#!/usr/bin/env python3
"""배터리 데이터 추출/감시 노드.

입력  /mavros/battery (sensor_msgs/BatteryState), /mavros/state
출력  /battery/summary (std_msgs/String, JSON)   전압, 셀 전압, 전류, 전력, 소모 mAh, 잔량 %, 남은 비행시간
      data/flights/<시각>/battery.csv              1 Hz 기록
경고  셀 전압 warn/crit 임계값, 잔량(reserve) 도달 시 ROS 경고 로그

잔존 수명: battery_health.py — 비행마다 실제 용량/내부저항을 추정해 data/battery/<battery_id>.json 에 누적,
          SOH(%)와 교체 기준(80%)까지 남은 사이클(RUL)을 예측. 배터리 팩마다 battery_id 를 다르게 지정.
이번 비행 남은 시간: 평균 전류 기반(용량) + 부하 셀전압 하강 추세 기반 중 보수적인 값

T1000 실기체: 6S 22000 mAh (BATT_CAPACITY=22000, DroneCAN 배터리 모니터)
"""
from collections import deque
import csv
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy

from mavros_msgs.msg import State
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from .battery_health import BatteryHealth
from .common import LATCHED, flight_dir


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__("battery_monitor")
        p = self.declare_parameter
        self.capacity = p("capacity_mah", 22000.0).value
        self.cells_param = p("cells", 6).value          # 0 이면 전압으로 자동 추정
        self.warn_cell = p("warn_cell_v", 3.60).value
        self.crit_cell = p("crit_cell_v", 3.45).value
        self.reserve_pct = p("reserve_pct", 25.0).value  # 이 잔량에서 복귀해야 한다고 보는 기준
        self.rest_wait = p("rest_wait_sec", 20.0).value   # 착륙 후 휴지 전압 측정까지 대기
        bid = p("battery_id", "t1000_pack1").value
        hist_dir = p("history_dir", "/root/drone_ws/data/battery").value
        self.health = BatteryHealth(os.path.join(hist_dir, f"{bid}.json"), bid, self.capacity,
                                    self.cells_param or 6, p("rated_cycles", 300).value,
                                    p("eol_soh_pct", 80.0).value, p("min_soc_drop_pct", 15.0).value)
        self.health_report = self.health.report()
        self.rest_v = None          # 무부하 상태 팩 전압
        self.was_armed = False
        self.disarm_t = None
        self.trend = deque(maxlen=240)   # (t, 부하 셀전압) 비행 중

        self.state = None
        self.batt = None
        self.t_last = None
        self.consumed_mah = 0.0
        self.i_avg = None           # 비행 중 평균 전류 (EMA, A)
        self.v_min = None
        self.level = "OK"
        self.armed_since = None

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, "/mavros/state", lambda m: setattr(self, "state", m), latched)
        self.create_subscription(BatteryState, "/mavros/battery", self.on_batt, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, "/battery/summary", LATCHED)

        self.path = os.path.join(flight_dir(), "battery.csv")
        self.f = open(self.path, "a", newline="")
        self.w = csv.writer(self.f)
        if self.f.tell() == 0:
            self.w.writerow(["t_unix", "armed", "mode", "voltage_v", "cell_v", "current_a", "power_w",
                             "consumed_mah", "remaining_pct", "est_flight_min", "temp_c", "level"])
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f"배터리 로그 → {self.path}")

    def on_batt(self, m: BatteryState):
        now = time.monotonic()
        cur = abs(m.current) if math.isfinite(m.current) else 0.0
        if self.t_last is not None and cur > 0:
            self.consumed_mah += cur * (now - self.t_last) / 3.6     # A*s → mAh
        self.t_last = now
        armed = bool(self.state and self.state.armed)
        if armed and cur > 0.5:
            self.i_avg = cur if self.i_avg is None else 0.97 * self.i_avg + 0.03 * cur
        self.batt = m
        self.flight_tracking(armed, float(m.voltage), cur, now)

    def flight_tracking(self, armed, v, cur, now):
        """비행 시작/종료를 감지해 배터리 건강 이력에 기록."""
        if v < 1.0:
            return
        if not armed and cur < 1.5:
            self.rest_v = v if self.rest_v is None else 0.8 * self.rest_v + 0.2 * v
        if armed and not self.was_armed:
            if self.health.fl is None:
                self.health.start_flight(self.rest_v, self.consumed_mah)
                self.get_logger().info(f"비행 시작 기록: 휴지 전압 {self.rest_v or 0:.2f} V")
            self.disarm_t = None
        if armed:
            self.health.sample(v, cur)
            self.trend.append((now, v / (self.cells_param or 6)))
        if not armed and self.was_armed:
            self.disarm_t = now
            self.rest_v = None
        if self.disarm_t and now - self.disarm_t > self.rest_wait and cur < 1.5 and self.rest_v:
            rec = self.health.end_flight(self.rest_v, self.consumed_mah)
            self.disarm_t = None
            self.trend.clear()
            self.health_report = self.health.report()
            if rec:
                h = self.health_report
                self.get_logger().info(
                    f"비행 기록 저장: {rec['used_mah']} mAh, 추정 용량 {rec['capacity_est_mah']} mAh, "
                    f"내부저항 {rec['r_int_mohm']} mΩ → SOH {h.get('soh_pct', '?')}%, "
                    f"잔존 수명 약 {h['rul_cycles']} 사이클 ({h['rul_method']})")
                for w in h["warnings"]:
                    self.get_logger().warn(f"배터리 수명: {w}")
        self.was_armed = armed

    def voltage_trend_min(self):
        """최근 부하 셀전압 하강 추세로 위험 전압(crit)까지 남은 분."""
        if len(self.trend) < 30 or self.trend[-1][0] - self.trend[0][0] < 30:
            return None
        t0 = self.trend[0][0]
        xs = [t - t0 for t, _ in self.trend]
        ys = [v for _, v in self.trend]
        n = len(xs)
        mx, my = sum(xs) / n, sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx else 0
        if b >= -1e-6:
            return None
        return max(0.0, (ys[-1] - self.crit_cell) / -b / 60.0)

    def cells(self, v):
        if self.cells_param > 0:
            return self.cells_param
        return max(1, round(v / 3.85))

    def compute(self):
        m = self.batt
        if m is None:
            return None
        v = float(m.voltage)
        n = self.cells(v)
        cells = [c for c in m.cell_voltage if math.isfinite(c) and 2.0 < c < 5.0]
        cell_v = min(cells) if len(cells) >= 2 else v / n       # 개별 셀 정보가 있으면 최저 셀
        cur = abs(m.current) if math.isfinite(m.current) else 0.0
        pct = float(m.percentage) * 100 if math.isfinite(m.percentage) and m.percentage >= 0 else None
        if pct is None:     # 전압 기반 근사 (LiPo 휴지 전압)
            pct = max(0.0, min(100.0, (cell_v - 3.5) / (4.2 - 3.5) * 100))
        remain_mah = self.capacity * pct / 100.0
        usable = max(0.0, remain_mah - self.capacity * self.reserve_pct / 100.0)
        i_est = self.i_avg or (cur if cur > 2 else None)
        est_min = usable / 1000.0 / i_est * 60 if i_est else None
        est_v = self.voltage_trend_min()
        est_final = min(x for x in (est_min, est_v) if x is not None) if (est_min or est_v) else None
        temp = float(m.temperature) if math.isfinite(m.temperature) and m.temperature != 0 else None
        self.v_min = v if self.v_min is None else min(self.v_min, v)
        if v < 1.0:
            level = "NO_DATA"
        elif cell_v <= self.crit_cell:
            level = "CRITICAL"
        elif cell_v <= self.warn_cell or pct <= self.reserve_pct:
            level = "LOW"
        else:
            level = "OK"
        return {
            "voltage_v": round(v, 2), "cells": n, "cell_v": round(cell_v, 3), "current_a": round(cur, 2),
            "power_w": round(v * cur, 1), "consumed_mah": round(self.consumed_mah, 0),
            "remaining_pct": round(pct, 1), "remaining_mah": round(remain_mah, 0),
            "avg_flight_current_a": round(self.i_avg, 2) if self.i_avg else None,
            "est_flight_min_to_reserve": round(est_final, 1) if est_final is not None else None,
            "est_min_capacity": round(est_min, 1) if est_min is not None else None,
            "est_min_voltage_trend": round(est_v, 1) if est_v is not None else None,
            "rest_v": round(self.rest_v, 2) if self.rest_v else None,
            "health": self.health_report,
            "temp_c": round(temp, 1) if temp is not None else None, "voltage_min_v": round(self.v_min, 2),
            "capacity_mah": self.capacity, "reserve_pct": self.reserve_pct, "level": level,
        }

    def tick(self):
        s = self.compute()
        if s is None:
            self.get_logger().warn("배터리 데이터 없음 (/mavros/battery)", throttle_duration_sec=30)
            return
        st = self.state
        s["armed"] = bool(st and st.armed)
        s["mode"] = st.mode if st else ""
        s["t"] = time.time()
        self.pub.publish(String(data=json.dumps(s)))
        self.w.writerow([f"{s['t']:.1f}", int(s["armed"]), s["mode"], s["voltage_v"], s["cell_v"], s["current_a"],
                         s["power_w"], s["consumed_mah"], s["remaining_pct"],
                         s["est_flight_min_to_reserve"] if s["est_flight_min_to_reserve"] is not None else "",
                         s["temp_c"] if s["temp_c"] is not None else "", s["level"]])
        self.f.flush()
        if s["level"] != self.level:
            msg = (f"배터리 {s['level']}: {s['voltage_v']} V (셀 {s['cell_v']} V), 잔량 {s['remaining_pct']}%")
            (self.get_logger().error if s["level"] == "CRITICAL" else
             self.get_logger().warn if s["level"] == "LOW" else self.get_logger().info)(msg)
            self.level = s["level"]

    def destroy_node(self):
        self.f.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
