#!/usr/bin/env python3
"""악취 센서 입력 노드 → /odor/reading (odor_msgs/OdorReading, 위치 태깅).

source 파라미터로 센서 경로를 고른다.
  mavlink : 비행컨트롤러 Lua 스크립트(odor_sensor.lua)가 텔레메트리로 보내는 NAMED_VALUE_FLOAT
            (/mavros/debug_value/named_value_float). 동반컴퓨터 없이 라디오만으로 수신. ← 기본
  serial  : 지상/동반컴퓨터에 직접 연결한 센서. 한 줄에 "ODOR=1.2,H2S=0.5" 또는 JSON 형식
  sim     : 지상 측 플룸 모사 (Lua 스크립트가 없는 PX4 SITL 등에서 사용)

    ros2 run odor_monitor odor_sensor --ros-args -p source:=mavlink
"""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import DebugValue, HomePosition
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from odor_msgs.msg import OdorReading

from .common import Plume, geo_to_enu


class OdorSensor(Node):
    def __init__(self):
        super().__init__("odor_sensor")
        p = self.declare_parameter
        self.source = p("source", "mavlink").value
        self.primary = p("primary_key", "ODOR").value
        self.stale_sec = p("stale_sec", 3.0).value
        # serial
        self.port = p("serial_port", "/dev/ttyUSB1").value
        self.baud = p("serial_baud", 9600).value
        # sim
        self.rate = p("sim_rate_hz", 2.0).value
        self.plume = Plume(p("sim_src_n", 60.0).value, p("sim_src_e", -40.0).value, 0.0,
                           p("sim_wind_from_deg", 225.0).value, p("sim_wind_ms", 3.0).value,
                           p("sim_q", 4000.0).value)

        self.fix = None
        self.pose = None
        self.rel_alt = None
        self.home = None
        self.channels = {}          # name -> (value, t)
        self.count = 0

        sd = qos_profile_sensor_data
        self.create_subscription(NavSatFix, "/mavros/global_position/global", self.on_fix, sd)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: setattr(self, "pose", m), sd)
        self.create_subscription(Float64, "/mavros/global_position/rel_alt",
                                 lambda m: setattr(self, "rel_alt", m.data), sd)
        self.create_subscription(HomePosition, "/mavros/home_position/home",
                                 lambda m: setattr(self, "home", m), sd)
        self.pub = self.create_publisher(OdorReading, "/odor/reading", 50)

        if self.source == "mavlink":
            self.create_subscription(DebugValue, "/mavros/debug_value/named_value_float", self.on_named, 50)
        elif self.source == "serial":
            threading.Thread(target=self.serial_loop, daemon=True).start()
        elif self.source == "sim":
            self.create_timer(1.0 / self.rate, self.sim_tick)
        else:
            raise ValueError(f"unknown source '{self.source}' (mavlink|serial|sim)")
        self.create_timer(10.0, self.heartbeat)
        self.get_logger().info(f"odor_sensor source={self.source} primary={self.primary}")

    def on_fix(self, m):
        if m.status.status >= 0 and math.isfinite(m.latitude):
            self.fix = m

    # ------------------------------------------------------------ sources
    def on_named(self, m: DebugValue):
        if m.type != DebugValue.TYPE_NAMED_VALUE_FLOAT:
            return
        name = m.name.strip("\x00 ").upper()
        now = time.monotonic()
        self.channels[name] = (m.value_float, now)
        if name == self.primary:      # 주 채널이 들어올 때 한 건으로 묶어 발행
            self.emit({k: v for k, (v, t) in self.channels.items() if now - t < self.stale_sec})

    def serial_loop(self):
        import serial
        while rclpy.ok():
            try:
                with serial.Serial(self.port, self.baud, timeout=1) as s:
                    self.get_logger().info(f"serial sensor open {self.port}@{self.baud}")
                    while rclpy.ok():
                        line = s.readline().decode(errors="ignore").strip()
                        vals = self.parse_line(line)
                        if vals:
                            self.emit(vals)
            except Exception as e:  # 장치 분리/재연결
                self.get_logger().warn(f"serial {self.port}: {e}; 3초 후 재시도", throttle_duration_sec=15)
                time.sleep(3)

    def parse_line(self, line):
        if not line:
            return None
        try:
            if line.startswith("{"):
                d = json.loads(line)
            else:
                d = dict(kv.split("=", 1) for kv in line.replace(";", ",").split(",") if "=" in kv)
            vals = {k.strip().upper(): float(v) for k, v in d.items()}
        except (ValueError, TypeError):
            return None
        if self.primary not in vals and vals:
            vals[self.primary] = next(iter(vals.values()))
        return vals

    def sim_tick(self):
        if self.pose is None:
            return
        p = self.pose.pose.position          # ENU: x=동, y=북
        ppm = self.plume.ppm(p.y, p.x, p.z)
        import random
        ppm = max(0.0, ppm * (1 + random.uniform(-0.08, 0.08)) + random.uniform(-0.01, 0.01))
        self.emit({"ODOR": ppm, "H2S": ppm * 0.6, "NH3": ppm * 0.3 + 0.05, "VOC": ppm * 1.8 + 0.2})

    # ------------------------------------------------------------ output
    def emit(self, vals):
        if self.primary not in vals:
            return
        m = OdorReading()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.source = self.source
        m.odor_ppm = float(vals[self.primary])
        m.names = list(vals.keys())
        m.values = [float(v) for v in vals.values()]
        if self.fix is not None:
            m.latitude, m.longitude = self.fix.latitude, self.fix.longitude
        if self.rel_alt is not None:
            m.altitude_rel = float(self.rel_alt)
        if self.pose is not None:
            m.position = self.pose.pose.position
            if self.rel_alt is None:
                m.altitude_rel = float(m.position.z)
        elif self.fix is not None and self.home is not None:
            e, n = geo_to_enu(self.fix.latitude, self.fix.longitude,
                              self.home.geo.latitude, self.home.geo.longitude)
            m.position.x, m.position.y, m.position.z = e, n, float(m.altitude_rel)
        m.position_valid = self.pose is not None or (self.fix is not None and self.home is not None)
        self.pub.publish(m)
        self.count += 1

    def heartbeat(self):
        if self.count == 0:
            hint = {"mavlink": "FC 에 odor_sensor.lua 설치/SCR_ENABLE=1, MAVROS debug_value 플러그인 확인",
                    "serial": f"{self.port} 연결/보율 확인", "sim": "/mavros/local_position/pose 대기 중"}
            self.get_logger().warn(f"아직 악취 데이터 없음 → {hint[self.source]}")
        else:
            self.get_logger().info(f"악취 측정 {self.count}건 수신", throttle_duration_sec=60)


def main():
    rclpy.init()
    node = OdorSensor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
