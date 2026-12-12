#!/usr/bin/env python3
"""드론 작동 점검 (ArduPilot/PX4 공용) (MAVROS / ROS 2).

연결 상태, 비행 모드, 배터리, GPS, 자세, 텔레메트리 링크 품질, FCU 경고 메시지를
일정 시간 수집한 뒤 PASS / WARN / FAIL 요약을 출력한다.

    python3 scripts/drone_check.py            # 15초 점검
    python3 scripts/drone_check.py -d 30 -w   # 30초, 실시간 출력
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import BatteryState, NavSatFix, Imu
from mavros_msgs.msg import State, StatusText, RadioStatus, GPSRAW, EstimatorStatus

GPS_FIX = {0: "NO_GPS", 1: "NO_FIX", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK_FLOAT", 6: "RTK_FIXED"}
SEVERITY = {0: "EMERG", 1: "ALERT", 2: "CRIT", 3: "ERROR", 4: "WARN", 5: "NOTICE", 6: "INFO", 7: "DEBUG"}
OK, WARN, FAIL = "\033[32mPASS\033[0m", "\033[33mWARN\033[0m", "\033[31mFAIL\033[0m"


def quat_to_rpy(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    siny = 2 * (q.w * q.z + q.x * q.y)
    cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
    return tuple(math.degrees(a) for a in (math.atan2(sinr, cosr), math.asin(sinp), math.atan2(siny, cosy)))


class Rate:
    def __init__(self):
        self.count, self.first, self.last = 0, None, None

    def tick(self):
        now = time.monotonic()
        self.first = self.first or now
        self.last = now
        self.count += 1

    def hz(self):
        if self.count < 2:
            return 0.0
        return (self.count - 1) / max(self.last - self.first, 1e-6)

    def stale(self, sec=2.0):
        return self.last is None or time.monotonic() - self.last > sec


class DroneCheck(Node):
    def __init__(self, ns):
        super().__init__("drone_check")
        self.state = self.batt = self.fix = self.gps = self.imu = self.radio = self.est = None
        self.texts = []
        self.rates = {k: Rate() for k in ("state", "imu", "batt", "gps", "radio")}
        self.connected_ever = False

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sd = qos_profile_sensor_data
        sub = self.create_subscription
        sub(State, f"{ns}/state", self.on_state, latched)
        sub(BatteryState, f"{ns}/battery", self.on_batt, sd)
        sub(NavSatFix, f"{ns}/global_position/raw/fix", lambda m: setattr(self, "fix", m), sd)
        sub(GPSRAW, f"{ns}/gpsstatus/gps1/raw", self.on_gps, sd)
        sub(Imu, f"{ns}/imu/data", self.on_imu, sd)
        sub(RadioStatus, f"{ns}/radio_status", self.on_radio, sd)
        sub(EstimatorStatus, f"{ns}/estimator_status", lambda m: setattr(self, "est", m), sd)
        sub(StatusText, f"{ns}/statustext/recv", self.on_text, sd)  # MAVROS publishes it BEST_EFFORT

    def on_state(self, m):
        self.state = m
        self.rates["state"].tick()
        self.connected_ever |= m.connected

    def on_batt(self, m):
        self.batt = m
        self.rates["batt"].tick()

    def on_gps(self, m):
        self.gps = m
        self.rates["gps"].tick()

    def on_imu(self, m):
        self.imu = m
        self.rates["imu"].tick()

    def on_radio(self, m):
        self.radio = m
        self.rates["radio"].tick()

    def on_text(self, m):
        self.texts.append((m.severity, m.text))
        if m.severity <= 4:
            self.get_logger().warn(f"[FCU {SEVERITY.get(m.severity, m.severity)}] {m.text}")
        else:
            self.get_logger().info(f"[FCU] {m.text}")

    # ------------------------------------------------------------------ report
    def live_line(self):
        s = self.state
        parts = [f"conn={'Y' if s and s.connected else 'N'}",
                 f"mode={s.mode if s else '-'}",
                 f"armed={'Y' if s and s.armed else 'N'}"]
        if self.batt:
            parts.append(f"batt={self.batt.voltage:.2f}V")
        if self.gps:
            parts.append(f"gps={GPS_FIX.get(self.gps.fix_type, self.gps.fix_type)}/{self.gps.satellites_visible}sat")
        if self.imu:
            r, p, y = quat_to_rpy(self.imu.orientation)
            parts.append(f"rpy=({r:+.1f},{p:+.1f},{y:+.1f})")
        if self.radio:
            parts.append(f"rssi={self.radio.rssi}/{self.radio.remrssi}")
        return "  ".join(parts)

    def report(self):
        rows = []
        add = lambda name, st, detail: rows.append((name, st, detail))

        s = self.state
        if s is None:
            add("MAVROS", FAIL, "/mavros/state 수신 없음 → mavros 컨테이너가 실행 중인지 확인")
        elif not s.connected:
            add("FCU 연결", FAIL, "MAVROS는 떴지만 하트비트 없음 → 포트/보율(FCU_URL), 배선, 라디오 페어링 확인")
        else:
            add("FCU 연결", OK, f"heartbeat OK, state {self.rates['state'].hz():.1f} Hz")
            add("비행 모드", OK, f"{s.mode}  armed={s.armed}  system_status={s.system_status}")

        if s and s.connected:
            imu_hz = self.rates["imu"].hz()
            if self.imu is None:
                add("IMU/자세", FAIL, "/mavros/imu/data 수신 없음")
            else:
                r, p, y = quat_to_rpy(self.imu.orientation)
                st = OK if imu_hz >= 5 else WARN
                add("IMU/자세", st, f"roll {r:+.1f}° pitch {p:+.1f}° yaw {y:+.1f}°  ({imu_hz:.1f} Hz)")
                if abs(r) > 10 or abs(p) > 10:
                    add("수평", WARN, "기체가 10° 이상 기울어짐 → 평평한 곳에서 레벨 캘리브레이션 확인")

            b = self.batt
            if b is None:
                add("배터리", WARN, "배터리 정보 없음 (USB 전원만 연결 시 정상)")
            else:
                pct = f"{b.percentage * 100:.0f}%" if b.percentage >= 0 else "?"
                st = OK if b.voltage > 6.0 else WARN
                add("배터리", st, f"{b.voltage:.2f} V  {pct}"
                    + ("" if b.voltage > 6.0 else "  (USB 전원 또는 전압 센서 미설정)"))

            g = self.gps
            if g is None:
                add("GPS", WARN, "GPS 정보 없음 (GPS 미장착 또는 gps_status 플러그인 비활성)")
            else:
                fx = GPS_FIX.get(g.fix_type, g.fix_type)
                st = OK if g.fix_type >= 3 and g.satellites_visible >= 8 else WARN
                extra = ""
                if self.fix and self.fix.status.status >= 0:
                    extra = f"  lat {self.fix.latitude:.6f} lon {self.fix.longitude:.6f}"
                add("GPS", st, f"fix={fx} sats={g.satellites_visible} hdop={g.eph / 100:.1f}{extra}"
                    + ("" if st == OK else "  (실외에서 3D fix / 8개 이상 권장)"))

            if self.radio is None:
                add("텔레메트리 링크", OK, "RADIO_STATUS 없음 (USB 직결/비 SiK 라디오면 정상)")
            else:
                rd = self.radio
                st = OK if min(rd.rssi, rd.remrssi) > 100 and rd.rxerrors < 50 else WARN
                add("텔레메트리 링크", st, f"rssi {rd.rssi} / remote {rd.remrssi}, noise {rd.noise}/{rd.remnoise}, "
                    f"rxerr {rd.rxerrors}, fixed {rd.fixed}, txbuf {rd.txbuf}%")

            errs = [t for sev, t in self.texts if sev <= 4]
            if errs:
                add("FCU 경고", WARN, f"{len(errs)}건 → " + " | ".join(dict.fromkeys(errs))[:300])
            else:
                add("FCU 경고", OK, "점검 시간 동안 경고/오류 메시지 없음")

        print("\n================ 드론 점검 결과 ================")
        for name, st, detail in rows:
            print(f" {st}  {name:<10} {detail}")
        print("================================================")
        prearm = [t for _, t in self.texts if "arm" in t.lower() or "preflight" in t.lower()]
        if prearm:
            print("Pre-arm / Preflight 관련 메시지:")
            for t in dict.fromkeys(prearm):
                print("  -", t)
        return all(st != FAIL for _, st, _ in rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--duration", type=float, default=15.0, help="점검 시간(초)")
    ap.add_argument("-w", "--watch", action="store_true", help="1초마다 실시간 상태 출력")
    ap.add_argument("--ns", default="/mavros", help="MAVROS 네임스페이스")
    args = ap.parse_args()

    rclpy.init()
    node = DroneCheck(args.ns)
    print(f"{args.duration:.0f}초 동안 {args.ns} 토픽 수집 중... (Ctrl+C 로 조기 종료)")
    end = time.monotonic() + args.duration
    next_print = time.monotonic()
    ok = False
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if args.watch and time.monotonic() >= next_print:
                print(node.live_line())
                next_print += 1.0
    except KeyboardInterrupt:
        pass
    finally:
        ok = node.report()
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
