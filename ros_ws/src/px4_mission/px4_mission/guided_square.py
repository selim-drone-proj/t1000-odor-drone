#!/usr/bin/env python3
"""ArduCopter GUIDED 제어 예제 (SITL 전용): 시동 → 이륙 → 사각형 → 착륙.

    python3 guided_square.py --ros-args -p altitude:=5.0 -p side:=8.0

안전장치
  - MAVROS 가 실제로 쓰는 fcu_url 을 조회해 로컬 SITL(127.0.0.1/localhost)이 아니면 거부한다.
    셸의 FCU_URL 환경변수는 MAVROS 의 실제 연결과 다를 수 있어 믿지 않는다.
  - 비행 중 모드가 GUIDED 에서 벗어나면(조종자 개입/failsafe) 즉시 명령을 멈추고 되돌리지 않는다.
  - 단계별 시간 초과, Ctrl+C 시 LAND 를 요청한다.
"""
import math
import re
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, StatusText
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

LOCAL_URL = re.compile(r"^(tcp|udp)://[^@]*@?(127\.0\.0\.1|localhost):\d+/?$")


class Abort(Exception):
    """비행 중단. land=True 이면 LAND 를 요청한다."""

    def __init__(self, msg, land=True):
        super().__init__(msg)
        self.land = land


class GuidedSquare(Node):
    def __init__(self):
        super().__init__("guided_square")
        self.alt = float(self.declare_parameter("altitude", 5.0).value)
        self.side = float(self.declare_parameter("side", 8.0).value)
        self.tol = float(self.declare_parameter("tolerance", 0.7).value)
        self.state = self.pose = None
        self.t_start = self.get_clock().now().nanoseconds
        self.flying = False          # GUIDED 이탈 감시 여부
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, "/mavros/state", self.on_state, latched)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self.on_text, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.mode_cli = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_cli = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.tko_cli = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.rate_cli = self.create_client(StreamRate, "/mavros/set_stream_rate")
        self.url_cli = self.create_client(GetParameters, "/mavros_router/get_parameters")

    def on_state(self, m):
        # /mavros/state 는 latched 라 접속 직후 과거 상태(이전 비행의 armed 등)가 재전송된다 → 무시
        if m.header.stamp.sec * 10**9 + m.header.stamp.nanosec >= self.t_start:
            self.state = m

    def on_pose(self, m):
        self.pose = m.pose

    def on_text(self, m):
        if m.severity <= 4:
            self.get_logger().warn(f"[FCU] {m.text}")

    def call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise Abort(f"서비스 없음: {cli.srv_name}")
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def check_pilot(self):
        if self.flying and (not self.state.connected or self.state.mode != "GUIDED" or not self.state.armed):
            raise Abort(f"GUIDED 이탈 (mode={self.state.mode}, armed={self.state.armed}, "
                        f"connected={self.state.connected}) → 명령 중지", land=False)

    def wait(self, cond, timeout, what, each=None, period=1.0):
        end, nxt = time.monotonic() + timeout, 0.0
        while not cond():
            if time.monotonic() > end:
                raise Abort(f"시간 초과: {what}")
            if each and time.monotonic() >= nxt:
                each()
                nxt = time.monotonic() + period
            rclpy.spin_once(self, timeout_sec=0.05)
            self.check_pilot()

    def require_sitl(self):
        res = self.call(self.url_cli, GetParameters.Request(names=["fcu_urls"]), 15.0)
        urls = list(res.values[0].string_array_value) if res and res.values else []
        if not urls or not all(LOCAL_URL.match(u) for u in urls):
            raise Abort(f"MAVROS 연결이 로컬 SITL 이 아닙니다 ({urls or '확인 불가'}) → 실행 거부", land=False)
        self.get_logger().info(f"SITL 연결 확인: {urls}")

    def goto(self, x, y, z):
        sp = PoseStamped()
        sp.header.frame_id = "map"
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = x, y, z
        sp.pose.orientation = self.hold_q      # 이륙 시 기수 방향 유지

        def send():
            sp.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(sp)

        def err():
            p = self.pose.position
            return math.dist((p.x, p.y, p.z), (x, y, z))
        self.wait(lambda: err() < self.tol, 60, f"목표점 ({x:.1f}, {y:.1f}, {z:.1f})", send, 0.2)
        self.get_logger().info(f"목표 도달 ({x:.1f}, {y:.1f}, {z:.1f}) 오차 {err():.2f} m")

    def fly(self):
        self.require_sitl()
        self.wait(lambda: self.state and self.state.connected, 60, "FCU 연결")
        if self.state.armed:
            raise Abort("이미 시동이 걸려 있음 → 실행 거부", land=False)
        self.wait(lambda: self.pose is not None, 120, "로컬 위치(EKF)",
                  lambda: self.call(self.rate_cli, StreamRate.Request(stream_id=0, message_rate=10, on_off=True)), 5.0)
        self.wait(lambda: self.state.mode == "GUIDED", 60, "GUIDED 모드",
                  lambda: self.call(self.mode_cli, SetMode.Request(custom_mode="GUIDED")), 2.0)
        self.wait(lambda: self.state.armed, 120, "시동 (Pre-arm 메시지 확인)",
                  lambda: self.call(self.arm_cli, CommandBool.Request(value=True)), 3.0)
        self.flying = True
        p = self.pose.position
        x0, y0, z0 = p.x, p.y, p.z
        self.hold_q = self.pose.orientation
        res = self.call(self.tko_cli, CommandTOL.Request(altitude=self.alt))
        if not res or not res.success:
            raise Abort("이륙 명령 거부")
        self.get_logger().info(f"시동 완료, {self.alt:.1f} m 이륙")
        z = z0 + self.alt
        self.wait(lambda: self.pose.position.z > z - self.tol, 60, "이륙 고도")
        s = self.side
        for dx, dy in ((s, 0), (s, s), (0, s), (0, 0)):
            self.goto(x0 + dx, y0 + dy, z)

    def land(self):
        self.flying = False
        self.wait(lambda: self.state.mode == "LAND" or not self.state.armed, 20, "LAND 모드",
                  lambda: self.call(self.mode_cli, SetMode.Request(custom_mode="LAND")), 2.0)
        self.get_logger().info("착륙 중")
        self.wait(lambda: not self.state.armed, 120, "착륙/시동 해제")
        self.get_logger().info("착륙 및 시동 해제 완료")


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)   # Ctrl+C 후에도 LAND 전송
    node = GuidedSquare()
    rc = 0
    try:
        try:
            node.fly()
            node.land()
        except (Abort, KeyboardInterrupt) as e:
            rc = 1
            node.get_logger().error(str(e) or "사용자 중단")
            if getattr(e, "land", True) and node.state and node.state.armed:
                node.land()
    except Abort as e:
        node.get_logger().error(f"착륙 확인 실패: {e}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
