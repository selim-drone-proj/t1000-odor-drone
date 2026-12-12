#!/usr/bin/env python3
"""업로드된 미션 자동 수행 (ArduCopter): GUIDED → 시동 → 이륙 → AUTO → (미션 끝 RTL) → 착륙/시동해제.

안전장치
  - FCU_URL 이 시리얼(/dev/...)이면 실기체로 보고 실행을 거부한다. 실기체 비행은 조종자가 RC 로
    대기하는 상태에서 QGC 로 시작하는 것을 권장. 꼭 필요하면 -p allow_real:=true (책임하에).
  - 시동 요청은 2초 간격으로만 재시도 (Pre-arm 실패 메시지는 로그로 출력)

    ros2 run odor_monitor mission_runner --ros-args -p takeoff_alt:=20.0
"""
import time

import rclpy
import rclpy.time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy

from mavros_msgs.msg import State, WaypointList, WaypointReached, StatusText
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from std_msgs.msg import Float64

from .common import is_real_vehicle


class MissionRunner(Node):
    def __init__(self):
        super().__init__("mission_runner")
        self.alt = self.declare_parameter("takeoff_alt", 20.0).value
        self.allow_real = self.declare_parameter("allow_real", False).value

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = None
        self.wps = None
        self.rel_alt = 0.0
        self.phase = "WAIT"
        self.pending = None
        self.last_call = 0.0
        self.t_phase = time.monotonic()
        self.was_airborne = False

        self.t_start = self.get_clock().now()
        self.create_subscription(State, "/mavros/state", self.on_state, latched)
        self.create_subscription(WaypointList, "/mavros/mission/waypoints", lambda m: setattr(self, "wps", m), latched)
        self.create_subscription(WaypointReached, "/mavros/mission/reached", self.on_reached, 10)
        self.create_subscription(Float64, "/mavros/global_position/rel_alt",
                                 lambda m: setattr(self, "rel_alt", m.data), qos_profile_sensor_data)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self.on_text, qos_profile_sensor_data)
        self.cli_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.cli_arm = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cli_tko = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self.create_timer(0.2, self.tick)

        if is_real_vehicle() and not self.allow_real:
            self.get_logger().error("FCU_URL 이 시리얼 장치(실기체)입니다. 자동 시동/이륙을 거부합니다. "
                                    "실기체는 QGC/RC 로 시작하세요 (강제: -p allow_real:=true).")
            self.phase = "REFUSED"

    def on_state(self, m):
        # /mavros/state 는 TRANSIENT_LOCAL: 구독 직후 과거 상태(예: armed=true)가 재전송될 수 있으므로
        # 노드 시작 이전 타임스탬프 메시지는 버린다
        if rclpy.time.Time.from_msg(m.header.stamp) < self.t_start:
            return
        self.state = m

    def on_reached(self, m):
        self.get_logger().info(f"WP {m.wp_seq} 도달")

    def on_text(self, m):
        if "PreArm" in m.text or "Arm" in m.text or m.severity <= 3:
            self.get_logger().warn(f"[FCU] {m.text}", throttle_duration_sec=5)

    def call(self, cli, req, interval=2.0):
        if self.pending is not None and not self.pending.done():
            return None
        if self.pending is not None:
            res, self.pending = self.pending.result(), None
            return res
        if time.monotonic() - self.last_call < interval or not cli.service_is_ready():
            return None
        self.last_call = time.monotonic()
        self.pending = cli.call_async(req)
        return None

    def goto(self, phase):
        self.get_logger().info(f"{self.phase} → {phase}")
        self.phase, self.t_phase = phase, time.monotonic()
        self.pending = None

    def tick(self):
        s = self.state
        if self.phase in ("REFUSED", "DONE") or s is None:
            return
        n_wp = len(self.wps.waypoints) if self.wps else 0
        if self.phase == "WAIT":
            if s.connected and n_wp > 2:
                self.get_logger().info(f"FCU 연결, 미션 {n_wp}개 항목 확인")
                self.goto("GUIDED")
            else:
                self.get_logger().info("FCU 연결/미션 업로드 대기 (survey_planner upload:=true)",
                                       throttle_duration_sec=10)
        elif self.phase == "GUIDED":
            if s.mode == "GUIDED":
                self.goto("ARM")
            else:
                self.call(self.cli_mode, SetMode.Request(custom_mode="GUIDED"))
        elif self.phase == "ARM":
            if s.armed:
                self.goto("TAKEOFF")
            else:
                self.call(self.cli_arm, CommandBool.Request(value=True))
                if time.monotonic() - self.t_phase > 120:
                    self.get_logger().error("2분 동안 시동 실패 → 중단 (Pre-arm 메시지 확인)")
                    self.goto("DONE")
        elif self.phase == "TAKEOFF":
            if self.rel_alt > 0.9 * self.alt:
                self.was_airborne = True
                self.goto("AUTO")
            elif time.monotonic() - self.t_phase < 3 or self.rel_alt < 0.5:
                r = self.call(self.cli_tko, CommandTOL.Request(altitude=float(self.alt)), interval=3.0)
                if r is not None and not r.success:
                    self.get_logger().warn("이륙 명령 거부, 재시도")
            if not s.armed:
                self.get_logger().error("이륙 중 시동 해제됨 → 처음부터")
                self.goto("GUIDED")
        elif self.phase == "AUTO":
            if s.mode == "AUTO":
                self.goto("MISSION")
            else:
                self.call(self.cli_mode, SetMode.Request(custom_mode="AUTO"), interval=1.0)
        elif self.phase == "MISSION":
            cur = self.wps.current_seq if self.wps else -1
            self.get_logger().info(f"미션 수행 중: 모드 {s.mode}, 현재 WP {cur}/{n_wp - 1}, 고도 {self.rel_alt:.1f} m",
                                   throttle_duration_sec=10)
            if not s.armed:
                self.get_logger().info("착륙 및 시동 해제 → 미션 완료")
                self.goto("DONE")


def main():
    rclpy.init()
    node = MissionRunner()
    try:
        while rclpy.ok() and node.phase not in ("DONE", "REFUSED"):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
