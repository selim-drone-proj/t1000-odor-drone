#!/usr/bin/env python3
"""MAVROS OFFBOARD 예제: 이륙 → 지정 고도 호버링 → 착륙.

    ros2 run px4_mission offboard_hover --ros-args -p altitude:=2.0 -p hover_sec:=10.0
    ros2 run px4_mission offboard_hover --ros-args -p altitude:=5.0 -p square_size:=8.0   # 사각형 경로

⚠ 실기체에서는 프로펠러/안전 확인 후, 조종기로 즉시 모드 전환이 가능한 상태에서만 실행.
   PX4 는 OFFBOARD 진입 전과 유지 중에 2 Hz 이상 setpoint 스트림을 요구한다.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL


class OffboardHover(Node):
    def __init__(self):
        super().__init__("offboard_hover")
        self.altitude = self.declare_parameter("altitude", 2.0).value
        self.hover_sec = self.declare_parameter("hover_sec", 10.0).value
        self.square = self.declare_parameter("square_size", 0.0).value  # >0 이면 호버 후 사각형 비행
        self.wps, self.wp_i = [], 0

        self.state = State()
        self.pose = None
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, "/mavros/state", self._on_state, latched)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose",
                                 self._on_pose, qos_profile_sensor_data)
        self.sp_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)

        self.arm_cli = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.mode_cli = self.create_client(SetMode, "/mavros/set_mode")
        self.land_cli = self.create_client(CommandTOL, "/mavros/cmd/land")

        self.target = None
        self.phase = "WAIT_CONNECT"
        self.t_phase = self.now()
        self.sp_count = 0
        self.pending = None
        self.last_call = 0.0
        self.create_timer(0.05, self.loop)  # 20 Hz

    # ---------------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, m):
        self.state = m

    def _on_pose(self, m):
        self.pose = m

    def goto(self, phase):
        self.get_logger().info(f"→ {phase}")
        self.phase, self.t_phase = phase, self.now()

    def call(self, cli, req, min_interval=1.0):
        """Send a service request at most once per min_interval, never overlapping."""
        if self.pending is not None and not self.pending.done():
            return
        if self.now() - self.last_call < min_interval or not cli.service_is_ready():
            return
        self.last_call = self.now()
        self.pending = cli.call_async(req)

    def publish_sp(self):
        if self.target is None:
            return
        self.target.header.stamp = self.get_clock().now().to_msg()
        self.sp_pub.publish(self.target)
        self.sp_count += 1

    # ------------------------------------------------------------------ FSM
    def loop(self):
        self.publish_sp()
        elapsed = self.now() - self.t_phase

        if self.phase == "WAIT_CONNECT":
            if self.state.connected and self.pose is not None:
                self.target = PoseStamped()
                self.target.header.frame_id = "map"
                self.target.pose.position.x = self.pose.pose.position.x
                self.target.pose.position.y = self.pose.pose.position.y
                self.target.pose.position.z = self.pose.pose.position.z + self.altitude
                self.target.pose.orientation = self.pose.pose.orientation
                self.sp_count = 0
                self.goto("STREAM_SETPOINTS")

        elif self.phase == "STREAM_SETPOINTS":
            if self.sp_count >= 40:  # 2 s @ 20 Hz before switching mode
                self.goto("SET_OFFBOARD")

        elif self.phase == "SET_OFFBOARD":
            if self.state.mode == "OFFBOARD":
                self.goto("ARM")
            elif elapsed > 0.5:
                self.call(self.mode_cli, SetMode.Request(custom_mode="OFFBOARD"))

        elif self.phase == "ARM":
            if self.state.armed:
                self.goto("CLIMB")
            elif elapsed > 0.5:
                self.call(self.arm_cli, CommandBool.Request(value=True))
            if elapsed > 15:
                self.get_logger().error("아밍 실패 (pre-arm 체크 확인). 종료.")
                self.goto("DONE")

        elif self.phase == "CLIMB":
            if self.pose and abs(self.pose.pose.position.z - self.target.pose.position.z) < 0.3:
                self.goto("HOVER")
            elif elapsed > 30:
                self.get_logger().warn("목표 고도 미도달, 착륙으로 전환")
                self.goto("LAND")

        elif self.phase == "HOVER":
            if elapsed > self.hover_sec:
                if self.square > 0:
                    x0, y0, a = self.target.pose.position.x, self.target.pose.position.y, self.square
                    self.wps = [(x0 + a, y0), (x0 + a, y0 + a), (x0, y0 + a), (x0, y0)]
                    self.wp_i = 0
                    self.goto("SQUARE")
                else:
                    self.goto("LAND")

        elif self.phase == "SQUARE":
            wx, wy = self.wps[self.wp_i]
            self.target.pose.position.x, self.target.pose.position.y = wx, wy
            p = self.pose.pose.position
            if (p.x - wx) ** 2 + (p.y - wy) ** 2 < 0.4 ** 2:
                self.get_logger().info(f"웨이포인트 {self.wp_i + 1}/{len(self.wps)} 도달")
                self.wp_i += 1
                if self.wp_i >= len(self.wps):
                    self.goto("SETTLE")
            elif elapsed > 120:
                self.get_logger().warn("사각형 비행 시간 초과, 착륙")
                self.goto("LAND")

        elif self.phase == "SETTLE":
            # 관성으로 밀린 상태에서 바로 착륙하지 않도록 마지막 지점에서 정지 후 착륙
            if elapsed > 3.0:
                self.goto("LAND")

        elif self.phase == "LAND":
            if self.state.mode == "AUTO.LAND":
                self.goto("WAIT_DISARM")
            elif elapsed > 0.5:
                self.call(self.land_cli, CommandTOL.Request())

        elif self.phase == "WAIT_DISARM":
            if not self.state.armed:
                self.get_logger().info("착륙 및 디스아밍 완료")
                self.goto("DONE")

        if self.pose and int(self.now() * 1) != int((self.now() - 0.05) * 1):
            p = self.pose.pose.position
            self.get_logger().info(
                f"[{self.phase}] mode={self.state.mode} armed={self.state.armed} "
                f"pos=({p.x:+.2f},{p.y:+.2f},{p.z:+.2f})")


def main():
    rclpy.init()
    node = OffboardHover()
    try:
        while rclpy.ok() and node.phase != "DONE":
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
