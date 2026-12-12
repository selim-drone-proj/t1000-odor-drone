#!/usr/bin/env python3
"""MAVROS → RViz 브리지.

- /mavros/local_position/pose (ENU, map)  →  TF  map → base_link
- 비행 궤적                                →  /drone/path        (nav_msgs/Path)
- 현재 setpoint                           →  /drone/setpoint_marker (visualization_msgs/Marker)
- 상태 텍스트(모드/아밍/고도/배터리)       →  /drone/status_marker
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import BatteryState
from visualization_msgs.msg import Marker
from mavros_msgs.msg import State, PositionTarget
from tf2_ros import TransformBroadcaster


class RvizBridge(Node):
    def __init__(self):
        super().__init__("rviz_bridge")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.path_len = self.declare_parameter("path_max_points", 3000).value
        self.min_step = self.declare_parameter("path_min_step_m", 0.05).value

        self.tf = TransformBroadcaster(self)
        self.path = Path()
        self.path.header.frame_id = self.map_frame
        self.state, self.batt, self.pose = State(), None, None

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sd = qos_profile_sensor_data
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.on_pose, sd)
        self.create_subscription(State, "/mavros/state", lambda m: setattr(self, "state", m),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(BatteryState, "/mavros/battery", lambda m: setattr(self, "batt", m), sd)
        self.create_subscription(PoseStamped, "/mavros/setpoint_position/local", self.on_sp_pose, 10)
        self.create_subscription(PositionTarget, "/mavros/setpoint_raw/target_local", self.on_sp_raw, sd)

        self.path_pub = self.create_publisher(Path, "/drone/path", latched)
        self.sp_pub = self.create_publisher(Marker, "/drone/setpoint_marker", 10)
        self.txt_pub = self.create_publisher(Marker, "/drone/status_marker", 10)
        self.create_timer(0.5, self.publish_status)

    def on_pose(self, m):
        self.pose = m
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.base_frame
        p, q = m.pose.position, m.pose.orientation
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = q
        self.tf.sendTransform(t)

        last = self.path.poses[-1].pose.position if self.path.poses else None
        if last is None or (p.x - last.x)**2 + (p.y - last.y)**2 + (p.z - last.z)**2 > self.min_step**2:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = m.header.stamp
            ps.pose = m.pose
            self.path.poses.append(ps)
            del self.path.poses[:-self.path_len]
            self.path.header.stamp = m.header.stamp
            self.path_pub.publish(self.path)

    def _sp_marker(self, x, y, z, stamp):
        if not all(math.isfinite(v) for v in (x, y, z)):
            return  # PX4 가 위치가 아닌 속도/가속 제어 중이면 NaN (예: AUTO.LAND)
        mk = Marker()
        mk.header.frame_id = self.map_frame
        mk.header.stamp = stamp
        mk.ns, mk.id, mk.type, mk.action = "setpoint", 0, Marker.SPHERE, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, z
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 0.3
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.1, 0.9, 0.2, 0.7
        mk.lifetime.sec = 1
        self.sp_pub.publish(mk)

    def on_sp_pose(self, m):
        p = m.pose.position
        self._sp_marker(p.x, p.y, p.z, self.get_clock().now().to_msg())

    def on_sp_raw(self, m):
        # PX4 가 실제로 추종 중인 목표 (OFFBOARD 이외 모드에서도 표시)
        p = m.position
        self._sp_marker(p.x, p.y, p.z, self.get_clock().now().to_msg())

    def publish_status(self):
        if self.pose is None:
            return
        s, p = self.state, self.pose.pose.position
        batt = f"{self.batt.voltage:.1f}V" if self.batt else "-"
        mk = Marker()
        mk.header.frame_id = self.base_frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = "status", 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        mk.pose.position.z = 1.0
        mk.pose.orientation.w = 1.0
        mk.scale.z = 0.35
        mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
        mk.text = (f"{s.mode}  {'ARMED' if s.armed else 'disarmed'}\n"
                   f"alt {p.z:.1f} m   batt {batt}")
        self.txt_pub.publish(mk)


def main():
    rclpy.init()
    rclpy.spin(RvizBridge())


if __name__ == "__main__":
    main()
