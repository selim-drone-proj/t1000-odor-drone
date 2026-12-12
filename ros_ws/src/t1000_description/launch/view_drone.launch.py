"""T1000 RViz 시각화: URDF(robot_state_publisher) + MAVROS→TF/Path 브리지 + RViz2.

    ros2 launch t1000_description view_drone.launch.py            # RViz 포함
    ros2 launch t1000_description view_drone.launch.py rviz:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("t1000_description")
    with open(os.path.join(share, "urdf", "t1000_octo.urdf")) as f:
        urdf = f.read()
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="px4_mission", executable="rviz_bridge", output="screen"),
        # MAVROS 의 odom→odom_ned 트리를 map 트리에 연결 (PX4 local 원점 = map = odom)
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "map", "--child-frame-id", "odom"]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(share, "rviz", "t1000.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
