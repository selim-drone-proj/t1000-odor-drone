"""악취 모니터링 지상 시스템 일괄 실행 (MAVROS 는 docker compose 의 mavros 서비스가 따로 실행).

    ros2 launch odor_monitor odor_system.launch.py                       # 실기체: Lua→텔레메트리 수신
    ros2 launch odor_monitor odor_system.launch.py stream_rate:=10        # ArduPilot SITL
    ros2 launch odor_monitor odor_system.launch.py sensor_source:=lora lora_port:=/dev/ttyUSB1   # Pi4+LoRa
    ros2 launch odor_monitor odor_system.launch.py sensor_source:=serial serial_port:=/dev/ttyUSB1
    ros2 launch odor_monitor odor_system.launch.py rviz:=false            # 대시보드만 (헤드리스)

구성: odor_sensor → odor_mapper (RViz 지도/CSV/GeoJSON), battery_monitor, web_dashboard(:8080),
      T1000 모델 + TF/궤적 브리지, RViz2
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("odor_monitor")
    with open(os.path.join(get_package_share_directory("t1000_description"), "urdf", "t1000_octo.urdf")) as f:
        urdf = f.read()
    root = os.environ.get("ODOR_DATA_ROOT", "/root/drone_ws/data/flights")
    flight = os.path.join(root, time.strftime("%Y%m%d_%H%M%S"))
    return LaunchDescription([
        DeclareLaunchArgument("sensor_source", default_value="mavlink", description="mavlink | lora | serial | sim"),
        DeclareLaunchArgument("lora_port", default_value="/dev/ttyUSB1", description="LoRa 모듈 포트 또는 udp:5600(모사)"),
        DeclareLaunchArgument("lora_baud", default_value="9600"),
        DeclareLaunchArgument("battery_id", default_value="t1000_pack1", description="배터리 팩 이름(수명 이력 파일)"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB1"),
        DeclareLaunchArgument("serial_baud", default_value="9600"),
        DeclareLaunchArgument("alert_ppm", default_value="5.0"),
        DeclareLaunchArgument("stream_rate", default_value="0", description="0=변경 안 함, SITL=10, 실기체 2~4"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("dashboard", default_value="true"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("uplink_url", default_value=""),
        SetEnvironmentVariable("ODOR_FLIGHT_DIR", flight),

        Node(package="odor_monitor", executable="stream_rate", parameters=[{"rate": LC("stream_rate")}],
             output="screen"),
        Node(package="odor_monitor", executable="odor_sensor", output="screen",
             parameters=[{"source": LC("sensor_source"), "serial_port": LC("serial_port"),
                          "serial_baud": LC("serial_baud")}],
             condition=IfCondition(PythonExpression(["'", LC("sensor_source"), "' != 'lora'"]))),
        Node(package="odor_monitor", executable="lora_receiver", output="screen",
             parameters=[{"port": LC("lora_port"), "baud": LC("lora_baud")}],
             condition=IfCondition(PythonExpression(["'", LC("sensor_source"), "' == 'lora'"]))),
        Node(package="odor_monitor", executable="odor_mapper", output="screen",
             parameters=[{"alert_ppm": LC("alert_ppm")}]),
        Node(package="odor_monitor", executable="battery_monitor", output="screen",
             parameters=[{"battery_id": LC("battery_id")}]),
        Node(package="odor_monitor", executable="web_dashboard", output="screen",
             parameters=[{"port": LC("port"), "uplink_url": LC("uplink_url")}],
             condition=IfCondition(LC("dashboard"))),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="px4_mission", executable="rviz_bridge"),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "map", "--child-frame-id", "odom"]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(share, "rviz", "odor.rviz")],
             condition=IfCondition(LC("rviz"))),
    ])
