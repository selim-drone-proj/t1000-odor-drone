#!/usr/bin/env python3
"""FCU 텔레메트리 스트림 주기 설정 (ArduPilot REQUEST_DATA_STREAM). 연결되면 한 번 요청 후 종료.

rate=0 이면 아무것도 바꾸지 않는다 (실기체 기본값). SITL 은 기본 스트림이 거의 없어 10 Hz 권장.
57600 bps 텔레메트리 실기체는 2~4 Hz 권장 (값은 FCU RAM 에만 반영, 재부팅 시 SRx_ 파라미터 값으로 복귀할 수 있음).
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from mavros_msgs.msg import State
from mavros_msgs.srv import StreamRate


def main():
    rclpy.init()
    node = Node("stream_rate")
    rate = node.declare_parameter("rate", 0).value
    if rate <= 0:
        node.get_logger().info("rate=0 → 스트림 주기 변경 안 함")
        return
    st = {"c": False}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(State, "/mavros/state", lambda m: st.__setitem__("c", m.connected), latched)
    cli = node.create_client(StreamRate, "/mavros/set_stream_rate")
    done, t0 = 0, time.monotonic()
    while rclpy.ok() and done < 3 and time.monotonic() - t0 < 300:
        rclpy.spin_once(node, timeout_sec=0.5)
        if st["c"] and cli.service_is_ready():
            f = cli.call_async(StreamRate.Request(stream_id=0, message_rate=int(rate), on_off=True))
            rclpy.spin_until_future_complete(node, f, timeout_sec=3)
            done += 1          # 손실 대비 3회 전송
            time.sleep(1.0)
    node.get_logger().info(f"스트림 주기 {rate} Hz 요청 {'완료' if done else '실패(FCU 미연결)'}")
    node.destroy_node()
    rclpy.try_shutdown()
