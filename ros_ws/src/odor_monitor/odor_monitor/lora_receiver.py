#!/usr/bin/env python3
"""지상 LoRa 수신 노드: Pi 4(odor_lora_node.py)가 보낸 악취/위치/배터리 프레임 → ROS.

출력  /odor/reading  (odor_msgs/OdorReading, source=lora)  → odor_mapper / 대시보드가 그대로 사용
      /lora/link     (std_msgs/String JSON)  수신 수, 손실률, CRC 오류, 마지막 수신 경과, ping RTT
      /lora/battery  (std_msgs/String JSON)  Pi 가 FCU 에서 받아 중계한 배터리 (텔레메트리와 이중화)
입력  /lora/cmd      (std_msgs/String)  "ping" | "rate 2" | "alert 5" | "mark"  → Pi 로 하향 명령

    ros2 run odor_monitor lora_receiver --ros-args -p port:=/dev/ttyUSB1 -p baud:=9600
    ros2 run odor_monitor lora_receiver --ros-args -p port:=udp:5600          # SITL/LoRa 모사
    ros2 topic pub --once /lora/cmd std_msgs/String "data: 'rate 2'"

로컬(map) 좌표: MAVROS 홈 위치가 있으면 그 기준(텔레메트리와 같은 좌표), 없으면 첫 GPS 수신점 기준.
"""
import json
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mavros_msgs.msg import HomePosition
from std_msgs.msg import String
from odor_msgs.msg import OdorReading

from . import lora_protocol as lp
from .common import LATCHED, geo_to_enu


class LoraReceiver(Node):
    def __init__(self):
        super().__init__("lora_receiver")
        self.port = self.declare_parameter("port", "/dev/ttyUSB1").value
        self.baud = self.declare_parameter("baud", 9600).value
        self.dec = lp.Decoder()
        self.seq = lp.SeqTracker()
        self.home = None
        self.origin = None
        self.last_rx = None
        self.last_data = None
        self.cmd_seq = 0
        self.pings = {}
        self.rtt = None
        self.udp_peer = None
        self.lock = threading.Lock()

        self.create_subscription(HomePosition, "/mavros/home_position/home", self.on_home, qos_profile_sensor_data)
        self.create_subscription(String, "/lora/cmd", self.on_cmd, 10)
        self.pub = self.create_publisher(OdorReading, "/odor/reading", 50)
        self.pub_link = self.create_publisher(String, "/lora/link", LATCHED)
        self.pub_batt = self.create_publisher(String, "/lora/battery", LATCHED)
        self.create_timer(1.0, self.publish_link)
        threading.Thread(target=self.rx_loop, daemon=True).start()
        self.get_logger().info(f"LoRa 수신 대기: {self.port} @ {self.baud}")

    def on_home(self, m):
        if abs(m.geo.latitude) > 1e-6:
            self.home = m

    # ------------------------------------------------------------ link I/O
    def rx_loop(self):
        while rclpy.ok():
            try:
                if self.port.startswith("udp:"):
                    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    self.sock.bind(("0.0.0.0", int(self.port.split(":")[1])))
                    self.sock.settimeout(0.5)
                    self.ser = None
                    while rclpy.ok():
                        try:
                            data, self.udp_peer = self.sock.recvfrom(1024)
                        except socket.timeout:
                            continue
                        self.on_bytes(data)
                else:
                    import serial
                    self.ser = serial.Serial(self.port, int(self.baud), timeout=0.2)
                    self.get_logger().info(f"LoRa 모듈 열림 {self.port}")
                    while rclpy.ok():
                        data = self.ser.read(256)
                        if data:
                            self.on_bytes(data)
            except Exception as e:
                self.get_logger().warn(f"LoRa 포트 {self.port}: {e}; 3초 후 재시도", throttle_duration_sec=15)
                time.sleep(3)

    def send(self, b):
        if self.port.startswith("udp:"):
            if self.udp_peer:
                self.sock.sendto(b, self.udp_peer)
                return True
            return False
        if getattr(self, "ser", None):
            self.ser.write(b)
            return True
        return False

    def on_bytes(self, data):
        for m in self.dec.feed(data):
            self.last_rx = time.monotonic()
            if m["type"] == "data":
                self.on_data(m)
            elif m["type"] == "ack":
                name = lp.CMD_NAMES.get(m["cmd"], m["cmd"])
                if m["cmd"] == lp.CMD_PING and m["seq"] in self.pings:
                    self.rtt = time.monotonic() - self.pings.pop(m["seq"])
                    self.get_logger().info(f"LoRa PING 응답 RTT {self.rtt * 1000:.0f} ms")
                else:
                    self.get_logger().info(f"LoRa ACK {name} status={m['status']} value={m['value']:.2f}")

    def on_data(self, m):
        self.seq.update(m["seq"])
        self.last_data = m
        self.pub_batt.publish(String(data=json.dumps({
            "voltage_v": m["batt_v"], "remaining_pct": m["batt_pct"], "armed": m["armed"], "fcu_link": m["fcu"],
            "t": time.time()})))
        if not m["channels"] or "ODOR" not in m["channels"]:
            return
        r = OdorReading()
        r.header.stamp = self.get_clock().now().to_msg()
        r.header.frame_id = "map"
        r.source = "lora"
        r.odor_ppm = float(m["channels"]["ODOR"])
        r.names = list(m["channels"].keys())
        r.values = [float(v) for v in m["channels"].values()]
        r.latitude, r.longitude, r.altitude_rel = m["lat"], m["lon"], float(m["alt_rel"])
        if m["gps"] and abs(m["lat"]) > 1e-6:
            if self.home is not None:
                e, n = geo_to_enu(m["lat"], m["lon"], self.home.geo.latitude, self.home.geo.longitude)
                e, n = e + self.home.position.x, n + self.home.position.y
            else:
                self.origin = self.origin or (m["lat"], m["lon"])
                e, n = geo_to_enu(m["lat"], m["lon"], *self.origin)
            r.position.x, r.position.y, r.position.z = e, n, float(m["alt_rel"])
            r.position_valid = True
        self.pub.publish(r)

    # ------------------------------------------------------------ commands / status
    def on_cmd(self, msg):
        parts = msg.data.strip().lower().split()
        if not parts:
            return
        table = {"ping": lp.CMD_PING, "rate": lp.CMD_SET_RATE, "alert": lp.CMD_SET_ALERT, "mark": lp.CMD_MARK}
        if parts[0] not in table:
            self.get_logger().warn(f"알 수 없는 명령 '{msg.data}' (ping | rate <Hz> | alert <ppm> | mark)")
            return
        arg = float(parts[1]) if len(parts) > 1 else 0.0
        self.cmd_seq = (self.cmd_seq + 1) & 0xFF
        if table[parts[0]] == lp.CMD_PING:
            self.pings[self.cmd_seq] = time.monotonic()
        ok = self.send(lp.encode_cmd(table[parts[0]], self.cmd_seq, arg))
        self.get_logger().info(f"LoRa 명령 전송 {parts[0]} {arg if len(parts) > 1 else ''} {'' if ok else '(링크 없음)'}")

    def publish_link(self):
        age = time.monotonic() - self.last_rx if self.last_rx else None
        d = self.last_data or {}
        s = {"port": self.port, "received": self.seq.received, "lost": self.seq.lost,
             "loss_pct": round(self.seq.loss_pct, 1), "crc_errors": self.dec.crc_errors,
             "age_s": round(age, 1) if age is not None else None, "ok": age is not None and age < 5,
             "rtt_ms": round(self.rtt * 1000) if self.rtt else None, "node": d.get("node"),
             "pi_fcu_link": d.get("fcu"), "pi_gps": d.get("gps"), "sensor_ok": d.get("sensor_ok")}
        self.pub_link.publish(String(data=json.dumps(s)))
        if age is not None and age > 10:
            self.get_logger().warn(f"LoRa 수신 끊김 {age:.0f}초", throttle_duration_sec=10)


def main():
    rclpy.init()
    node = LoraReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
