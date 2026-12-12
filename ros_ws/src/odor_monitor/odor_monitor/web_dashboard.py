#!/usr/bin/env python3
"""현장용 웹 대시보드 + 데이터 업링크.

같은 네트워크(노트북 핫스팟/공유기)의 휴대폰·태블릿 브라우저에서 http://<노트북IP>:8080 접속
→ 기체 상태, 배터리, 실시간 악취 농도, 비행 궤적/농도 지도, 미션 경로를 본다 (읽기 전용, 제어 기능 없음).

JSON API
  GET /api/state   현재 상태 전체 (아래 구조)
  GET /api/track   측정점 목록 [x, y, ppm, lat, lon, alt]
  GET /api/files   이번 비행 로그 폴더/파일 목록

업링크 (선택): uplink_url 을 주면 uplink_period 초마다 /api/state 와 같은 JSON 을 HTTP POST
             (예: LTE 라우터를 통해 관제 서버/클라우드로 전송). 실패해도 비행/기록에는 영향 없음.
"""
import json
import math
import os
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, StatusText
from nav_msgs.msg import Path
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, String
from odor_msgs.msg import OdorReading

from .common import LATCHED, flight_dir


class Dashboard(Node):
    def __init__(self):
        super().__init__("web_dashboard")
        self.port = self.declare_parameter("port", 8080).value
        self.uplink_url = self.declare_parameter("uplink_url", "").value
        self.uplink_period = self.declare_parameter("uplink_period", 5.0).value
        self.lock = threading.Lock()
        self.d = {"state": {}, "battery": {}, "odor": {}, "pos": {}, "texts": [], "mission": []}
        self.track = []
        self.odor_series = []
        self.uplink_ok = None

        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sd = qos_profile_sensor_data
        sub = self.create_subscription
        sub(State, "/mavros/state", self.on_state, latched)
        sub(String, "/battery/summary", lambda m: self.put("battery", json.loads(m.data)), LATCHED)
        sub(String, "/odor/summary", lambda m: self.put("odor", json.loads(m.data)), LATCHED)
        sub(String, "/lora/link", lambda m: self.put("lora", json.loads(m.data)), LATCHED)
        sub(OdorReading, "/odor/reading", self.on_reading, 50)
        sub(NavSatFix, "/mavros/global_position/global", self.on_fix, sd)
        sub(Float64, "/mavros/global_position/rel_alt", lambda m: self.pos_update(alt=m.data), sd)
        sub(PoseStamped, "/mavros/local_position/pose", self.on_pose, sd)
        sub(Path, "/odor/mission_path", self.on_mission, LATCHED)
        sub(StatusText, "/mavros/statustext/recv", self.on_text, sd)

        with open(os.path.join(get_package_share_directory("odor_monitor"), "web", "dashboard.html"), "rb") as f:
            self.html = f.read()
        self.server = ThreadingHTTPServer(("0.0.0.0", self.port), self.handler())
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        if self.uplink_url:
            self.create_timer(self.uplink_period, self.uplink)
        self.get_logger().info(f"대시보드: http://<이 PC IP>:{self.port}  (uplink={self.uplink_url or '끔'})")

    # ------------------------------------------------------------ ROS → 상태
    def put(self, key, val):
        with self.lock:
            self.d[key] = val

    def pos_update(self, **kw):
        with self.lock:
            self.d["pos"].update({k: (round(v, 7) if isinstance(v, float) else v) for k, v in kw.items()})

    def on_state(self, m):
        self.put("state", {"connected": m.connected, "armed": m.armed, "mode": m.mode,
                           "system_status": m.system_status, "t": time.time()})

    def on_fix(self, m):
        if math.isfinite(m.latitude):
            self.pos_update(lat=m.latitude, lon=m.longitude, fix=m.status.status)

    def on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.pos_update(x=round(p.x, 2), y=round(p.y, 2), z=round(p.z, 2), yaw=round(yaw, 1))

    def on_reading(self, m):
        with self.lock:
            if m.position_valid:
                self.track.append([round(m.position.x, 2), round(m.position.y, 2), round(m.odor_ppm, 4),
                                   round(m.latitude, 7), round(m.longitude, 7), round(m.altitude_rel, 1)])
                self.track = self.track[-20000:]
            self.odor_series.append([round(time.time(), 1), round(m.odor_ppm, 4)])
            self.odor_series = self.odor_series[-600:]
            self.d["latest"] = {"ppm": m.odor_ppm, "channels": dict(zip(m.names, [round(v, 4) for v in m.values])),
                                "source": m.source, "t": time.time()}

    def on_mission(self, m):
        self.put("mission", [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in m.poses])

    def on_text(self, m):
        with self.lock:
            self.d["texts"] = (self.d["texts"] + [[time.strftime("%H:%M:%S"), m.severity, m.text]])[-12:]

    def snapshot(self, track=False):
        with self.lock:
            s = json.loads(json.dumps(self.d))
            s["series"] = list(self.odor_series)
            s["server_time"] = time.time()
            s["flight_dir"] = flight_dir()
            s["uplink"] = {"url": bool(self.uplink_url), "ok": self.uplink_ok}
            if track:
                s["track"] = list(self.track)
        return s

    # ------------------------------------------------------------ HTTP
    def handler(self):
        node = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, code, body, ctype="application/json"):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    self.send(200, node.html, "text/html; charset=utf-8")
                elif path == "/api/state":
                    self.send(200, json.dumps(node.snapshot()).encode())
                elif path == "/api/track":
                    with node.lock:
                        self.send(200, json.dumps(node.track).encode())
                elif path == "/api/files":
                    d = flight_dir()
                    files = {f: os.path.getsize(os.path.join(d, f)) for f in sorted(os.listdir(d))}
                    self.send(200, json.dumps({"dir": d, "files": files}).encode())
                elif path.startswith("/files/"):
                    name = os.path.basename(path[len("/files/"):])
                    fp = os.path.join(flight_dir(), name)
                    if name and os.path.isfile(fp):
                        with open(fp, "rb") as f:
                            self.send(200, f.read(), "application/octet-stream")
                    else:
                        self.send(404, b'{"error":"not found"}')
                else:
                    self.send(404, b'{"error":"not found"}')
        return H

    def uplink(self):
        body = json.dumps(self.snapshot()).encode()
        req = urllib.request.Request(self.uplink_url, data=body, headers={"Content-Type": "application/json"})

        def send():
            try:
                urllib.request.urlopen(req, timeout=3).read()
                self.uplink_ok = True
            except Exception as e:
                if self.uplink_ok is not False:
                    self.get_logger().warn(f"업링크 실패: {e}")
                self.uplink_ok = False
        threading.Thread(target=send, daemon=True).start()

    def destroy_node(self):
        self.server.shutdown()
        super().destroy_node()


def main():
    rclpy.init()
    node = Dashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
