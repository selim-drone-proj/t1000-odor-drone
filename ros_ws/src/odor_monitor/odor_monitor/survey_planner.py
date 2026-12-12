#!/usr/bin/env python3
"""악취 측정용 측량(잔디깎기 패턴) 미션 생성기.

중심점, 구역 크기, 측선 간격, 측선 방향, 고도, 속도로 왕복 경로를 만든다.
  - missions/<이름>.waypoints (QGC WPL 110 형식: QGroundControl / Mission Planner 에서 바로 열림)
  - /odor/mission_path (nav_msgs/Path) + /odor/mission_markers → RViz
  - upload:=true 이면 MAVROS(/mavros/mission/push)로 비행컨트롤러에 업로드

    ros2 run odor_monitor survey_planner --ros-args -p width:=120.0 -p length:=160.0 -p spacing:=20.0 \
        -p altitude:=20.0 -p heading_deg:=45.0 -p upload:=true

center_lat/center_lon 을 주지 않으면 홈 위치(없으면 현재 GPS 위치)를 중심으로 쓴다.
terrain_follow:=true(기본) 이면 측량 WP 고도를 '지면 위 고도'(MAV_FRAME_GLOBAL_TERRAIN_ALT)로 보낸다.
  저고도 악취 측정에서 지형이 홈보다 높아지면 상대고도 WP 는 지면에 충돌한다 (SITL 에서 실제 확인).
  실기체는 TERRAIN_ENABLE=1 + 지형 데이터 필요: SD 카드 APM/terrain 에 미리 넣거나, 지형 데이터를 제공하는
  GCS(Mission Planner) 연결, 또는 하향 거리센서(RNGFND) 사용. 데이터가 없으면 FC 가 미션을 거부/중단한다.
풍향을 알면 heading_deg 를 바람 방향과 직각으로 두면 플룸을 가로지르며 측정할 수 있다.
"""
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped, Point
from mavros_msgs.msg import HomePosition, TerrainReport, Waypoint
from mavros_msgs.srv import WaypointPush
from nav_msgs.msg import Path
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .common import LATCHED, enu_to_geo, geo_to_enu, is_real_vehicle

FRAME_GLOBAL, FRAME_REL_ALT, FRAME_TERRAIN = 0, 3, 10
CMD_WAYPOINT, CMD_RTL, CMD_TAKEOFF, CMD_CHANGE_SPEED = 16, 20, 22, 178


def lawnmower(width, length, spacing, heading_deg):
    """중심 (0,0) 기준 (E,N) 점 목록. heading = 측선 진행 방향(북=0, 시계방향)."""
    h = math.radians(heading_deg)
    d = (math.sin(h), math.cos(h))          # 진행 방향
    c = (math.cos(h), -math.sin(h))         # 측선 사이 이동 방향
    n_lanes = max(1, int(math.floor(width / spacing + 1e-6)) + 1)
    x0 = -(n_lanes - 1) * spacing / 2.0
    pts = []
    for i in range(n_lanes):
        a = x0 + i * spacing
        ends = (-length / 2.0, length / 2.0) if i % 2 == 0 else (length / 2.0, -length / 2.0)
        for b in ends:
            pts.append((a * c[0] + b * d[0], a * c[1] + b * d[1]))
    return pts


class SurveyPlanner(Node):
    def __init__(self):
        super().__init__("survey_planner")
        p = self.declare_parameter
        self.center = (p("center_lat", 0.0).value, p("center_lon", 0.0).value)
        self.offset = (p("offset_e", 0.0).value, p("offset_n", 0.0).value)   # 홈 기준 구역 중심 이동(m)
        self.width = p("width", 120.0).value
        self.length = p("length", 160.0).value
        self.spacing = p("spacing", 20.0).value
        self.heading = p("heading_deg", 0.0).value
        self.alt = p("altitude", 20.0).value
        self.speed = p("speed", 5.0).value
        self.accept = p("accept_radius", 3.0).value
        self.upload = p("upload", False).value
        self.name = p("name", "").value or time.strftime("survey_%Y%m%d_%H%M%S")
        self.out_dir = p("out_dir", "/root/drone_ws/missions").value
        self.max_min = p("max_flight_min", 18.0).value
        self.terrain = p("terrain_follow", True).value
        self.terrain_rep = None

        self.home = self.fix = self.pose = None
        sd = qos_profile_sensor_data
        self.create_subscription(HomePosition, "/mavros/home_position/home", self.on_home, sd)
        self.create_subscription(NavSatFix, "/mavros/global_position/global", self.on_fix, sd)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: setattr(self, "pose", m), sd)
        self.create_subscription(TerrainReport, "/mavros/terrain/report",
                                 lambda m: setattr(self, "terrain_rep", (time.monotonic(), m)), sd)
        self.pub_path = self.create_publisher(Path, "/odor/mission_path", LATCHED)
        self.pub_mk = self.create_publisher(MarkerArray, "/odor/mission_markers", LATCHED)
        self.push = self.create_client(WaypointPush, "/mavros/mission/push")

        self.geo = None          # [(lat, lon, alt_rel)] 측량 경로
        self.done_upload = False
        self.t0 = time.monotonic()
        self.create_timer(0.5, self.tick)

    def on_home(self, m):
        self.home = m

    def on_fix(self, m):
        if m.status.status >= 0 and math.isfinite(m.latitude) and abs(m.latitude) > 1e-6:
            self.fix = m

    # ------------------------------------------------------------ plan
    def ref_geo(self):
        if self.center[0] or self.center[1]:
            return self.center
        if self.home is not None and abs(self.home.geo.latitude) > 1e-6:
            return self.home.geo.latitude, self.home.geo.longitude
        if self.fix is not None:
            return self.fix.latitude, self.fix.longitude
        return None

    def plan(self, lat0, lon0):
        lat_c, lon_c = enu_to_geo(self.offset[0], self.offset[1], lat0, lon0)
        self.geo = [(*enu_to_geo(e, n, lat_c, lon_c), self.alt)
                    for e, n in lawnmower(self.width, self.length, self.spacing, self.heading)]
        dist = sum(math.dist(geo_to_enu(a[0], a[1], lat_c, lon_c), geo_to_enu(b[0], b[1], lat_c, lon_c))
                   for a, b in zip(self.geo, self.geo[1:]))
        e0, n0 = geo_to_enu(self.geo[0][0], self.geo[0][1], lat0, lon0)
        e1, n1 = geo_to_enu(self.geo[-1][0], self.geo[-1][1], lat0, lon0)
        transit = math.hypot(e0, n0) + math.hypot(e1, n1)
        minutes = ((dist + transit) / self.speed + 2 * self.alt / 2.0 + 30) / 60.0
        self.stats = {"waypoints": len(self.geo), "survey_m": dist, "total_m": dist + transit, "minutes": minutes}
        self.get_logger().info(
            f"측량 경로: 중심 ({lat_c:.6f}, {lon_c:.6f}), {self.width:.0f}x{self.length:.0f} m, 간격 {self.spacing:.0f} m, "
            f"방향 {self.heading:.0f}°, 고도 {self.alt:.0f} m, 속도 {self.speed:.1f} m/s → "
            f"WP {len(self.geo)}개, 총 {dist + transit:.0f} m, 예상 {minutes:.1f} 분, "
            f"고도 기준 {'지면(지형추종)' if self.terrain else '홈 상대'}")
        if minutes > self.max_min:
            self.get_logger().warn(f"예상 비행시간 {minutes:.1f}분 > 기준 {self.max_min}분 → 구역/간격 조정 또는 배터리 확인")
        self.items = self.mission_items(lat0, lon0)
        self.write_file()

    def mission_items(self, home_lat, home_lon):
        def wp(cmd, frame=FRAME_REL_ALT, lat=0.0, lon=0.0, alt=0.0, p1=0.0, p2=0.0, p3=0.0, p4=0.0):
            w = Waypoint()
            w.frame, w.command, w.autocontinue = frame, cmd, True
            w.param1, w.param2, w.param3, w.param4 = float(p1), float(p2), float(p3), float(p4)
            w.x_lat, w.y_long, w.z_alt = float(lat), float(lon), float(alt)
            return w
        items = [wp(CMD_WAYPOINT, FRAME_GLOBAL, home_lat, home_lon, 0.0),          # 0: 홈 (ArduPilot 규약)
                 wp(CMD_TAKEOFF, alt=self.alt),
                 wp(CMD_CHANGE_SPEED, p1=1, p2=self.speed, p3=-1)]
        frame = FRAME_TERRAIN if self.terrain else FRAME_REL_ALT
        items += [wp(CMD_WAYPOINT, frame, lat=la, lon=lo, alt=al, p2=self.accept) for la, lo, al in self.geo]
        items.append(wp(CMD_RTL))
        items[0].is_current = True
        return items

    def write_file(self):
        os.makedirs(self.out_dir, exist_ok=True)
        path = os.path.join(self.out_dir, f"{self.name}.waypoints")
        with open(path, "w") as f:
            f.write("QGC WPL 110\n")
            for i, w in enumerate(self.items):
                f.write("\t".join(str(v) for v in (
                    i, int(i == 0), w.frame, w.command, w.param1, w.param2, w.param3, w.param4,
                    f"{w.x_lat:.8f}", f"{w.y_long:.8f}", f"{w.z_alt:.2f}", 1)) + "\n")
        self.get_logger().info(f"미션 파일 저장: {path} (QGC/Mission Planner 에서 열기 가능)")

    # ------------------------------------------------------------ RViz
    def local_of(self, lat, lon):
        """geo → map(ENU) 좌표. 홈(geo+local) 기준, 없으면 현재 GPS+로컬 포즈 쌍 기준."""
        if self.home is not None and abs(self.home.geo.latitude) > 1e-6:
            e, n = geo_to_enu(lat, lon, self.home.geo.latitude, self.home.geo.longitude)
            return e + self.home.position.x, n + self.home.position.y
        if self.fix is not None and self.pose is not None:
            e, n = geo_to_enu(lat, lon, self.fix.latitude, self.fix.longitude)
            return e + self.pose.pose.position.x, n + self.pose.pose.position.y
        return None

    def publish_viz(self):
        loc = [self.local_of(la, lo) for la, lo, _ in self.geo]
        if any(l is None for l in loc):
            return False
        now = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id, path.header.stamp = "map", now
        for (x, y), (_, _, alt) in zip(loc, self.geo):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, alt
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_path.publish(path)
        ma = MarkerArray()
        dots = Marker()
        dots.header = path.header
        dots.ns, dots.id, dots.type = "wp", 0, Marker.SPHERE_LIST
        dots.pose.orientation.w = 1.0
        dots.scale.x = dots.scale.y = dots.scale.z = 2.0
        dots.color = ColorRGBA(r=0.2, g=1.0, b=0.3, a=0.9)
        dots.points = [Point(x=x, y=y, z=self.alt) for x, y in loc]
        ma.markers.append(dots)
        for i, (x, y) in enumerate(loc):
            t = Marker()
            t.header = path.header
            t.ns, t.id, t.type = "wp_label", i + 1, Marker.TEXT_VIEW_FACING
            t.pose.position = Point(x=x, y=y, z=self.alt + 3.0)
            t.pose.orientation.w = 1.0
            t.scale.z = 2.5
            t.color = ColorRGBA(r=0.6, g=1.0, b=0.6, a=1.0)
            t.text = str(i + 3)          # 미션 seq 번호 (0 홈, 1 이륙, 2 속도)
            ma.markers.append(t)
        self.pub_mk.publish(ma)
        return True

    # ------------------------------------------------------------ loop
    def tick(self):
        if self.geo is None:
            ref = self.ref_geo()
            if ref is None:
                if time.monotonic() - self.t0 > 5:
                    self.get_logger().warn("홈/GPS 위치 대기 중 (실내라면 center_lat/center_lon 지정)",
                                           throttle_duration_sec=10)
                return
            self.plan(*ref)
            self.viz_ok = False
        if not self.viz_ok:
            self.viz_ok = self.publish_viz()
        if self.upload and not self.done_upload:
            self.do_upload()

    def terrain_ready(self):
        """지형추종 미션은 FC 가 지형 데이터를 가진 경우에만 업로드 (없으면 미션 중 terrain failsafe)."""
        r = self.terrain_rep
        ok = (r is not None and time.monotonic() - r[0] < 10 and r[1].loaded > 0 and r[1].pending == 0
              and math.isfinite(r[1].terrain_height))
        if not ok:
            why = ("TERRAIN_REPORT 없음 (TERRAIN_ENABLE=0 이거나 스트림 없음)" if r is None else
                   f"지형 데이터 loaded={r[1].loaded} pending={r[1].pending}")
            self.get_logger().warn(
                f"지형추종 업로드 보류: {why}. SD 카드 terrain 데이터/Mission Planner 연결/거리센서를 준비하거나 "
                f"terrain_follow:=false 로 (최고 지형 + 여유) 고도를 지정하세요.", throttle_duration_sec=10)
            if time.monotonic() - self.t0 > 60:
                self.get_logger().error("60초 동안 지형 데이터 확인 실패 → 업로드 취소")
                self.done_upload = True
        return ok

    def do_upload(self):
        if getattr(self, "pending", None) is not None:
            if not self.pending.done():
                return
            r = self.pending.result()
            self.pending = None
            if r and r.success:
                self.done_upload = True
                self.get_logger().info(f"미션 업로드 완료: {r.wp_transfered}개 항목 → FCU")
            else:
                self.get_logger().error(f"미션 업로드 실패 ({r.wp_transfered if r else '?'}개 전송), 5초 후 재시도")
                self.retry_at = time.monotonic() + 5
            return
        if time.monotonic() < getattr(self, "retry_at", 0) or not self.push.service_is_ready():
            return
        if self.terrain and not self.terrain_ready():
            return
        if is_real_vehicle():
            self.get_logger().warn("실기체에 미션을 업로드합니다. QGC 에서 경로를 꼭 확인하세요.")
        req = WaypointPush.Request(start_index=0, waypoints=self.items)
        self.pending = self.push.call_async(req)


def main():
    rclpy.init()
    node = SurveyPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
