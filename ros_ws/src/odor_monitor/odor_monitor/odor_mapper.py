#!/usr/bin/env python3
"""악취 지도 작성 노드.

입력  /odor/reading (odor_msgs/OdorReading)
출력  /odor/markers  (MarkerArray)   측정점(농도 색상), 최대점, 추정 악취원 → RViz
      /odor/grid     (OccupancyGrid) 격자 평균 농도 히트맵 → RViz Map(costmap 색상)
      /odor/summary  (std_msgs/String, JSON) 대시보드/다른 노드용 요약
      data/flights/<시각>/odor_readings.csv, odor_map.geojson, odor_summary.json
"""
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray
from odor_msgs.msg import OdorReading

from .common import LATCHED, colormap, flight_dir

STD_CH = ["H2S", "NH3", "VOC"]


class OdorMapper(Node):
    def __init__(self):
        super().__init__("odor_mapper")
        p = self.declare_parameter
        self.cell = p("grid_cell_m", 4.0).value
        self.scale = p("marker_scale", 1.5).value
        self.ppm_max = p("color_max_ppm", 0.0).value      # 0 이면 측정 최대값으로 자동
        self.alert_ppm = p("alert_ppm", 5.0).value
        self.max_points = p("max_points", 20000).value

        self.rows = []          # (t, lat, lon, alt, x, y, z, ppm, vals dict, valid)
        self.alerted = False
        self.dir = flight_dir()
        self.csv_path = os.path.join(self.dir, "odor_readings.csv")
        self.csv_f = open(self.csv_path, "a", newline="")
        self.csv = csv.writer(self.csv_f)
        if self.csv_f.tell() == 0:
            self.csv.writerow(["t_unix", "lat", "lon", "alt_rel_m", "x_e_m", "y_n_m", "z_m",
                               "odor_ppm", *STD_CH, "other", "source", "position_valid"])

        self.create_subscription(OdorReading, "/odor/reading", self.on_reading, 100)
        self.pub_mk = self.create_publisher(MarkerArray, "/odor/markers", LATCHED)
        self.pub_grid = self.create_publisher(OccupancyGrid, "/odor/grid", LATCHED)
        self.pub_sum = self.create_publisher(String, "/odor/summary", LATCHED)
        self.create_timer(1.0, self.publish_viz)
        self.create_timer(10.0, self.save_files)
        self.dirty = False
        self.get_logger().info(f"악취 로그 → {self.dir}")

    def on_reading(self, m: OdorReading):
        vals = dict(zip(m.names, m.values))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.position
        self.rows.append((t, m.latitude, m.longitude, m.altitude_rel, p.x, p.y, p.z, m.odor_ppm, vals,
                          m.position_valid))
        if len(self.rows) > self.max_points:
            self.rows = self.rows[-self.max_points:]
        other = {k: round(v, 4) for k, v in vals.items() if k not in STD_CH and k != "ODOR"}
        self.csv.writerow([f"{t:.3f}", f"{m.latitude:.7f}", f"{m.longitude:.7f}", f"{m.altitude_rel:.2f}",
                           f"{p.x:.2f}", f"{p.y:.2f}", f"{p.z:.2f}", f"{m.odor_ppm:.4f}",
                           *[f"{vals[c]:.4f}" if c in vals else "" for c in STD_CH],
                           json.dumps(other) if other else "", m.source, int(m.position_valid)])
        self.dirty = True
        if m.odor_ppm >= self.alert_ppm and not self.alerted:
            self.alerted = True
            self.get_logger().warn(f"악취 경보: {m.odor_ppm:.2f} ppm ≥ {self.alert_ppm} @ "
                                   f"({m.latitude:.6f}, {m.longitude:.6f}) alt {m.altitude_rel:.1f} m")
        elif m.odor_ppm < self.alert_ppm * 0.5:
            self.alerted = False

    # ------------------------------------------------------------ analysis
    def valid_rows(self):
        return [r for r in self.rows if r[9]]

    def estimate_source(self, rows):
        """상위 10% 농도 측정점의 농도 가중 중심 = 추정 악취원 (간이)."""
        if len(rows) < 5:
            return None
        ppm = np.array([r[7] for r in rows])
        thr = np.percentile(ppm, 90)
        sel = [r for r in rows if r[7] >= thr]
        w = np.array([r[7] for r in sel])
        if w.sum() <= 0:
            return None
        f = lambda i: float(np.average([r[i] for r in sel], weights=w))
        return {"x": f(4), "y": f(5), "lat": f(1), "lon": f(2), "threshold_ppm": float(thr), "n": len(sel)}

    def summary(self):
        rows = self.valid_rows()
        if not self.rows:
            return {"count": 0, "dir": self.dir}
        ppm = np.array([r[7] for r in self.rows])
        imax = int(ppm.argmax())
        rmax = self.rows[imax]
        last = self.rows[-1]
        return {
            "count": len(self.rows), "dir": self.dir,
            "mean_ppm": float(ppm.mean()), "max_ppm": float(ppm.max()),
            "max_at": {"lat": rmax[1], "lon": rmax[2], "alt": rmax[3], "x": rmax[4], "y": rmax[5]},
            "last": {"t": last[0], "ppm": last[7], "channels": last[8], "lat": last[1], "lon": last[2],
                     "alt": last[3]},
            "source_estimate": self.estimate_source(rows),
            "alert_ppm": self.alert_ppm,
        }

    # ------------------------------------------------------------ RViz
    def publish_viz(self):
        if not self.dirty:
            return
        rows = self.valid_rows()
        s = self.summary()
        self.pub_sum.publish(String(data=json.dumps(s)))
        if not rows:
            return
        now = self.get_clock().now().to_msg()
        vmax = self.ppm_max or max(r[7] for r in rows) or 1.0
        ma = MarkerArray()

        pts = Marker()
        pts.header.frame_id, pts.header.stamp = "map", now
        pts.ns, pts.id, pts.type, pts.action = "readings", 0, Marker.SPHERE_LIST, Marker.ADD
        pts.pose.orientation.w = 1.0
        pts.scale.x = pts.scale.y = pts.scale.z = self.scale
        for r in rows[-8000:]:
            pts.points.append(Point(x=r[4], y=r[5], z=r[6]))
            c = colormap(r[7] / vmax)
            pts.colors.append(ColorRGBA(r=c[0], g=c[1], b=c[2], a=0.9))
        ma.markers.append(pts)

        mx = max(rows, key=lambda r: r[7])
        txt = Marker()
        txt.header.frame_id, txt.header.stamp = "map", now
        txt.ns, txt.id, txt.type = "max", 1, Marker.TEXT_VIEW_FACING
        txt.pose.position = Point(x=mx[4], y=mx[5], z=mx[6] + 3 * self.scale)
        txt.pose.orientation.w = 1.0
        txt.scale.z = 2.0 * self.scale
        txt.color = ColorRGBA(r=1.0, g=0.3, b=0.3, a=1.0)
        txt.text = f"MAX {mx[7]:.2f} ppm"
        ma.markers.append(txt)

        src = s.get("source_estimate")
        if src:
            cyl = Marker()
            cyl.header.frame_id, cyl.header.stamp = "map", now
            cyl.ns, cyl.id, cyl.type = "source", 2, Marker.CYLINDER
            cyl.pose.position = Point(x=src["x"], y=src["y"], z=5.0)
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = cyl.scale.y = 6 * self.scale
            cyl.scale.z = 10.0
            cyl.color = ColorRGBA(r=1.0, g=0.0, b=0.6, a=0.35)
            ma.markers.append(cyl)
            lab = Marker()
            lab.header = cyl.header
            lab.ns, lab.id, lab.type = "source", 3, Marker.TEXT_VIEW_FACING
            lab.pose.position = Point(x=src["x"], y=src["y"], z=12.0)
            lab.pose.orientation.w = 1.0
            lab.scale.z = 2.0 * self.scale
            lab.color = ColorRGBA(r=1.0, g=0.4, b=0.8, a=1.0)
            lab.text = "추정 악취원"
            ma.markers.append(lab)
        self.pub_mk.publish(ma)
        self.publish_grid(rows, vmax, now)
        self.dirty = False

    def publish_grid(self, rows, vmax, stamp):
        xy = np.array([(r[4], r[5]) for r in rows])
        v = np.array([r[7] for r in rows])
        x0, y0 = xy.min(0) - 2 * self.cell
        x1, y1 = xy.max(0) + 2 * self.cell
        w = int(math.ceil((x1 - x0) / self.cell)) + 1
        h = int(math.ceil((y1 - y0) / self.cell)) + 1
        if w * h > 250000:
            return
        ix = ((xy[:, 0] - x0) / self.cell).astype(int)
        iy = ((xy[:, 1] - y0) / self.cell).astype(int)
        s = np.zeros((h, w))
        n = np.zeros((h, w))
        np.add.at(s, (iy, ix), v)
        np.add.at(n, (iy, ix), 1)
        # 빈 칸을 주변 평균으로 메우는 3x3 평활
        k_s = sum(np.roll(np.roll(s, dy, 0), dx, 1) for dy in (-1, 0, 1) for dx in (-1, 0, 1))
        k_n = sum(np.roll(np.roll(n, dy, 0), dx, 1) for dy in (-1, 0, 1) for dx in (-1, 0, 1))
        mean = np.where(n > 0, s / np.maximum(n, 1), np.where(k_n > 0, k_s / np.maximum(k_n, 1), 0))
        has = (n > 0) | (k_n > 0)
        # costmap 색상표: 0=투명, 1..98 = 파랑→빨강
        data = np.where(has, np.clip(1 + 97 * mean / vmax, 1, 98), 0).astype(np.int8)
        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = "map", stamp
        g.info.resolution = float(self.cell)
        g.info.width, g.info.height = w, h
        g.info.origin.position.x, g.info.origin.position.y = float(x0), float(y0)
        g.info.origin.position.z = -0.05
        g.info.origin.orientation.w = 1.0
        g.data = data.flatten().tolist()
        self.pub_grid.publish(g)

    # ------------------------------------------------------------ files
    def save_files(self):
        if not self.rows:
            return
        self.csv_f.flush()
        feats = [{"type": "Feature",
                  "geometry": {"type": "Point", "coordinates": [round(r[2], 7), round(r[1], 7), round(r[3], 2)]},
                  "properties": {"t": round(r[0], 2), "odor_ppm": round(r[7], 4),
                                 **{k: round(v, 4) for k, v in r[8].items()}}}
                 for r in self.rows if r[9] and (r[1] or r[2])]
        s = self.summary()
        if s.get("source_estimate"):
            se = s["source_estimate"]
            feats.append({"type": "Feature", "geometry": {"type": "Point", "coordinates": [se["lon"], se["lat"]]},
                          "properties": {"kind": "source_estimate", "threshold_ppm": se["threshold_ppm"]}})
        tmp = os.path.join(self.dir, ".odor_map.geojson.tmp")
        with open(tmp, "w") as f:
            json.dump({"type": "FeatureCollection", "features": feats}, f)
        os.replace(tmp, os.path.join(self.dir, "odor_map.geojson"))
        with open(os.path.join(self.dir, "odor_summary.json"), "w") as f:
            json.dump(s, f, indent=2, ensure_ascii=False)

    def destroy_node(self):
        try:
            self.save_files()
            self.csv_f.close()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = OdorMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
