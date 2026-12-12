"""공용 유틸: 좌표 변환, 가우시안 플룸 모델, 비행 데이터 폴더, QoS."""
import math
import os
import time

from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

EARTH_R = 6378137.0

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)


def geo_to_enu(lat, lon, lat0, lon0):
    """(lat0,lon0) 기준 동(E)/북(N) 거리 [m]. 수 km 이내 측량용 등장방형 근사."""
    de = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    dn = math.radians(lat - lat0) * EARTH_R
    return de, dn


def enu_to_geo(e, n, lat0, lon0):
    lat = lat0 + math.degrees(n / EARTH_R)
    lon = lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(lat0))))
    return lat, lon


class Plume:
    """가우시안 플룸 (Pasquill-Gifford 안정도 D 근사). 좌표는 홈 기준 북/동 [m].

    sim/ardupilot/scripts/odor_sensor.lua 의 모델과 같은 식 → SITL 과 지상 모사가 같은 장을 만든다.
    """

    def __init__(self, src_n=60.0, src_e=-40.0, src_h=0.0, wind_from_deg=225.0, wind_ms=3.0, q=4000.0):
        self.src_n, self.src_e, self.src_h = src_n, src_e, src_h
        self.wind_from, self.wind, self.q = wind_from_deg, wind_ms, q

    def ppm(self, n, e, h):
        to = math.radians(self.wind_from + 180.0)
        wn, we = math.cos(to), math.sin(to)
        dn, de = n - self.src_n, e - self.src_e
        x = dn * wn + de * we
        y = -dn * we + de * wn
        if x <= 0.5:
            return 0.02 + 8.0 * math.exp(-(dn * dn + de * de) / 8.0)
        sy = max(0.08 * x / math.sqrt(1 + 0.0001 * x), 1.0)
        sz = max(0.06 * x / math.sqrt(1 + 0.0015 * x), 1.0)
        c = (self.q / (2 * math.pi * self.wind * sy * sz) * math.exp(-y * y / (2 * sy * sy))
             * (math.exp(-(h - self.src_h) ** 2 / (2 * sz * sz)) + math.exp(-(h + self.src_h) ** 2 / (2 * sz * sz))))
        return 0.02 + c


_FLIGHT_DIR = None


def flight_dir(root=None):
    """이번 실행(비행)의 로그 폴더. 같은 프로세스 안에서는 한 번만 만든다.

    여러 노드가 같은 폴더를 쓰도록 ODOR_FLIGHT_DIR 환경변수(launch 가 설정)를 우선 사용.
    """
    global _FLIGHT_DIR
    if _FLIGHT_DIR:
        return _FLIGHT_DIR
    d = os.environ.get("ODOR_FLIGHT_DIR")
    if not d:
        root = root or os.environ.get("ODOR_DATA_ROOT", "/root/drone_ws/data/flights")
        d = os.path.join(root, time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(d, exist_ok=True)
    _FLIGHT_DIR = d
    return d


def is_real_vehicle():
    """FCU_URL 이 시리얼 장치면 실기체로 판단 (SITL 은 tcp/udp)."""
    url = os.environ.get("FCU_URL", "")
    return url.startswith("/dev/") or url.startswith("serial")


def colormap(t):
    """0..1 → (r,g,b) 0..1, 파랑→청록→노랑→빨강 (악취 농도 표시용)."""
    t = max(0.0, min(1.0, t))
    stops = [(0.0, (0.15, 0.25, 0.85)), (0.33, (0.1, 0.8, 0.8)), (0.66, (0.95, 0.85, 0.1)), (1.0, (0.9, 0.1, 0.1))]
    for (t0, c0), (t1, c1) in zip(stops, stops[1:]):
        if t <= t1:
            k = (t - t0) / (t1 - t0)
            return tuple(a + (b - a) * k for a, b in zip(c0, c1))
    return stops[-1][1]
