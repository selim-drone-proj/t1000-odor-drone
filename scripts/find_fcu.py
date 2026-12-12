#!/usr/bin/env python3
"""연결된 시리얼 포트 x 보율 조합을 돌면서 MAVLink 하트비트를 찾는다 (ROS 불필요).

    python3 scripts/find_fcu.py
    python3 scripts/find_fcu.py --ports /dev/ttyUSB0 --bauds 57600

MAVROS 가 같은 포트를 쓰고 있으면 먼저 멈추세요:  docker compose stop mavros
"""
import argparse
import glob
import os

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402
from serial.tools import list_ports  # noqa: E402

BAUDS = [57600, 115200, 921600, 460800, 38400, 9600]


def describe_ports():
    info = {p.device: p for p in list_ports.comports()}
    for dev in sorted(set(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))):
        p = info.get(dev)
        desc = f"{p.vid:04x}:{p.pid:04x} {p.manufacturer or ''} {p.product or ''}".strip() if p and p.vid else "?"
        yield dev, desc


def probe(dev, baud, timeout):
    try:
        m = mavutil.mavlink_connection(dev, baud=baud, autoreconnect=False)
    except Exception as e:  # permission denied, busy, ...
        return f"open 실패: {e}"
    try:
        hb = m.wait_heartbeat(timeout=timeout)
        if not hb:
            return None
        ap = mavutil.mavlink.enums["MAV_AUTOPILOT"][hb.autopilot].name
        vt = mavutil.mavlink.enums["MAV_TYPE"][hb.type].name
        mode = m.flightmode
        m.mav.request_data_stream_send(m.target_system, m.target_component,
                                       mavutil.mavlink.MAV_DATA_STREAM_ALL, 2, 1)
        ver = m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=1)
        return (f"HEARTBEAT sys={m.target_system} comp={m.target_component} "
                f"{ap} {vt} mode={mode} mavlink{m.WIRE_PROTOCOL_VERSION}"
                + (f" fw=0x{ver.flight_sw_version:08x}" if ver else ""))
    finally:
        m.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ports", nargs="*")
    ap.add_argument("--bauds", nargs="*", type=int, default=BAUDS)
    ap.add_argument("--timeout", type=float, default=3.0)
    a = ap.parse_args()

    ports = list(describe_ports())
    if a.ports:
        ports = [(d, desc) for d, desc in ports if d in a.ports] or [(d, "?") for d in a.ports]
    if not ports:
        print("시리얼 장치가 없습니다. USB 연결 후 `lsusb` / `dmesg | tail` 로 인식 여부를 확인하세요.")
        return 1

    for dev, desc in ports:
        print(f"\n== {dev}  [{desc}]")
        bauds = [115200] if "ACM" in dev else a.bauds  # USB CDC(Pixhawk 직결)는 보율 무관
        for b in bauds:
            r = probe(dev, b, a.timeout)
            print(f"   {b:>7}: {r or '하트비트 없음'}")
            if r and r.startswith("HEARTBEAT"):
                print(f"\n>>> 찾음!  .env 에  FCU_URL={dev}:{b}  로 설정하세요.")
                return 0
            if r and r.startswith("open"):
                break
    print("\nMAVLink 를 찾지 못했습니다. 배선(TX/RX), 라디오 페어링(LED 고정 점등), PX4 MAV_x_CONFIG 를 확인하세요.")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
