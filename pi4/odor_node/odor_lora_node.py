#!/usr/bin/env python3
"""T1000 탑재 Raspberry Pi 4 노드: 악취 센서 + Pixhawk 위치/배터리 → LoRa 송신, 지상 명령 수신.

  [악취 센서] ─┐
               ├─ Pi 4 ── LoRa 모듈(UART) ~~~~~ LoRa 모듈(USB) ── 지상 노트북 (ROS lora_receiver)
  [Pixhawk] ───┘   │  (MAVLink: GPS·고도·배터리·시동 상태)
                   └─ SD 카드 CSV 백업 (LoRa 손실 대비) + 선택: NAMED_VALUE_FLOAT 로 FC 에도 전달

예)
  # 실기체: Pixhawk SERIAL4 ↔ Pi UART(/dev/ttyAMA1), LoRa HAT ↔ /dev/serial0, 센서 ADS1115(I2C)
  python3 odor_lora_node.py --lora /dev/serial0:9600 --mav /dev/ttyAMA1:115200 --sensor ads1115

  # 시뮬레이션: ArduPilot SITL(SERIAL1=tcp:5762) + 가상 플룸 센서 + LoRa 를 UDP 로 대체
  python3 odor_lora_node.py --lora udp:127.0.0.1:5600 --mav tcp:127.0.0.1:5762 --sensor sim

센서 종류 (--sensor)
  sim                  : 가우시안 플룸 모사 (홈 기준 악취원)
  serial:/dev/ttyUSB0:9600 : 한 줄에 "ODOR=1.2,H2S=0.5" 또는 JSON 을 출력하는 센서/MCU
  ads1115[:addr]       : I2C ADC(ADS1115) A0~A3 전압 → ppm (채널별 V0/감도는 --ads-cal 로 교정)
"""
import argparse
import csv
import json
import math
import os
import random
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lora_protocol as lp  # noqa: E402


# ============================================================ transports
class SerialLink:
    def __init__(self, spec):
        import serial
        dev, _, baud = spec.rpartition(":") if spec.count(":") else (spec, "", "9600")
        self.s = serial.Serial(dev, int(baud), timeout=0.1)

    def send(self, b):
        self.s.write(b)

    def recv(self):
        return self.s.read(256)


class UdpLink:
    """시뮬레이션용 LoRa 대체: udp:<지상 host>:<port>. 지상은 port 에서 수신하고 보낸 주소로 응답."""

    def __init__(self, spec):
        _, host, port = spec.split(":")
        self.dst = (host, int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.settimeout(0.1)
        self.loss = float(os.environ.get("LORA_SIM_LOSS", "0"))     # 손실 모사 (0~1)

    def send(self, b):
        if random.random() >= self.loss:
            self.sock.sendto(b, self.dst)

    def recv(self):
        try:
            return self.sock.recv(512)
        except socket.timeout:
            return b""


def open_link(spec):
    return UdpLink(spec) if spec.startswith("udp:") else SerialLink(spec.replace("serial:", ""))


# ============================================================ FCU (MAVLink)
class Fcu:
    def __init__(self, spec, forward=False):
        from pymavlink import mavutil
        self.mavutil = mavutil
        if spec.startswith("/dev/"):
            dev, _, baud = spec.partition(":")
            self.m = mavutil.mavlink_connection(dev, baud=int(baud or 115200), source_system=1,
                                                source_component=191)
        else:
            self.m = mavutil.mavlink_connection(spec, source_system=1, source_component=191)
        self.forward = forward
        self.d = {"lat": 0.0, "lon": 0.0, "alt_rel": 0.0, "gps": False, "armed": False, "batt_v": 0.0,
                  "batt_pct": -1, "home": None, "t": 0.0, "n": 0.0, "e": 0.0}
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        mav = self.mavutil.mavlink
        last_req = 0
        while True:
            if time.time() - last_req > 10:          # 스트림 요청 (이 포트에서 2~4 Hz)
                last_req = time.time()
                try:
                    self.m.mav.request_data_stream_send(1, 1, mav.MAV_DATA_STREAM_ALL, 4, 1)
                    self.m.mav.command_long_send(1, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0, 242, 0, 0, 0, 0, 0, 0)
                except Exception:
                    pass
            msg = self.m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = msg.get_type()
            d = self.d
            if t == "GLOBAL_POSITION_INT":
                d["lat"], d["lon"], d["alt_rel"] = msg.lat * 1e-7, msg.lon * 1e-7, msg.relative_alt / 1000.0
                d["t"] = time.time()
                if d["home"]:
                    h = d["home"]
                    d["n"] = math.radians(d["lat"] - h[0]) * 6378137.0
                    d["e"] = math.radians(d["lon"] - h[1]) * 6378137.0 * math.cos(math.radians(h[0]))
            elif t == "GPS_RAW_INT":
                d["gps"] = msg.fix_type >= 3
            elif t == "HOME_POSITION":
                d["home"] = (msg.latitude * 1e-7, msg.longitude * 1e-7)
            elif t == "HEARTBEAT" and msg.get_srcComponent() == 1:
                d["armed"] = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == "SYS_STATUS":
                d["batt_v"] = msg.voltage_battery / 1000.0
                d["batt_pct"] = msg.battery_remaining

    @property
    def ok(self):
        return time.time() - self.d["t"] < 3

    def send_named(self, vals):
        if not self.forward:
            return
        for k, v in vals.items():
            try:
                self.m.mav.named_value_float_send(int(time.monotonic() * 1000) & 0xFFFFFFFF, k.encode()[:10], v)
            except Exception:
                pass


# ============================================================ sensors
class SimSensor:
    """odor_monitor.common.Plume 과 같은 식 (홈 기준 북/동 좌표)."""

    def __init__(self, fcu, src_n=60.0, src_e=-40.0, wind_from=225.0, wind=3.0, q=4000.0):
        self.fcu, self.src, self.wf, self.w, self.q = fcu, (src_n, src_e), wind_from, wind, q

    def read(self):
        if not self.fcu or not self.fcu.d["home"]:
            return None
        n, e, h = self.fcu.d["n"], self.fcu.d["e"], self.fcu.d["alt_rel"]
        to = math.radians(self.wf + 180)
        dn, de = n - self.src[0], e - self.src[1]
        x = dn * math.cos(to) + de * math.sin(to)
        y = -dn * math.sin(to) + de * math.cos(to)
        if x <= 0.5:
            c = 0.02 + 8.0 * math.exp(-(dn * dn + de * de) / 8.0)
        else:
            sy = max(0.08 * x / math.sqrt(1 + 0.0001 * x), 1.0)
            sz = max(0.06 * x / math.sqrt(1 + 0.0015 * x), 1.0)
            c = 0.02 + (self.q / (2 * math.pi * self.w * sy * sz) * math.exp(-y * y / (2 * sy * sy))
                        * 2 * math.exp(-h * h / (2 * sz * sz)))
        c = max(0.0, c * (1 + random.uniform(-0.08, 0.08)) + random.uniform(-0.01, 0.01))
        return {"ODOR": c, "H2S": c * 0.6, "NH3": c * 0.3 + 0.05, "VOC": c * 1.8 + 0.2}


class LineSensor:
    def __init__(self, spec):
        import serial
        dev, _, baud = spec.rpartition(":")
        self.s = serial.Serial(dev, int(baud), timeout=0.2)
        self.last = None
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while True:
            line = self.s.readline().decode(errors="ignore").strip()
            if not line:
                continue
            try:
                d = json.loads(line) if line.startswith("{") else \
                    dict(kv.split("=", 1) for kv in line.replace(";", ",").split(",") if "=" in kv)
                vals = {k.strip().upper(): float(v) for k, v in d.items()}
                if "ODOR" not in vals and vals:
                    vals["ODOR"] = next(iter(vals.values()))
                self.last = (time.time(), vals)
            except (ValueError, TypeError):
                pass

    def read(self):
        if self.last and time.time() - self.last[0] < 3:
            return self.last[1]
        return None


class Ads1115Sensor:
    """ADS1115 4채널 ADC. 채널별 (이름, V0, ppm/V). 전기화학식 센서 모듈 아날로그 출력용."""
    DEFAULT_CAL = [("H2S", 0.40, 50.0), ("NH3", 0.40, 100.0), ("VOC", 0.10, 20.0), ("ODOR", 0.40, 50.0)]

    def __init__(self, addr=0x48, cal=None, bus=1):
        from smbus2 import SMBus
        self.bus, self.addr = SMBus(bus), addr
        self.cal = cal or self.DEFAULT_CAL

    def volts(self, ch):
        cfg = 0x8000 | ((4 + ch) << 12) | (1 << 9) | (1 << 8) | (4 << 5) | 3   # 단발, ±4.096V, 128SPS
        self.bus.write_i2c_block_data(self.addr, 0x01, [cfg >> 8, cfg & 0xFF])
        time.sleep(0.009)
        hi, lo = self.bus.read_i2c_block_data(self.addr, 0x00, 2)
        raw = (hi << 8) | lo
        raw = raw - 65536 if raw > 32767 else raw
        return raw * 4.096 / 32768

    def read(self):
        vals = {}
        for ch, (name, v0, k) in enumerate(self.cal):
            if name:
                vals[name] = max(0.0, (self.volts(ch) - v0) * k)
        return vals


def open_sensor(spec, fcu, cal):
    if spec == "sim":
        return SimSensor(fcu)
    if spec.startswith("serial:"):
        return LineSensor(spec[len("serial:"):])
    if spec.startswith("ads1115"):
        addr = int(spec.split(":")[1], 0) if ":" in spec else 0x48
        return Ads1115Sensor(addr, cal)
    raise SystemExit(f"알 수 없는 센서 {spec}")


# ============================================================ main loop
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lora", required=True, help="/dev/serial0:9600 | udp:<host>:<port>")
    ap.add_argument("--mav", default="", help="Pixhawk MAVLink: /dev/ttyAMA1:115200 | tcp:127.0.0.1:5762 (생략 가능)")
    ap.add_argument("--sensor", default="sim")
    ap.add_argument("--ads-cal", default="", help='JSON: [["H2S",0.4,50],["NH3",0.4,100],["VOC",0.1,20],["ODOR",0.4,50]]')
    ap.add_argument("--rate", type=float, default=1.0, help="LoRa 전송 주기 Hz (모듈 공중 속도에 맞게)")
    ap.add_argument("--node-id", type=int, default=1)
    ap.add_argument("--log-dir", default=os.path.expanduser("~/odor_logs"))
    ap.add_argument("--forward-fcu", action="store_true", help="측정값을 NAMED_VALUE_FLOAT 로 FC 에도 전달(텔레메트리 이중화/FC 로그)")
    a = ap.parse_args()

    link = open_link(a.lora)
    fcu = Fcu(a.mav, a.forward_fcu) if a.mav else None
    sensor = open_sensor(a.sensor, fcu, json.loads(a.ads_cal) if a.ads_cal else None)
    os.makedirs(a.log_dir, exist_ok=True)
    log_path = os.path.join(a.log_dir, time.strftime("odor_%Y%m%d_%H%M%S.csv"))
    logf = open(log_path, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["unix_s", "seq", "lat", "lon", "alt_rel", "batt_v", "batt_pct", "armed", "channels_json"])
    print(f"[odor_lora] LoRa={a.lora} MAV={a.mav or '-'} sensor={a.sensor} rate={a.rate}Hz log={log_path}", flush=True)

    dec = lp.Decoder()
    state = {"rate": a.rate, "seq": 0, "mark": 0}

    def rx_loop():
        while True:
            data = link.recv()
            if not data:
                continue
            for m in dec.feed(data):
                if m["type"] != "cmd":
                    continue
                st, val = 0, 0.0
                if m["cmd"] == lp.CMD_PING:
                    val = time.time() % 100000
                elif m["cmd"] == lp.CMD_SET_RATE and 0.05 <= m["arg"] <= 10:
                    state["rate"] = m["arg"]
                    val = m["arg"]
                elif m["cmd"] == lp.CMD_MARK:
                    state["mark"] += 1
                    val = state["mark"]
                    log.writerow([f"{time.time():.2f}", "MARK", "", "", "", "", "", "", json.dumps({"mark": val})])
                else:
                    st = 1
                print(f"[odor_lora] CMD {lp.CMD_NAMES.get(m['cmd'], m['cmd'])} arg={m['arg']:.2f} → ack {st}",
                      flush=True)
                link.send(lp.encode_ack(m["cmd"], m["seq"], st, val))

    threading.Thread(target=rx_loop, daemon=True).start()

    next_t = time.monotonic()
    while True:
        next_t += 1.0 / state["rate"]
        vals = None
        try:
            vals = sensor.read()
        except Exception as e:
            print(f"[odor_lora] 센서 오류: {e}", flush=True)
        d = fcu.d if fcu else {}
        flags = ((lp.FLAG_GPS if d.get("gps") else 0) | (lp.FLAG_ARMED if d.get("armed") else 0)
                 | (lp.FLAG_SENSOR_OK if vals else 0) | (lp.FLAG_FCU if fcu and fcu.ok else 0))
        now = time.time()
        pkt = lp.encode_data(a.node_id, state["seq"], now, d.get("lat", 0.0), d.get("lon", 0.0),
                             d.get("alt_rel", 0.0), d.get("batt_v", 0.0), d.get("batt_pct", -1), flags, vals or {})
        link.send(pkt)
        log.writerow([f"{now:.2f}", state["seq"], f"{d.get('lat', 0):.7f}", f"{d.get('lon', 0):.7f}",
                      f"{d.get('alt_rel', 0):.1f}", d.get("batt_v", ""), d.get("batt_pct", ""),
                      int(bool(d.get("armed"))), json.dumps({k: round(v, 4) for k, v in (vals or {}).items()})])
        logf.flush()
        if vals and fcu:
            fcu.send_named(vals)
        state["seq"] = (state["seq"] + 1) & 0xFFFF
        time.sleep(max(0.0, next_t - time.monotonic()))
        if time.monotonic() - next_t > 2:
            next_t = time.monotonic()


if __name__ == "__main__":
    main()
