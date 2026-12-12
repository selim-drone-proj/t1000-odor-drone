"""LoRa 악취 데이터 프레임 프로토콜 (Pi 4 송신기 ↔ 지상 수신기 공용, 순수 파이썬/의존성 없음).

LoRa 는 대역폭이 작으므로(수백 bps~수 kbps, 패킷당 수십~240 B) 고정 소수점 바이너리로 보낸다.
UART 투명 모드 LoRa 모듈(EBYTE E22/E32, Waveshare SX1262/SX1268 HAT 등)은 프레임을 나눠 보낼 수 있으므로
SYNC + 길이 + CRC16 으로 수신 측에서 다시 맞춘다.

  frame  = SYNC(A5 0D) | len(1) | type(1) | payload(len) | crc16-ccitt(2, len~payload)
  DATA(1)  드론→지상 : node B, seq H, unix_s I, lat i(1e-7°), lon i, alt_rel h(0.1 m),
                       batt_v H(0.01 V), batt_pct b(-1=없음), flags B, n B, n×(ch_id B, value f32)
  CMD(2)   지상→드론 : cmd B, seq B, arg f32         (PING=1, SET_RATE=2, SET_ALERT=3, MARK=4)
  ACK(3)   드론→지상 : cmd B, seq B, status B, value f32
4채널 DATA 프레임 = 50 B → SF7/125 kHz 기준 약 0.1 s 송신, 1 Hz 전송 가능.
"""
import struct

SYNC = b"\xA5\x0D"
T_DATA, T_CMD, T_ACK = 1, 2, 3
CMD_PING, CMD_SET_RATE, CMD_SET_ALERT, CMD_MARK = 1, 2, 3, 4
CMD_NAMES = {CMD_PING: "PING", CMD_SET_RATE: "SET_RATE", CMD_SET_ALERT: "SET_ALERT", CMD_MARK: "MARK"}

FLAG_GPS, FLAG_ARMED, FLAG_SENSOR_OK, FLAG_FCU = 1, 2, 4, 8

CHANNELS = {1: "ODOR", 2: "H2S", 3: "NH3", 4: "VOC", 5: "TEMP", 6: "HUM", 7: "PM25", 8: "CH4"}
CHANNEL_IDS = {v: k for k, v in CHANNELS.items()}

_HDR = struct.Struct("<BHIiihHbBB")


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(ftype, payload):
    body = bytes([len(payload), ftype]) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


def encode_data(node, seq, unix_s, lat, lon, alt_rel, batt_v, batt_pct, flags, channels):
    """channels: {"ODOR": 1.23, ...} (알 수 없는 이름은 무시)"""
    items = [(CHANNEL_IDS[k], float(v)) for k, v in channels.items() if k in CHANNEL_IDS]
    p = _HDR.pack(node & 0xFF, seq & 0xFFFF, int(unix_s) & 0xFFFFFFFF,
                  int(round(lat * 1e7)), int(round(lon * 1e7)),
                  max(-32768, min(32767, int(round(alt_rel * 10)))),
                  max(0, min(65535, int(round(batt_v * 100)))),
                  max(-1, min(100, int(round(batt_pct)))), flags & 0xFF, len(items))
    p += b"".join(struct.pack("<Bf", i, v) for i, v in items)
    return frame(T_DATA, p)


def encode_cmd(cmd, seq, arg=0.0):
    return frame(T_CMD, struct.pack("<BBf", cmd, seq & 0xFF, float(arg)))


def encode_ack(cmd, seq, status, value=0.0):
    return frame(T_ACK, struct.pack("<BBBf", cmd, seq & 0xFF, status, float(value)))


def decode_payload(ftype, p):
    if ftype == T_DATA:
        node, seq, t, lat, lon, alt, bv, bp, flags, n = _HDR.unpack_from(p)
        ch, off = {}, _HDR.size
        for _ in range(n):
            i, v = struct.unpack_from("<Bf", p, off)
            off += 5
            ch[CHANNELS.get(i, f"CH{i}")] = v
        return {"type": "data", "node": node, "seq": seq, "unix_s": t, "lat": lat * 1e-7, "lon": lon * 1e-7,
                "alt_rel": alt / 10.0, "batt_v": bv / 100.0, "batt_pct": bp, "flags": flags,
                "gps": bool(flags & FLAG_GPS), "armed": bool(flags & FLAG_ARMED),
                "sensor_ok": bool(flags & FLAG_SENSOR_OK), "fcu": bool(flags & FLAG_FCU), "channels": ch}
    if ftype == T_CMD:
        cmd, seq, arg = struct.unpack("<BBf", p)
        return {"type": "cmd", "cmd": cmd, "seq": seq, "arg": arg}
    if ftype == T_ACK:
        cmd, seq, st, val = struct.unpack("<BBBf", p)
        return {"type": "ack", "cmd": cmd, "seq": seq, "status": st, "value": val}
    return None


class Decoder:
    """바이트 스트림을 넣으면 완성된 프레임(dict)을 돌려준다. 깨진 바이트는 건너뛴다."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            if i:
                del self.buf[:i]
            if len(self.buf) < 6:
                return out
            n = self.buf[2]
            total = 2 + 2 + n + 2
            if len(self.buf) < total:
                return out
            body = bytes(self.buf[2:4 + n])
            (crc,) = struct.unpack_from("<H", self.buf, 4 + n)
            if crc16(body) == crc:
                try:
                    msg = decode_payload(body[1], body[2:])
                except struct.error:
                    msg = None
                if msg:
                    out.append(msg)
                del self.buf[:total]
            else:
                self.crc_errors += 1
                del self.buf[:2]       # SYNC 오검출 → 다음 SYNC 찾기


class SeqTracker:
    """seq 연속성으로 LoRa 패킷 손실률 계산."""

    def __init__(self):
        self.last = None
        self.received = 0
        self.lost = 0

    def update(self, seq):
        if self.last is not None:
            gap = (seq - self.last) & 0xFFFF
            if 1 < gap < 1000:
                self.lost += gap - 1
        self.last = seq
        self.received += 1

    @property
    def loss_pct(self):
        tot = self.received + self.lost
        return 100.0 * self.lost / tot if tot else 0.0
