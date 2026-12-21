"""Pi ↔ Arduino 바이너리 프로토콜 (arduino/rc_racer/protocol.h 와 반드시 동일하게 유지).

텍스트("S1500,V120\\n") 대신 고정 길이 바이너리:
  - 파싱이 정수 복사뿐 (아두이노에서 atoi/String 불필요, 메모리 단편화 없음)
  - 10바이트 @1Mbps = 0.1ms 전송 (텍스트 ~15바이트 @115200 = 1.3ms)
  - CRC-8 로 손상 패킷 폐기, seq 로 누락 감지

CMD  (Pi→Ard, 10B): A5 5A | 01 | seq u8 | steer u16 | speed_mms i16 | flags u8 | crc8
                     steer = 서보 펄스 us, 차동 구동(F_DIFF)이면 i16 좌우 속도차 d mm/s
                     (왼쪽 = speed - d, 오른쪽 = speed + d)
FB   (Ard→Pi, 19B): A5 5A | 81 | seq_echo u8 | speed_mms i16 | odom_mm i32 | batt_mv u16
                     | crc_err u16 | timeouts u16 | flags u8 | overruns u8 | crc8
CRC-8: poly 0x07, init 0x00, type 바이트부터 crc 직전까지.
"""
from __future__ import annotations

import struct

H0, H1 = 0xA5, 0x5A
T_CMD, T_FB = 0x01, 0x81
F_ENABLE, F_BRAKE, F_RAW, F_DIFF = 0x01, 0x02, 0x04, 0x08   # F_BRAKE: 예약 (펌웨어 미사용)
FB_FAILSAFE, FB_ENCODER, FB_ENC_FAULT, FB_DIFF, FB_VBAT = 0x01, 0x02, 0x04, 0x08, 0x10

_CMD = struct.Struct("<BBBBHhB")       # h0 h1 type seq steer speed flags
_FB = struct.Struct("<BBBBhiHHHBB")    # h0 h1 type seq speed odom batt crcerr timeouts flags overruns
CMD_LEN = _CMD.size + 1
FB_LEN = _FB.size + 1


def _make_table():
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return bytes(t)


CRC_TABLE = _make_table()


def crc8(data, start=0, end=None) -> int:
    c = 0
    tbl = CRC_TABLE
    for b in memoryview(data)[start:end]:
        c = tbl[c ^ b]
    return c


def encode_cmd(seq, steer_us, speed_mms, flags=F_ENABLE, out: bytearray | None = None) -> bytearray:
    out = out if out is not None else bytearray(CMD_LEN)
    # steer 는 서보 us(양수) 또는 차동 속도차(음수 가능) → 16비트 2의 보수로 실어 보낸다
    st = max(-32768, min(65535, int(steer_us))) & 0xFFFF
    _CMD.pack_into(out, 0, H0, H1, T_CMD, seq & 0xFF, st, max(-32768, min(32767, int(speed_mms))), flags)
    out[CMD_LEN - 1] = crc8(out, 2, CMD_LEN - 1)
    return out


def decode_cmd(buf):
    if len(buf) < CMD_LEN or buf[0] != H0 or buf[1] != H1 or buf[2] != T_CMD:
        return None
    if crc8(buf, 2, CMD_LEN - 1) != buf[CMD_LEN - 1]:
        return None
    _, _, _, seq, steer, speed, flags = _CMD.unpack_from(buf, 0)
    return seq, steer, speed, flags


def encode_fb(seq, speed_mms, odom_mm, batt_mv, crc_err, timeouts, flags, overruns) -> bytes:
    b = bytearray(FB_LEN)
    _FB.pack_into(b, 0, H0, H1, T_FB, seq & 0xFF, int(speed_mms), int(odom_mm), int(batt_mv),
                  crc_err & 0xFFFF, timeouts & 0xFFFF, flags, overruns & 0xFF)
    b[FB_LEN - 1] = crc8(b, 2, FB_LEN - 1)
    return bytes(b)


class FeedbackParser:
    """바이트 스트림에서 FB 패킷 추출 (헤더 재동기화 지원)."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        b = self.buf
        while True:
            i = b.find(b"\xA5\x5A")
            if i < 0:
                del b[:-1 if b.endswith(b"\xA5") else len(b)]
                break
            if i:
                del b[:i]
            if len(b) < FB_LEN:
                break
            if b[2] != T_FB:
                del b[:2]
                continue
            if crc8(b, 2, FB_LEN - 1) != b[FB_LEN - 1]:
                self.crc_errors += 1
                del b[:2]
                continue
            _, _, _, seq, spd, odom, batt, ce, to, fl, ov = _FB.unpack_from(b, 0)
            out.append({"seq": seq, "speed": spd / 10.0, "odom": odom / 10.0, "batt": batt / 1000.0,
                        "ard_crc_err": ce, "timeouts": to, "flags": fl, "overruns": ov})
            del b[:FB_LEN]
        return out
