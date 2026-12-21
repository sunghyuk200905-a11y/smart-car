"""시리얼 송수신 스레드 + 오도메트리 이력.

TX 스레드: 제어 스레드가 만든 최신 명령만 즉시 송신(LatestSlot), 새 명령이 없으면
keepalive 로 마지막 명령 재전송(아두이노 failsafe 방지). 송신 직후 캡처→송신 지연(e2e) 기록.
RX 스레드: 피드백(실제 속도, 오도메트리, 배터리, 에러 카운트) 파싱.
"""
from __future__ import annotations

import bisect
import threading
import time
from collections import deque
from dataclasses import dataclass

from ..latest import LatestSlot
from .protocol import CMD_LEN, F_DIFF, F_ENABLE, FB_DIFF, FeedbackParser, encode_cmd


def find_port(spec="auto"):
    """serial.port: auto → 아두이노로 보이는 장치를 찾는다.
    /dev/serial/by-id (USB 를 다시 꽂아도 이름 고정) → /dev/ttyACM* (정품 Uno) → /dev/ttyUSB* (CH340 호환보드)."""
    import glob
    if spec and spec != "auto":
        return spec
    cands = sorted(glob.glob("/dev/serial/by-id/*"))
    pref = [c for c in cands if any(k in c.lower() for k in ("arduino", "ch340", "1a86", "wch", "usb-serial"))]
    for c in pref + cands + sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")):
        return c
    raise RuntimeError("아두이노 시리얼 장치를 찾지 못했습니다. USB 케이블(데이터용인지), 'ls /dev/ttyACM* /dev/ttyUSB*' 를 확인하세요.")


class LinkError(RuntimeError):
    pass


@dataclass
class Command:
    t_frame: float          # 이 명령의 근거가 된 프레임 캡처 시각
    steer_us: int           # ackermann: 서보 us / differential: 좌우 속도차 d (mm/s, 부호 있음)
    speed_cms: float
    steer_deg: float
    fresh: bool = True      # 새 프레임 기반(True) / 예측 기반(False)
    flags: int = F_ENABLE


class OdomHistory:
    """(t, odom_cm) 이력. 프레임 캡처 시각의 오도메트리를 보간 → 정지 위치 정밀도 확보
    (1 m/s 에서 30ms 시간 어긋남 = 3cm 오차이므로 보간이 중요)."""

    def __init__(self, n=256):
        self.t = deque(maxlen=n)
        self.o = deque(maxlen=n)
        self.lock = threading.Lock()
        self.speed = 0.0

    def add(self, t, odom, speed):
        with self.lock:
            self.t.append(t)
            self.o.append(odom)
            self.speed = speed

    def at(self, t):
        with self.lock:
            if not self.t:
                return 0.0
            ts = list(self.t)
            os_ = list(self.o)
        if t >= ts[-1]:
            return os_[-1] + self.speed * min(t - ts[-1], 0.1)   # 짧은 외삽
        if t <= ts[0]:
            return os_[0]
        i = bisect.bisect_right(ts, t)
        t0, t1 = ts[i - 1], ts[i]
        a = (t - t0) / max(t1 - t0, 1e-9)
        return os_[i - 1] + a * (os_[i] - os_[i - 1])

    def latest(self):
        with self.lock:
            return (self.t[-1], self.o[-1], self.speed) if self.t else (0.0, 0.0, 0.0)


class SerialLink:
    def __init__(self, cfg, prof, port=None, ser=None):
        s = cfg["serial"]
        self.prof = prof
        if ser is None:
            import serial  # pyserial
            port = find_port(port or s["port"])
            ser = serial.Serial(port, int(s["baud"]), timeout=0.02, write_timeout=0.05)
        self.port_name = getattr(ser, "port", port)
        self.ser = ser
        self.baud = int(s["baud"])
        self.handshake_s = float(s.get("handshake_s", 4.0))
        self.diff = cfg["vehicle"].get("drive", "ackermann") == "differential"
        self.base_flags = F_DIFF if self.diff else 0     # 모든 명령에 붙는 모드 플래그
        self.keepalive = 1.0 / float(s["keepalive_hz"])
        self.cmd_slot = LatestSlot()
        self.odom = OdomHistory()
        self.status = {}
        self.parser = FeedbackParser()
        self.seq = 0
        self._buf = bytearray(CMD_LEN)   # 송신 버퍼 재사용 (write 는 커널로 복사 후 반환)
        self._run = False
        self.tx_count = 0
        self.last_cmd: Command | None = None
        self.on_send = None   # 콜백(cmd, t_send, e2e_ms)

    def handshake(self, timeout=None):
        """스레드 시작 전에: 모터를 켜지 않는 명령(ENABLE 없음)을 보내며 첫 상태 회신을 기다린다.
        Uno 는 포트를 열면 리셋되어 ~1.6초 동안 아무것도 받지 않는다 → 여기서 흡수.
        회신이 없거나 구동 모드가 config 와 다르면 원인 후보와 함께 LinkError."""
        timeout = self.handshake_s if timeout is None else timeout
        t_end = time.monotonic() + timeout
        steer = 0 if self.diff else 1500
        fb = None
        nxt = 0.0
        while time.monotonic() < t_end and fb is None:
            if time.monotonic() >= nxt:
                self.seq = (self.seq + 1) & 0xFF
                self.ser.write(encode_cmd(self.seq, steer, 0, self.base_flags))
                nxt = time.monotonic() + 0.05
            data = self.ser.read(self.ser.in_waiting or 1)
            for f in self.parser.feed(data) if data else ():
                fb = f
        if fb is None:
            raise LinkError(
                f"아두이노 응답 없음 ({self.port_name}, {self.baud} bps, {timeout:.0f}초 대기).\n"
                "  1) 펌웨어(arduino/rc_racer) 를 업로드했나?  scripts/upload_arduino.sh\n"
                "  2) rc_racer.ino 의 BAUD 와 config.yaml serial.baud 가 같은가?\n"
                "  3) 다른 프로그램(시리얼 모니터, 다른 main.py)이 포트를 쓰고 있지 않나?\n"
                "  4) 포트가 맞나?  ls /dev/ttyACM* /dev/ttyUSB*")
        fw_diff = bool(fb["flags"] & FB_DIFF)
        if fw_diff != self.diff:
            raise LinkError(
                f"구동 방식 불일치: config vehicle.drive={'differential' if self.diff else 'ackermann'}, "
                f"펌웨어 DRIVE_DIFF={int(fw_diff)}. 둘을 맞추고 다시 업로드하세요.")
        fb["t"] = time.monotonic()
        self.status = fb
        return fb

    def start(self):
        self._run = True
        self._tx = threading.Thread(target=self._tx_loop, name="serial_tx", daemon=True)
        self._rx = threading.Thread(target=self._rx_loop, name="serial_rx", daemon=True)
        self._tx.start()
        self._rx.start()

    def stop(self):
        # 정지 명령 몇 번 보내고 종료
        self._run = False
        self.cmd_slot.close()
        try:
            for _ in range(3):
                steer = 0 if self.diff else (self.last_cmd.steer_us if self.last_cmd else 1500)
                self._send(Command(time.monotonic(), steer, 0, 0, False, self.base_flags))
                time.sleep(0.01)
        except Exception:
            pass

    def send(self, cmd: Command):
        self.cmd_slot.put(cmd)

    def _send(self, cmd: Command):
        self.seq = (self.seq + 1) & 0xFF
        pkt = encode_cmd(self.seq, cmd.steer_us, round(cmd.speed_cms * 10), cmd.flags | self.base_flags, self._buf)
        self.ser.write(pkt)

    def _tx_loop(self):
        last = 0
        while self._run:
            seq, cmd = self.cmd_slot.get(last, self.keepalive)
            if not self._run:
                break
            if cmd is None:
                if self.last_cmd is not None:
                    self._send(self.last_cmd)          # keepalive
                    self.prof.count("keepalive")
                continue
            if seq - last > 1 and last:
                self.prof.count("cmd_dropped", seq - last - 1)
            last = seq
            t0 = time.perf_counter()
            self._send(cmd)
            t_send = time.monotonic()
            self.prof.add_ms("serial_tx", (time.perf_counter() - t0) * 1e3)
            self.last_cmd = cmd
            self.tx_count += 1
            e2e = (t_send - cmd.t_frame) * 1e3
            if cmd.fresh:
                self.prof.add_ms("e2e", e2e)
            if self.on_send:
                self.on_send(cmd, t_send, e2e)

    def _rx_loop(self):
        while self._run:
            try:
                n = self.ser.in_waiting
                data = self.ser.read(n if n else 1)
            except Exception:
                time.sleep(0.01)
                continue
            if not data:
                continue
            t = time.monotonic()
            for fb in self.parser.feed(data):
                self.odom.add(t, fb["odom"], fb["speed"])
                fb["t"] = t
                fb["pi_crc_err"] = self.parser.crc_errors
                self.status = fb
