"""가상 아두이노: pty(가상 시리얼) 위에서 실제와 같은 바이너리 프로토콜로 동작.
100Hz 고정 주기로 차량 물리를 진행하고 50Hz 로 피드백을 보낸다.
Pi 쪽 코드는 진짜 /dev/ttyACM0 와 똑같이 pyserial 로 이 pty 를 연다 → 직렬화·파싱·송신 경로까지 실측."""
from __future__ import annotations

import os
import select
import termios
import threading
import time
import tty

from ..comm.protocol import (CMD_LEN, F_DIFF, F_ENABLE, F_RAW, FB_DIFF, FB_ENCODER, FB_FAILSAFE, FB_VBAT, crc8,
                             encode_fb)
from ..control.steering import ServoCal


class FakeArduino:
    def __init__(self, cfg, vehicle, hz=100.0):
        self.veh = vehicle
        self.cal = ServoCal(cfg["servo"])
        self.diff = cfg["vehicle"].get("drive", "ackermann") == "differential"   # 펌웨어 DRIVE_DIFF 에 해당
        self.mode_mismatch = 0
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        attrs = termios.tcgetattr(self.slave)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(self.slave, termios.TCSANOW, attrs)
        self.port = os.ttyname(self.slave)
        self.dt = 1.0 / hz
        self.buf = bytearray()
        self.crc_err = 0
        self.timeouts = 0
        self.overruns = 0
        self.last_rx = 0.0
        self.last_seq = 0
        self.rx_count = 0
        self.batt_mv = 7800.0
        self._run = False
        self.on_step = None   # 매 물리 스텝 콜백 (시뮬 감독용)
        self.sim_t = 0.0

    def start(self):
        self._run = True
        self.th = threading.Thread(target=self._loop, name="fake_arduino", daemon=True)
        self.th.start()

    def stop(self):
        self._run = False
        self.th.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)

    def _parse(self):
        b = self.buf
        while True:
            i = b.find(b"\xA5\x5A")
            if i < 0:
                del b[:-1 if b.endswith(b"\xA5") else len(b)]
                return
            del b[:i]
            if len(b) < CMD_LEN:
                return
            if b[2] != 0x01 or crc8(b, 2, CMD_LEN - 1) != b[CMD_LEN - 1]:
                self.crc_err += 1
                del b[:2]
                continue
            seq, steer, speed, flags = b[3], b[4] | (b[5] << 8), int.from_bytes(b[6:8], "little", signed=True), b[8]
            del b[:CMD_LEN]
            self.last_rx = time.monotonic()
            self.last_seq = seq
            self.rx_count += 1
            run = bool(flags & F_ENABLE) and not (flags & F_RAW)
            if bool(flags & F_DIFF) != self.diff:      # 펌웨어와 같이: 모드 불일치면 구동 안 함
                self.mode_mismatch += 1
                run = False
            raw = bool(flags & F_RAW) and bool(flags & F_DIFF) == self.diff
            with self.veh.lock:
                vh = getattr(self.veh, "v_max_hw", 100.0)
                if self.diff:
                    d = steer - 65536 if steer >= 32768 else steer
                    self.veh.target_d = (d / 255.0 * vh if raw else d / 10.0) if (run or raw) else 0.0
                else:
                    self.veh.target_steer = self.cal.to_deg(steer)
                # F_RAW: speed = PWM(-255..255) → 대략 최고속도 비례로 흉내
                self.veh.target_v = speed / 255.0 * vh if raw else (speed / 10.0 if run else 0.0)

    def _loop(self):
        nxt = time.monotonic()
        tick = 0
        while self._run:
            r, _, _ = select.select([self.master], [], [], 0)
            if r:
                try:
                    self.buf += os.read(self.master, 4096)
                except OSError:
                    break
                self._parse()
            failsafe = time.monotonic() - self.last_rx > 0.25
            if failsafe:
                with self.veh.lock:
                    self.veh.target_v = 0.0
                    self.veh.target_d = 0.0
                if self.last_rx:
                    self.timeouts += 1
            self.veh.step(self.dt)
            self.sim_t += self.dt
            self.batt_mv = max(7000.0, self.batt_mv - 0.02)
            if self.on_step:
                self.on_step(self.sim_t)
            tick += 1
            if tick % 2 == 0:
                enc = getattr(self.veh, "encoder", True)
                fl = (FB_ENCODER if enc else 0) | FB_VBAT | (FB_DIFF if self.diff else 0) | (FB_FAILSAFE if failsafe else 0)
                v_rep, od_rep = self.veh.reported()
                pkt = encode_fb(self.last_seq, v_rep * 10, od_rep * 10, self.batt_mv,
                                self.crc_err, self.timeouts, fl, self.overruns)
                try:
                    os.write(self.master, pkt)
                except OSError:
                    break
            nxt += self.dt
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                self.overruns += 1
                if d < -0.1:
                    nxt = time.monotonic()
