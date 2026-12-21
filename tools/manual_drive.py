#!/usr/bin/env python3
"""키보드 수동 주행 (SSH 터미널에서 동작, 화면·마우스 불필요).

  python3 tools/manual_drive.py                 # 속도 제어 (cm/s)
  python3 tools/manual_drive.py --raw           # PWM 직접 (-255..255) — 모터/배선 점검용
  python3 tools/manual_drive.py --sim           # 하드웨어 없이 연습 (가상 아두이노)

키:  w / s  : 전진 속도 +/-      a / d : 왼쪽 / 오른쪽
     space  : 정지 (속도 0, 조향 0)
     x      : 명령 송신 멈춤/재개 → 0.25초 뒤 아두이노 failsafe 로 스스로 서는지 확인
     q      : 종료 (정지 명령 후)
화면 한 줄: 보낸 명령 | 아두이노 회신(속도, 오도메트리, 배터리, 플래그)

★ 처음에는 차를 받침대에 올려 바퀴를 띄운 상태로 시험할 것 ★
"""
from __future__ import annotations

import argparse
import math
import os
import select
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tools.common import open_link  # noqa: E402
from racer.comm.protocol import F_ENABLE, F_RAW, FB_DIFF, FB_ENC_FAULT, FB_ENCODER, FB_FAILSAFE, FB_VBAT  # noqa: E402
from racer.comm.serial_link import Command, LinkError  # noqa: E402
from racer.config import load_config  # noqa: E402
from racer.control.steering import ServoCal  # noqa: E402


def flag_text(fl):
    out = []
    for bit, name in ((FB_FAILSAFE, "FAILSAFE"), (FB_ENCODER, "ENC"), (FB_ENC_FAULT, "ENC_FAULT!"),
                      (FB_DIFF, "DIFF"), (FB_VBAT, "VBAT")):
        if fl & bit:
            out.append(name)
    return ",".join(out) or "-"


class Keys:
    """터미널 원시 입력 (논블로킹). --script 가 있으면 그 키 목록을 차례로 돌려줌 (자동 테스트용)."""

    def __init__(self, script=None):
        self.script = list(script.split(",")) if script else None
        self.fd = None
        if self.script is None and sys.stdin.isatty():
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def get(self, timeout):
        if self.script is not None:
            time.sleep(timeout)
            if not self.script:
                return "q"
            k = self.script.pop(0)
            return " " if k == "space" else k
        if self.fd is None:
            time.sleep(timeout)
            return None
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if r else None

    def close(self):
        if self.fd is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", action="store_true", help="PWM 직접 모드 (-255..255)")
    ap.add_argument("--max", type=float, default=None, help="최대 속도 cm/s (기본 vehicle.max_speed_cms) / --raw 면 PWM")
    ap.add_argument("--step", type=float, default=None, help="w/s 한 번에 바뀌는 양 (기본 10 cm/s, raw 20)")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--script", default=None, help="자동 테스트: 'w,w,a,space,q' 처럼 0.1초마다 키 입력")
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args()
    cfg = load_config(None, None, a.set)
    diff = cfg["vehicle"].get("drive", "ackermann") == "differential"
    vmax = a.max or (255.0 if a.raw else float(cfg["vehicle"].get("max_speed_cms") or 100.0))
    step = a.step or (20.0 if a.raw else 10.0)
    try:
        link, ard = open_link(cfg, a.sim)
    except LinkError as e:
        print(f"✖ {e}")
        return 2
    cal = ServoCal(cfg["servo"])
    max_steer = float(cfg["vehicle"]["max_steer_deg"])
    print(f"연결: {link.port_name}  drive={'differential' if diff else 'ackermann'}  "
          f"{'RAW PWM' if a.raw else 'cm/s'} max={vmax:.0f}")
    print("w/s 속도, a/d 조향, space 정지, x 송신 멈춤(failsafe 확인), q 종료")
    link.start()
    keys = Keys(a.script)
    v, turn, paused = 0.0, 0.0, False          # turn: -1(왼쪽) .. +1(오른쪽)
    try:
        while True:
            k = keys.get(0.1)
            if k == "q":
                break
            if k == "w":
                v = min(vmax, v + step)
            elif k == "s":
                v = max(-vmax, v - step)
            elif k == "a":
                turn = max(-1.0, turn - 0.2)
            elif k == "d":
                turn = min(1.0, turn + 0.2)
            elif k == " ":
                v, turn = 0.0, 0.0
            elif k == "x":
                paused = not paused
                print("\n송신 멈춤 → 0.25초 뒤 FAILSAFE 가 떠야 정상" if paused else "\n송신 재개")
            if diff:
                # 왼쪽 = v - d, 오른쪽 = v + d. 오른쪽(turn>0)으로 돌려면 왼쪽이 빨라야 → d < 0
                base = abs(v) if abs(v) > 1 else (60.0 if a.raw else 30.0)   # 제자리에서도 돌 수 있게
                d = -turn * 0.9 * base + 0.0
                steer_field = int(round(d if a.raw else d * 10))
                steer_txt = f"d={d + 0.0:+.0f}"
            else:
                deg = turn * max_steer
                steer_field = cal.to_us(deg)
                steer_txt = f"{deg:+.0f}°({steer_field}us)"
            if a.raw:
                cmd = Command(time.monotonic(), steer_field, v / 10.0, 0.0, flags=F_RAW)   # _send 가 ×10 → PWM
            else:
                cmd = Command(time.monotonic(), steer_field, v, 0.0, flags=F_ENABLE if (v or turn) else 0)
            if not paused:
                link.send(cmd)
                link.last_cmd = cmd
            else:
                link.last_cmd = None
            fb = link.status or {}
            age = time.monotonic() - fb.get("t", 0)
            line = (f"\rcmd v={v:+5.0f} {steer_txt:<12}| fb v={fb.get('speed', 0):+6.1f}cm/s "
                    f"odom={fb.get('odom', 0):7.1f}cm batt={fb.get('batt', 0):5.2f}V "
                    f"[{flag_text(fb.get('flags', 0))}]{' (회신 없음!)' if age > 0.5 else ''}   ")
            sys.stdout.write(line)
            sys.stdout.flush()
    finally:
        keys.close()
        link.stop()
        if ard:
            ard.stop()
        print("\n정지 명령 송신 후 종료")
    return 0


if __name__ == "__main__":
    sys.exit(main())
