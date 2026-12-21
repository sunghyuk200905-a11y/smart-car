#!/usr/bin/env python3
"""서보 캘리브레이션: 중앙값 · 좌우 한계 · 비선형 보정 테이블 → calib/servo_cal.yaml

순서 (바퀴를 띄우거나 바닥에 두고, 모터는 F_RAW 모드로 정지 상태):
  1) python3 tools/calibrate_servo.py interactive
       ←/→ (a/d) 10us, A/D 1us 조절. c=현재값을 중앙으로, l=왼쪽 한계, r=오른쪽 한계, q=저장/종료
       한계 = 링키지가 걸리기 직전(서보가 '웅' 소리 내기 직전) 값. 걸린 채 두면 서보가 탄다.
  2) 각 펄스에서의 실제 조향각 측정 (권장: 회전반경 측정법)
       python3 tools/calibrate_servo.py point --us 1300 --diameter 182
       → 그 펄스로 천천히 한 바퀴 돈 원의 지름(뒷바퀴 궤적, cm). δ = atan(L / R)
       또는 --deg 로 각도기 측정값 직접 입력. 좌우 3~4점씩.
  3) python3 tools/calibrate_servo.py fit   → 단조 보정 테이블 저장
시리얼 없이 테이블만 계산하려면 point/fit 만 사용.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.comm.protocol import F_RAW, encode_cmd  # noqa: E402
from racer.config import ROOT, load_config  # noqa: E402
from racer.control.steering import ServoCal  # noqa: E402

STATE = os.path.join(ROOT, "calib", "servo_points.yaml")


def load_state(cfg):
    if os.path.exists(STATE):
        with open(STATE) as f:
            return yaml.safe_load(f)
    s = cfg["servo"]
    return {"center_us": s["center_us"], "min_us": s["min_us"], "max_us": s["max_us"], "points": []}


def save_state(st):
    os.makedirs(os.path.dirname(STATE), exist_ok=True)
    with open(STATE, "w") as f:
        yaml.safe_dump(st, f)


def interactive(cfg, st):
    import serial
    import termios
    import tty
    from racer.comm.serial_link import find_port
    ser = serial.Serial(find_port(cfg["serial"]["port"]), cfg["serial"]["baud"], timeout=0)
    time.sleep(2.0)   # Uno 는 포트를 열면 리셋된다 (부트로더 ~1.6s)
    us = st["center_us"]
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    seq = 0
    print("a/d ±10us, A/D ±1us, c=center l=left-limit r=right-limit q=save")
    try:
        last = 0.0
        while True:
            import select
            if select.select([sys.stdin], [], [], 0.02)[0]:
                k = sys.stdin.read(1)
                us += {"a": -10, "d": 10, "A": -1, "D": 1}.get(k, 0)
                if k == "c":
                    st["center_us"] = us
                elif k == "l":
                    st["min_us"] = us
                elif k == "r":
                    st["max_us"] = us
                elif k == "q":
                    break
                print(f"\rus={us:4d}  center={st['center_us']} min={st['min_us']} max={st['max_us']}   ", end="")
            if time.monotonic() - last > 0.02:   # keepalive 50Hz (failsafe 방지)
                seq += 1
                ser.write(encode_cmd(seq, us, 0, F_RAW))
                last = time.monotonic()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    save_state(st)
    print(f"\nsaved {STATE}")


def fit(cfg, st):
    L = cfg["vehicle"]["wheelbase_cm"]
    pts = [(0.0, st["center_us"])] + [(p["deg"], p["us"]) for p in st["points"]]
    pts.sort(key=lambda p: p[1])
    # 단조성 검사: 펄스↑ 에 각도 단조 (서보 방향이 반대면 전부 감소)
    degs = [p[0] for p in pts]
    inc = all(b >= a for a, b in zip(degs, degs[1:]))
    dec = all(b <= a for a, b in zip(degs, degs[1:]))
    if not (inc or dec):
        print("경고: 측정값이 단조가 아님 — 재측정 권장", degs)
    # 한계 펄스에서의 각도는 양끝 구간 선형 외삽
    def extrap(us):
        (d0, u0), (d1, u1) = (pts[0], pts[1]) if us < pts[0][1] else (pts[-2], pts[-1])
        return d0 + (d1 - d0) * (us - u0) / (u1 - u0) if u1 != u0 else d0
    table = list(pts)
    if st["min_us"] < pts[0][1]:
        table.insert(0, (extrap(st["min_us"]), st["min_us"]))
    if st["max_us"] > pts[-1][1]:
        table.append((extrap(st["max_us"]), st["max_us"]))
    out = os.path.join(ROOT, cfg["servo"]["calibration_file"])
    ServoCal.save(out, st["center_us"], st["min_us"], st["max_us"], [(round(d, 2), u) for d, u in table])
    mx = min(abs(table[0][0]), abs(table[-1][0]))
    print("deg ↔ us:", ", ".join(f"{d:+.1f}°→{u}" for d, u in table))
    print(f"→ {out}\n권장: config vehicle.max_steer_deg = {mx:.1f}  (좌우 중 작은 쪽, L={L}cm)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["interactive", "point", "fit", "show"])
    ap.add_argument("--us", type=int)
    ap.add_argument("--deg", type=float, help="측정 조향각 (+오른쪽)")
    ap.add_argument("--diameter", type=float, help="회전원 지름 cm (뒷바퀴 중심 궤적)")
    ap.add_argument("--left", action="store_true", help="--diameter 사용 시 왼쪽 회전이면 지정")
    a = ap.parse_args()
    cfg = load_config()
    if cfg["vehicle"].get("drive") == "differential":
        raise SystemExit("이 차는 vehicle.drive: differential (조향 서보 없음) 입니다. "
                         "tools/calibrate_drive.py 를 쓰세요.")
    st = load_state(cfg)
    if a.cmd == "interactive":
        interactive(cfg, st)
    elif a.cmd == "point":
        if a.deg is None:
            R = a.diameter / 2.0
            a.deg = math.degrees(math.atan(cfg["vehicle"]["wheelbase_cm"] / R)) * (-1 if a.left else 1)
        st["points"] = [p for p in st["points"] if p["us"] != a.us] + [{"us": a.us, "deg": round(a.deg, 2)}]
        save_state(st)
        print(f"point us={a.us} deg={a.deg:+.2f}  (총 {len(st['points'])}점)")
    elif a.cmd == "fit":
        fit(cfg, st)
    else:
        print(yaml.safe_dump(st))


if __name__ == "__main__":
    main()
