#!/usr/bin/env python3
"""구동 캘리브레이션 (4륜 스키드 스티어 키트용, vehicle.drive: differential)

바닥에서 실제로 달리며 줄자로 잰다. 넓은 공간(2 m 이상)이 필요하다.

1) 직진 속도 — 모터 모델(KV, KS)과 최고속도
     python3 tools/calibrate_drive.py speed --pwm 120 --seconds 2
     → 차가 PWM 120 으로 2초 직진 후 정지. 출발 위치~정지 위치 거리(cm)를 물어본다.
     PWM 80, 120, 160, 200, 255 로 반복 (각 2회 권장). 결과는 calib/drive_samples.csv 에 쌓인다.
2) 회전 — 유효 윤거 B (미끄러짐 포함)
     python3 tools/calibrate_drive.py turn --speed 40 --ratio 0.3 --seconds 10
     → 왼쪽 바퀴 = v(1-r), 오른쪽 = v(1+r) 로 원을 그린다. 차체 중심이 그린 원의 지름(cm)을 물어본다.
     --left / (기본 오른쪽) 양쪽 다 측정. 이론: B = r × 지름
3) 계산
     python3 tools/calibrate_drive.py fit
     → calib/drive_cal.yaml (track_width_eff_cm, max_speed_cms) 저장 + 펌웨어에 넣을 KV, KS 출력
       (rc_racer.ino 의 KV/KS 를 고치고 다시 업로드)
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tools.common import ROOT, open_link  # noqa: E402
from racer.comm.protocol import F_ENABLE, F_RAW  # noqa: E402
from racer.comm.serial_link import Command, LinkError  # noqa: E402
from racer.config import load_config  # noqa: E402

CAL = os.path.join(ROOT, "calib")
SAMPLES = os.path.join(CAL, "drive_samples.csv")
OUT = os.path.join(CAL, "drive_cal.yaml")


def run_cmd(link, steer, speed_field_cms, flags, seconds):
    """seconds 동안 같은 명령을 20Hz 로 보내고 정지. speed_field_cms 는 _send 에서 ×10 된다."""
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        link.send(Command(time.monotonic(), steer, speed_field_cms, 0.0, flags=flags))
        time.sleep(0.05)
    for _ in range(5):
        link.send(Command(time.monotonic(), 0, 0.0, 0.0, flags=0))
        time.sleep(0.05)
    time.sleep(0.8)          # 완전히 설 때까지


def ask(prompt, given):
    if given is not None:
        return float(given)
    return float(input(prompt))


def append(row):
    os.makedirs(CAL, exist_ok=True)
    new = not os.path.isfile(SAMPLES)
    with open(SAMPLES, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["kind", "pwm", "seconds", "dist_cm", "vbat", "speed_cms", "ratio", "diameter_cm", "side"])
        w.writerow(row)


def cmd_speed(a, cfg):
    link, ard = open_link(cfg, a.sim)
    link.start()
    try:
        vbat = float(link.status.get("batt", 0.0))
        print(f"PWM {a.pwm} 으로 {a.seconds}s 직진합니다. 3초 뒤 출발 — 출발 위치를 표시하세요.")
        time.sleep(3.0 if not a.sim else 0.1)
        run_cmd(link, 0, a.pwm / 10.0, F_RAW, a.seconds)
    finally:
        link.stop()
        if ard:
            ard.stop()
    d = ask("이동 거리(cm, 출발~정지 앞범퍼): ", a.dist)
    # 가속·감속 구간 보정: 시정수 τ≈0.15s 동안 평균 절반 속도 → 유효 시간 ≈ seconds
    v = d / a.seconds
    append(["speed", a.pwm, a.seconds, d, vbat, v, "", "", ""])
    print(f"기록: PWM {a.pwm} → {v:.1f} cm/s (배터리 {vbat:.2f} V)")


def cmd_turn(a, cfg):
    link, ard = open_link(cfg, a.sim)
    link.start()
    side = "left" if a.left else "right"
    # 왼쪽 = v - d, 오른쪽 = v + d.  오른쪽으로 돌려면 d < 0
    d = (a.ratio if a.left else -a.ratio) * a.speed
    try:
        print(f"{side} 회전: v={a.speed} cm/s, r={a.ratio} 로 {a.seconds}s. 바닥에 차체 중심 궤적을 표시하세요.")
        time.sleep(3.0 if not a.sim else 0.1)
        run_cmd(link, int(round(d * 10)), a.speed, F_ENABLE, a.seconds)
    finally:
        link.stop()
        if ard:
            ard.stop()
    D = ask("차체 중심이 그린 원의 지름(cm): ", a.diameter)
    append(["turn", "", a.seconds, "", "", a.speed, a.ratio, D, side])
    print(f"기록: {side} r={a.ratio} → 지름 {D:.0f} cm → B ≈ {a.ratio * D:.1f} cm")


def cmd_fit(a, cfg):
    if not os.path.isfile(SAMPLES):
        raise SystemExit(f"{SAMPLES} 없음 — speed / turn 측정을 먼저 하세요")
    rows = list(csv.DictReader(open(SAMPLES)))
    sp = [r for r in rows if r["kind"] == "speed"]
    tn = [r for r in rows if r["kind"] == "turn"]
    out = {}
    if os.path.isfile(OUT):
        out = yaml.safe_load(open(OUT)) or {}
    if len(sp) >= 2:
        vb = np.array([float(r["vbat"]) or 7.4 for r in sp])
        u = np.array([float(r["pwm"]) for r in sp]) / 255.0 * vb          # 인가 전압 (V)
        v = np.array([float(r["speed_cms"]) for r in sp]) * 10.0          # mm/s
        A = np.c_[v, np.ones_like(v)]
        (kv, ks), *_ = np.linalg.lstsq(A, u, rcond=None)
        vmax = (np.median(vb) - ks) / kv / 10.0                           # 최대 전압에서 cm/s
        out["max_speed_cms"] = round(float(0.9 * vmax), 1)                # 10% 여유
        print(f"모터 모델: V = {kv:.5f}·v(mm/s) + {ks:.2f}   최고속도 ≈ {vmax:.0f} cm/s")
        print("→ arduino/rc_racer/rc_racer.ino 를 이렇게 고치고 다시 업로드:")
        print(f"     float KV = {kv:.5f}f;\n     float KS = {max(0.0, ks):.2f}f;")
    else:
        print("speed 측정이 2개 미만 → 모터 모델 생략")
    if tn:
        B = [float(r["ratio"]) * float(r["diameter_cm"]) for r in tn]
        out["track_width_eff_cm"] = round(float(np.mean(B)), 1)
        print(f"유효 윤거 B = {np.mean(B):.1f} cm  (측정 {len(B)}회, 표준편차 {np.std(B):.1f})")
    os.makedirs(CAL, exist_ok=True)
    with open(OUT, "w") as f:
        yaml.safe_dump(out, f)
    print(f"→ {OUT} (config.yaml vehicle 값을 자동으로 덮어씀)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["speed", "turn", "fit"])
    ap.add_argument("--pwm", type=int, default=120)
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--dist", type=float, default=None, help="측정 거리 cm (주면 묻지 않음)")
    ap.add_argument("--speed", type=float, default=40.0)
    ap.add_argument("--ratio", type=float, default=0.3)
    ap.add_argument("--left", action="store_true")
    ap.add_argument("--diameter", type=float, default=None, help="원 지름 cm (주면 묻지 않음)")
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()
    cfg = load_config()
    if cfg["vehicle"].get("drive") != "differential":
        raise SystemExit("vehicle.drive 가 differential 이 아닙니다. 서보 조향 차는 tools/calibrate_servo.py 를 쓰세요.")
    try:
        {"speed": cmd_speed, "turn": cmd_turn, "fit": cmd_fit}[a.cmd](a, cfg)
    except LinkError as e:
        print(f"✖ {e}")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
