#!/usr/bin/env python3
"""박스 높이(px) → 실제 거리(cm) 보정 테이블 생성 (클래스별) + 정지선 거리 보정.

사용법 (실차):
  1) 물체(사람 인형/표지판/신호등)를 앞범퍼에서 정확히 D cm 앞에 두고:
       python3 tools/calibrate_distance.py collect --cls stop --dist 50
     → IMX500 검출을 2초간 모아 박스 높이 중앙값을 calib/distance_samples.csv 에 추가
     거리 30~300cm 사이 6~8개 지점을 반복.
  2) python3 tools/calibrate_distance.py fit
     → 클래스별 d = a/h + b 피팅 + 단조 테이블 → calib/distance_tables.yaml
     (config.yaml 의 distance_tables_file 로 자동 로드)
  정지선:
     python3 tools/calibrate_distance.py stopline --dist 60
     → 차선 BEV 가 측정한 정지선 거리 vs 실제 거리(앞범퍼→정지선 앞가장자리, 줄자) 기록,
       fit 시 correction_table 생성 (측정 = 뒷축 기준이므로 범퍼 오프셋을 더해서 저장)
시뮬레이터 자동 생성:
  python3 tools/calibrate_distance.py sim      → calib/distance_tables_sim.yaml (시뮬레이터 전용, 실차에 로드 안 됨)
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
from racer.config import ROOT, load_config  # noqa: E402

SAMPLES = os.path.join(ROOT, "calib", "distance_samples.csv")
OUT = os.path.join(ROOT, "calib", "distance_tables.yaml")


def append_samples(rows):
    os.makedirs(os.path.dirname(SAMPLES), exist_ok=True)
    new = not os.path.exists(SAMPLES)
    with open(SAMPLES, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["kind", "cls", "measured", "true_cm"])
        w.writerows(rows)


def fit_tables(rows, bumper):
    by = {}
    sl = []
    for kind, cls, meas, true in rows:
        if kind == "box":
            by.setdefault(cls, []).append((float(meas), float(true)))
        else:
            sl.append((float(meas), float(true) + bumper))
    tables = {}
    report = []
    for cls, pts in by.items():
        a = np.array(pts)
        h, d = a[:, 0], a[:, 1]
        # 핀홀: d ≈ k/h + b  → 최소자승
        A = np.column_stack([1.0 / h, np.ones_like(h)])
        (k, b), *_ = np.linalg.lstsq(A, d, rcond=None)
        pred = k / h + b
        rmse = float(np.sqrt(np.mean((pred - d) ** 2)))
        hs = np.linspace(h.min() * 0.8, h.max() * 1.2, 8)
        tables[cls] = [[round(float(x), 1), round(float(k / x + b), 1)] for x in hs]
        report.append(f"{cls:<14} n={len(h):>3}  d = {k:.0f}/h + {b:.1f}   RMSE {rmse:.1f} cm")
    out = {"distance_tables": tables}
    if sl:
        a = np.array(sorted(sl))
        out["stopline_correction"] = [[round(float(m), 1), round(float(t), 1)] for m, t in a]
        err = a[:, 0] - a[:, 1]
        report.append(f"stopline       n={len(a):>3}  bias {err.mean():+.1f} cm  std {err.std():.1f} cm (보정 전)")
    return out, report


def cmd_fit(args, cfg):
    with open(SAMPLES) as f:
        rows = [(r["kind"], r["cls"], r["measured"], r["true_cm"]) for r in csv.DictReader(f)]
    out, rep = fit_tables(rows, cfg["vehicle"]["rear_axle_to_front_bumper_cm"])
    with open(args.out or OUT, "w") as f:
        yaml.safe_dump(out, f)
    print("\n".join(rep))
    print(f"→ {args.out or OUT}")


def cmd_sim(args, cfg):
    """시뮬레이터 카메라 모델로 클래스별 샘플을 만들어 테이블 생성 (실차는 collect 사용)."""
    from racer.sim.camera import SimCamera
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import SimObject, make_track
    bumper = cfg["vehicle"]["rear_axle_to_front_bumper_cm"]
    tr = make_track("stopline_straight", cfg["lane"]["lane_width_cm"], objects=False)
    veh = SimVehicle(cfg, tr, s0=50)
    cam = SimCamera(cfg, tr, veh)
    proto = {"person": dict(width=10, height=28, z0=0, lateral=0.0),
             "sign": dict(width=12, height=12, z0=6, lateral=34.5),
             "light": dict(width=8, height=20, z0=6, lateral=34.5)}
    names = {"person": ["person"], "sign": ["stop", "slow", "left", "right"],
             "light": ["light_red", "light_yellow", "light_green"]}
    rows = []
    p, th = veh.pose()
    for kind, kw in proto.items():
        for dist in np.arange(30, 320, 10.0):
            ob = SimObject(kind, s=50 + bumper + dist, **kw)
            box, _ = cam.project_object(ob, p, th)
            if box is None:
                continue
            for n in names[kind]:
                rows.append(("box", n, round(box[3], 2), dist))
    # 정지선: 실제 렌더 + 차선 검출기로 측정
    from racer.lane.birdseye import ground_to_image_h
    from racer.lane.detector import LaneTracker
    H = ground_to_image_h(cfg["camera"], tuple(cfg["camera"]["lores_size"]))
    buf = np.zeros(tuple(cfg["camera"]["lores_size"])[::-1], np.uint8)
    sl_s = tr.stoplines[0]
    for dist in np.arange(10, 85, 5.0):
        lt = LaneTracker(cfg, H, tuple(cfg["camera"]["lores_size"]))
        s0 = sl_s - bumper - dist
        v = SimVehicle(cfg, tr, s0=s0)
        pp, tt = v.pose()
        ys = []
        for k in range(3):
            cam.render(pp, tt, buf)
            st = lt.process(buf, k / 30.0)
            if st.stopline_cm == st.stopline_cm:
                ys.append(st.stopline_cm)
        if ys:
            rows.append(("stopline", "stopline", round(float(np.median(ys)), 2), dist))
    out, rep = fit_tables(rows, bumper)
    dst = args.out or os.path.join(ROOT, "calib", "distance_tables_sim.yaml")
    with open(dst, "w") as f:
        yaml.safe_dump(out, f)
    print("\n".join(rep))
    print(f"→ {dst}")


def cmd_collect(args, cfg):
    from racer.camera import PiCamera
    from racer.perception.sources import IMX500Parser
    cam = PiCamera(cfg)
    parser = IMX500Parser(cfg, cam)
    cam.start()
    hs = []
    t_end = time.monotonic() + args.seconds
    while time.monotonic() < t_end:
        fr = cam.capture()
        if fr.meta is None:
            continue
        for d in parser.parse(fr.meta):
            if d.cls == args.cls:
                hs.append(d.box[3])
    cam.stop()
    if not hs:
        print("검출 없음 — 물체 위치/조명 확인")
        return
    h = float(np.median(hs))
    print(f"{args.cls} @ {args.dist}cm : box_h median {h:.1f}px (n={len(hs)}, std {np.std(hs):.1f})")
    append_samples([("box", args.cls, round(h, 2), args.dist)])


def cmd_stopline(args, cfg):
    from racer.camera import PiCamera
    from racer.lane.birdseye import load_homography
    from racer.lane.detector import LaneTracker
    cfg["perception"]["enabled"] = False
    cam = PiCamera(cfg)
    size = tuple(cfg["camera"]["lores_size"])
    lt = LaneTracker(cfg, load_homography(cfg["camera"], size, ROOT), size)
    cam.start()
    ys = []
    t_end = time.monotonic() + args.seconds
    while time.monotonic() < t_end:
        fr = cam.capture()
        st = lt.process(fr.y, fr.t)
        if st.stopline_cm == st.stopline_cm:
            ys.append(st.stopline_cm)
    cam.stop()
    if not ys:
        print("정지선 미검출")
        return
    m = float(np.median(ys))
    print(f"stopline: measured(axle) {m:.1f}cm  true(bumper) {args.dist}cm")
    append_samples([("stopline", "stopline", round(m, 2), args.dist)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["collect", "stopline", "fit", "sim"])
    ap.add_argument("--cls")
    ap.add_argument("--dist", type=float)
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--out")
    args = ap.parse_args()
    cfg = load_config()
    {"collect": cmd_collect, "stopline": cmd_stopline, "fit": cmd_fit, "sim": cmd_sim}[args.cmd](args, cfg)


if __name__ == "__main__":
    main()
