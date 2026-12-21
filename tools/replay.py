#!/usr/bin/env python3
"""저장한 영상(frames.y8)+로그로 차선 알고리즘을 오프라인 재실행 → 파라미터 비교 (하드웨어 불필요).

  # 녹화:  python3 main.py --mode debug --record          (또는 --sim --record)
  python3 tools/replay.py runs/<run>                                       # 현재 config 로 재실행
  python3 tools/replay.py runs/<run> --set lane.adaptive_c=-10             # 한 세트
  python3 tools/replay.py runs/<run> --sweep lane.adaptive_c=-8,-12,-16 --sweep lane.n_bands=8,16
                                                                            # 조합 전부 비교표
  python3 tools/replay.py runs/<run> --video out.mp4                        # 오버레이 영상 저장

지표:
  measured%  : 실제 측정(hold/lost 아님) 비율          ↑ 좋음
  lost%      : 0.5초 hold 초과 소실 비율                ↓
  jitter     : 횡오차 2차 차분 RMS (cm) — 떨림           ↓
  steerΔ     : 오프라인 Pure Pursuit 조향 vs 로그 조향 RMS (deg) — 파라미터 변화가 주행에 주는 영향
  ms p95     : 프레임당 처리시간                         ↓ (목표 < 8ms)
"""
from __future__ import annotations

import argparse
import csv
import itertools
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.config import ROOT, load_config, parse_overrides  # noqa: E402
from racer.control.steering import PurePursuit  # noqa: E402
from racer.lane.birdseye import load_homography  # noqa: E402
from racer.lane.detector import LaneTracker, poly_eval  # noqa: E402
from racer.pipeline import tune_opencv  # noqa: E402


def load_run(run):
    with open(os.path.join(run, "frames.csv")) as f:
        idx = list(csv.DictReader(f))
    if not idx:
        raise SystemExit("frames.csv 비어 있음 — --record 로 녹화했는지 확인")
    h, w = int(idx[0]["h"]), int(idx[0]["w"])
    frames = np.memmap(os.path.join(run, "frames.y8"), np.uint8, "r").reshape(-1, h, w)
    ft = np.array([float(r["t"]) for r in idx])
    with open(os.path.join(run, "log.csv")) as f:
        rows = list(csv.DictReader(f))
    lt = np.array([float(r["t"]) for r in rows])
    odom = np.array([float(r["odom"]) for r in rows])
    steer = np.array([float(r["steer_deg"]) for r in rows])
    v = np.array([float(r["v_meas"]) for r in rows])
    return frames[: len(ft)], ft, lt, odom, steer, v


def run_once(cfg, frames, ft, lt, odom, steer, v, video=None):
    size = (frames.shape[2], frames.shape[1])
    tr = LaneTracker(cfg, load_homography(cfg["camera"], size, ROOT), size)
    c = dict(cfg["control"], _cam_y=cfg["camera"]["y_from_rear_axle_cm"])
    pp = PurePursuit(c, cfg["vehicle"]["wheelbase_cm"])
    od_f = np.interp(ft, lt, odom)
    st_f = np.interp(ft, lt, steer)
    v_f = np.interp(ft, lt, v)
    meas = lost = 0
    lat, times, dsteer = [], [], []
    prev = None
    writer = None
    for i in range(len(ft)):
        ds = 0.0 if prev is None else max(0.0, od_f[i] - prev)
        prev = od_f[i]
        t0 = time.perf_counter()
        s = tr.process(frames[i], ft[i], ds, st_f[i], i)
        times.append((time.perf_counter() - t0) * 1e3)
        meas += s.measured
        lost += (s.mode == "lost")
        lat.append(s.lateral_err_cm)
        if s.valid:
            dsteer.append(pp.compute(s.coef, v_f[i]) - st_f[i])
        if video:
            writer = _draw(video, writer, frames[i], tr, s)
    if writer is not None:
        writer.release()
    lat = np.array(lat)
    n = len(ft)
    return {
        "measured%": 100.0 * meas / n,
        "lost%": 100.0 * lost / n,
        "jitter": float(np.sqrt(np.mean(np.diff(lat, 2) ** 2))) if n > 3 else float("nan"),
        "steerΔ": float(np.sqrt(np.mean(np.square(dsteer)))) if dsteer else float("nan"),
        "ms mean": float(np.mean(times)),
        "ms p95": float(np.percentile(times, 95)),
    }


def _draw(path, writer, y, tr, s):
    import cv2
    d = tr.det
    be = d.be
    bev = cv2.cvtColor(d.bev, cv2.COLOR_GRAY2BGR)
    binr = cv2.cvtColor(d.bin, cv2.COLOR_GRAY2BGR)
    rows = np.arange(be.H)
    ys = be.row_to_y_cm(rows)
    for coef, col in ((d.prev_left, (255, 0, 0)), (d.prev_right, (0, 0, 255)), (s.coef, (0, 255, 0))):
        if coef is None:
            continue
        cols = be.x_cm_to_col(poly_eval(coef, ys))
        pts = np.stack([cols, rows], 1).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(binr, [pts], False, col, 1)
    cam = cv2.cvtColor(np.ascontiguousarray(y), cv2.COLOR_GRAY2BGR)
    h = cam.shape[0]
    side = cv2.resize(np.hstack([bev, binr]), (2 * h, h))
    img = np.hstack([cam, side])
    cv2.putText(img, f"{s.mode} lat {s.lateral_err_cm:+.1f} hd {s.heading_err_deg:+.1f}", (5, 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    if writer is None:
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 30, (img.shape[1], img.shape[0]))
    writer.write(img)
    return writer


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--mode", default=None)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--sweep", action="append", default=[], help="key=v1,v2,...")
    ap.add_argument("--video", default=None)
    ap.add_argument("--max-frames", type=int, default=None)
    a = ap.parse_args()
    tune_opencv()
    frames, ft, lt, odom, steer, v = load_run(a.run)
    if a.max_frames:
        frames, ft = frames[: a.max_frames], ft[: a.max_frames]
    base = parse_overrides(a.set)
    axes = []
    for sw in a.sweep:
        k, _, vals = sw.partition("=")
        axes.append([(k, x) for x in parse_overrides([f"{k}={x}" for x in vals.split(",")])])
    combos = [[]] + [] if not axes else list(itertools.product(*axes))
    print(f"replay {a.run}: {len(ft)} frames")
    hdr = f"{'params':<44}{'measured%':>10}{'lost%':>7}{'jitter':>8}{'steerΔ':>8}{'ms mean':>9}{'ms p95':>8}"
    print(hdr)
    print("-" * len(hdr))
    best = None
    for combo in combos:
        over = base + [kv for kv in combo] if combo else base
        over = [kv[1] if isinstance(kv[1], tuple) else kv for kv in over]
        cfg = load_config(None, a.mode, over)
        r = run_once(cfg, frames, ft, lt, odom, steer, v, a.video if len(combos) == 1 else None)
        name = ", ".join(f"{k}={val}" for k, val in over) or "(config)"
        print(f"{name:<44}{r['measured%']:>10.1f}{r['lost%']:>7.1f}{r['jitter']:>8.3f}{r['steerΔ']:>8.2f}"
              f"{r['ms mean']:>9.2f}{r['ms p95']:>8.2f}")
        score = r["measured%"] - 5 * r["lost%"] - 20 * r["jitter"]
        if best is None or score > best[0]:
            best = (score, name)
    if len(combos) > 1:
        print(f"\n추천: {best[1]}  (score = measured% - 5*lost% - 20*jitter)")
    if a.video and len(combos) == 1:
        print(f"video → {a.video}")


if __name__ == "__main__":
    main()
