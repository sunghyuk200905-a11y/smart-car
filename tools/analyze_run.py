#!/usr/bin/env python3
"""주행 로그 분석: 그래프 PNG + 요약 (랩타임, 차선 이탈 구간, 지연 통계).

  python3 tools/analyze_run.py runs/20261220_101500_race            # → runs/.../analysis.png
  python3 tools/analyze_run.py runs/A runs/B                         # 여러 주행 요약 비교
  옵션: --track-length 1237  (실차: 오도메트리/트랙길이로 랩 추정)
        --lat-thresh 15       (|횡오차| 이 값 초과 or 차선 lost = 이탈 구간)
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

import numpy as np


def load(run_dir):
    with open(os.path.join(run_dir, "log.csv")) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f"{run_dir}: 빈 로그")
    cols = {}
    for k in rows[0]:
        vals = [r[k] for r in rows]
        try:
            cols[k] = np.array([float(v) if v not in ("", "nan") else np.nan for v in vals])
        except ValueError:
            cols[k] = np.array(vals, dtype=object)
    cols["t"] = cols["t"] - cols["t"][0]
    ev = []
    p = os.path.join(run_dir, "events.csv")
    if os.path.exists(p):
        with open(p) as f:
            ev = [(float(r["t"]), r["event"]) for r in csv.DictReader(f)]
    return cols, ev


def spans(mask, t):
    out = []
    start = None
    for i, m in enumerate(mask):
        if m and start is None:
            start = t[i]
        elif not m and start is not None:
            out.append((start, t[i]))
            start = None
    if start is not None:
        out.append((start, t[-1]))
    return out


def laps_from(c, track_length=None):
    t = c["t"]
    if "lap" in c and np.nanmax(c["lap"]) > 0 and "sim_progress" in c:
        lap = c["lap"]
        idx = np.flatnonzero(np.diff(lap) > 0) + 1
        moving = np.flatnonzero(c["v_meas"] > 1)
        t0 = t[moving[0]] if len(moving) else 0.0
        ts = [t0] + list(t[idx])
        return list(np.diff(ts))
    if track_length:
        k = np.floor(c["odom"] / track_length)
        idx = np.flatnonzero(np.diff(k) > 0) + 1
        moving = np.flatnonzero(c["v_meas"] > 1)
        t0 = t[moving[0]] if len(moving) else 0.0
        return list(np.diff([t0] + list(t[idx])))
    return []


def summarize(run_dir, c, ev, args):
    t = c["t"]
    lat = c["sim_lat"] if "sim_lat" in c and np.isfinite(c["sim_lat"]).any() and np.nanmax(np.abs(c["sim_lat"])) > 0 else c["lat_err"]
    lost = c["lane_valid"] < 0.5
    off = (np.abs(lat) > args.lat_thresh) | lost
    off_spans = [s for s in spans(off, t) if s[1] - s[0] > 0.05]
    laps = laps_from(c, args.track_length)
    dur = t[-1] - t[0]
    fresh = c["fresh"] > 0.5
    s = {
        "run": os.path.basename(run_dir.rstrip("/")),
        "duration_s": dur,
        "laps": laps,
        "best_lap": min(laps) if laps else None,
        "avg_speed": float(np.nanmean(c["v_meas"])),
        "lat_abs_mean": float(np.nanmean(np.abs(lat))),
        "lat_abs_max": float(np.nanmax(np.abs(lat))),
        "lane_lost_frac": float(lost.mean()),
        "off_spans": off_spans,
        "control_hz": len(t) / dur if dur > 0 else 0,
        "lane_ms_p95": float(np.nanpercentile(c["lat_lane_ms"][fresh], 95)) if fresh.any() else float("nan"),
        "age_ms_p95": float(np.nanpercentile(c["age_ms"][fresh], 95)) if fresh.any() else float("nan"),
        # 조향 총변동(Σ|Δsteer|/시간). 트랙 형상이 요구하는 양보다 크면 떨림
        "steer_jitter_dps": float(np.nansum(np.abs(np.diff(c["steer_deg"]))) / max(dur, 1e-6)),
        "events": len(ev),
    }
    return s, lat, off_spans


def plot(run_dir, c, ev, lat, off_spans, s):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = c["t"]
    fig, ax = plt.subplots(5, 1, figsize=(13, 13), sharex=True)
    for a in ax:
        for (t0, t1) in off_spans:
            a.axvspan(t0, t1, color="#d62728", alpha=0.12, lw=0)
        a.grid(alpha=0.3)
    ax[0].plot(t, lat, lw=1, label="lateral err (cm)")
    ax[0].plot(t, c["head_err"], lw=0.8, alpha=0.7, label="heading err (deg)")
    ax[0].set_ylabel("error")
    ax[0].legend(loc="upper right")
    ax[0].set_title(f"{s['run']}   laps: {', '.join(f'{x:.2f}s' for x in s['laps']) or '-'}   "
                    f"|lat| mean {s['lat_abs_mean']:.1f} / max {s['lat_abs_max']:.1f} cm   (red = off-lane/lost)")
    ax[1].plot(t, c["steer_deg"], lw=1, label="steer (deg)")
    ax[1].set_ylabel("steer deg")
    ax2 = ax[1].twinx()
    ax2.plot(t, c["curv"] * 100, color="#ff7f0e", lw=0.8, alpha=0.7, label="curvature x100 (1/cm)")
    ax2.set_ylabel("κ·100")
    ax[1].legend(loc="upper left"); ax2.legend(loc="upper right")
    ax[2].plot(t, c["v_cmd"], lw=1, label="v cmd")
    ax[2].plot(t, c["v_meas"], lw=1, label="v measured")
    ax[2].set_ylabel("cm/s")
    ax[2].legend(loc="upper right")
    ax[3].plot(t, c["lat_lane_ms"], lw=0.8, label="lane proc ms")
    fr = c["fresh"] > 0.5
    ax[3].plot(t[fr], c["age_ms"][fr], lw=0.8, label="capture->cmd (fresh, ms)")
    ax[3].axhline(8, color="k", ls="--", lw=0.6)
    ax[3].axhline(50, color="r", ls="--", lw=0.6)
    ax[3].set_ylabel("ms")
    ax[3].set_yscale("symlog", linthresh=10)
    ax[3].legend(loc="upper right")
    modes = {"window": 3, "poly": 2, "hold": 1, "lost": 0}
    mv = np.array([modes.get(str(m), 0) for m in c["lane_mode"]])
    ax[4].plot(t, mv, drawstyle="steps-post", lw=1)
    ax[4].set_yticks([0, 1, 2, 3], ["lost", "hold", "poly", "window"])
    with open(os.path.join(run_dir, "log.csv")) as f:
        t_abs0 = float(next(csv.DictReader(f))["t"])
    for (te, text) in ev:
        x = te - t_abs0
        for a in ax:
            a.axvline(x, color="purple", lw=0.6, alpha=0.5)
        ax[4].text(x, 3.2, text, rotation=60, fontsize=7, color="purple", va="bottom")
    ax[4].set_ylim(-0.3, 5)
    ax[4].set_xlabel("time (s)")
    fig.tight_layout()
    out = os.path.join(run_dir, "analysis.png")
    fig.savefig(out, dpi=90)
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--track-length", type=float, default=None)
    ap.add_argument("--lat-thresh", type=float, default=15.0)
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()
    for r in args.runs:
        c, ev = load(r)
        s, lat, off = summarize(r, c, ev, args)
        print(f"== {s['run']}")
        print(f"   duration {s['duration_s']:.1f}s  control {s['control_hz']:.0f}Hz  avg v {s['avg_speed']:.0f}cm/s")
        print(f"   laps: {', '.join(f'{x:.2f}' for x in s['laps']) or '-'}  best {s['best_lap'] if s['best_lap'] is None else round(s['best_lap'], 2)}")
        print(f"   |lat| mean {s['lat_abs_mean']:.2f} max {s['lat_abs_max']:.2f} cm   lane lost {100 * s['lane_lost_frac']:.1f}%"
              f"   steer TV {s['steer_jitter_dps']:.1f} deg/s")
        print(f"   lane p95 {s['lane_ms_p95']:.2f} ms   frame-age@cmd p95 {s['age_ms_p95']:.1f} ms   events {s['events']}")
        if off:
            print("   이탈/lost 구간: " + ", ".join(f"{a:.2f}-{b:.2f}s" for a, b in off[:12]))
        if not args.no_plot:
            print(f"   plot → {plot(r, c, ev, lat, off, s)}")


if __name__ == "__main__":
    sys.exit(main())
