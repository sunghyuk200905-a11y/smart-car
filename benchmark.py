#!/usr/bin/env python3
"""성능 목표 자동 측정 → PASS/FAIL 리포트 (+ runs/benchmark_*.json)

  python3 benchmark.py                 # 시뮬레이터 기반 전체 (어느 PC 에서나)
  python3 benchmark.py --hw --no-motor # 실차: 실제 카메라(SensorTimestamp)·시리얼로 e2e/주기/CPU/메모리 측정, 바퀴 안 돎
  python3 benchmark.py --hw            # 실차 + 모터 구동 (기본 safe 프로파일, 반드시 바퀴를 띄울 것)
  python3 benchmark.py --quick         # 짧게

측정 항목 / 목표
  lane_ms_p95        차선 처리 1프레임 p95            < 8 ms
  e2e_ms_p95         캡처 → 시리얼 송신 p95             < 50 ms
  control_hz_min     1초 창 최소 제어 주기              ≥ 30 Hz
  cpu_percent        프로세스 CPU / 전체 코어 용량       < 70 %
  rss_mb             메모리 RSS                       < 400 MB
  stop_err_cm        정지선/신호등/표지판/사람 정지 오차  |e| ≤ 5 cm  (시뮬레이터 폐루프)
※ 시뮬레이터 모드의 e2e 는 '프레임이 사용자공간에 도착한 시각 → 송신' (센서 readout 제외).
  실차(--hw)는 libcamera SensorTimestamp 기준이라 센서 readout(30fps 에서 ~20-30ms)이 포함된다.
※ 공식 판정은 반드시 Pi 5 에서 실행한 결과로 할 것 (x86 PC 는 2~3배 빠름).
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from racer.config import ROOT, load_config  # noqa: E402
from racer.pipeline import Racer, tune_opencv  # noqa: E402

TARGETS = {
    "lane_ms_p95": ("<", 8.0),
    "e2e_ms_p95": ("<", 50.0),
    "control_hz_min": (">=", 30.0),
    "cpu_percent": ("<", 70.0),
    "rss_mb": ("<", 400.0),
    "stop_err_cm_max": ("<=", 5.0),
}


def judge(name, val):
    op, tgt = TARGETS[name]
    ok = {"<": val < tgt, "<=": val <= tgt, ">=": val >= tgt}[op]
    return ok, f"{op} {tgt:g}"


# ---------------------------------------------------------------- 1. lane per-frame
def bench_lane(cfg, n=600):
    """시뮬레이터로 직선·커브·오프셋·잡음 프레임을 미리 렌더 → 차선 처리만 반복 측정 (단계별)."""
    import math
    from racer.lane.birdseye import ground_to_image_h
    from racer.lane.detector import LaneTracker
    from racer.sim.camera import SimCamera
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import make_track
    tr = make_track("oval", cfg["lane"]["lane_width_cm"], objects=False)
    veh = SimVehicle(cfg, tr)
    cam = SimCamera(cfg, tr, veh)
    size = tuple(cfg["camera"]["lores_size"])
    frames = []
    for i, s in enumerate(np.linspace(0, tr.length, n, endpoint=False)):
        p, th = tr.pose_at(s)
        r = np.array([-math.sin(th), math.cos(th)])
        y = np.zeros(size[::-1], np.uint8)
        cam.render(p + 6 * math.sin(i / 17) * r, th + math.radians(5 * math.sin(i / 11)), y)
        frames.append(y)
    lt = LaneTracker(cfg, ground_to_image_h(cfg["camera"], size), size)
    det = lt.det
    import cv2
    stages = {k: [] for k in ("warp", "threshold", "histogram", "fit+search", "kalman+out", "total")}
    ds = tr.length / n
    for rep in range(3):
        for i, y in enumerate(frames):
            t0 = time.perf_counter()
            det.be.warp(y, det.bev)
            t1 = time.perf_counter()
            cv2.adaptiveThreshold(det.bev, 255, cv2.ADAPTIVE_THRESH_MEAN_C, det.thr_type, det.block, det.C, dst=det.bin)
            cv2.bitwise_and(det.bin, det.valid, dst=det.bin)
            t2 = time.perf_counter()
            cv2.resize(det.bin, (det.be.W, det.nb), dst=det.band_u8, interpolation=cv2.INTER_AREA)
            np.multiply(det.band_u8, det.count_scale, out=det.hist, casting="unsafe")
            t3 = time.perf_counter()
            det.detect_lines()
            t4 = time.perf_counter()
            # 전체 경로 (실제 사용 함수) 별도 측정
            t5 = time.perf_counter()
            lt.process(y, (rep * n + i) / 30.0, ds, 0.0, i)
            t6 = time.perf_counter()
            if rep:   # 첫 패스는 워밍업
                stages["warp"].append((t1 - t0) * 1e3)
                stages["threshold"].append((t2 - t1) * 1e3)
                stages["histogram"].append((t3 - t2) * 1e3)
                stages["fit+search"].append((t4 - t3) * 1e3)
                stages["total"].append((t6 - t5) * 1e3)
    tot = np.array(stages["total"])
    parts = sum(np.mean(stages[k]) for k in ("warp", "threshold", "histogram", "fit+search"))
    stages["kalman+out"] = [max(0.0, tot.mean() - parts)]
    return {k: {"mean": float(np.mean(v)), "p95": float(np.percentile(v, 95)), "max": float(np.max(v))}
            for k, v in stages.items()}


# ---------------------------------------------------------------- 2. pipeline
class CpuMeter:
    """프로세스 CPU 를 스레드별로 측정. 시뮬레이터 전용 스레드/렌더링 비용은 제외."""

    SIM_THREADS = {"fake_arduino", "sim_imx500"}

    def __init__(self):
        import psutil
        self.ps = psutil.Process()
        self.ncpu = psutil.cpu_count() or 1
        self.t0 = time.monotonic()
        self.c0 = self._snap()
        self.rss_peak = 0.0
        self._run = True
        threading.Thread(target=self._mem_loop, daemon=True).start()

    def _snap(self):
        names = {t.native_id: t.name for t in threading.enumerate()}
        out = {}
        for th in self.ps.threads():
            out[th.id] = (names.get(th.id, "other"), th.user_time + th.system_time)
        return out

    def _mem_loop(self):
        while self._run:
            self.rss_peak = max(self.rss_peak, self.ps.memory_info().rss / 2**20)
            time.sleep(0.2)

    def stop(self, exclude_cpu_s=0.0):
        self._run = False
        wall = time.monotonic() - self.t0
        c1 = self._snap()
        total = sim = 0.0
        per = {}
        for tid, (name, cpu) in c1.items():
            d = cpu - self.c0.get(tid, (name, 0.0))[1]
            per[name] = per.get(name, 0.0) + d
            total += d
            if name in self.SIM_THREADS:
                sim += d
        racer = max(0.0, total - sim - exclude_cpu_s)
        return {
            "cpu_percent": 100.0 * racer / (wall * self.ncpu),
            "cpu_core_equiv": racer / wall,
            "cpu_sim_excluded_s": sim + exclude_cpu_s,
            "per_thread_core_pct": {k: round(100 * v / wall, 1) for k, v in sorted(per.items(), key=lambda x: -x[1])},
            "rss_mb": self.rss_peak,
            "ncpu": self.ncpu,
        }


def bench_pipeline(cfg, seconds, hw=False, no_motor=False):
    r = Racer(cfg, sim=not hw, profile=False, log=True, track="oval", tag="bench", quiet=not hw, no_motor=no_motor)
    st = {"t0": None, "meter": None, "cpu": None, "r0": 0.0}

    def tick(rr):
        # 1초 워밍업 후 측정 시작, 종료 직전(스레드가 살아있을 때) 측정 종료
        now = time.monotonic()
        if st["t0"] is None:
            st["t0"] = now
        if st["meter"] is None and now - st["t0"] >= 1.0:
            st["meter"] = CpuMeter()
            st["r0"] = getattr(rr.cam, "render_cpu", 0.0)
        if now - st["t0"] >= seconds:
            excl = (getattr(rr.cam, "render_cpu", 0.0) - st["r0"]) if not hw else 0.0
            st["cpu"] = st["meter"].stop(exclude_cpu_s=excl)
            return True
        return False

    r.run(stop_when=tick)
    cpu = st["cpu"]
    mn, avg = r.control_rate_stats()
    out = {
        "control_hz_min": mn, "control_hz_avg": avg,
        "e2e": r.prof.stats("e2e"), "lane": r.prof.stats("lane"), "control": r.prof.stats("control"),
        "capture": r.prof.stats("capture"), "perception": r.prof.stats("perception"),
        "serial_tx": r.prof.stats("serial_tx"),
        "counters": dict(r.prof.counters), **cpu,
        "log_dir": r.logger.dir if r.logger else None,
    }
    if not hw:
        out["laps_s"] = r.laps
        out["max_lat_cm"] = r.vehicle.max_lat
        out["serial_crc_errors"] = r.ard.crc_err + r.serial.parser.crc_errors
    return out


# ---------------------------------------------------------------- 3. stop accuracy (sim)
LEGACY = [("lane.mode", "poly"), ("perception.enabled", True), ("camera.y_from_rear_axle_cm", 22.0), ("camera.x_offset_cm", 0.0), ("camera.pitch_deg", 18.0), ("camera.ignore_boxes", [])]


def bench_stop(cfg, scenario, v_max):
    """직선 트랙 폐루프: 목표 대비 앞범퍼 정지 위치 오차(cm). +면 지나침."""
    c = load_config(None, "race", [("control.speed.v_max", v_max)] + LEGACY)
    r = Racer(c, sim=True, log=False, track="stopline_straight", scenario=scenario, sim_start={"s0": 60.0}, quiet=True)
    bumper = c["vehicle"]["rear_axle_to_front_bumper_cm"]
    line = r.track.stoplines[0]
    margin = c["control"]["stop"]["stopline_margin_cm"]
    state = {"moved": False, "stop_pos": None, "still": 0, "resumed": False}

    def watch(rr):
        v = rr.vehicle
        if v.v > 20:
            state["moved"] = True
        if state["moved"] and state["stop_pos"] is None:
            state["still"] = state["still"] + 1 if v.v < 0.5 else 0
            if state["still"] >= 6:           # 0.3s 정지
                state["stop_pos"] = v.progress + bumper
        if state["stop_pos"] is not None and v.v > 20:
            state["resumed"] = True
        if scenario == "red_light":
            return state["stop_pos"] is not None
        return state["resumed"] or (state["stop_pos"] is not None and False)

    r.run(duration=28.0, stop_when=watch)
    if state["stop_pos"] is None:
        return {"scenario": scenario, "v_max": v_max, "err_cm": float("nan"), "stopped": False}
    if scenario == "person":
        ob = r.track.objects[0]
        target = ob.s - c["perception"]["person"]["stop_gap_cm"]
    else:
        target = line - margin
    return {"scenario": scenario, "v_max": v_max, "err_cm": float(state["stop_pos"] - target),
            "stopped": True, "resumed": state["resumed"], "target": target, "bumper": state["stop_pos"]}


# ---------------------------------------------------------------- 4. protocol
def bench_protocol(n=20000):
    from racer.comm.protocol import CMD_LEN, decode_cmd, encode_cmd
    rng = np.random.default_rng(0)
    buf = bytearray(CMD_LEN)
    t0 = time.perf_counter()
    for i in range(n):
        encode_cmd(i, 1500 + (i % 400), i % 3000 - 1500, 1, buf)
    enc_us = (time.perf_counter() - t0) / n * 1e6
    detected = 0
    for i in range(n):
        p = bytearray(encode_cmd(i, 1234, 567, 1))
        k = int(rng.integers(1, 4))
        bits = rng.choice((CMD_LEN - 2) * 8, size=k, replace=False)   # 서로 다른 비트 k 개 반전
        for b in bits:
            p[2 + int(b) // 8] ^= 1 << (int(b) % 8)
        if decode_cmd(p) is None:
            detected += 1
    return {"encode_us": enc_us, "corrupt_detect_rate": detected / n, "packet_bytes": CMD_LEN,
            "tx_time_us_1mbps": CMD_LEN * 10 / 1.0, "tx_time_us_115200": CMD_LEN * 10 / 0.1152}


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hw", action="store_true")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--mode", default=None, help="기본: 시뮬=race, --hw=safe")
    ap.add_argument("--no-motor", action="store_true", help="(--hw) 모터 ENABLE 끔 — 바퀴가 돌지 않음")
    ap.add_argument("--yes", action="store_true", help="(--hw) 모터 구동 경고 카운트다운 생략")
    a = ap.parse_args()
    a.mode = a.mode or ("safe" if a.hw else "race")
    if a.hw and not a.no_motor:
        # 실차에서 파이프라인을 돌리면 실제로 모터가 돈다 → 사고 방지
        print("!" * 66)
        print(f"! --hw: 모터가 실제로 돕니다 (mode={a.mode}). 차를 받침대에 올려 바퀴를 띄우세요.")
        print("! 바퀴를 돌리지 않고 측정하려면 Ctrl+C 후 --no-motor 를 붙이세요.")
        print("!" * 66, flush=True)
        if not a.yes:
            for i in range(5, 0, -1):
                print(f"  {i}...", flush=True)
                time.sleep(1)
    tune_opencv()
    cfg = load_config(None, a.mode, None if a.hw else LEGACY)      # 시뮬 벤치마크는 예전 큰 트랙·인식 포함 경로를 잰다
    secs = a.seconds or (10.0 if a.quick else 25.0)
    rep = {"platform": f"{platform.machine()} {platform.processor() or ''} {platform.python_version()}",
           "mode": a.mode, "hw": a.hw, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    print(f"== RC Racer benchmark ({rep['platform']}, mode={a.mode}, {'HW' if a.hw else 'SIM'})")

    print("[1/4] lane per-frame ...", flush=True)
    rep["lane_bench"] = bench_lane(cfg, 300 if a.quick else 600)
    print(f"[2/4] pipeline {secs:.0f}s ...", flush=True)
    from racer.comm.serial_link import LinkError
    try:
        rep["pipeline"] = bench_pipeline(cfg, secs, hw=a.hw, no_motor=a.no_motor)
    except LinkError as e:
        print(f"✖ {e}")
        return 2
    stops = []
    if not a.hw:
        print("[3/4] stop accuracy ...", flush=True)
        speeds = [150.0] if a.quick else [100.0, 200.0]
        for sc in ("red_light", "stop_sign", "person"):
            for v in speeds:
                s = bench_stop(cfg, sc, v)
                stops.append(s)
                print(f"      {sc:<10} v_max {v:>4.0f}: err {s['err_cm']:+.1f} cm  resumed={s.get('resumed')}")
    rep["stops"] = stops
    print("[4/4] protocol ...", flush=True)
    rep["protocol"] = bench_protocol(5000 if a.quick else 20000)

    p = rep["pipeline"]
    lb = rep["lane_bench"]
    metrics = {
        "lane_ms_p95": max(lb["total"]["p95"], (p["lane"] or {"p95": 0})["p95"]),
        "e2e_ms_p95": (p["e2e"] or {"p95": float("inf")})["p95"],
        "control_hz_min": p["control_hz_min"],
        "cpu_percent": p["cpu_percent"],
        "rss_mb": p["rss_mb"],
    }
    if stops:
        errs = [abs(s["err_cm"]) if s["stopped"] else float("inf") for s in stops]
        metrics["stop_err_cm_max"] = max(errs)
    rep["metrics"] = metrics

    print("\n" + "=" * 66)
    print(f"{'metric':<20}{'value':>12}{'target':>12}{'result':>10}")
    print("-" * 66)
    allok = True
    rep["verdict"] = {}
    for k, v in metrics.items():
        ok, tgt = judge(k, v)
        allok &= ok
        rep["verdict"][k] = ok
        print(f"{k:<20}{v:>12.2f}{tgt:>12}{'PASS' if ok else 'FAIL':>10}")
    print("-" * 66)
    print(f"OVERALL: {'PASS' if allok else 'FAIL'}")
    print("\n세부:")
    print("  lane stages (ms mean/p95): " + ", ".join(f"{k} {v['mean']:.3f}/{v['p95']:.3f}" for k, v in lb.items()))
    for k in ("capture", "lane", "control", "serial_tx", "e2e", "perception"):
        s = p.get(k)
        if s:
            print(f"  {k:<11} mean {s['mean']:.2f}  p95 {s['p95']:.2f}  max {s['max']:.2f} ms")
    print(f"  control avg {p['control_hz_avg']:.1f} Hz, counters {p['counters']}")
    print(f"  CPU {p['cpu_percent']:.1f}% of {p['ncpu']} cores (= {p['cpu_core_equiv']:.2f} core), "
          f"threads(%core): {p['per_thread_core_pct']}")
    if not a.hw:
        print(f"  sim laps {', '.join(f'{x:.2f}s' for x in p['laps_s'])}  max|lat| {p['max_lat_cm']:.1f} cm  "
              f"serial crc errors {p['serial_crc_errors']}")
    pr = rep["protocol"]
    print(f"  protocol: {pr['packet_bytes']}B, encode {pr['encode_us']:.1f}us, tx {pr['tx_time_us_1mbps']:.0f}us@1M "
          f"/ {pr['tx_time_us_115200']:.0f}us@115200, corrupt detect {100 * pr['corrupt_detect_rate']:.2f}%")
    if platform.machine() not in ("aarch64", "armv7l"):
        print("\n※ 이 결과는 Pi 가 아닌 머신에서 측정됨. 대회 판정은 Pi 5 에서 다시 실행할 것.")
    out = os.path.join(ROOT, "runs", f"benchmark_{time.strftime('%Y%m%d_%H%M%S')}.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        json.dump(rep, f, indent=2, default=float)
    print(f"→ {out}")
    return 0 if allok else 1


if __name__ == "__main__":
    sys.exit(main())
