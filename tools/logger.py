"""주행 로거: 제어 루프를 막지 않도록 큐 + 백그라운드 스레드로 CSV/영상 기록.

runs/<YYYYmmdd_HHMMSS>_<mode>/
  log.csv          제어 틱마다 1행 (타임스탬프, 차선 오차, 조향, 속도, 인식, 단계별 지연)
  events.csv       인식/행동 이벤트
  frames.y8        (record_video) lores Y 평면 raw 연속 저장 — 인코딩 비용 0
  frames.csv       frame index, seq, t
  meta.yaml        설정 스냅샷
"""
from __future__ import annotations

import csv
import os
import queue
import threading
import time

import yaml

LOG_FIELDS = [
    "t", "frame_seq", "fresh", "lane_mode", "lane_valid", "lat_err", "head_err", "curv", "quality",
    "n_left", "n_right", "stopline", "steer_deg", "steer_us", "v_plan", "v_cmd", "v_meas", "odom",
    "batt", "behavior", "lookahead", "kmax",
    "lat_lane_ms", "lat_control_ms", "age_ms", "sim_lat", "sim_progress", "lap",
]


class RunLogger:
    def __init__(self, base_dir, mode, cfg=None, record_video=False, frame_shape=None, tag=""):
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.dir = os.path.join(base_dir, f"{ts}_{mode}{('_' + tag) if tag else ''}")
        os.makedirs(self.dir, exist_ok=True)
        if cfg is not None:
            with open(os.path.join(self.dir, "meta.yaml"), "w") as f:
                yaml.safe_dump(_plain(cfg), f, allow_unicode=True)
        self.q: queue.Queue = queue.Queue(maxsize=4096)
        self.dropped = 0
        self.record_video = record_video
        self.frame_shape = frame_shape
        self._run = True
        self.th = threading.Thread(target=self._loop, name="logger", daemon=True)
        self.th.start()

    # 생산자 쪽 (non-blocking) ----------------------------------------------
    def log(self, row: dict):
        self._put(("row", row))

    def event(self, t, text):
        self._put(("ev", (t, text)))

    def frame(self, seq, t, y):
        if self.record_video:
            self._put(("frame", (seq, t, y.copy())))   # 76KB 복사 ~10us, 링버퍼 덮어쓰기 방지

    def _put(self, item):
        try:
            self.q.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    # 기록 스레드 ------------------------------------------------------------
    def _loop(self):
        f = open(os.path.join(self.dir, "log.csv"), "w", newline="")
        w = csv.DictWriter(f, LOG_FIELDS, extrasaction="ignore")
        w.writeheader()
        fe = open(os.path.join(self.dir, "events.csv"), "w", newline="")
        we = csv.writer(fe)
        we.writerow(["t", "event"])
        fv = fi = wi = None
        if self.record_video:
            fv = open(os.path.join(self.dir, "frames.y8"), "wb")
            fi = open(os.path.join(self.dir, "frames.csv"), "w", newline="")
            wi = csv.writer(fi)
            wi.writerow(["idx", "seq", "t", "h", "w"])
        idx = 0
        last_flush = time.monotonic()
        while self._run or not self.q.empty():
            try:
                kind, d = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            if kind == "row":
                w.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in d.items()})
            elif kind == "ev":
                we.writerow([f"{d[0]:.4f}", d[1]])
            elif kind == "frame" and fv:
                seq, t, y = d
                fv.write(y.tobytes())
                wi.writerow([idx, seq, f"{t:.6f}", y.shape[0], y.shape[1]])
                idx += 1
            if time.monotonic() - last_flush > 1.0:
                f.flush(); fe.flush()
                last_flush = time.monotonic()
        for h in (f, fe, fv, fi):
            if h:
                h.close()

    def close(self):
        self._run = False
        self.th.join(timeout=5)


def _plain(o):
    if isinstance(o, dict):
        return {str(k): _plain(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_plain(v) for v in o]
    return o
