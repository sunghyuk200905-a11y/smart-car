"""단계별 처리시간 프로파일러.

각 단계는 하나의 스레드만 기록하므로 락 없이 고정 크기 링버퍼(사전 할당)에 쓴다.
report() 는 1초마다 mean/p95/max/rate 와 병목 단계를 출력한다.
"""
from __future__ import annotations

import threading
import time

import numpy as np

# 제어 경로에 직렬로 걸리는 단계 (병목 판정 대상). e2e 는 결과 지표라 제외.
PIPELINE_STAGES = ("capture", "lane", "control", "serial_tx")
TARGETS_MS = {"lane": 8.0, "e2e": 50.0}


class _Ring:
    __slots__ = ("buf", "n", "i", "total", "last_total")

    def __init__(self, n=4096):
        self.buf = np.zeros(n, np.float64)
        self.n = n
        self.i = 0
        self.total = 0
        self.last_total = 0

    def add(self, v):
        self.buf[self.i] = v
        self.i = (self.i + 1) % self.n
        self.total += 1

    def window(self, k):
        k = min(k, self.total, self.n)
        if k <= 0:
            return self.buf[:0]
        idx = (self.i - k + np.arange(k)) % self.n
        return self.buf[idx]


class Profiler:
    def __init__(self):
        self.rings: dict[str, _Ring] = {}
        self.counters: dict[str, int] = {}
        self._lock = threading.Lock()
        self._last_report = time.monotonic()

    def _ring(self, name):
        r = self.rings.get(name)
        if r is None:
            with self._lock:
                r = self.rings.setdefault(name, _Ring())
        return r

    def add_ms(self, name: str, ms: float):
        self._ring(name).add(ms)

    def count(self, name: str, k: int = 1):
        self.counters[name] = self.counters.get(name, 0) + k

    def stats(self, name: str, last: int = 4096):
        r = self.rings.get(name)
        if r is None or r.total == 0:
            return None
        w = r.window(last)
        return {"n": int(r.total), "mean": float(w.mean()), "p50": float(np.percentile(w, 50)),
                "p95": float(np.percentile(w, 95)), "p99": float(np.percentile(w, 99)),
                "max": float(w.max())}

    def report(self) -> str:
        now = time.monotonic()
        dt = max(now - self._last_report, 1e-6)
        self._last_report = now
        lines = [f"{'stage':<14}{'rate':>7}{'mean':>8}{'p95':>8}{'max':>8}  (ms)"]
        worst, worst_p95 = None, -1.0
        for name in sorted(self.rings):
            r = self.rings[name]
            k = r.total - r.last_total
            r.last_total = r.total
            if k <= 0:
                continue
            w = r.window(k)
            p95 = float(np.percentile(w, 95))
            tgt = TARGETS_MS.get(name)
            flag = "" if tgt is None else ("  OK" if p95 < tgt else f"  >{tgt:g}ms!")
            lines.append(f"{name:<14}{k / dt:>6.1f}/s{w.mean():>7.2f}{p95:>8.2f}{w.max():>8.2f}{flag}")
            if name in PIPELINE_STAGES and p95 > worst_p95:
                worst, worst_p95 = name, p95
        if worst:
            lines.append(f"bottleneck → {worst} (p95 {worst_p95:.2f} ms)")
        if self.counters:
            lines.append("counters: " + ", ".join(f"{k}={v}" for k, v in sorted(self.counters.items())))
        return "\n".join(lines)


class Timer:
    """with prof.timer('lane'): ...  (perf_counter 기반)"""
    __slots__ = ("p", "name", "t0")

    def __init__(self, p, name):
        self.p, self.name = p, name

    def __enter__(self):
        self.t0 = time.perf_counter()
        return self

    def __exit__(self, *a):
        self.p.add_ms(self.name, (time.perf_counter() - self.t0) * 1e3)
