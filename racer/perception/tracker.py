"""간단한 IoU 트래커 + N프레임 확인 + 히스테리시스.

 * 같은 클래스끼리 IoU 탐욕 매칭 → ID 유지
 * hits >= confirm_frames 가 되어야 'confirmed' (단발성 오검출 무시)
 * misses > max_misses 가 되어야 삭제 (한두 프레임 놓쳐도 상태 유지 = 히스테리시스)
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Detection:
    cls: str
    score: float
    box: tuple          # (x, y, w, h) main 스트림 px


@dataclass
class Track:
    id: int
    cls: str
    box: tuple
    score: float
    hits: int = 1
    misses: int = 0
    age: int = 1
    confirmed: bool = False
    t_last: float = 0.0
    info: dict = field(default_factory=dict)   # 거리, 색 검증 결과 등


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x0, y0 = max(ax, bx), max(ay, by)
    x1, y1 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    u = aw * ah + bw * bh - inter
    return inter / u if u > 0 else 0.0


class IoUTracker:
    def __init__(self, iou_threshold=0.25, confirm_frames=3, max_misses=4):
        self.thr = iou_threshold
        self.confirm = confirm_frames
        self.max_misses = max_misses
        self.tracks: list[Track] = []
        self._next = 1

    def update(self, dets: list[Detection], t: float) -> list[Track]:
        pairs = []
        for ti, tr in enumerate(self.tracks):
            for di, d in enumerate(dets):
                if d.cls == tr.cls:
                    v = iou(tr.box, d.box)
                    if v >= self.thr:
                        pairs.append((v, ti, di))
        pairs.sort(reverse=True)
        used_t, used_d = set(), set()
        for v, ti, di in pairs:
            if ti in used_t or di in used_d:
                continue
            used_t.add(ti); used_d.add(di)
            tr, d = self.tracks[ti], dets[di]
            # 박스는 약하게 평활화 (거리 추정 떨림 감소)
            tr.box = tuple(0.6 * np.asarray(d.box) + 0.4 * np.asarray(tr.box))
            tr.score = d.score
            tr.hits += 1
            tr.misses = 0
            tr.t_last = t
            if tr.hits >= self.confirm:
                tr.confirmed = True
        for ti, tr in enumerate(self.tracks):
            tr.age += 1
            if ti not in used_t:
                tr.misses += 1
                if not tr.confirmed:
                    tr.hits = max(0, tr.hits - 1)
        for di, d in enumerate(dets):
            if di not in used_d:
                self.tracks.append(Track(self._next, d.cls, tuple(d.box), d.score, t_last=t,
                                         confirmed=self.confirm <= 1))
                self._next += 1
        self.tracks = [t_ for t_ in self.tracks if t_.misses <= self.max_misses]
        return self.tracks
