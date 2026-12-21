"""신호등 HSV 이중 확인 + 박스 높이 → 거리 테이블."""
from __future__ import annotations

import cv2
import numpy as np


class LightColorVerifier:
    """박스 내부에서 채도·명도가 높은(켜진 램프) 픽셀의 색상(H) 분포로 색을 판정."""

    def __init__(self, c_hsv):
        self.min_ratio = float(c_hsv["min_ratio"])
        self.min_s = int(c_hsv["min_s"])
        self.min_v = int(c_hsv["min_v"])
        self.ranges = {k: c_hsv[k] for k in ("red", "yellow", "green")}

    def classify(self, crop_bgr):
        """→ (color | None, ratios dict)"""
        if crop_bgr is None or crop_bgr.size == 0:
            return None, {}
        hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)
        lit = (s >= self.min_s) & (v >= self.min_v)
        n = float(h.size)
        hl = h[lit]
        ratios = {}
        for col, rngs in self.ranges.items():
            cnt = 0
            for lo, hi in rngs:
                cnt += int(np.count_nonzero((hl >= lo) & (hl <= hi)))
            ratios[col] = cnt / n
        best = max(ratios, key=ratios.get)
        return (best if ratios[best] >= self.min_ratio else None), ratios


class DistanceTable:
    """클래스별 [box_h_px, 거리_cm] 테이블 선형보간. 거리 = 앞범퍼 기준."""

    def __init__(self, tables: dict):
        self.t = {}
        for cls, rows in tables.items():
            a = np.array(sorted(rows), float)
            self.t[cls] = (a[:, 0], a[:, 1])

    def distance(self, cls, box_h_px) -> float:
        if cls not in self.t:
            return float("nan")
        h, d = self.t[cls]
        if box_h_px < h[0]:
            # 테이블 바깥(더 멀리): 핀홀 모델 d ∝ 1/h 로 외삽
            return float(d[0] * h[0] / max(box_h_px, 1e-3))
        if box_h_px > h[-1]:
            return float(d[-1] * h[-1] / box_h_px)
        return float(np.interp(box_h_px, h, d))
