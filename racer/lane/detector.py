"""차선 인식: Y 평면 → BEV(remap 캐시) → 적응형 이진화 → 밴드 히스토그램
→ 슬라이딩 윈도우 / search-around-poly → 가중 2차 피팅 → 칼만 필터.

성능 설계 (Pi 5 목표 < 8 ms/frame, 실제 ~1 ms 수준):
 * 입력은 lores Y 평면 그대로 (색변환 0회), BEV 는 160x160 으로 작게.
 * 큰 버퍼(BEV, 이진 영상, 밴드 히스토그램)는 __init__ 에서 한 번만 할당하고
   OpenCV 함수의 dst= 로 재사용 → 루프 안 큰 메모리 할당 0.
   (윈도우 인덱스 같은 수백 바이트짜리 임시 배열은 남겨둠: 재사용 코드가 더 느리고 복잡)
 * 밴드별 열 히스토그램은 INTER_AREA 리사이즈 한 번으로 계산(H→n_bands 행).
   numpy sum(axis) 보다 빠르고 SIMD 최적화되어 있음.
 * 직전 프레임 피팅이 있으면 그 예측선 주변만(search-around-poly) 벡터화로 한 번에 탐색.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from .birdseye import BirdsEye
from .kalman import LaneKF, offset_poly, shift_poly


@dataclass
class LaneState:
    t: float = 0.0                      # 이 상태의 기준 프레임 캡처 시각(monotonic s)
    frame_seq: int = 0
    valid: bool = False                 # 제어에 써도 되는가 (측정 or hold 시간 내 예측)
    measured: bool = False              # 이번 프레임에서 실제 측정됐나
    mode: str = "lost"                  # window | poly | hold | lost
    coef: np.ndarray = field(default_factory=lambda: np.zeros(3))  # 중심선 x(y)=c0+c1y+c2y^2
    lateral_err_cm: float = 0.0
    heading_err_deg: float = 0.0
    curvature: float = 0.0              # 1/cm, +면 오른쪽으로 휨 (y=ref 지점)
    quality: float = 0.0
    n_left: int = 0
    n_right: int = 0
    since_meas_s: float = 0.0
    stopline_cm: float = float("nan")   # 뒷축 기준 정지선까지 거리(보정 전)
    proc_ms: float = 0.0


def poly_eval(c, y):
    return c[0] + c[1] * y + c[2] * y * y


def poly_curvature(c, y):
    d1 = c[1] + 2.0 * c[2] * y
    return 2.0 * c[2] / (1.0 + d1 * d1) ** 1.5


class LaneDetector:
    def __init__(self, cfg_lane, H_ground_to_img, src_size):
        L = cfg_lane
        self.cfg = L
        self.be = BirdsEye(H_ground_to_img, src_size, L["bev_size"], L["bev_x_range_cm"], L["bev_y_range_cm"])
        W, H = self.be.W, self.be.H
        self.nb = int(L["n_bands"])
        if H % self.nb:
            raise ValueError("bev height must be divisible by n_bands")
        self.bh = H // self.nb
        # ---- 사전 할당 버퍼 ----
        self.bev = np.zeros((H, W), np.uint8)
        self.bin = np.zeros((H, W), np.uint8)
        self.band_u8 = np.zeros((self.nb, W), np.uint8)
        self.hist = np.zeros((self.nb, W), np.float32)
        self.rowfill = np.zeros((H, 1), np.float32)
        # 경계 무효영역은 약간 침식해 가장자리 아티팩트 제거
        self.valid = cv2.erode(self.be.valid, np.ones((5, 5), np.uint8))
        self.cols = np.arange(W, dtype=np.float32)
        # 밴드 중심 y(cm): 0 = 가장 먼 밴드
        self.band_y = np.array([self.be.row_to_y_cm(b * self.bh + (self.bh - 1) / 2) for b in range(self.nb)])
        self.px_per_cm = 1.0 / self.be.cm_per_px_x
        self.win_m = max(2, int(round(L["window_margin_cm"] * self.px_per_cm)))
        self.srch_m = max(2, int(round(L["search_margin_cm"] * self.px_per_cm)))
        self.offs_srch = np.arange(-self.srch_m, self.srch_m + 1)
        # 히스토그램 값(0..255 평균) → 픽셀 개수 환산
        self.count_scale = self.bh / 255.0
        self.min_pix = float(L["min_band_pixels"])
        self.thr_type = cv2.THRESH_BINARY if L["lane_color"] == "white" else cv2.THRESH_BINARY_INV
        self.block = int(L["adaptive_block"]) | 1
        self.C = float(L["adaptive_c"]) if L["lane_color"] == "white" else -float(L["adaptive_c"])
        self.lane_w = float(L["lane_width_cm"])
        self.lane_w_tol = float(L["lane_width_tol_cm"])
        # 피팅 조건수 개선용 스케일
        self.y_scale = 100.0
        # 직전 차선 다항식(cm) — search-around-poly 용
        self.prev_left = None
        self.prev_right = None
        self.bias = None   # 'left' | 'right' | None (갈림길 방향 선택)
        sl = L["stopline"]
        self.sl_enabled = bool(sl["enabled"])
        self.sl_min_fill = float(sl["min_fill"])
        self.sl_min_rows = int(sl["min_rows"])
        self.sl_side = float(sl["side_margin_cm"])
        self.timing = {}

    # ------------------------------------------------------------------
    def binarize(self, y_img):
        self.be.warp(y_img, self.bev)
        cv2.adaptiveThreshold(self.bev, 255, cv2.ADAPTIVE_THRESH_MEAN_C, self.thr_type,
                              self.block, self.C, dst=self.bin)
        cv2.bitwise_and(self.bin, self.valid, dst=self.bin)
        # 밴드별 열 히스토그램: (H,W) → (nb,W) 영역평균. 값 = 255*개수/bh
        cv2.resize(self.bin, (self.be.W, self.nb), dst=self.band_u8, interpolation=cv2.INTER_AREA)
        np.multiply(self.band_u8, self.count_scale, out=self.hist, casting="unsafe")

    # ------------------------------------------------------------------
    def _search_around(self, prev_coef):
        """직전 다항식 예측 위치 주변만 모든 밴드를 한 번에(벡터화) 탐색."""
        pred = np.rint(self.be.x_cm_to_col(poly_eval(prev_coef, self.band_y))).astype(np.int32)
        inside = (pred >= 0) & (pred < self.be.W)
        idx = np.clip(pred[:, None] + self.offs_srch[None, :], 0, self.be.W - 1)
        vals = np.take_along_axis(self.hist, idx, axis=1)
        s = vals.sum(axis=1)
        ok = inside & (s >= self.min_pix)
        cen = np.where(ok, (vals * idx).sum(axis=1) / np.maximum(s, 1e-6), 0.0)
        return cen, s, ok

    def _sliding_window(self, x_start):
        """아래 밴드부터 위로 창을 이동하며 무게중심 추적 (초기 획득용)."""
        nb, m, W = self.nb, self.win_m, self.be.W
        cen = np.zeros(nb)
        cnt = np.zeros(nb)
        ok = np.zeros(nb, bool)
        x = float(x_start)
        dx = 0.0
        misses = 0
        for b in range(nb - 1, -1, -1):
            lo = int(max(0, x - m))
            hi = int(min(W, x + m + 1))
            if hi - lo < 3:
                break
            seg = self.hist[b, lo:hi]
            s = float(seg.sum())
            if s >= self.min_pix:
                xc = float(seg @ self.cols[lo:hi]) / s
                if ok[b + 1:].any():
                    dx = 0.5 * dx + 0.5 * (xc - x)
                x = xc
                cen[b], cnt[b], ok[b] = xc, s, True
                misses = 0
            else:
                x += dx           # 관성으로 다음 창 위치 예측 (곡선 추적)
                misses += 1
                if misses > 4:
                    break
        return cen, cnt, ok

    def _fit(self, cen_px, cnt, ok):
        n = int(ok.sum())
        if n < self.cfg["min_bands"]:
            return None, n
        y = self.band_y[ok] / self.y_scale
        x = self.be.col_to_x_cm(cen_px[ok])
        w = np.sqrt(cnt[ok])
        deg = 2 if (n >= 5 and (y.max() - y.min()) * self.y_scale > 25.0) else 1
        A = np.vander(y, deg + 1, increasing=True) * w[:, None]
        p, *_ = np.linalg.lstsq(A, x * w, rcond=None)
        if deg == 1:
            p = np.array([p[0], p[1], 0.0])
        c = np.array([p[0], p[1] / self.y_scale, p[2] / self.y_scale ** 2])
        return c, n

    def _base_peaks(self):
        lower = self.hist[self.nb // 2:].sum(axis=0)
        lower = np.convolve(lower, np.ones(5, np.float32) / 5, mode="same")
        mid = self.be.W // 2
        # 차량 중앙(=BEV 중앙) 기준 좌우 반쪽에서 최댓값
        li = int(np.argmax(lower[:mid]))
        ri = mid + int(np.argmax(lower[mid:]))
        thr = self.min_pix * 2
        return (li if lower[li] >= thr else None), (ri if lower[ri] >= thr else None)

    def detect_lines(self):
        """좌/우 차선 다항식(cm) 과 사용 밴드 수, 모드 반환."""
        mode = "poly"
        res = {}
        for side, prev in (("left", self.prev_left), ("right", self.prev_right)):
            if prev is not None:
                cen, cnt, ok = self._search_around(prev)
                c, n = self._fit(cen, cnt, ok)
                if c is not None:
                    res[side] = (c, n)
        if len(res) < 2:
            # 한쪽이라도 놓쳤으면 해당 쪽만 sliding window 로 재획득
            li, ri = self._base_peaks()
            for side, start in (("left", li), ("right", ri)):
                if side in res or start is None:
                    continue
                cen, cnt, ok = self._sliding_window(start)
                c, n = self._fit(cen, cnt, ok)
                if c is not None:
                    res[side] = (c, n)
                    mode = "window"
        L = res.get("left")
        R = res.get("right")
        yref = self.band_y[-1]
        if L and R:
            wnear = poly_eval(R[0], yref) - poly_eval(L[0], yref)
            if wnear > self.lane_w + self.lane_w_tol and self.bias in ("left", "right"):
                # 갈림길: 두 선이 정상적으로 벌어지는 중 → 표지판이 지시한 쪽 선만 남긴다
                if self.bias == "left":
                    R = None
                else:
                    L = None
            elif abs(wnear - self.lane_w) > self.lane_w_tol:
                # 두 창이 같은 선을 잡았거나 잡음 → 밴드 수 적은 쪽 버림
                if L[1] >= R[1]:
                    R = None
                else:
                    L = None
        # 한쪽만 남았는데 반대쪽 자리에 있다면 (예: 커브에서 왼쪽 선이 오른쪽 반에 보임) 그대로 둠
        return L, R, mode

    # ------------------------------------------------------------------
    def stopline(self, center_c):
        """차선 사이 통로에서 가로로 꽉 찬 행 = 정지선. 가장 가까운 쪽 가장자리 y(cm)."""
        xc = poly_eval(center_c, 0.5 * (self.be.y0 + self.be.y1))
        half = 0.5 * self.lane_w - self.sl_side
        c0 = int(max(0, self.be.x_cm_to_col(xc - half)))
        c1 = int(min(self.be.W, self.be.x_cm_to_col(xc + half)))
        if c1 - c0 < 8:
            return float("nan")
        cv2.reduce(self.bin[:, c0:c1], 1, cv2.REDUCE_AVG, dst=self.rowfill, dtype=cv2.CV_32F)
        full = self.rowfill[:, 0] >= self.sl_min_fill * 255.0
        if full.sum() < self.sl_min_rows:
            return float("nan")
        rows = np.flatnonzero(full)
        # 가장 가까운(행 번호 큰) 연속 구간
        r = rows[-1]
        run = 1
        for k in range(len(rows) - 2, -1, -1):
            if rows[k] == rows[k + 1] - 1:
                run += 1
            else:
                break
        if run < self.sl_min_rows:
            return float("nan")
        return float(self.be.row_to_y_cm(r + 0.5))


class LaneTracker:
    """검출기 + 칼만 + hold(0.5s) 로직. 한 스레드에서만 호출."""

    def __init__(self, cfg, H_ground_to_img, src_size):
        L = cfg["lane"]
        self.det = LaneDetector(L, H_ground_to_img, src_size)
        k = L["kalman"]
        y0, y1 = L["bev_y_range_cm"]
        self.ys = (y0 + 0.1 * (y1 - y0), 0.5 * (y0 + y1), y1 - 0.1 * (y1 - y0))  # 칼만 상태점(보이는 영역 안)
        self.kf = LaneKF(k["q"], k["r"], k["gate_chi2"], k["reset_after_rejects"], self.ys)
        self.hold_s = float(L["hold_time_s"])
        self.lane_w = float(L["lane_width_cm"])
        self.wheelbase = float(cfg["vehicle"]["wheelbase_cm"])
        self.last_meas_t = -1e9
        self.last_t = None
        self.y_ref = float(self.det.be.y0)   # 오차 계산 기준 지점 (BEV 가장 가까운 곳)

    def set_bias(self, side):
        self.det.bias = side

    def process(self, y_img, t: float, ds: float = 0.0, steer_deg: float = 0.0, seq: int = 0) -> LaneState:
        """y_img: lores Y 평면, t: 캡처시각(s), ds: 직전 프레임 이후 이동거리(cm, 오도메트리)."""
        d = self.det
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        dtheta = ds * math.tan(math.radians(steer_deg)) / self.wheelbase
        # 1) 예측: 칼만과 search-around-poly 의 이전 차선 모두 차량 이동만큼 이동
        self.kf.predict(ds, dtheta, dt)
        if d.prev_left is not None:
            d.prev_left = shift_poly(d.prev_left, ds, dtheta, self.ys)
        if d.prev_right is not None:
            d.prev_right = shift_poly(d.prev_right, ds, dtheta, self.ys)

        d.binarize(y_img)
        L, R, mode = d.detect_lines()
        d.prev_left = L[0] if L else None
        d.prev_right = R[0] if R else None

        st = LaneState(t=t, frame_seq=seq)
        st.n_left = L[1] if L else 0
        st.n_right = R[1] if R else 0
        z = None
        half = 0.5 * self.lane_w
        bias = d.bias
        ys = self.ys
        if bias == "left" and L:
            z = offset_poly(L[0], half, ys); q = L[1] / d.nb
        elif bias == "right" and R:
            z = offset_poly(R[0], -half, ys); q = R[1] / d.nb
        elif L and R:
            z = 0.5 * (L[0] + R[0]); q = min(1.0, (L[1] + R[1]) / (1.5 * d.nb))
        elif L:
            z = offset_poly(L[0], half, ys); q = 0.6 * L[1] / d.nb
        elif R:
            z = offset_poly(R[0], -half, ys); q = 0.6 * R[1] / d.nb
        accepted = False
        if z is not None:
            accepted = self.kf.update(z, q)
            st.quality = q
        if accepted:
            self.last_meas_t = t
            st.measured = True
            st.mode = mode
        st.since_meas_s = t - self.last_meas_t
        if self.kf.initialized and st.since_meas_s <= self.hold_s:
            st.valid = True
            if not st.measured:
                st.mode = "hold"
        else:
            st.mode = "lost"
            if st.since_meas_s > 3 * self.hold_s:
                self.kf.reset()
        c = self.kf.x.copy()
        st.coef = c
        y = self.y_ref
        st.lateral_err_cm = float(poly_eval(c, y))
        st.heading_err_deg = math.degrees(math.atan(c[1] + 2 * c[2] * y))
        st.curvature = float(poly_curvature(c, y))
        if d.sl_enabled and st.measured:
            st.stopline_cm = d.stopline(c)
        return st
