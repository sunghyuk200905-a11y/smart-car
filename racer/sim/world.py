"""시뮬레이터 트랙/월드. 하드웨어 없이 전체 파이프라인을 폐루프로 측정하기 위함.

월드 좌표 = 이미지형 좌표(cm): x 오른쪽, y 아래(남쪽). 차량 헤딩 θ 는 +x 에서 시계방향(+y 쪽)
차량 전방 f=(cosθ, sinθ), 오른쪽 r=(-sinθ, cosθ).  (조향 +=오른쪽 → θ 증가)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

FLOOR = 55
TAPE = 215


@dataclass
class SimObject:
    cls: str                 # person | stop | slow | left | right | light
    s: float                 # 트랙 진행거리 위치(cm)
    lateral: float           # 중심선 기준 오른쪽(+) 오프셋(cm)
    width: float
    height: float
    z0: float = 0.0          # 바닥에서 떠 있는 높이
    t_on: float = 0.0        # 등장 시간 구간 (사람용)
    t_off: float = 1e9
    cycle: tuple = ()        # 신호등: ((color, dur), ...)
    phase: float = 0.0
    appear_dist: float = 0.0 # >0: 차량이 트랙상 이 거리 안으로 접근하면 등장 (duration 초 동안)
    duration: float = 0.0
    lap: int = 0             # appear_dist 사용 시 몇 번째 랩에서 등장할지

    def light_color(self, t):
        if not self.cycle:
            return None
        T = sum(d for _, d in self.cycle)
        u = (t + self.phase) % T
        for c, d in self.cycle:
            if u < d:
                return c
            u -= d
        return self.cycle[-1][0]

    def active(self, t):
        return self.t_on <= t < self.t_off


@dataclass
class Track:
    pts: np.ndarray          # (N,2) 중심선 (1cm 간격)
    heading: np.ndarray      # (N,)
    curvature: np.ndarray    # (N,) 1/cm, +면 오른쪽(시계방향) 커브
    length: float
    lane_width: float
    closed: bool
    stoplines: list = field(default_factory=list)   # 진행거리 s 목록
    objects: list = field(default_factory=list)
    size_cm: tuple = (0, 0)
    lines: list = field(default_factory=list)       # 직접 그릴 차선 폴리라인 (있으면 중심선에서 계산하지 않음)

    def pose_at(self, s):
        i = int(s) % len(self.pts) if self.closed else int(np.clip(s, 0, len(self.pts) - 1))
        return self.pts[i], self.heading[i]

    def nearest(self, p, hint=None, window=200):
        """p 에서 가장 가까운 중심선 index 와 부호 있는 횡오차(+오른쪽)."""
        n = len(self.pts)
        if hint is None:
            idx = np.arange(n)
        else:
            idx = (np.arange(hint - window, hint + window)) % n if self.closed else \
                np.arange(max(0, hint - window), min(n, hint + window))
        d = self.pts[idx] - p
        k = idx[int(np.argmin((d * d).sum(1)))]
        th = self.heading[k]
        r = np.array([-math.sin(th), math.cos(th)])
        lat = float((p - self.pts[k]) @ r)
        return int(k), lat


def _build(segments, start, heading0, closed):
    """segments: [('S', len) | ('A', radius(+오른쪽), angle_deg)] → 1cm 간격 폴리라인."""
    pts, hs, ks = [], [], []
    p = np.array(start, float)
    th = heading0
    for seg in segments:
        if seg[0] == "S":
            n = int(round(seg[1]))
            for _ in range(n):
                pts.append(p.copy()); hs.append(th); ks.append(0.0)
                p = p + np.array([math.cos(th), math.sin(th)])
        else:
            R, ang = seg[1], math.radians(seg[2])
            n = int(round(abs(R) * ang))
            k = 1.0 / R
            for _ in range(n):
                pts.append(p.copy()); hs.append(th); ks.append(k)
                th += k
                p = p + np.array([math.cos(th), math.sin(th)])
    return np.array(pts), np.array(hs), np.array(ks)


def make_track(name="oval", lane_width=45.0, objects=True, scenario=None):
    if name == "oval":
        S, R = 320.0, 95.0
        m = 60.0
        start = (m + R, m)                         # 윗 직선 왼쪽 끝, 동쪽 진행 (시계방향 주행)
        segs = [("S", S), ("A", R, 180), ("S", S), ("A", R, 180)]
        pts, hs, ks = _build(segs, start, 0.0, True)
        size = (int(S + 2 * (R + m)), int(2 * (R + m)))
        tr = Track(pts, hs, ks, float(len(pts)), lane_width, True, size_cm=size)
        # 정지선: 아래 직선 중간 (진행거리 기준)
        s_bottom = S + math.pi * R
        tr.stoplines = [s_bottom + 0.6 * S]
        if objects:
            tr.objects = [
                # 신호등은 정지선 90cm 뒤: 정지 위치에서도 카메라 시야(±33°) 안에 들어와야
                # 초록불을 보고 재출발할 수 있음 (실제 트랙 배치에도 동일하게 적용되는 조건)
                SimObject("light", s=s_bottom + 0.6 * S + 90, lateral=lane_width / 2 + 8, width=8, height=20,
                          z0=6, cycle=(("green", 7.0), ("yellow", 1.5), ("red", 4.0)), phase=0.0),
                SimObject("slow", s=0.55 * S, lateral=lane_width / 2 + 12, width=12, height=12, z0=6),
                # 2랩째 아래 직선에서 사람이 차선 위에 3초간 등장
                SimObject("person", s=s_bottom + 0.3 * S, lateral=0.0, width=10, height=28,
                          appear_dist=170.0, duration=3.0, lap=1, t_on=1e9),
            ]
        return tr
    if name == "stopline_straight":
        L = 700.0
        start = (40.0, 100.0)
        pts, hs, ks = _build([("S", L)], start, 0.0, False)
        tr = Track(pts, hs, ks, L, lane_width, False, size_cm=(int(L + 80), 200))
        tr.stoplines = [450.0]
        side = lane_width / 2 + 8
        if scenario == "red_light":
            tr.objects = [SimObject("light", s=450 + 90, lateral=side, width=8, height=20, z0=6,
                                    cycle=(("red", 1e9),))]
        elif scenario == "stop_sign":
            tr.objects = [SimObject("stop", s=450 + 15, lateral=side, width=12, height=12, z0=6)]
        elif scenario == "person":
            tr.objects = [SimObject("person", s=450, lateral=0.0, width=10, height=28,
                                    appear_dist=200.0, duration=9.0, t_on=1e9)]
        return tr
    if name == "corners":                               # 90도로 꺾이는 길 (오른쪽·왼쪽 섞음, 닫힌 길)
        V = np.array([[60, 60], [460, 60], [460, 260], [660, 260], [660, 480], [60, 480]], float) + 40
        return _corner_track(V, lane_width)
    if name == "lab":
        return _measured_track(LAB_LEFT, LAB_RIGHT, LAB_MID)
    if name == "sharp":
        return _measured_track(SHARP_LEFT, SHARP_RIGHT, SHARP_MID)
    if name == "real":
        return _video_track()
    raise ValueError(name)


def _video_track(warp=0.0, seed=0):
    """2026-12-28 영상에서 뽑은 진짜 트랙 (racer/maps). warp > 0 이면 지도와 조금 다르게 휘게 해서 지도 오차를 흉내낸다 (cm)."""
    import os
    z = np.load(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "maps", "track_20261228.npz"))
    k, t, line = float(z["px_per_cm"]), z["tape"], z["line"].astype(float)
    pad = 60
    img = np.full((int(t.shape[0] / k) * 4 + 8 * pad, int(t.shape[1] / k) * 4 + 8 * pad), FLOOR, np.uint8)
    im = img[4 * pad:4 * pad + t.shape[0], 4 * pad:4 * pad + t.shape[1]]
    dash = z["dashes"].astype(float)
    for i in range(0, len(dash) - 4, 13):                       # 짧은 검은 점선
        cv2.line(im, tuple(int(v * 4) for v in dash[i]), tuple(int(v * 4) for v in dash[i + 4]), 40, 1, cv2.LINE_AA)
    im[t > 100] = TAPE
    line = line + pad
    if warp > 0:
        rng = np.random.default_rng(seed)
        h, w = img.shape
        g = [cv2.resize(rng.normal(0, warp, (6, 5)).astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC) for _ in range(2)]
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        img = cv2.remap(img, xx + 4 * g[0], yy + 4 * g[1], cv2.INTER_LINEAR, borderValue=FLOOR)
        u = np.clip((line * 4).astype(int), 0, [w - 1, h - 1])
        line = line - np.stack([g[0][u[:, 1], u[:, 0]], g[1][u[:, 1], u[:, 0]]], 1)
    d = np.roll(line, -2, 0) - np.roll(line, 2, 0)
    tr = Track(line, np.arctan2(d[:, 1], d[:, 0]), np.zeros(len(line)), float(len(line)), 21.0, True,
               size_cm=(img.shape[1] // 4, img.shape[0] // 4))
    tr.image = img
    return tr


def _corner_track(V, w):
    n = len(V)
    E = np.roll(V, -1, 0) - V
    ln = np.hypot(E[:, 0], E[:, 1])
    U = E / ln[:, None]
    pts, hs = [], []
    for i in range(n):
        for k in range(int(ln[i])):
            pts.append(V[i] + k * U[i]); hs.append(math.atan2(U[i][1], U[i][0]))
    lines = []
    for side in (-1, 1):
        q = []
        for i in range(n):
            a, b = U[i - 1], U[i]                       # 꼭짓점 i 로 들어오는 / 나가는 방향
            ra, rb = np.array([-a[1], a[0]]), np.array([-b[1], b[0]])
            q.append(V[i] + side * 0.5 * w * (ra + rb))  # 직각이므로 두 법선의 합 = 꼭짓점
        lines.append(np.array(q))
    size = tuple(int(x) for x in V.max(0) + 100)
    return Track(np.array(pts), np.array(hs), np.zeros(len(pts)), float(len(pts)), w, True, size_cm=size, lines=lines)


# 실험실 트랙 실측 모양 (cm, 위가 -y). 2026-12-23 영상 44장을 이어 붙여 위에서 본 모양으로 편 뒤,
# 출발 직선 폭 22cm 로 크기를 맞췄다. 자로 잰 값이 아니라 몇 cm 오차가 있을 수 있다.
LAB_LEFT = [(0, 0), (3.5, -63.9), (29.7, -63.5), (29.5, -82.8), (-31.7, -82.2), (-32.7, -121.9), (35.7, -157.4),
            (36.1, -178.8), (-25.3, -178.3)]
LAB_RIGHT = [(23.6, -1.9), (23.8, -37.3), (55.8, -37.4), (53.1, -102.9), (-11.0, -103.2), (-11.0, -105.6), (55.6, -142.0),
             (56.0, -198.9), (-26.9, -199.1)]
LAB_MID = [(11.9, 0), (13.6, -50.6), (42.7, -50.5), (41.3, -92.9), (-21.8, -92.7), (-22.3, -113.0), (45.7, -149.7),
           (46.0, -188.9), (-26.0, -188.7)]


# 2026-12-28 다시 깐 트랙의 첫 코너 (주행 화면에서 어림): 왼쪽 줄이 뾰족하게 꺾여 135도쯤 되돌아간다. 그 뒤 모양은 임의.
SHARP_LEFT = [(0, 0), (0, -71), (-60, -11), (-88, -11)]
SHARP_RIGHT = [(22, 0), (22, -91), (-9, -91), (-67, -33), (-88, -33)]
SHARP_MID = [(11, 0), (11, -79), (-7, -79), (-64, -22), (-88, -22)]


def _measured_track(left, right, mid):
    L, R, V = (np.array(a, float) for a in (left, right, mid))
    for a in (L, R):                                  # 출발선 뒤로 25cm 이어 그린다
        a[0] -= 25 * (a[1] - a[0]) / np.hypot(*(a[1] - a[0]))
    off = 45 - np.vstack([L, R]).min(0)
    L, R, V = L + off, R + off, V + off
    pts, hs = [], []
    for p, q in zip(V[:-1], V[1:]):
        d = q - p
        n = int(round(np.hypot(*d)))
        pts += [p + d * k / n for k in range(n)]
        hs += [math.atan2(d[1], d[0])] * n
    size = tuple(int(x) for x in np.vstack([L, R]).max(0) + 45)
    return Track(np.array(pts), np.array(hs), np.zeros(len(pts)), float(len(pts)), 22.0, False, size_cm=size,
                 lines=[L, R])


def render_world(track: Track, px_per_cm: float, tape_cm=2.5) -> np.ndarray:
    if getattr(track, "image", None) is not None:
        return cv2.resize(track.image, None, fx=px_per_cm / 4.0, fy=px_per_cm / 4.0, interpolation=cv2.INTER_AREA)
    W = int(track.size_cm[0] * px_per_cm)
    H = int(track.size_cm[1] * px_per_cm)
    img = np.full((H, W), FLOOR, np.uint8)
    # 바닥 텍스처(약한 얼룩) → 적응형 이진화가 잡음에 강한지 확인용
    rng = np.random.default_rng(1)
    tex = cv2.resize(rng.normal(0, 8, (H // 40 + 1, W // 40 + 1)).astype(np.float32), (W, H))
    img = np.clip(img + tex, 0, 255).astype(np.uint8)
    sh = 4
    sc = px_per_cm * (1 << sh)
    th = int(max(1, round(tape_cm * px_per_cm)))
    for side in (-1, 1):
        r = np.stack([-np.sin(track.heading), np.cos(track.heading)], 1)
        line = track.lines[(side + 1) // 2] if track.lines else track.pts + side * 0.5 * track.lane_width * r
        poly = np.round(line * sc).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [poly], track.closed, TAPE, th, cv2.LINE_AA, shift=sh)
    for s in track.stoplines:
        p, hd = track.pose_at(s)
        f = np.array([math.cos(hd), math.sin(hd)])
        r = np.array([-math.sin(hd), math.cos(hd)])
        hw = 0.5 * track.lane_width
        quad = np.array([p - hw * r, p + hw * r, p + hw * r + 5 * f, p - hw * r + 5 * f])
        cv2.fillConvexPoly(img, np.round(quad * sc).astype(np.int32), TAPE, cv2.LINE_AA, shift=sh)
    return img
