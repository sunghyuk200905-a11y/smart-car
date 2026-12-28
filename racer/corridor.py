"""차선 전용 주행: 파란 테이프 두 줄 사이의 '통로'를 따라간다 (짧고 좁은 꺾인 길용).

기존 방식(2차 곡선 + 직각 커브 상태기계)은 긴 직선이 있어야 동작한다. 여기서는 모양을 가정하지 않는다.
  1) 색차 U-V 로 파란 테이프만 고른다 (골판지 이음새, 그림자는 밝기만 다르므로 걸러진다)
  2) 바닥 좌표로 펴서 작은 지도에 쌓는다 → 카메라에 안 보이는 차 바로 앞도 기억으로 안다
  3) 지도와 새 영상을 맞춰 실제 이동·회전량을 추정한다 (엔코더가 없으므로 명령값만으로는 틀린다)
  4) 테이프를 벽으로 보고 갈 수 있는 가장 먼 곳까지의 길을 찾는다. 지나온 쪽은 막는다
  5) 길 위의 앞 지점을 향해 간다. 방향 차이가 크면 제자리에서 돈다
좌표: 차량 x 오른쪽, y 앞, 각도는 오른쪽 회전이 +. 단위 cm, rad.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import cv2
import numpy as np

from .lane.birdseye import BirdsEye

X0, X1, Y0, Y1 = -60.0, 60.0, -25.0, 105.0       # 지도에서 잘라 쓰는 차 주변 영역
LW, LH = int(X1 - X0), int(Y1 - Y0)
K3 = np.ones((3, 3), np.uint8)
CROSS = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))


_g = np.mgrid[-9:10, -9:10].astype(np.float32)
_r = np.hypot(_g[0], _g[1])
_ring = ((_r >= 3.5) & (_r <= 9.5)).astype(np.float32)
_KX, _KY = _ring * _g[1] / np.maximum(_r, 1), _ring * _g[0] / np.maximum(_r, 1)


def tape_ends(tape, seen, cut=None):
    """테이프가 끊긴 끝. 반환 [(x, y, dx, dy)] 격자 좌표, d = 줄이 이어질 방향. 못 본 곳과 닿은 끝은 빼서 cut 에 담는다."""
    t = tape.astype(np.float32)
    b = cv2.BORDER_CONSTANT
    n = cv2.filter2D(t, cv2.CV_32F, _ring, borderType=b)
    sx = cv2.filter2D(t, cv2.CV_32F, _KX, borderType=b)
    sy = cv2.filter2D(t, cv2.CV_32F, _KY, borderType=b)
    R = np.hypot(sx, sy) / np.maximum(n, 1)                     # 둘레 테이프가 한쪽에만 몰려 있으면 1 에 가깝다
    cand = ((tape > 0) & (n >= 6) & (R > 0.9)).astype(np.uint8)
    k, lab = cv2.connectedComponents(cand, connectivity=8)
    H, W = tape.shape
    out = []
    for i in range(1, k):
        r, c = np.nonzero(lab == i)
        d = -np.array([sx[r, c].sum(), sy[r, c].sum()])
        d /= np.hypot(*d) + 1e-9
        j = int(np.argmax(c * d[0] + r * d[1]))
        x, y = float(c.mean() + ((c[j] - c.mean()) * d[0] + (r[j] - r.mean()) * d[1]) * d[0]), \
            float(r.mean() + ((c[j] - c.mean()) * d[0] + (r[j] - r.mean()) * d[1]) * d[1])
        ok, off = True, False
        for q in (3.0, 5.0):
            u, v = int(round(x + q * d[0])), int(round(y + q * d[1]))
            if not (0 <= u < W and 0 <= v < H) or tape[v, u]:
                ok = off = False
                break
            if not seen[v, u]:
                ok, off = False, True
        if off and cut is not None and not _is_corner(tape, x, y, d):
            cut.append((x, y, float(d[0]), float(d[1])))
        if ok and not _is_corner(tape, x, y, d):
            out.append((x, y, float(d[0]), float(d[1])))
    return out


def _is_corner(tape, x, y, d):
    """끝처럼 보이지만 뾰족한 모서리(두 줄이 좁은 각으로 만남)인가: 뒤쪽 4~11cm 에서 테이프가 옆으로 벌어져 있으면 모서리."""
    x0, y0 = max(0, int(x) - 13), max(0, int(y) - 13)
    r, c = np.nonzero(tape[y0:int(y) + 14, x0:int(x) + 14])
    u, v = c + x0 - x, r + y0 - y
    along, side = -(u * d[0] + v * d[1]), u * d[1] - v * d[0]
    for a in (4.0, 6.0, 8.0):
        q = side[(along >= a) & (along < a + 3.0) & (np.abs(side) < 0.75 * (a + 3.0))]
        if len(q) >= 4 and np.ptp(q) > 6.0:
            return True
    return False


def bridge_gaps(tape, seen, max_gap, extend, start=False):
    """끊긴 테이프를 잇는 가상의 줄 (uint8). ① 같은 줄 위의 두 끝 ② 직각으로 만나는 두 끝 ③ 짝이 없으면 조금 연장."""
    v = np.zeros_like(tape)
    cut = []
    E = tape_ends(tape, seen, cut)
    used = [False] * len(E)
    pairs = []
    for i in range(len(E)):
        for j in range(i + 1, len(E)):
            a, b = np.array(E[i][:2]), np.array(E[j][:2])
            da, db = np.array(E[i][2:]), np.array(E[j][2:])
            w = b - a
            L = float(np.hypot(*w))
            if L < 1.0 or L > 1.4 * max_gap:
                continue
            u = w / L
            if L <= max_gap and da @ u > 0.93 and -(db @ u) > 0.93:
                pairs.append((L, i, j, [a, b]))
                continue
            det = da[0] * db[1] - da[1] * db[0]
            if abs(det) > 0.75:                                 # 거의 직각: 두 줄을 늘려 만나는 점 = 없어진 모서리
                s = (w[0] * db[1] - w[1] * db[0]) / det
                t = (w[0] * da[1] - w[1] * da[0]) / det
                if -3 < s < 0.8 * max_gap and -3 < t < 0.8 * max_gap:
                    pairs.append((abs(s) + abs(t), i, j, [a, a + s * da, b]))
    for L, i, j, pts in sorted(pairs, key=lambda p: p[0]):
        if used[i] or used[j]:
            continue
        used[i] = used[j] = True
        cv2.polylines(v, [np.round(np.array(pts)).astype(np.int32)], False, 1, 2)
    for (x, y, dx, dy), u in zip(E, used):
        if not u and extend > 0:
            k = np.arange(3.0, extend + 2.0)
            c = np.clip(np.round(x + k * dx).astype(int), 0, tape.shape[1] - 1)
            r = np.clip(np.round(y + k * dy).astype(int), 0, tape.shape[0] - 1)
            if tape[r, c].any():                                # 다른 줄 옆구리에 가서 닿는 연장은 길을 막는 가짜 벽
                continue
            cv2.line(v, (int(round(x)), int(round(y))), (int(round(x + extend * dx)), int(round(y + extend * dy))), 1, 2)
    if extend > 0:                                              # 화면 끝에서 잘린 줄: 못 본 곳으로 곧게 이어진다고 본다
        for x, y, dx, dy in cut:
            if start and dy > 0.7 and abs(x + X0) < 25 and y > Y1 - 50:   # 출발 직선의 차 옆 줄은 이미 지도에 있다
                continue
            z = np.zeros_like(tape)
            cv2.line(z, (int(round(x)), int(round(y))), (int(round(x + extend * dx)), int(round(y + extend * dy))), 1, 2)
            near = np.zeros_like(tape)
            cv2.circle(near, (int(round(x)), int(round(y))), 6, 1, -1)
            v |= z & ((seen == 0).astype(np.uint8) | near)
    return v


@dataclass
class CorridorOut:
    t: float = 0.0
    seq: int = 0
    seen: bool = False           # 이번 영상에 테이프가 보였나
    path: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))   # 차량 좌표
    length: float = 0.0
    blind_cm: float = 0.0        # 테이프를 못 본 채 지도만 믿고 움직인 양 (회전 1rad = 12cm 로 셈)
    pose: tuple = (0.0, 0.0, 0.0)
    n_tape: int = 0
    k_go: float = 1.0            # 실제 움직임 / 명령 (직진, 회전). 배터리가 약하거나 바퀴가 미끄러지면 1 보다 작다
    k_turn: float = 1.0
    bias: float = 0.0            # 직진 명령 1cm 마다 저절로 도는 각 (rad, 오른쪽 +)
    on_map: bool = False         # 아는 지도 위에서 달리는 중 (racer/mapdrive.py)
    target: tuple = (0.0, 0.0)   # 지금 향해 갈 점 (차량 좌표)


class CorridorTracker:
    """차선 스레드에서만 호출."""

    def __init__(self, cfg, H_ground_to_img, src_size):
        c = cfg["lane"]["corridor"]
        self.w = float(cfg["lane"]["lane_width_cm"])
        self.thr = float(c["blue_min"])
        self.near_free = float(c["start_free_cm"])
        self.ld = float(c["lookahead_cm"])
        self.gap = float(c.get("max_gap_cm", 0.0))
        self.gap_ext = float(c.get("gap_extend_cm", 0.0))
        self.k_go0, self.k_turn0 = float(c.get("k_go_start", 1.0)), float(c.get("k_turn_start", 1.0))
        self.pad, self.open_end = 7, False                         # 테이프 둘레 여유(칸), 길 끝이 아직 못 본 곳으로 이어지나
        self.min_len = 30.0
        self.virtual = None                                        # 끊긴 곳을 이은 가상의 줄 (차량 격자)
        self.src = src_size
        self.own = np.full((src_size[1], src_size[0]), 255, np.uint8)      # 0 = 내 차 부품이 가리는 곳
        for a, b, c1, d in cfg["camera"].get("ignore_boxes") or []:
            self.own[int(b * src_size[1]):int(math.ceil(d * src_size[1])),
                     int(a * src_size[0]):int(math.ceil(c1 * src_size[0]))] = 0
        self.set_homography(H_ground_to_img)
        self.size = 1000
        self.reset()

    def set_homography(self, H):
        y1 = 100.0
        self.be = BirdsEye(H, self.src, (LW, int(y1)), (X0, X1), (0.0, y1))
        self.valid = cv2.erode(self.be.valid, np.ones((5, 5), np.uint8))
        self.valid[: 100 - 92] = 0
        self.valid[self.be.warp(self.own, np.zeros_like(self.valid)) < 250] = 0
        self.bev = np.zeros((self.be.H, self.be.W), np.uint8)

    def reset(self):
        self.E = np.zeros((self.size, self.size), np.float32)      # 테이프 확률
        self.S = np.zeros((self.size, self.size), np.uint8)        # 본 적 있음
        self.x = self.y = 0.5 * self.size                          # 월드 위치 (cm = 칸)
        self.th = 0.0
        self.trail = [(self.x, self.y)]
        self.blind = 0.0
        self.frames = 0
        self.k_turn = self.k_turn0                                 # 실제 회전 / 명령 회전 (달리면서 다시 배운다)
        self.k_go = self.k_go0
        self.bias = 0.0                                            # 직진 명령 1cm 마다 저절로 도는 각 (rad, 오른쪽 +): 한쪽 바퀴가 약하면 0 이 아니다
        self.n_go = self.n_turn = 0                                # 비율을 배운 횟수
        self.win = np.zeros(5)                                     # 배우기 창: 명령 이동·회전, 실제 이동·회전, 프레임 수
        self.St, self.rt, self.Sg, self.rg = np.zeros((2, 2)), np.zeros(2), 0.0, 0.0
        self.last_path = None                                      # 직전 길 (월드)

    # ---------------------------------------------------------------- geometry
    def _l2w(self, y_top):
        """차량 격자(열,행) → 월드 격자 아핀 행렬."""
        c, s = math.cos(self.th), math.sin(self.th)
        # 차량 x = col+0.5+X0, y = y_top-row-0.5 ; 월드 = p + y*(c,s) + x*(-s,c)
        ax, ay = 0.5 + X0, y_top - 0.5
        return np.array([[-s, -c, self.x + ay * c - ax * s], [c, -s, self.y + ay * s + ax * c]])

    def _to_world(self, p, x, y, th):
        c, s = math.cos(th), math.sin(th)
        return x + p[:, 1] * c - p[:, 0] * s, y + p[:, 1] * s + p[:, 0] * c

    # ---------------------------------------------------------------- step
    def tape_mask(self, blue):
        """blue: U-V+128 (uint8, 원본 lores 크기 또는 절반)."""
        if (blue.shape[1], blue.shape[0]) != tuple(self.src):
            blue = cv2.resize(blue, self.src, interpolation=cv2.INTER_LINEAR)
        self.be.warp(blue, self.bev)
        m = ((self.bev > 128 + self.thr) & (self.valid > 0)).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        if n > 1:                                                  # 작은 얼룩 제거
            keep = st[:, cv2.CC_STAT_AREA] >= 15
            keep[0] = False
            m = keep[lab].astype(np.uint8)
        return m

    def process(self, blue, t, ds, dth, seq=0) -> CorridorOut:
        """ds, dth: 직전 영상 이후 명령 기준 이동(cm)·회전(rad)."""
        m = self.tape_mask(blue)
        rows, cols = np.nonzero(m)
        out = CorridorOut(t=t, seq=seq, n_tape=len(rows), seen=len(rows) >= 25)
        self.blind = 0.0 if out.seen else self.blind + abs(ds) + 12.0 * abs(dth)
        out.blind_cm = self.blind if self.frames or out.seen else 1e9
        rds, rdth = ds, dth                                        # 명령 그대로의 이동·회전
        ds, dth = rds * self.k_go, rdth * self.k_turn + rds * self.bias
        th0 = self.th
        mid = th0 + 0.5 * dth
        px, py, pth = self.x + ds * math.cos(mid), self.y + ds * math.sin(mid), th0 + dth
        if out.seen and self.frames > 0:
            pts = np.stack([cols + 0.5 + X0, 100.0 - rows - 0.5], 1)
            u = 1.0 if self.n_go < 20 else 0.0                     # 비율을 아직 모를 때는 예측에서 더 벗어나도 된다
            px, py, pth = self._match(pts, px, py, pth, max(abs(ds), u * abs(rds)), max(abs(dth), 0.5 * abs(rdth)) + 0.02 * u * abs(rds))
        if out.seen and self.frames > 3:
            go = (px - self.x) * math.cos(mid) + (py - self.y) * math.sin(mid)
            self._learn(rds, rdth, go, pth - th0)
        self.x, self.y, self.th = px, py, pth
        if ds < 0:                                                 # 후진: 되돌아온 만큼 지나온 길에서 지운다
            c, s = math.cos(pth), math.sin(pth)
            while len(self.trail) > 1 and (self.trail[-1][0] - px) * c + (self.trail[-1][1] - py) * s > 0:
                self.trail.pop()
        elif math.hypot(px - self.trail[-1][0], py - self.trail[-1][1]) > 1.5:
            self.trail = (self.trail + [(px, py)])[-90:]
        if self.frames == 0 and out.seen:
            self._extend_start(m)
        self._integrate(m)
        if out.seen or self.frames:
            self.frames += 1
        out.path, out.length = self._plan()
        if len(out.path):
            self.last_path = np.stack(self._to_world(out.path, self.x, self.y, self.th), 1)
            out.target = self._target(out.path)
        out.pose = (self.x, self.y, self.th)
        out.k_go = self.k_go if self.n_go >= 12 else max(self.k_go, 0.75)      # 충분히 재기 전에는 세게 돌리지 않는다
        out.k_turn = self.k_turn if self.n_turn >= 8 else max(self.k_turn, 0.4)
        out.bias = self.bias
        return out

    def save_map(self, folder):
        """달리면서 만든 테이프 지도를 남긴다: map.png (위 = 출발 방향, 1칸 = 0.5cm, 초록 = 지나온 길), map.npz."""
        if self.frames < 5:
            return
        im = np.zeros((self.size, self.size, 3), np.uint8)
        im[self.S > 0] = 45
        im[self.E > 0.4] = 255
        for x, y in self.trail:
            cv2.circle(im, (int(x), int(y)), 1, (0, 255, 0), -1)
        r, c = np.nonzero(self.S)
        a, b, d, e = max(0, r.min() - 5), r.max() + 5, max(0, c.min() - 5), c.max() + 5
        view = cv2.rotate(im[a:b, d:e], cv2.ROTATE_90_COUNTERCLOCKWISE)     # 출발 방향(+x)이 위로
        cv2.imwrite(os.path.join(folder, "map.png"), cv2.resize(view, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
        np.savez_compressed(os.path.join(folder, "map.npz"), tape=np.round(self.E * 255).astype(np.uint8), seen=self.S,
                            trail=np.array(self.trail), pose=(self.x, self.y, self.th),
                            ratio=(self.k_go, self.k_turn, self.bias))

    def _learn(self, rds, rdth, go, turn):
        """명령 대비 실제 이동·회전 비율과 좌우 바퀴 차이를 배운다 (배터리·미끄러짐·약한 바퀴).
        바퀴가 늦게 반응하는 것에 속지 않게 몇 프레임씩 묶어서 최소제곱으로 맞춘다."""
        self.win += (rds, rdth, go, turn, 1.0)
        a, w, g, t, n = self.win
        if n < 6:
            return
        self.win = np.zeros(5)
        if abs(a) < 0.5 and abs(w) < 0.05:
            return
        x = np.array([w, a])
        self.St, self.rt = 0.96 * self.St + np.outer(x, x), 0.96 * self.rt + x * t
        P = np.diag([0.01, 9.0])                                   # 처음 어림값을 믿는 정도
        k, b = np.linalg.solve(self.St + P, self.rt + P @ np.array([self.k_turn0, 0.0]))
        self.k_turn, self.bias = min(1.6, max(0.1, float(k))), min(0.04, max(-0.04, float(b)))
        self.n_turn += 6 * (abs(w) >= 0.05)
        if abs(a) >= 0.5:
            self.Sg, self.rg = 0.95 * self.Sg + a * a, 0.95 * self.rg + a * g
            self.k_go = min(1.8, max(0.12, (self.rg + 2.8 * self.k_go0) / (self.Sg + 2.8)))
            self.n_go += 6

    def _extend_start(self, m):
        """출발 자리는 직선이라고 보고, 보이는 두 줄을 카메라에 안 보이는 차 옆·뒤까지 이어 지도에 그린다."""
        rows, cols = np.nonzero(m)
        x, y = cols + 0.5 + X0, 100.0 - rows - 0.5
        vis = np.flatnonzero(self.valid[:, int(-X0)])
        near = 100.0 - vis.max() if len(vis) else self.near_free
        self.near_free = max(self.near_free, near + 6.0)
        got = {}
        for side in (-1, 1):
            k = (x * side > 0.12 * self.w) & (x * side < 1.1 * self.w) & (y < near + 20)
            cnt = np.bincount(rows[k], minlength=m.shape[0])       # 옆으로 뻗은 테이프가 있는 줄은 방향 계산에서 뺀다
            k &= cnt[rows] <= 6
            for lim in (3.0, 2.0, 1.6):
                if k.sum() < 12 or np.ptp(y[k]) < 5:
                    break
                p = np.polyfit(y[k], x[k], 1)
                got[side] = (p, float(np.std(x[k] - np.polyval(p, y[k]))) / np.ptp(y[k]))
                k = (np.abs(x - np.polyval(p, y)) < lim) & (y < near + 30)
        got = {k: v for k, v in got.items() if abs(v[0][0]) < 0.45}
        if not got:
            return
        far = 0.0
        ref = min(got, key=lambda k: got[k][1])                # 더 곧게 보이는 줄의 방향을 두 줄에 같이 쓴다
        m0 = got[ref][0][0]
        lines = [np.array([m0, np.polyval(p, near + 5) - m0 * (near + 5)]) for p, _ in got.values()]
        if len(lines) == 1:                                    # 한 줄만 보이면 차선 폭만큼 떨어진 곳에 나머지 줄
            lines.append(lines[0] - np.array([0.0, ref * self.w * math.hypot(1, m0)]))
            # 보이는 줄이 바깥으로 꺾이면(안쪽 코너) 안 보이는 바깥 벽은 거기서 차선 폭만큼 더 간다.
            # 카메라에 보이는 칸은 바로 뒤 _integrate 가 실제 영상으로 덮어쓰므로 안 보이는 곳에만 남는다
            off = (x - np.polyval(lines[0], y)) * ref
            arm = (off > 5.0) & (off < 16.0) & (y > 15.0)
            if arm.sum() >= 15:
                far = float(np.percentile(y[arm], 20)) + self.w
        for i, p in enumerate(lines):
            q = np.array([[np.polyval(p, v), v] for v in (-20.0, max(near + 3.0, far if i else 0.0))])
            wx, wy = self._to_world(q, self.x, self.y, self.th)
            a, b = [(int(round(u - 0.5)), int(round(v - 0.5))) for u, v in zip(wx, wy)]
            cv2.line(self.E, a, b, 1.0, 2)

    def _roi(self, r=112):
        x0 = int(min(self.size - 2 * r, max(0, self.x - r)))
        y0 = int(min(self.size - 2 * r, max(0, self.y - r)))
        return x0, y0, 2 * r

    def _match(self, pts, x, y, th, ds, dth):
        x0, y0, n = self._roi()
        tape = (self.E[y0:y0 + n, x0:x0 + n] < 0.5).astype(np.uint8)
        if tape.all():
            return x, y, th
        D = cv2.distanceTransform(tape, cv2.DIST_L2, 3)
        seen = self.S[y0:y0 + n, x0:x0 + n]
        if len(pts) > 350:
            pts = pts[:: len(pts) // 350 + 1]
        # 예측에서 벗어나도 되는 정도: 진행 방향, 옆, 각도
        sg = np.array([0.4 + 0.5 * abs(ds), 0.25 + 0.1 * abs(ds) + 4.0 * abs(dth), 0.008 + 0.6 * abs(dth)])
        P = np.diag(6.0 / sg ** 2)
        q = np.zeros(3)                                        # (앞, 옆, 각도) 보정
        for _ in range(5):
            a = th + q[2]
            c, s = math.cos(a), math.sin(a)
            cx, cy = x + q[0] * c - q[1] * s, y + q[0] * s + q[1] * c
            wx, wy = self._to_world(pts, cx, cy, a)
            u, v = wx - x0 - 0.5, wy - y0 - 0.5
            iu, iv = u.astype(np.int32), v.astype(np.int32)
            ok = (iu >= 1) & (iv >= 1) & (iu < n - 2) & (iv < n - 2)
            iu, iv, fu, fv = iu[ok], iv[ok], (u - iu)[ok], (v - iv)[ok]
            d00, d01, d10, d11 = D[iv, iu], D[iv, iu + 1], D[iv + 1, iu], D[iv + 1, iu + 1]
            r = (d00 * (1 - fu) + d01 * fu) * (1 - fv) + (d10 * (1 - fu) + d11 * fu) * fv
            gx = (d01 - d00) * (1 - fv) + (d11 - d10) * fv
            gy = (d10 - d00) * (1 - fu) + (d11 - d01) * fu
            use = (r < 7.0) & (seen[iv, iu] > 0)
            if use.sum() < 20:
                return x, y, th
            wgt = np.where(use, 1.0 / (1.0 + (r / 2.5) ** 2), 0.0)
            pp = pts[ok]
            J = np.stack([gx * c + gy * s, -gx * s + gy * c,
                          gx * (-pp[:, 1] * s - pp[:, 0] * c) + gy * (pp[:, 1] * c - pp[:, 0] * s)], 1)
            A = (J * wgt[:, None]).T @ J + P
            b = -(J * wgt[:, None]).T @ r - P @ q
            dq = np.linalg.solve(A, b)
            q = q + dq
            if abs(dq[0]) + abs(dq[1]) < 0.03 and abs(dq[2]) < 0.001:
                break
        lim = 3.0 * sg
        q = np.clip(q, -lim, lim)
        a = th + q[2]
        return (x + q[0] * math.cos(a) - q[1] * math.sin(a), y + q[0] * math.sin(a) + q[1] * math.cos(a), a)

    def _integrate(self, m):
        x0, y0, n = self._roi()
        M = self._l2w(100.0)
        M[:, 2] -= (x0 + 0.5, y0 + 0.5)
        obs = cv2.warpAffine((m * 255).astype(np.uint8), M, (n, n), flags=cv2.INTER_LINEAR)
        vis = cv2.warpAffine(self.valid, M, (n, n), flags=cv2.INTER_NEAREST) > 0
        E = self.E[y0:y0 + n, x0:x0 + n]
        S = self.S[y0:y0 + n, x0:x0 + n]
        g = np.where(S > 0, 0.3, 1.0).astype(np.float32)
        E[:] = np.where(vis, E + g * (obs * (1 / 255.0) - E), E)
        S[vis] = 1

    # ---------------------------------------------------------------- planning
    def _plan(self):
        self.pad = 7
        best = self._plan_pad()
        if self.open_end:
            return best
        # 막다른 길로 나오면 지도에서 좁게 보이는 출구가 있는지 여유를 줄여 다시 본다.
        # 갑자기 훨씬 길어진 길은 테이프 끝 틈으로 트랙 밖에 새어 나간 것이므로 버린다
        self.pad = 5
        q = self._plan_pad()
        if self.open_end and self.min_len <= q[1] <= best[1] + 35.0:
            return q
        self.pad, self.open_end = 7, False
        return best

    def _plan_pad(self):
        if self.gap <= 0:
            return self._search(0.0, 0.0)
        p, n = self._search(self.gap, self.gap_ext)
        if n < 30.0:                                            # 이은 줄이 진짜 길을 막았을 수 있다 → 덜 잇고 다시
            for g, e in ((self.gap, 0.0), (0.6 * self.w, 0.0)):
                q, m = self._search(g, e)
                if m > max(30.0, 1.5 * n):
                    return q, m
            self._search(self.gap, self.gap_ext)
        return p, n

    def _search(self, gap, ext):
        self.open_end = False
        M = self._l2w(Y1)
        M[:, 2] -= 0.5
        tape = cv2.warpAffine(self.E, M, (LW, LH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP) > 0.4
        seen = cv2.warpAffine(self.S, M, (LW, LH), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)
        free = seen.copy()
        cx, cy = int(-X0), int(Y1)                                  # 차 중심 칸
        if len(self.trail) < 2 or self._dist_from_start() < self.near_free:
            # 출발 때 아직 못 본 차 바로 앞은 비었다고 본다
            r0 = int(Y1 - self.near_free)
            free[r0:cy + 3, cx - 7:cx + 8] = 1
        cv2.circle(free, (cx, cy), 9, 1, -1)
        tape = tape.astype(np.uint8)
        if gap > 0:
            self.virtual = bridge_gaps(tape, seen, gap, ext, self._dist_from_start() < self.near_free)
            tape = tape | self.virtual
        block = cv2.dilate(tape, np.ones((self.pad, self.pad), np.uint8))         # 테이프의 작은 틈은 메운다
        clear = cv2.distanceTransform(1 - tape, cv2.DIST_L2, 3)
        # 지나온 길 막기
        c, s = math.cos(self.th), math.sin(self.th)
        back = 0.0
        prev = (self.x, self.y)
        for tx, ty in reversed(self.trail):
            back += math.hypot(tx - prev[0], ty - prev[1])
            prev = (tx, ty)
            if back < 0.62 * self.w:
                continue
            dx, dy = tx - self.x, ty - self.y
            lx, ly = -dx * s + dy * c, dx * c + dy * s
            rad = int(min(0.6 * self.w, math.hypot(dx, dy) - 6.0))  # 제자리에서 돌거나 후진한 뒤 내 자리까지 막지 않게
            if rad > 0:
                cv2.circle(block, (int(lx - X0), int(Y1 - ly)), rad, 1, -1)
            if back > 60:
                break
        cv2.circle(block, (cx, cy), 4, 0, -1)
        go = ((free > 0) & (block == 0)).astype(np.uint8)
        if self._dist_from_start() < 0.62 * self.w:
            go[cy + 4:] = 0                                         # 출발 직후에는 뒤로 가지 않는다
        front = np.zeros((LH, LW), np.uint8)
        front[cy, cx] = 1
        front = cv2.dilate(front, K3, iterations=3) & go
        if not front.any() and self.last_path is not None:          # 테이프를 밟고 있으면 직전 길 쪽에서 다시 시작
            d = self.last_path - (self.x, self.y)
            d = d[np.hypot(*d.T) < 18]
            for lx, ly in zip(-d[:, 0] * s + d[:, 1] * c, d[:, 0] * c + d[:, 1] * s):
                cv2.circle(front, (int(lx - X0), int(Y1 - ly)), 3, 1, -1)
            front &= go
        self.clear = clear
        level = np.zeros((LH, LW), np.int16)
        left = go.copy()
        left[front > 0] = 0
        level[front > 0] = 1
        k = 1
        while k < 260:
            front = cv2.dilate(front, CROSS if k & 1 else K3) & left   # 십자/사각 번갈아 = 거의 원형 거리
            if not cv2.countNonZero(front):
                break
            k += 1
            level[front > 0] = k
            left &= 1 - front
        if k < 6:
            return np.zeros((0, 2)), 0.0
        # 막다른 구석보다, 아직 못 본 곳으로 이어지는 칸(= 길이 계속되는 쪽)을 목표로 한다
        open_ = ((free == 0) & (block == 0)).astype(np.uint8)
        edge = (cv2.dilate(open_, K3, iterations=2) > 0) & (level >= max(20, int(0.6 * k)))
        self.open_end = bool(edge.any())
        if self.open_end:
            k = int(level[edge].max())
            rr, cc = np.nonzero(edge & (level == k))
        else:
            rr, cc = np.nonzero(level == k)
        j = int(np.argmax(clear[rr, cc]))
        r, q = int(rr[j]), int(cc[j])
        path = [(r, q)]
        while level[r, q] > 1:                                      # 여유가 가장 큰 칸으로 되짚어 온다
            a, b = max(0, r - 1), max(0, q - 1)
            L = level[a:r + 2, b:q + 2]
            C = np.where((L > 0) & (L < level[r, q]), np.minimum(clear[a:r + 2, b:q + 2], 0.5 * self.w), -1.0)
            i = int(np.argmax(C))
            r, q = a + i // L.shape[1], b + i % L.shape[1]
            path.append((r, q))
        p = np.array(path[::-1], float)
        p = np.stack([p[:, 1] + 0.5 + X0, Y1 - p[:, 0] - 0.5], 1)
        p[0] = 0.0
        if len(p) > 9:                                              # 지그재그 펴기
            ker = np.ones(7) / 7
            q2 = np.pad(p, ((3, 3), (0, 0)), mode="edge")
            p = np.stack([np.convolve(q2[:, i], ker, "valid") for i in (0, 1)], 1)
        return p, float(np.hypot(*np.diff(p, axis=0).T).sum())

    def _target(self, p):
        """길 위 lookahead 지점. 곧장 가면 테이프를 밟는 꺾임에서는 밟지 않을 만큼 가까운 점."""
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
        f = np.linspace(0.25, 1.0, 10)
        ld = self.ld
        while True:
            t = np.array([np.interp(ld, s, p[:, 0]), np.interp(ld, s, p[:, 1])])
            c = np.clip((f * t[0] - X0).astype(int), 0, LW - 1)
            r = np.clip((Y1 - f * t[1]).astype(int), 0, LH - 1)
            if ld <= 9.0 or self.clear[r, c].min() >= 0.3 * self.w:
                return float(t[0]), float(t[1])
            ld -= 1.5

    def _dist_from_start(self):
        t = self.trail
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(t[-60:-1], t[-59:])) if len(t) > 1 else 0.0


class CorridorDriver:
    """제어 스레드: 길 → (전진 속도, 좌우 속도차)."""

    def __init__(self, cfg):
        c = cfg["lane"]["corridor"]
        self.v = float(c["speed"])
        self.v_slow = float(c["slow_speed"])
        self.ld = float(c["lookahead_cm"])
        self.pivot_on = math.radians(float(c["pivot_on_deg"]))
        self.pivot_off = math.radians(float(c["pivot_off_deg"]))
        self.rate = math.radians(float(c["pivot_dps"]))
        self.hold = float(cfg["lane"]["hold_time_s"])
        self.max_blind = float(c["max_blind_cm"])
        self.min_path = float(c["min_path_cm"])
        self.B = float(cfg["vehicle"].get("track_width_eff_cm", 20.0))
        self.dmax = float(cfg["vehicle"].get("diff_max_ratio", 0.9))
        self.tries = int(c.get("recover_tries", 0))            # 길을 놓쳤을 때 후진·둘러보기 횟수 (0 = 끔)
        self.boost_max = float(c.get("boost_max", 1.0))        # 바퀴 명령을 최대 몇 배까지 키우나 (1 = 끔)
        self.reset_recover()
        self.pivoting = False
        self.side = 0
        self.why = "wait"
        self.target = (0.0, 0.0)

    def reset_recover(self):
        self.moved = 0.0                                        # 마지막으로 길을 잃은 뒤 제대로 달린 시간
        self.n_try, self.phase, self.t_ph, self.t_bad, self.t_last = 0, None, 0.0, None, None

    def _recover(self, out, now):
        """길이 안 보일 때: 0.5초 기다림 → 10cm 후진 → 왼쪽·오른쪽 둘러보기. 길이 다시 보이면 바로 끝낸다."""
        good = out.length >= max(28.0, 2 * self.min_path) and out.blind_cm <= self.max_blind
        if self.phase in ("back", "left", "right", "wait") and good and now - self.t_ph > 0.25:
            self.phase = None
            return None
        if self.phase is None:
            if self.n_try >= self.tries:
                return None
            self.n_try += 1
            self.phase, self.t_ph = "back", now
            self.first = -1 if self.n_try % 2 else 1
        el = now - self.t_ph
        if self.phase == "back":
            if el < 0.7:
                return -15.0, 0.0, 0.0
            self.phase, self.t_ph, el = "left", now, 0.0
        turn = math.radians(35.0) / (0.8 * self.rate)
        if self.phase == "left":                                # 먼저 한쪽으로 35도
            if el < turn:
                w = self.first * 0.8 * self.rate
                return 0.0, -w * self.B / 2, w
            self.phase, self.t_ph, el = "right", now, 0.0
        if self.phase == "right":                               # 반대쪽으로 70도
            if el < 2 * turn:
                w = -self.first * 0.8 * self.rate
                return 0.0, -w * self.B / 2, w
            self.phase, self.t_ph, el = "wait", now, 0.0
        if el < 0.4:
            return 0.0, 0.0, 0.0
        self.phase = None
        return self._recover(out, now) if self.n_try < self.tries else None

    def step(self, out: CorridorOut | None, now):
        if self.tries <= 0 or out is None or now - out.t > self.hold:
            return self._step(out, now)
        dt = 0.0 if self.t_last is None else min(0.1, now - self.t_last)
        self.t_last = now
        r = self._step(out, now) if self.phase is None else (0.0, 0.0, 0.0)
        bad = self.phase is not None or self.why in ("end", "lost")
        if not bad:
            self.t_bad = None
            self.moved += dt
            if self.moved > 3.0:                                # 3초 넘게 잘 달렸으면 횟수를 다시 채운다
                self.n_try = 0
            return r
        if self.t_bad is None:
            self.t_bad = now
        if self.phase is None and (now - self.t_bad < 0.5 or (self.moved < 0.3 and self.n_try == 0)):
            return r                                            # 출발도 못 한 상태에서는 움직이지 않는다
        z = self._recover(out, now)
        if z is None:
            self.t_bad = None if self.phase is None and self.n_try < self.tries else self.t_bad
            self.moved = min(self.moved, 0.5)
            return self._step(out, now)
        self.pivoting = False
        self.why = "recover"
        return z

    @staticmethod
    def _gain(k):
        return max(1.0, float(np.interp(k, (0.6, 0.75), (0.95, 0.75))) / max(k, 0.1))

    def boost(self, out, v, d):
        """덜 움직인 만큼 바퀴를 더 세게: 화면으로 잰 실제/명령 비율로 키운다. 75% 넘게 움직이면 그대로 둔다. 반환 (v, d, w)."""
        if out is not None and self.boost_max > 1.0:
            v *= min(self.boost_max, self._gain(out.k_go))
            lim = self.dmax * abs(v) if self.why == "drive" else 1e9
            d *= min(self.boost_max, self._gain(out.k_turn))
            d += 0.5 * self.B * out.bias * v / max(out.k_turn, 0.15)       # 약한 쪽으로 휘는 만큼 미리 반대로
            d = max(-lim, min(lim, d))
        return v, d, -2 * d / self.B

    def _step(self, out: CorridorOut | None, now):
        """반환 (v, d, w): d = 좌우 속도차(cm/s, +면 왼쪽으로 돎), w = 회전율(rad/s, 오른쪽 +)."""
        if out is None or now - out.t > self.hold or out.blind_cm > self.max_blind:
            self.pivoting, self.why = False, "lost"
            return 0.0, 0.0, 0.0
        if out.length < self.min_path:
            self.pivoting, self.why = False, "end"
            return 0.0, 0.0, 0.0
        p = out.path
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
        tx, ty = self.target = out.target
        a = math.atan2(tx, ty)
        if self.pivoting:
            if abs(a) < self.pivot_off or a * self.side < 0:
                self.pivoting = False
        elif abs(a) > self.pivot_on:
            self.pivoting, self.side = True, (1 if a > 0 else -1)
        if self.pivoting:
            self.why = "pivot"
            w = self.side * self.rate
            return 0.0, -w * self.B / 2, w
        self.why = "drive"
        L2 = max(tx * tx + ty * ty, 25.0)
        k = 2.0 * tx / L2
        # 앞에서 꺾이면 미리 늦춘다
        far = (float(np.interp(2.0 * self.ld, s, p[:, i])) for i in (0, 1))
        fx, fy = far
        bend = abs(math.atan2(fx - tx, fy - ty)) if s[-1] > 1.3 * self.ld else 1.0
        v = self.v_slow + (self.v - self.v_slow) * max(0.0, 1.0 - max(bend, 2 * abs(a)) / 0.8)
        d = -v * k * self.B / 2
        lim = self.dmax * v
        d = max(-lim, min(lim, d))
        return v, d, -2 * d / self.B


def _trace(m, own=None, edges=False):
    """영상 맨 아래쪽에서 시작해 테이프 한 줄의 가운데 점을 위로 따라간다. 꺾이거나 끊기면 멈춘다. 반환 (N,2) u,v"""
    h, w = m.shape

    def cut(v, a, b):                               # 내 차 부품에 가려 잘린 줄
        return own is not None and (own[v, max(0, a - 1)] == 0 or own[v, min(w - 1, b)] == 0)
    pts, width, u, du, miss = [], None, None, 0.0, 0
    for v in range(h - 1, 0, -1):
        e = np.flatnonzero(np.diff(np.concatenate([[0], m[v], [0]]).astype(np.int8)))
        runs = [(e[i], e[i + 1]) for i in range(0, len(e), 2) if e[i + 1] - e[i] >= 2]
        if u is None:
            c = [(a, b) for a, b in runs if a > 0 and b < w and b - a < 0.35 * w and not cut(v, a, b)]
            if not c:
                continue
            a, b = min(c, key=lambda r: abs(0.5 * (r[0] + r[1]) - 0.5 * w))
        else:
            c = [(a, b) for a, b in runs if a - 3 <= u + du <= b + 3]
            if not c:
                miss += 1
                if miss > 3:
                    if len(pts) >= 10:
                        break
                    pts, width, u, du, miss = [], None, None, 0.0, 0
                continue
            a, b = c[0]
            if b - a > 1.45 * width + 3:            # 가로 테이프를 만남
                if len(pts) >= 10:
                    break
                pts, width, u, du, miss = [], None, None, 0.0, 0
                continue
        if a == 0 or b == w or cut(v, a, b):                        # 화면 옆에서 잘린 부분은 가운데를 알 수 없다
            if len(pts) >= 10:
                break
            pts, width, u, du, miss = [], None, None, 0.0, 0        # 화면 옆에서 잘린 울퉁불퉁한 끝을 잡은 것 → 위에서 다시 시작
            continue
        n = 0.5 * (a + b)
        if u is not None:
            du = 0.8 * du + 0.2 * (n - u)
        u, miss = n, 0
        width = b - a if width is None else 0.9 * width + 0.1 * (b - a)
        pts.append((n, v + 0.5, a, b) if edges else (n, v + 0.5))
    return np.array(pts)


def fit_camera_tilt(blue, cam, size, lane_w, thr, own=None):
    """직선 차로에 놓인 상태에서 두 줄이 나란하고 폭이 맞도록 카메라 기울기(pitch)와 옆 기울기(roll)를 찾는다.
    반환 (pitch_deg, roll_deg, 오차 cm) 또는 None (두 줄이 충분히 안 보임)."""
    from .lane.birdseye import ground_to_image_h
    if (blue.shape[1], blue.shape[0]) != tuple(size):
        blue = cv2.resize(blue, tuple(size), interpolation=cv2.INTER_LINEAR)
    m = (blue > 128 + thr).astype(np.uint8)
    if own is not None:
        m[own == 0] = 0
    n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    keep = st[:, cv2.CC_STAT_AREA] >= 80
    keep[0] = False
    m = keep[lab].astype(np.uint8)
    lines = []
    for _ in range(6):                               # 아래에서부터 곧은 줄 두 개를 찾는다
        q = _trace(m, own)
        if not len(q):
            break
        lab = cv2.connectedComponents(m, connectivity=8)[1]
        m[lab == lab[int(q[0, 1]), int(q[0, 0])]] = 0
        while len(q) >= 14:                          # 곧은 부분만 남을 때까지 위에서부터 줄인다
            p = np.polyfit(q[:, 1], q[:, 0], 1)
            if np.std(q[:, 0] - np.polyval(p, q[:, 1])) < 0.8:
                break
            q = q[: int(0.92 * len(q))]
        if len(q) < 14:
            continue
        q = q[: max(14, int(0.92 * len(q)))]
        p = np.polyfit(q[:, 1], q[:, 0], 1)
        lines.append([(np.polyval(p, v), v, 1.0) for v in (q[0, 1], q[-1, 1])])
        if len(lines) == 2:
            break
    if len(lines) < 2:
        return None
    ends = sorted(lines, key=lambda e: e[1][0])
    P = np.array(ends[0] + ends[1]).T                # 왼쪽 가까운/먼, 오른쪽 가까운/먼
    if P[0, 2] - P[0, 0] < 0.15 * size[0]:
        return None

    def cost(pitch, roll):
        g = np.linalg.inv(ground_to_image_h(dict(cam, pitch_deg=pitch, roll_deg=roll), size)) @ P
        if not (np.sign(g[2]) == np.sign(g[2, 0])).all():
            return 1e9, 1e9
        x, y = g[0] / g[2], g[1] / g[2]
        if (y < 0).any() or (y > 250).any():
            return 1e9, 1e9
        a, b = (x[1] - x[0]) / (y[1] - y[0]), (x[3] - x[2]) / (y[3] - y[2])
        ym = [max(y[0], y[2]), min(y[1], y[3])]
        cs = 1.0 / math.hypot(1.0, 0.5 * (a + b))
        e = [(x[2] + b * (v - y[2]) - x[0] - a * (v - y[0])) * cs - lane_w for v in ym]
        r = math.sqrt(0.5 * (e[0] ** 2 + e[1] ** 2))
        return r * r / 0.25 + (roll / 4.0) ** 2, r

    best = (1e8, 0.0, 0.0, 0.0)
    for step, span in ((2.0, None), (0.5, 2.0), (0.1, 0.5)):
        ps = np.arange(6, 60.1, step) if span is None else best[1] + np.arange(-span, span + .01, step)
        rs = np.arange(-10, 10.1, step) if span is None else best[2] + np.arange(-span, span + .01, step)
        for p in ps:
            for r in rs:
                e, w = cost(p, r)
                if e < best[0]:
                    best = (e, float(p), float(r), w)
    if best[0] >= 1e8:
        return None
    g = np.linalg.inv(ground_to_image_h(dict(cam, pitch_deg=best[1], roll_deg=best[2], yaw_deg=0.0), size)) @ P
    x, y = g[0] / g[2], g[1] / g[2]
    d = np.array([x[1] + x[3] - x[0] - x[2], y[1] + y[3] - y[0] - y[2]])
    d /= np.hypot(*d)
    c = np.array([float(cam.get("x_offset_cm", 0.0)), float(cam["y_from_rear_axle_cm"])])
    lat = [d[1] * (x[i] - c[0]) - d[0] * (y[i] - c[1]) for i in (0, 2)]
    return best[1], best[2], best[3], -math.degrees(math.atan2(d[0], d[1])), 0.5 * (lat[0] + lat[1])


def fit_camera_one_line(blue, cam, size, thr, own=None, corner_deg=90.0):
    """한 줄만 보일 때: 그 줄이 corner_deg 만큼 꺾이는 것(90 = 직각)과 테이프 굵기가 일정한 것을 이용해 카메라 각도를 찾는다.
    차가 출발 직선과 나란히 놓였다고 보고, 줄이 비스듬하게 보이는 만큼은 카메라가 옆을 본 것(yaw)으로 친다.
    반환 (pitch_deg, roll_deg, 오차, yaw_deg, 테이프 굵기 cm, 카메라에서 줄까지 옆 거리 cm) 또는 None."""
    from .lane.birdseye import ground_to_image_h
    if (blue.shape[1], blue.shape[0]) != tuple(size):
        blue = cv2.resize(blue, tuple(size), interpolation=cv2.INTER_LINEAR)
    m = (blue > 128 + thr).astype(np.uint8)
    if own is not None:
        m[own == 0] = 0
    q = _trace(m, own, edges=True)
    if len(q) < 30:
        return None
    lab = cv2.connectedComponents(m, connectivity=8)[1]
    comp = lab == lab[int(q[0, 1]), int(q[0, 0])]
    while len(q) >= 30:
        p = np.polyfit(q[:, 1], q[:, 0], 1)
        if np.std(q[:, 0] - np.polyval(p, q[:, 1])) < 0.8:
            break
        q = q[: int(0.92 * len(q))]
    if len(q) < 30:
        return None
    q = q[: max(30, int(0.92 * len(q)))]
    ea, eb = np.polyfit(q[:, 1], q[:, 2], 1), np.polyfit(q[:, 1], q[:, 3], 1)
    v0, v1 = q[0, 1], q[-1, 1]
    P = np.array([(np.polyval(e, v), v, 1.0) for e in (ea, eb) for v in (v0, v1)]).T    # 왼쪽 가장자리 가까운/먼, 오른쪽
    rows, cols = np.nonzero(comp[: int(v1) + 1])
    if len(rows) < 60:
        return None
    k = max(1, len(rows) // 1500)
    A = np.stack([cols[::k] + 0.5, rows[::k] + 0.5, np.ones(len(rows[::k]))])
    base = dict(cam, yaw_deg=0.0)

    def solve(pitch, roll):
        Hi = np.linalg.inv(ground_to_image_h(dict(base, pitch_deg=pitch, roll_deg=roll), size))
        g, h = Hi @ P, Hi @ A
        sg = np.sign(g[2, 0])
        if not (np.sign(g[2]) == sg).all():
            return None
        x, y = g[0] / g[2], g[1] / g[2]
        d = np.array([x[1] + x[3] - x[0] - x[2], y[1] + y[3] - y[0] - y[2]])
        d /= np.hypot(*d) + 1e-9
        r = np.array([d[1], -d[0]])                         # 줄의 오른쪽 방향
        w0, w1 = r @ (x[2] - x[0], y[2] - y[0]), r @ (x[3] - x[1], y[3] - y[1])
        tw = 0.5 * (w0 + w1)
        if d[1] < 0.5 or min(w0, w1) < 1.0 or tw > 8.0:
            return None
        ok = np.sign(h[2]) == sg
        gx, gy = h[0, ok] / h[2, ok] - 0.5 * (x[0] + x[2]), h[1, ok] / h[2, ok] - 0.5 * (y[0] + y[2])
        lat, lon = gx * r[0] + gy * r[1], gx * d[0] + gy * d[1]
        side = 1.0 if np.median(lat) >= 0 else -1.0
        lat = lat * side
        use = (lat > 1.3 * tw) & (lat < 1.3 * tw + 22) & (lon < 150)
        if use.sum() < 40:
            return None
        b = ((lat[use] - 1.3 * tw) / 1.5).astype(int)
        n = np.bincount(b)
        good = np.flatnonzero(n >= 4)
        if len(good) < 5:
            return None
        lonu = lon[use]
        c = np.array([0.5 * (lonu[b == i].min() + lonu[b == i].max()) for i in good])
        ext = np.array([np.ptp(lonu[b == i]) for i in good])
        g2 = ext > 0.6 * np.median(ext)                     # 화면 끝에서 비스듬히 잘린 칸은 뺀다
        if g2.sum() < 5:
            return None
        sl = np.polyfit(good[g2] * 1.5, c[g2], 1)[0]
        ang = math.degrees(math.atan(sl))                   # 직각에서 벗어난 정도
        e = ((w1 / w0 - 1.0) / 0.08) ** 2 + ((ang - (90.0 - corner_deg)) / 3.0) ** 2 + (roll / 4.0) ** 2
        yaw = -math.degrees(math.atan2(d[0], d[1]))
        # 차가 줄과 나란할 때 카메라에서 줄 가운데까지의 옆 거리 (+오른쪽)
        cx, cy = float(cam.get("x_offset_cm", 0.0)), float(cam["y_from_rear_axle_cm"])
        lat0 = r @ (0.25 * x.sum() - cx, 0.25 * y.sum() - cy)
        return e, yaw, tw, lat0

    best = None
    for step, span in ((3.0, None), (1.0, 3.0), (0.25, 1.0)):
        ps = np.arange(8, 60.1, step) if span is None else best[1] + np.arange(-span, span + .01, step)
        rs = np.arange(-9, 9.1, step) if span is None else best[2] + np.arange(-span, span + .01, step)
        for p in ps:
            for r in rs:
                z = solve(p, r)
                if z and (best is None or z[0] < best[0]):
                    best = (z[0], float(p), float(r), z[1], z[2], float(z[3]))
        if best is None:
            return None
    if abs(best[3]) > 30:                                   # 이만큼 틀어져 있으면 차를 잘못 놓은 것
        return None
    return best[1], best[2], best[0], best[3], best[4], best[5]
