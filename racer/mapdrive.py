"""아는 트랙 지도 위에서 내 위치를 찾고, 가운데 검은 점선을 이은 길을 따라 부드럽게 달린다.

지도(racer/maps/*.npz)는 2026-12-28 트랙 영상을 위에서 본 모양으로 펴서 만들었다: 파란 테이프, 검은 점선, 점선을 둥글게 이은 길.
- 위치: 화면의 파란 테이프를 지도에 맞춘다. 지도를 달리며 새로 만들지 않으므로 오래 달려도 꼬이지 않는다.
- 길: 검은 점선을 이은 닫힌 곡선. 화면에 점선이 보이면 그쪽으로 조금(최대 2cm) 더 붙는다.
- 지도와 화면이 안 맞으면(다른 트랙, 엉뚱한 자리) 예전 방식(corridor.py)으로 달린다."""
from __future__ import annotations

import math
import os

import cv2
import numpy as np

from .corridor import CorridorDriver, CorridorOut, CorridorTracker
from .lane.birdseye import ground_to_image_h

_wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi


class TrackMap:
    def __init__(self, path, size=1000):
        z = np.load(path)
        k = float(z["px_per_cm"])
        t = z["tape"]
        h, w = int(math.ceil(t.shape[0] / k)), int(math.ceil(t.shape[1] / k))
        self.off = np.array([(size - w) // 2, (size - h) // 2], float)
        fine = np.zeros((int(h * k), int(w * k)), np.uint8)
        fine[: t.shape[0], : t.shape[1]] = t
        self.tape = np.zeros((size, size), np.float32)
        ox, oy = self.off.astype(int)
        self.tape[oy:oy + h, ox:ox + w] = cv2.resize(fine, (w, h), interpolation=cv2.INTER_AREA) / 255.0
        big = np.zeros((size * 2, size * 2), np.uint8)
        big[2 * oy:2 * (oy + h), 2 * ox:2 * (ox + w)] = cv2.resize(fine, (2 * w, 2 * h), interpolation=cv2.INTER_AREA)
        D = cv2.distanceTransform((big < 110).astype(np.uint8), cv2.DIST_L2, 5) * 0.5
        self.D = cv2.resize(D, (size, size), interpolation=cv2.INTER_AREA).astype(np.float32)   # 테이프까지 거리 (cm)
        # 트랙 바깥(바닥 타일·벽의 푸른 얼룩)은 세지 않는다
        out = np.full((size, size), 255, np.uint8)
        cv2.fillPoly(out, [np.round(z["outer"] + self.off).astype(np.int32)], 0)
        self.outside = cv2.distanceTransform(out, cv2.DIST_L2, 5) > 4.0
        self.cost = np.where(self.outside, 2.0, np.minimum(self.D, 7.0)).astype(np.float32)
        r, c = np.nonzero(self.tape > 0.5)
        self.tape_pts = np.stack([c + 0.5, r + 0.5], 1).astype(np.float32)[::3]
        line = z["line"].astype(float) + self.off
        self.ds = 1.0
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(np.vstack([line, line[:1]]), axis=0).T))]
        self.n = int(round(s[-1]))
        q = np.arange(self.n) * s[-1] / self.n
        cl = np.vstack([line, line[:1]])
        self.line = np.stack([np.interp(q, s, cl[:, i]) for i in (0, 1)], 1)
        d = np.roll(self.line, -2, 0) - np.roll(self.line, 2, 0)
        self.head = np.arctan2(d[:, 1], d[:, 0])
        self.box = (ox - 4, oy - 4, ox + w + 4, oy + h + 4)


    def straight(self, i, th, span=26):
        """i 둘레에서 가장 곧은 곳의 방향. 차는 코너 바로 앞뒤에서도 직선에 나란히 놓이므로 둥글린 길의 방향을 쓰면 안 된다."""
        k = (i + np.arange(-span, span + 1)) % self.n
        b = np.array([np.abs(_wrap(self.head[(j + np.arange(-6, 7)) % self.n] - self.head[j])).max() for j in k])
        b = b + 0.004 * np.abs(np.arange(-span, span + 1))
        k = k[b <= max(0.12, float(b.min()) + 0.02)]            # 곧은 곳들 중 지금 차 방향과 가장 가까운 것 (코너 앞뒤로 두 직선이 있다)
        e = _wrap(self.head[k] - th)
        e = np.abs(np.where(np.abs(e) > math.pi / 2, _wrap(e + math.pi), e))
        return float(self.head[k[int(np.argmin(e))]])


class MapTracker(CorridorTracker):
    """CorridorTracker 와 같은 자리에 끼워 쓴다. mode = 'map' (지도 위 주행) | 'free' (예전 방식)."""

    def __init__(self, cfg, H, src, path):
        self.map = TrackMap(path)
        self.mode, self.good, self.bad_t = "free", False, 0.0
        self.ok = None                       # 마지막으로 확실했던 (자세, 카메라 숙임)
        self.pose0 = None                    # 출발 전 찾은 자리 (reset 을 견딤)
        self.dirn = 1                        # 길을 도는 방향 (+1 = 지도 순서)
        self.dr = self.dr_ = self.dr_best = 0.0   # 옆 기울기 보정 (출발 전에 맞춘 뒤 고정)
        self.dp = 0.0                        # 달리는 중 카메라가 까딱인 각 (도)
        self.cam = None
        self.fit = None                      # 마지막 위치 찾기 결과 (맞은 비율, 오차 cm)
        self._t = 0.0
        super().__init__(cfg, H, src)
        c = cfg["lane"]["corridor"].get("map") or {}
        self.min_in = float(c.get("min_match", 0.72))
        self.dash_max = float(c.get("dash_max_cm", 2.0))
        self.camcfg = cfg["camera"]
        self.home = c.get("start_cm")          # 평소 출발하는 자리 (길을 따라 잰 cm). 비슷하게 생긴 곳이 여럿일 때 여기를 고른다
        self.moving = False

    # ---------------------------------------------------------------- camera
    def set_homography(self, H):
        super().set_homography(H)
        self.Hi = {}
        self.wmap = {}

    def _hinv(self, dp, dr=0.0):
        """카메라가 dp 도 더 숙고 dr 도 더 옆으로 기울었을 때 화면(lores) → 지면 행렬."""
        k = (round(dp * 20), round(dr * 20))
        if k not in self.Hi:
            if len(self.Hi) > 400:
                self.Hi.clear()
            cam = dict(self.camcfg, pitch_deg=float(self.camcfg["pitch_deg"]) + k[0] / 20.0, roll_deg=float(self.camcfg.get("roll_deg", 0.0)) + k[1] / 20.0)
            M = np.linalg.inv(ground_to_image_h(cam, self.src))
            g = M @ np.array([self.src[0] / 2, self.src[1] - 1.0, 1.0])
            self.Hi[k] = M * np.sign(g[2])
        return self.Hi[k]

    def _pixels(self, blue, n=200, far=95.0):
        """파란 픽셀을 지면에서 고르게 n 개쯤 뽑는다 → lores 화면 좌표 (3,N)."""
        h, w = blue.shape
        if far not in self.wmap:
            sx, sy = self.src[0] / w, self.src[1] / h
            u, v = np.meshgrid((np.arange(w) + 0.5) * sx, (np.arange(h) + 0.5) * sy)
            g = np.tensordot(self._hinv(0.0), np.stack([u, v, np.ones_like(u)]), 1)
            z = np.where(g[2] > 1e-6, g[2], np.nan)
            x, y = g[0] / z, g[1] / z
            area = np.abs(np.gradient(y, axis=0) * np.gradient(x, axis=1))
            ok = (y > 5) & (y < far) & (np.abs(x) < 0.8 * far) & np.isfinite(area)
            own = cv2.resize(self.own, (w, h), interpolation=cv2.INTER_NEAREST) > 0
            self.wmap[far] = np.where(ok & own, np.sqrt(np.nan_to_num(np.clip(area, 0, 4.0))), 0.0).astype(np.float32)
            self.uv = np.stack([u, v, np.ones_like(u)]).reshape(3, -1)
        m = (blue > 128 + self.thr).astype(np.uint8)
        n_, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        ok = st[:, cv2.CC_STAT_AREA] >= 10                       # 반짝이는 점 제거
        ok[0] = False
        k = np.flatnonzero(ok[lab].ravel() & (self.wmap[far].ravel() > 0))
        if len(k) < 25:
            return None
        c = np.cumsum(self.wmap[far].ravel()[k])
        i = np.unique(np.searchsorted(c, (np.arange(n) + 0.5) * c[-1] / n))
        return self.uv[:, k[np.minimum(i, len(k) - 1)]]

    def _ground(self, uv, dp):
        g = self._hinv(dp, self.dr) @ uv
        z = np.maximum(g[2], 1e-6)
        p = np.stack([g[0] / z, g[1] / z], 1)
        return p[(p[:, 1] > 3) & (p[:, 1] < 150) & (np.abs(p[:, 0]) < 110) & (g[2] > 1e-6)]

    # ---------------------------------------------------------------- matching
    def _score(self, P, X):
        """자세 여러 개 X (K,3) 의 평균 잘린 거리 (K,)."""
        c, s = np.cos(X[:, 2:3]), np.sin(X[:, 2:3])
        wx = X[:, 0:1] + P[None, :, 1] * c - P[None, :, 0] * s
        wy = X[:, 1:2] + P[None, :, 1] * s + P[None, :, 0] * c
        iu, iv = np.clip(wx.astype(np.int32), 0, self.size - 1), np.clip(wy.astype(np.int32), 0, self.size - 1)
        return self.map.cost[iv, iu].mean(1)

    def _refine(self, uv, x, sg, it=6, pitch=True, dp=0.0, far=100.0):
        """가우스-뉴턴: (앞, 옆, 방향, 카메라 숙임) 보정. 반환 (자세, dp, 맞은 비율, 오차)."""
        D = self.map.D
        x = np.array(x, float)
        dr, roll = self.dr, len(sg) == 5                         # sg 가 5개면 옆 기울기도 맞춘다 (결과는 self.dr_)
        x0, dp0, dr0 = x.copy(), dp, dr
        Pr = np.diag(4.0 / np.array(sg) ** 2)
        inl, err = 0.0, 9.0
        for j in range(it):
            a = self._hinv(dp, dr) @ uv
            ok = a[2] > 1e-6
            p = (a[:2, ok] / a[2, ok]).T
            q = p[:, 1] < far
            p = p[q]
            if len(p) < 20:
                return x, dp, 0.0, 9.0
            c, s = math.cos(x[2]), math.sin(x[2])
            u, v = x[0] + p[:, 1] * c - p[:, 0] * s - 0.5, x[1] + p[:, 1] * s + p[:, 0] * c - 0.5
            iu, iv = np.clip(u.astype(np.int32), 1, self.size - 3), np.clip(v.astype(np.int32), 1, self.size - 3)
            fu, fv = np.clip(u - iu, 0, 1), np.clip(v - iv, 0, 1)
            d00, d01, d10, d11 = D[iv, iu], D[iv, iu + 1], D[iv + 1, iu], D[iv + 1, iu + 1]
            r = (d00 * (1 - fu) + d01 * fu) * (1 - fv) + (d10 * (1 - fu) + d11 * fu) * fv
            tol = 1.0 + 0.012 * p[:, 1]                          # 먼 점은 각도 오차가 커서 너그럽게
            good = r < 2.2 * tol
            cnt = ~self.map.outside[iv, iu]
            nc = int(cnt.sum())
            if nc < 20 or nc < 0.35 * len(p):
                return x, dp, 0.0, 9.0
            inl, err = float(good[cnt].mean()), float(np.minimum(r[cnt], 7).mean())
            self.frac = float((good & cnt).mean())               # 화면의 파란 점 전체 중 지도로 설명되는 비율
            if j == it - 1:
                break
            gx = (d01 - d00) * (1 - fv) + (d11 - d10) * fv
            gy = (d10 - d00) * (1 - fu) + (d11 - d01) * fu
            w = np.where((r < 9.0) & cnt, 1.0 / (1.0 + (r / (1.5 * tol)) ** 2), 0.0) / tol
            J = [gx * c + gy * s, -gx * s + gy * c,
                 gx * (-p[:, 1] * s - p[:, 0] * c) + gy * (p[:, 1] * c - p[:, 0] * s)]
            if pitch:
                b = self._hinv(dp + 0.5, dr) @ uv
                e = ((b[:2, ok] / np.maximum(b[2, ok], 1e-6)).T[q] - p) / 0.5
                J.append(gx * (e[:, 1] * c - e[:, 0] * s) + gy * (e[:, 1] * s + e[:, 0] * c))
            if roll:
                b = self._hinv(dp, dr + 0.5) @ uv
                e = ((b[:2, ok] / np.maximum(b[2, ok], 1e-6)).T[q] - p) / 0.5
                J.append(gx * (e[:, 1] * c - e[:, 0] * s) + gy * (e[:, 1] * s + e[:, 0] * c))
            J = np.stack(J, 1)
            m = J.shape[1]
            dx = x - x0
            e0 = np.array([dx[0] * c + dx[1] * s, -dx[0] * s + dx[1] * c, _wrap(dx[2]), dp - dp0, dr - dr0])[:m]
            A = (J * w[:, None]).T @ J + Pr[:m, :m]
            q_ = np.linalg.solve(A, -(J * w[:, None]).T @ r - Pr[:m, :m] @ e0)
            lim = np.array((6, 6, 0.25, 2, 2))[:m]
            q_ = np.clip(q_, -lim, lim)
            x += (q_[0] * c - q_[1] * s, q_[0] * s + q_[1] * c, q_[2])
            if m >= 4:
                dp = float(np.clip(dp + q_[3], -12, 12))
            if m == 5:
                dr = float(np.clip(dr + q_[4], -8, 8))
        self.dr_ = dr
        return x, dp, inl, err

    def _missing(self, blue, x, dp, dr=None, far=75.0, few=1.0):
        """이 자세라면 보여야 할 테이프 중 화면에 없는 비율 (비슷하게 생긴 다른 자리를 걸러낸다)."""
        M = np.linalg.inv(self._hinv(dp, self.dr if dr is None else dr))
        d = self.map.tape_pts - x[:2]
        c, s = math.cos(x[2]), math.sin(x[2])
        fy, fx = d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c
        k = (fy > 12) & (fy < far) & (np.abs(fx) < 0.8 * far)
        g = M @ np.stack([fx[k], fy[k], np.ones(int(k.sum()))])
        h, w = blue.shape
        u, v = (g[0] / g[2] * w / self.src[0]), (g[1] / g[2] * h / self.src[1])
        k = (u > 3) & (u < w - 3) & (v > 3) & (v < h - 3)
        if k.sum() < 15:
            return few                                           # 보일 테이프가 적어서 판단할 수 없음
        m = cv2.dilate((blue > 128 + self.thr).astype(np.uint8), np.ones((5, 5), np.uint8))
        return float(1.0 - m[v[k].astype(int), u[k].astype(int)].mean())

    def looks_like_tape(self, blue):
        """가까운 바닥의 파란 것이 가는 줄인가 (옷·벽 같은 큰 덩어리면 False)."""
        m = ((blue > 128 + self.thr) & (self.wmap[95.0] > 0)).astype(np.uint8) if 95.0 in self.wmap else (blue > 128 + self.thr).astype(np.uint8)
        k = max(3, int(round(13 * blue.shape[1] / 160))) | 1
        n = cv2.countNonZero(m)
        return n > 60 and cv2.countNonZero(cv2.erode(m, np.ones((k, k), np.uint8))) < 0.02 * n

    def locate(self, blue, yaw_free=False, dps=(0.0,), near=None, home=False):
        """지도 전체에서 내 자리를 찾는다. 카메라 각도는 맞춰져 있다고 본다. 반환 (자세, dp, 비율, 오차) 또는 None."""
        uv, self.q = self._pixels(blue, 260, 95.0 if near is not None else 140.0), 99.0
        if uv is None:
            return None
        L, h = self.map.line[::3], self.map.head[::3]
        n = np.stack([-np.sin(h), np.cos(h)], 1)
        da = np.radians(np.arange(-32, 33, 8.0) if yaw_free else np.arange(-10, 11, 5.0))
        X = np.concatenate([np.column_stack([L + o * n, h + a + f]) for o in (-4.0, 0.0, 4.0) for a in da for f in (0.0, math.pi)])
        if home:                                                # 평소 출발하는 직선에서만
            k = (int(self.home) + np.arange(-36, 37, 4)) % self.map.n
            L, h = self.map.line[k], self.map.head[k]
            n = np.stack([-np.sin(h), np.cos(h)], 1)
            X = np.concatenate([np.column_stack([L + o * n, h + a]) for o in (-3.0, 0.0, 3.0) for a in np.radians(np.arange(-24, 25, 6.0))])
        if near is not None:                                    # 방금 있던 자리 둘레만
            c, s = math.cos(near[2]), math.sin(near[2])
            X = np.array([(near[0] + f * c - o * s, near[1] + f * s + o * c, near[2] + a)
                          for f in range(-15, 16, 5) for o in (-4, 0, 4) for a in (-0.4, -0.2, 0.0, 0.2, 0.4)])
        best = []
        for dp in dps:
            P = self._ground(uv, dp)
            if len(P) < 25:
                continue
            P = P[:: max(1, len(P) // 60)].astype(np.float32)
            sc = np.concatenate([self._score(P, X[i:i + 2000].astype(np.float32)) for i in range(0, len(X), 2000)])
            for i in np.argsort(sc)[:40]:
                if all(np.hypot(*(X[i, :2] - b[1][:2])) > 5 or abs(_wrap(X[i, 2] - b[1][2])) > 0.3 or b[2] != dp for b in best):
                    best.append((sc[i], X[i], dp))
        res = []
        for _, x, dp in sorted(best, key=lambda b: b[0])[:14]:
            if near is not None:
                x, dp, inl, err = self._refine(uv, x, (12, 12, 0.5, 3.0), 10, True, dp)
                miss = self._missing(blue, x, dp)
            else:                                               # 먼 곳까지 맞춰 비슷하게 생긴 자리를 구별한다. 옆 기울기는 출발 전에만
                x, dp, inl, err = self._refine(uv, x, (12, 12, 0.5, 3.0) if self.moving else (12, 12, 0.5, 4.0, 3.0), 14, True, dp, 140.0)
                miss = self._missing(blue, x, dp, self.dr_, 100.0)
            i = int(np.argmin(np.hypot(*(self.map.line - x[:2]).T)))
            off = float(np.hypot(*(self.map.line[i] - x[:2])))
            back = near is None and math.cos(x[2] - self.map.head[i]) < 0      # 거꾸로 도는 방향은 덜 믿는다
            res.append((err + 4.0 * miss + 4.0 * (1 - inl) + 0.25 * max(0.0, off - 3.0) + 0.35 * back, x, dp, inl, err, miss, off, self.dr_))
        if not res:
            return None
        res.sort(key=lambda r: r[0])
        q, x, dp, inl, err, miss, off, self.dr_best = res[0]
        self.cand, self.q = res, q
        far = [z[0] for z in res[1:] if np.hypot(*(z[1][:2] - x[:2])) > 12 or abs(_wrap(z[1][2] - x[2])) > 0.6]
        self.margin = (far[0] - q) if far else 9.0              # 비슷하게 생긴 다른 자리와의 점수 차이
        if inl < self.min_in or miss > 0.4 or off > 14:
            self.q = 99.0
            return None
        return x, dp, inl, err

    # ---------------------------------------------------------------- hooks
    def reset(self):
        super().reset()
        if self.mode == "map" and self.pose0 is not None:
            self._enter(self.pose0)
            self.ok = (np.array(self.pose0, float), self.dp)

    def _enter(self, x):
        self.x, self.y, self.th = (float(v) for v in x)
        self.E = self.map.tape
        self.S = np.ones((self.size, self.size), np.uint8)
        self.trail = [(self.x, self.y)]
        self.virtual = None
        i = self._nearest()
        self.dirn = 1 if math.cos(self.th - self.map.head[i]) >= 0 else -1
        self.idx = i
        self.good, self.bad_n, self.lost_n = True, 0, 0
        self.dash = self.miss = 0.0

    def _nearest(self, near=None, span=40):
        L = self.map.line
        if near is None:
            return int(np.argmin((L[:, 0] - self.x) ** 2 + (L[:, 1] - self.y) ** 2))
        k = (near + np.arange(-span, span + 1)) % self.map.n
        return int(k[np.argmin((L[k, 0] - self.x) ** 2 + (L[k, 1] - self.y) ** 2)])

    def process(self, blue, t, ds, dth, seq=0, gray=None):
        if self.mode != "map":
            return super().process(blue, t, ds, dth, seq)
        self.moving = abs(ds) > 0.05 or self.n_go > 0
        out = CorridorOut(t=t, seq=seq)
        # 물체 감지가 같은 그림을 쓴다
        full = blue if (blue.shape[1], blue.shape[0]) == tuple(self.src) else cv2.resize(blue, self.src, interpolation=cv2.INTER_LINEAR)
        self.be.warp(full, self.bev)
        uv = self._pixels(blue)
        rds, rdth = ds, dth
        ds, dth = rds * self.k_go, rdth * self.k_turn + rds * self.bias
        th0, mid = self.th, self.th + 0.5 * dth
        x = np.array([self.x + ds * math.cos(mid), self.y + ds * math.sin(mid), self.th + dth])
        out.n_tape = 0 if uv is None else uv.shape[1]
        out.seen = uv is not None
        inl, err = 0.0, 9.0
        if uv is not None:
            u = 1.0 if self.n_go < 20 else 0.4
            sg = (0.5 + u * abs(rds), 0.35 + 0.15 * abs(rds) + 3.0 * abs(rdth) * self.k_turn, 0.012 + 0.6 * abs(rdth) * max(self.k_turn, 0.5) + 0.02 * u * abs(rds), 0.06)
            x1, dp, inl, err = self._refine(uv, x, sg, 5, True, self.dp)
            if inl < 0.8:                                        # 카메라가 까딱였거나 많이 벗어났으면 둘레 여러 곳에서 다시 맞춰 본다
                for da, f, g in ((0, 0, 0), (0, 0, 3), (0, 0, -3), (0.2, 0, 0), (-0.2, 0, 0), (0, 5, 0), (0, -5, 0)):
                    y = x + (f * math.cos(x[2]), f * math.sin(x[2]), da)
                    z = self._refine(uv, y, (3, 2.5, 0.2, 2.5), 6, True, self.dp + g)
                    if z[2] > inl + 0.05:
                        x1, dp, inl, err = z
                    if inl > 0.93:
                        break
            if inl > 0.45:
                x = x1
                self.dp += (0.5 if abs(dp - self.dp) < 1 else 1.0) * (dp - self.dp)
            if self.frames % 4 == 0:                             # 지도에 있어야 할 줄이 화면에 안 보이면 엉뚱한 자리에 맞은 것
                self.miss += 0.4 * (self._missing(blue, x, self.dp, few=min(self.miss, 0.2)) - self.miss)
        good = inl > 0.6 and self.miss < (0.65 if inl > 0.85 else 0.4)
        if good and self.frames > 3 and self.good:
            go = (x[0] - self.x) * math.cos(mid) + (x[1] - self.y) * math.sin(mid)
            self._learn(rds, rdth, go, _wrap(x[2] - th0))
        self.good, self.fit = good, (inl, err)
        self.x, self.y, self.th = float(x[0]), float(x[1]), _wrap(float(x[2]))
        self.frames += 1
        self.lost_n = 0 if good else self.lost_n + 1
        if good and self.lost_n == 0 and self.frames % 5 == 0 and inl > 0.85 and self.miss < 0.25:
            self.ok = (np.array([self.x, self.y, self.th]), self.dp)
        if self.lost_n >= 8 and self.lost_n % 6 == 2 and uv is not None and self.ok is not None:
            # 0.3초 넘게 안 맞음 → 멈추고 다시 찾는다. 먼저 방금 있던 자리 둘레, 1초 넘게 못 찾으면 (들어 옮겼을 때) 지도 전체
            x0, d0 = self.ok
            dps = (d0, d0 + 2.5, d0 - 2.5, d0 + 5, d0 - 5)
            r = self.locate(blue, True, dps, x0 if self.lost_n < 34 else None)
            sure = self.q < 0.8 and (self.lost_n < 34 or self.margin > 0.35 or self.lost_n > 150)
            if r is not None and sure:
                self._enter(r[0])
                self.dp, good = r[1], True
                self.ok = (np.array(r[0]), r[1])
        if math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 1.5:
            self.trail.append((self.x, self.y))
            self.trail = self.trail[-900:]
        self.blind = 0.0 if good else self.blind + abs(ds) + 12.0 * abs(dth)
        out.blind_cm = self.blind if self.lost_n < 8 else 1e9
        # 길: 지금 자리에서 앞으로 90cm
        i = self.idx = self._nearest(self.idx)
        k = (i + self.dirn * np.arange(0, 91)) % self.map.n
        P = self.map.line[k] - (self.x, self.y)
        c, s = math.cos(self.th), math.sin(self.th)
        fwd, rgt = P @ (c, s), P @ (-s, c)
        if gray is not None and good and self.dash_max > 0:
            self._see_dashes(gray, rgt, fwd)
            a = self.map.head[k] + (0.0 if self.dirn > 0 else math.pi) - self.th
            fade = np.clip(np.arange(91) / 8.0, 0, 1)
            rgt, fwd = rgt + self.dash * fade * np.cos(a), fwd - self.dash * fade * np.sin(a)
        out.path = np.stack([rgt, fwd], 1)
        out.length = 90.0
        j = 12
        out.target = (float(rgt[j]), float(fwd[j]))
        out.pose = (self.x, self.y, self.th)
        out.k_go = self.k_go if self.n_go >= 12 else max(self.k_go, 0.75)
        out.k_turn = self.k_turn if self.n_turn >= 8 else max(self.k_turn, 0.4)
        out.bias = self.bias
        out.on_map = True
        return out

    def _see_dashes(self, gray, rgt, fwd):
        """길 둘레의 검은 점선(가늘고 짧은 어두운 줄)을 화면에서 찾아 길이 옆으로 얼마나 어긋났는지 천천히 배운다 (+오른쪽)."""
        if not hasattr(self, "gbev"):
            self.gbev = np.zeros((self.be.H, self.be.W), np.uint8)
        self.be.warp(gray, self.gbev)
        g = self.gbev
        bh = cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, np.ones((5, 5), np.uint8))
        near = cv2.dilate((self.bev > 128 + 0.4 * self.thr).astype(np.uint8), np.ones((7, 7), np.uint8))
        m = ((bh > 14) & (near == 0) & (self.valid > 0)).astype(np.uint8)
        m[: self.be.H - 60] = 0
        n, lab, st, cen = cv2.connectedComponentsWithStats(m, connectivity=8)
        e = []
        for q in range(1, min(n, 40)):
            w, h, a = st[q, 2], st[q, 3], st[q, 4]
            if not (3 <= a <= 16 and 3 <= max(w, h) <= 9):
                continue
            x, y = cen[q][0] + 0.5 + self.be.x0, self.be.y1 - cen[q][1] - 0.5
            j = int(np.argmin((rgt - x) ** 2 + (fwd - y) ** 2))
            if j < 3 or j > 60:
                continue
            tx, ty = rgt[min(j + 2, 90)] - rgt[j - 2], fwd[min(j + 2, 90)] - fwd[j - 2]
            L = math.hypot(tx, ty) + 1e-6
            off = ((x - rgt[j]) * ty - (y - fwd[j]) * tx) / L
            r, c = np.nonzero(lab[st[q, 1]:st[q, 1] + h, st[q, 0]:st[q, 0] + w] == q)
            v = np.linalg.svd(np.stack([c - c.mean(), -(r - r.mean())], 1), full_matrices=False)[2][0]
            if abs(off) < 4.0 and abs(v[0] * tx + v[1] * ty) / L > 0.85:        # 길과 나란한 것만 (골판지 틈 제외)
                e.append(off)
        self.n_dash = len(e)
        t = float(np.clip(np.median(e), -self.dash_max, self.dash_max)) if e else 0.0
        self.dash += (0.06 if e else 0.01) * (t - self.dash)

    def save_map(self, folder):
        if self.mode != "map":
            return super().save_map(folder)
        x0, y0, x1, y1 = (int(v) for v in self.map.box)
        im = np.full((self.size, self.size, 3), 235, np.uint8)
        im[self.map.tape > 0.4] = (170, 60, 20)
        im = cv2.resize(im[y0:y1, x0:x1], None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
        q = lambda P: np.round((np.asarray(P) - (x0, y0)) * 3).astype(np.int32)
        cv2.polylines(im, [q(self.map.line)], True, (90, 90, 90), 1, cv2.LINE_AA)
        cv2.polylines(im, [q(self.trail)], False, (0, 160, 0), 3, cv2.LINE_AA)
        cv2.imwrite(os.path.join(folder, "map.png"), im)
        np.savez_compressed(os.path.join(folder, "map.npz"), trail=np.array(self.trail), ratio=(self.k_go, self.k_turn, self.bias))


class MapDriver(CorridorDriver):
    """검은 점선 길 따라가기: 멈췄다 돌지 않고, 굽은 만큼 두 바퀴 속도를 나눠 쉬지 않고 달린다."""

    def __init__(self, cfg):
        super().__init__(cfg)
        c = cfg["lane"]["corridor"].get("map") or {}
        self.wheel = float(cfg["vehicle"].get("wheel_cap_cms", 28.0))      # 바퀴 하나가 낼 수 있는 명령 속도. 넘기면 양쪽이 똑같아져 못 꺾는다
        self.ld_min, self.ld_max = float(c.get("lookahead_min_cm", 9.0)), float(c.get("lookahead_max_cm", 17.0))
        self.vmax = float(c.get("speed", 28.0))
        self.spin_on, self.spin_off = math.radians(float(c.get("spin_on_deg", 62.0))), math.radians(float(c.get("spin_off_deg", 25.0)))
        self.spin = 0
        self.on_map = False

    def step(self, out, now):
        self.on_map = bool(out is not None and getattr(out, "on_map", False))
        if not self.on_map:
            return super().step(out, now)
        if now - out.t > self.hold or out.blind_cm > self.max_blind:
            self.why, self.spin, self.pivoting = "lost", 0, False
            return 0.0, 0.0, 0.0
        p = out.path
        # 앞이 굽었으면 가까운 곳을, 곧으면 먼 곳을 본다
        h = np.arctan2(np.gradient(p[:, 0]), np.gradient(p[:, 1]))
        h = np.unwrap(h)
        bend = float(np.abs(h[4:26] - h[2]).max())
        ld = self.ld_max - (self.ld_max - self.ld_min) * min(1.0, bend / 0.9)
        d = np.hypot(p[:, 0], p[:, 1])
        near = int(np.argmin(d[:25]))
        k = near + int(np.argmax(d[near:near + 45] >= ld)) if (d[near:near + 45] >= ld).any() else near + 10
        tx, ty = p[min(k, len(p) - 1)]
        self.target = (float(tx), float(ty))
        a = math.atan2(tx, ty)
        if self.spin:
            if abs(a) < self.spin_off or a * self.spin < 0:
                self.spin = 0
        elif abs(a) > self.spin_on:
            self.spin = 1 if a > 0 else -1
        kg, kt = max(out.k_go, 0.12), max(out.k_turn, 0.08)
        if self.spin:                                           # 길과 많이 틀어졌을 때만 제자리 회전
            self.why = "pivot"
            w = self.spin * min(1.0, 0.45 + abs(a)) * 2 * self.wheel / self.B
            return 0.0, -w * self.B / 2, w
        self.why = "drive"
        kappa = 2.0 * math.sin(a) / max(math.hypot(tx, ty), 6.0)
        # 원하는 실제 움직임 (v, κv) → 바퀴 명령. 한쪽 바퀴가 한계를 넘으면 굽은 정도를 지키며 둘 다 줄인다
        vc = min(self.vmax, self.wheel)
        wc = (kappa * vc * kg - out.bias * vc) / kt
        dc = -0.5 * self.B * wc
        s = max(1.0, (abs(vc) + abs(dc)) / self.wheel)
        v, dd = vc / s, dc / s
        return v, dd, -2 * dd / self.B

    def boost(self, out, v, d):
        if self.on_map:
            return v, d, -2 * d / self.B
        v, d, w = super().boost(out, v, d)
        m = abs(v) + abs(d)
        if m > self.wheel:                                      # 예전 방식도 바퀴 한계를 지킨다: 꺾는 힘을 남긴다
            d = max(-self.wheel, min(self.wheel, d))
            v = math.copysign(max(0.0, self.wheel - abs(d)), v) if v else 0.0
        return v, d, -2 * d / self.B
