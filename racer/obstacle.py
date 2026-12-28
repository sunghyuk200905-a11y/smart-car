"""가려는 길 위의 물체 찾기 (카메라만 사용, 학습 모델 없음).

카메라가 40도쯤 아래를 보므로 사람 전체는 화면에 안 들어와 IMX500 사람 인식을 쓸 수 없다. 대신 바닥을 위에서 본
모양으로 펴고, 테이프가 아닌데 바닥과 밝기·색이 다른 덩어리가 '갈 길' 위에 있으면 물체로 본다.
한계: 급한 코너 바로 뒤처럼 카메라 시야 밖에 있는 물체는 못 본다. 바닥과 색이 비슷한 물체는 못 볼 수 있고, 진한 그림자를 물체로 볼 수 있다. 파란 물체는 테이프로 본다."""
from __future__ import annotations

import cv2
import numpy as np


class ObstacleWatch:
    def __init__(self, cfg, corr):
        o = cfg["lane"]["corridor"].get("obstacle") or {}
        self.on = bool(o.get("enabled", False))
        self.stop_cm = float(o.get("stop_cm", 32.0))
        self.slow_cm = float(o.get("slow_cm", 50.0))
        self.half = float(o.get("half_width_cm", 7.0))
        self.dark = float(o.get("dark", 45.0))
        self.chroma = float(o.get("chroma", 20.0))
        self.min_area = int(o.get("min_area_cm2", 14))
        self.corr = corr
        self.dist = None                 # 확인된 물체까지 길을 따라 잰 거리 (cm)
        self.blocked = False
        self.box = None                  # (x, y) 화면 표시용 (차량 좌표 cm)
        self.hit = self.miss = 0
        self.y = self.c = None

    def reset(self):
        self.dist, self.blocked, self.box, self.hit, self.miss = None, False, None, 0, 0

    def find(self, y_img, path):
        """길 위 가장 가까운 물체 → (거리, x, y) 또는 None. corr.process 직후 같은 스레드에서 호출."""
        k = self.corr
        be = k.be
        if self.y is None:
            self.y = np.zeros((be.H, be.W), np.uint8)
        be.warp(y_img, self.y)
        Y, C = self.y, k.bev
        blue = (C.astype(np.int16) > 128 + 0.45 * k.thr).astype(np.uint8)
        ok = (k.valid > 0) & (cv2.dilate(blue, np.ones((5, 5), np.uint8)) == 0)
        ok[: be.H - 80] = False
        if ok.sum() < 200 or len(path) < 3:
            return None
        fy, fc = float(np.median(Y[ok])), float(np.median(C[ok]))
        odd = (ok & ((Y < fy - self.dark) | (C < fc - self.chroma))).astype(np.uint8)
        odd = cv2.morphologyEx(odd, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(odd, connectivity=8)
        for i in range(1, n):                    # 골판지 이음새·틈처럼 가늘고 긴 것은 물체가 아니다
            if st[i, cv2.CC_STAT_AREA] < self.min_area:
                odd[lab == i] = 0
                continue
            r, c = np.nonzero(lab == i)
            (_, (w, h), _) = cv2.minAreaRect(np.stack([c, r], 1).astype(np.float32))
            w, h = max(w, h) + 1.0, min(w, h) + 1.0
            if w > 12.0 and len(r) / w < 4.5:
                odd[lab == i] = 0
        if not odd.any():
            return None
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))])
        q = np.arange(0.0, min(self.slow_cm + 4.0, s[-1]), 2.0)
        px, py = np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])
        r, c = np.nonzero(odd)
        x, y = c + 0.5 + be.x0, be.y1 - r - 0.5
        d2 = (x[:, None] - px) ** 2 + (y[:, None] - py) ** 2
        j = d2.argmin(1)
        on = d2[np.arange(len(j)), j] < self.half ** 2
        if on.sum() < self.min_area:
            return None
        d = float(np.percentile(q[j[on]], 10))
        near = on & (q[j] < d + 8)
        return d, float(x[near].mean()), float(y[near].mean())

    def update(self, y_img, path):
        if not self.on:
            return
        f = self.find(y_img, path)
        if f:
            self.hit, self.miss = min(self.hit + 1, 3), 0
            if self.hit >= 3:
                self.dist, self.box = f[0], f[1:]
                if f[0] < self.stop_cm:
                    self.blocked = True
        else:
            self.miss += 1
            self.hit = 0
            if self.miss >= 15:          # 약 0.5초 동안 계속 비어 있어야 다시 출발
                self.dist, self.blocked, self.box = None, False, None
