"""시뮬레이터 카메라: 월드 평면 이미지를 차량 자세에 맞게 원근 투영해 lores Y 프레임 생성.
실제 Picamera2 백엔드와 같은 Frame 인터페이스를 제공한다."""
from __future__ import annotations

import math
import threading
import time

import cv2
import numpy as np

from ..camera import Frame
from ..lane.birdseye import ground_to_image_h, project_points
from .world import FLOOR, render_world


class SimCamera:
    def __init__(self, cfg, track, vehicle, seed=0):
        self.cfg = cfg
        c = cfg["camera"]
        self.size = tuple(c["lores_size"])
        self.main_size = tuple(c["main_size"])
        self.fps = float(c["fps"])
        sc = cfg["sim"]
        self.pxcm = float(sc["world_px_per_cm"])
        self.world = render_world(track, self.pxcm)
        self.floor = FLOOR
        if cfg["lane"]["lane_color"] == "black":      # 밝은 바닥 + 어두운 테이프
            self.world = 270 - self.world.astype(np.int16)
            self.world = np.clip(self.world, 0, 255).astype(np.uint8)
            self.floor = 270 - FLOOR
        self.track = track
        self.veh = vehicle
        self.H = ground_to_image_h(c, self.size)
        self.Hinv = np.linalg.inv(self.H)
        w, h = self.size
        # 지평선 위(지면이 아닌) 행 계산: 역투영 w<=0 이거나 400cm 이상 먼 곳
        vs = np.arange(h) + 0.5
        pts = np.stack([np.full(h, w / 2), vs, np.ones(h)])
        g = self.Hinv @ pts
        sgn = np.sign(g[2, -1])            # 맨 아래 행(확실히 지면)과 부호가 다르면 지평선 위
        far = (g[2] * sgn <= 0) | (g[1] / np.where(g[2] == 0, 1, g[2]) > 450)
        self.sky_rows = int(np.max(np.flatnonzero(far)) + 1) if far.any() else 0
        self.noise_std = float(sc["noise_std"])
        self.rng = np.random.default_rng(seed)
        self._bufs = [np.zeros((h, w), np.uint8) for _ in range(4)]
        self._noise = np.zeros((h, w), np.int16)
        self._bi = 0
        self.seq = 0
        self.sensor_latency = float(sc.get("sensor_latency_ms", 0.0)) / 1e3
        self._next = time.monotonic()
        self.boxes = []                # 길 위의 물체 [(x, y, 반폭 cm)] (월드 좌표)
        self.started = False
        self.render_cpu = 0.0

    def start(self):
        self.started = True
        self._next = time.monotonic()

    def stop(self):
        self.started = False

    def world_to_image_matrix(self, p, th):
        s = self.pxcm
        r = np.array([-math.sin(th), math.cos(th)])
        f = np.array([math.cos(th), math.sin(th)])
        T = np.array([[s * r[0], s * f[0], s * p[0]], [s * r[1], s * f[1], s * p[1]], [0, 0, 1]])
        return T @ self.Hinv          # 이미지 px → 월드 px

    def render(self, p, th, out):
        A = self.world_to_image_matrix(p, th)
        cv2.warpPerspective(self.world, A, self.size, dst=out,
                            flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                            borderMode=cv2.BORDER_CONSTANT, borderValue=self.floor)
        out[: self.sky_rows] = 150
        if self.noise_std > 0:
            cv2.randn(self._noise, 0, self.noise_std)
            cv2.add(out, self._noise, dst=out, dtype=cv2.CV_8U)
        return out

    def capture(self) -> Frame:
        """실시간 페이싱: fps 주기로 프레임 생성 (Picamera2.capture_request 와 동일하게 블로킹)."""
        now = time.monotonic()
        if self._next > now:
            time.sleep(self._next - now)
        self._next = max(self._next + 1.0 / self.fps, time.monotonic() - 0.5 / self.fps)
        t_exp = time.monotonic()
        c0 = time.thread_time()
        p, th = self.veh.pose()
        buf = self._bufs[self._bi]
        self._bi = (self._bi + 1) % len(self._bufs)
        self.render(p, th, buf)
        self.render_cpu += time.thread_time() - c0   # 시뮬 전용 비용 (벤치마크 CPU 에서 제외)
        if self.sensor_latency:
            time.sleep(self.sensor_latency)
        self.seq += 1
        # 테이프(어두움/밝음) → 파란 색차로 흉내
        d = 150 - buf.astype(np.int16) if self.floor > 140 else buf.astype(np.int16) - 150
        d[: self.sky_rows] = -20
        c = cv2.resize(np.clip(128 + 0.6 * d, 0, 255).astype(np.uint8), (self.size[0] // 2, self.size[1] // 2),
                       interpolation=cv2.INTER_AREA)
        for bx, by, hw in self.boxes:
            f, rt = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)])
            q = np.array([[bx - hw, by - hw], [bx + hw, by - hw], [bx + hw, by + hw], [bx - hw, by + hw]]) - p
            g = np.stack([q @ rt, q @ f, np.ones(4)])
            if (g[1] < 9).any():
                continue
            uv = self.H @ g
            uv = (uv[:2] / uv[2]).T
            cv2.fillConvexPoly(buf, np.round(uv).astype(np.int32), 60)
            cv2.fillConvexPoly(c, np.round(uv / 2).astype(np.int32), 104)
        return Frame(seq=self.seq, t=t_exp, y=buf, c=c, meta=None)

    def color_crop(self, box):
        return None

    # 객체 투영 (SimDetector 용) -----------------------------------------
    def project_object(self, obj, p, th):
        tp, thd = self.track.pose_at(obj.s)
        rt = np.array([-math.sin(thd), math.cos(thd)])
        center = tp + obj.lateral * rt
        f = np.array([math.cos(th), math.sin(th)])
        r = np.array([-math.sin(th), math.cos(th)])
        d = center - p
        X, Y = float(d @ r), float(d @ f)
        if Y < 15:
            return None, Y
        hw = obj.width / 2
        pts = np.array([[X - hw, Y, obj.z0], [X + hw, Y, obj.z0],
                        [X - hw, Y, obj.z0 + obj.height], [X + hw, Y, obj.z0 + obj.height]])
        uv = project_points(self.cfg["camera"], self.main_size, pts)
        if np.isnan(uv).any():
            return None, Y
        x0, y0 = uv.min(0)
        x1, y1 = uv.max(0)
        W, H = self.main_size
        if x1 < 0 or x0 > W or y1 < 0 or y0 > H:
            return None, Y
        # 화면 밖으로 많이 잘리면 검출 안 됨
        cx0, cy0, cx1, cy1 = max(0, x0), max(0, y0), min(W, x1), min(H, y1)
        if (cx1 - cx0) * (cy1 - cy0) < 0.6 * (x1 - x0) * (y1 - y0):
            return None, Y
        return (cx0, cy0, cx1 - cx0, cy1 - cy0), Y
