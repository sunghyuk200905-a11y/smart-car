"""카메라 모델 + 버드아이뷰(BEV) 변환.

warpPerspective 는 매 프레임 픽셀마다 원근 나눗셈을 다시 계산한다. 변환이 고정이므로
BEV 픽셀 → 원본 픽셀 좌표를 한 번만 계산해 remap 맵으로 캐시하고, convertMaps 로
고정소수점(CV_16SC2) 형식으로 바꾼다. 이 형식이 float 맵보다 remap 이 약 2배 빠르다.
출력 크기가 작으므로(160x160) 리사이즈도 이 remap 한 번에 포함된다.
"""
from __future__ import annotations

import math
import os

import cv2
import numpy as np


def intrinsics(size, hfov_deg):
    w, h = size
    fx = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[fx, 0, w / 2], [0, fx, h / 2], [0, 0, 1]], np.float64)


def camera_axes(pitch_deg, roll_deg=0.0, yaw_deg=0.0):
    """차량좌표(x 오른쪽, y 전방, z 위)에서의 카메라 축 (x_c 오른쪽, y_c 이미지 아래, z_c 광축)."""
    t = math.radians(pitch_deg)
    xc = np.array([1.0, 0.0, 0.0])
    zc = np.array([0.0, math.cos(t), -math.sin(t)])
    yc = np.cross(zc, xc)
    if roll_deg:                       # +: 화면이 시계 방향으로 기운 카메라
        a = math.radians(roll_deg)
        xc, yc = xc * math.cos(a) + yc * math.sin(a), yc * math.cos(a) - xc * math.sin(a)
    R = np.stack([xc, yc, zc])
    if yaw_deg:                        # +: 오른쪽을 보는 카메라
        a = math.radians(yaw_deg)
        c, s = math.cos(a), math.sin(a)
        R = R @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return R  # 3x3, 행 = 축


def cam_pose(cam):
    return (camera_axes(cam["pitch_deg"], float(cam.get("roll_deg", 0.0)), float(cam.get("yaw_deg", 0.0))),
            np.array([float(cam.get("x_offset_cm", 0.0)), cam["y_from_rear_axle_cm"], cam["height_cm"]]))


def ground_to_image_h(cam, size) -> np.ndarray:
    """지면(z=0) 점 (x,y cm) → 이미지 픽셀 호모그래피 H (3x3)."""
    K = intrinsics(size, cam["hfov_deg"])
    R, C = cam_pose(cam)
    # p_cam = R (P - C), P=(x,y,0) → 선형: R[:, :2] @ [x,y] - R @ C
    M = np.column_stack([R[:, 0], R[:, 1], -R @ C])
    H = K @ M
    return H / H[2, 2]


def project_points(cam, size, pts_xyz: np.ndarray) -> np.ndarray:
    """차량좌표 3D 점들(N,3) → 이미지 픽셀 (N,2). 카메라 뒤쪽 점은 NaN."""
    K = intrinsics(size, cam["hfov_deg"])
    R, C = cam_pose(cam)
    pc = (pts_xyz - C) @ R.T
    out = np.full((len(pts_xyz), 2), np.nan)
    ok = pc[:, 2] > 1e-3
    uv = pc[ok] @ K.T
    out[ok] = uv[:, :2] / uv[:, 2:3]
    return out


def load_homography(cam, size, root="."):
    f = cam.get("homography_file")
    if f:
        p = f if os.path.isabs(f) else os.path.join(root, f)
        H = np.load(p)
        if H.shape == (3, 3):
            return H
    return ground_to_image_h(cam, size)


class BirdsEye:
    def __init__(self, H_ground_to_img, src_size, bev_size, x_range, y_range):
        self.src_w, self.src_h = src_size
        self.W, self.H = bev_size
        self.x0, self.x1 = x_range
        self.y0, self.y1 = y_range
        self.cm_per_px_x = (self.x1 - self.x0) / self.W
        self.cm_per_px_y = (self.y1 - self.y0) / self.H
        # BEV 픽셀 중심 → 지면 좌표 (행 0 = 가장 먼 곳)
        cols = np.arange(self.W) + 0.5
        rows = np.arange(self.H) + 0.5
        self.col_x_cm = (self.x0 + cols * self.cm_per_px_x).astype(np.float64)
        self.row_y_cm = (self.y1 - rows * self.cm_per_px_y).astype(np.float64)
        gx, gy = np.meshgrid(self.col_x_cm, self.row_y_cm)
        pts = np.stack([gx.ravel(), gy.ravel(), np.ones(gx.size)])
        uv = H_ground_to_img @ pts
        u = (uv[0] / uv[2]).reshape(self.H, self.W).astype(np.float32)
        v = (uv[1] / uv[2]).reshape(self.H, self.W).astype(np.float32)
        self.valid = ((u >= 0) & (u <= self.src_w - 1) & (v >= 0) & (v <= self.src_h - 1)).astype(np.uint8) * 255
        # 고정소수점 맵: remap 내부 보간 계산이 정수 연산이 되어 빠름
        self.map1, self.map2 = cv2.convertMaps(u, v, cv2.CV_16SC2)
        self.valid_frac_cols = (self.valid > 0).mean(axis=0)

    def warp(self, y_img: np.ndarray, out: np.ndarray) -> np.ndarray:
        cv2.remap(y_img, self.map1, self.map2, cv2.INTER_LINEAR, dst=out,
                  borderMode=cv2.BORDER_REPLICATE)
        return out

    # 좌표 변환 (스칼라/배열)
    def x_cm_to_col(self, x):
        return (np.asarray(x) - self.x0) / self.cm_per_px_x - 0.5

    def col_to_x_cm(self, c):
        return self.x0 + (np.asarray(c) + 0.5) * self.cm_per_px_x

    def row_to_y_cm(self, r):
        return self.y1 - (np.asarray(r) + 0.5) * self.cm_per_px_y
