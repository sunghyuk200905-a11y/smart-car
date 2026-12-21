#!/usr/bin/env python3
"""버드아이뷰 호모그래피 캘리브레이션 (해석적 카메라 모델보다 정확, 마운트 오차 흡수).

바닥에 사각형(예: A4 용지 2장 / 테이프로 만든 40x60cm 직사각형)을 두고 네 꼭짓점의
차량좌표(cm, 뒷축 중앙 기준, x 오른쪽, y 전방)를 줄자로 잰다.
  1) python3 tools/calibrate_birdseye.py capture            → calib/birdseye.png (lores Y)
  2) 이미지 뷰어로 네 꼭짓점 픽셀 좌표를 읽고:
     python3 tools/calibrate_birdseye.py solve \
        --img "102,201 221,200 250,120 78,121" --ground "-20,50 20,50 20,110 -20,110"
     → calib/homography.npy 저장. config.yaml 의 camera.homography_file 에 경로 지정.
  3) python3 tools/calibrate_birdseye.py check  → calib/birdseye_check.png (BEV 확인용)
점을 4개보다 많이 주면 RANSAC 최소자승으로 더 정확.
"""
from __future__ import annotations

import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.config import ROOT, load_config  # noqa: E402
from racer.lane.birdseye import BirdsEye, load_homography  # noqa: E402

CAL = os.path.join(ROOT, "calib")


def parse_pts(s):
    return np.array([[float(v) for v in p.split(",")] for p in s.split()], np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["capture", "solve", "check"])
    ap.add_argument("--img")
    ap.add_argument("--ground")
    ap.add_argument("--image-file", default=os.path.join(CAL, "birdseye.png"))
    a = ap.parse_args()
    cfg = load_config()
    size = tuple(cfg["camera"]["lores_size"])
    os.makedirs(CAL, exist_ok=True)
    if a.cmd == "capture":
        from racer.camera import PiCamera
        cfg["perception"]["enabled"] = False
        cam = PiCamera(cfg)
        cam.start()
        for _ in range(10):        # AE/AWB 안정화
            fr = cam.capture()
        cv2.imwrite(a.image_file, fr.y)
        cam.stop()
        print(f"→ {a.image_file}")
    elif a.cmd == "solve":
        img, gnd = parse_pts(a.img), parse_pts(a.ground)
        if len(img) != len(gnd) or len(img) < 4:
            raise SystemExit("--img 와 --ground 점 개수가 같고 4개 이상이어야 함")
        H, _ = cv2.findHomography(gnd, img, cv2.RANSAC if len(img) > 4 else 0)
        proj = cv2.perspectiveTransform(gnd.reshape(-1, 1, 2), H).reshape(-1, 2)
        err = np.linalg.norm(proj - img, axis=1)
        np.save(os.path.join(CAL, "homography.npy"), H)
        print(f"재투영 오차 px: mean {err.mean():.2f} max {err.max():.2f}")
        print(f"→ {os.path.join(CAL, 'homography.npy')}  (config camera.homography_file: calib/homography.npy)")
    else:
        H = load_homography(cfg["camera"], size, ROOT)
        y = cv2.imread(a.image_file, cv2.IMREAD_GRAYSCALE)
        L = cfg["lane"]
        be = BirdsEye(H, size, L["bev_size"], L["bev_x_range_cm"], L["bev_y_range_cm"])
        out = np.zeros((be.H, be.W), np.uint8)
        be.warp(y, out)
        big = cv2.resize(out, (be.W * 3, be.H * 3), interpolation=cv2.INTER_NEAREST)
        cv2.imwrite(os.path.join(CAL, "birdseye_check.png"), big)
        print("→ calib/birdseye_check.png  (직선 차선이 세로로 평행하면 OK)")


if __name__ == "__main__":
    main()
