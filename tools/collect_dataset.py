#!/usr/bin/env python3
"""IMX500 커스텀 모델용 학습 이미지 수집 (Pi, 실제 트랙 카메라 = 학습/추론 도메인 일치).

  python3 tools/collect_dataset.py --seconds 120 --every 0.3
      → datasets/raw/<시각>/img_00001.jpg ...   (main 스트림 640x480, 실제 주행과 같은 노출/화각)
  주행하면서 모으려면 main.py 와 동시에 돌리지 말고(카메라는 한 프로그램만 열 수 있음),
  차를 손으로 밀며 찍는다. (모터로 움직이려면 수집을 끝낸 뒤 tools/manual_drive.py 를 따로 사용)

수집 팁 (클래스당 라벨 150개 이상, 이상적으로 400+):
  * 거리 30~300cm, 좌/우/정면 각도, 조명(창가/형광등), 부분 가림을 골고루
  * 신호등은 빨강/노랑/초록 각각 따로 충분히, 꺼진 상태(배경)도
  * 표지판 left/right 는 서로 거울상이므로 학습 시 좌우반전 증강을 끔 (train_imx500.py 가 처리)
  * 배경만 있는 이미지(객체 없음)도 10% 정도 포함 → 오검출 감소
라벨링: Label Studio / CVAT / Roboflow 에서 YOLO 형식으로 export →
  datasets/racer/{images,labels}/{train,val}/  구조로 두고 train_imx500.py 실행.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.config import ROOT, load_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--every", type=float, default=0.3, help="저장 간격(s)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--min-diff", type=float, default=4.0,
                    help="직전 저장 이미지와 평균 밝기차가 이보다 작으면 건너뜀 (정지 중 중복 방지)")
    a = ap.parse_args()
    cfg = load_config()
    cfg["perception"]["enabled"] = False          # 수집 중에는 네트워크 불필요
    from racer.camera import PiCamera
    cam = PiCamera(cfg)
    cam.want_color = True
    out = a.out or os.path.join(ROOT, "datasets", "raw", time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    cam.start()
    n, last_t, last_small = 0, 0.0, None
    t_end = time.monotonic() + a.seconds
    try:
        while time.monotonic() < t_end:
            cam.capture()
            now = time.monotonic()
            if now - last_t < a.every:
                continue
            img = cam.color_crop((0, 0, *cam.main_size))
            if img is None:
                continue
            small = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (64, 48))
            if last_small is not None and cv2.absdiff(small, last_small).mean() < a.min_diff:
                continue
            n += 1
            cv2.imwrite(os.path.join(out, f"img_{n:05d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            last_t, last_small = now, small
            print(f"\r{n} images", end="", flush=True)
    finally:
        cam.stop()
    print(f"\n→ {out}")


if __name__ == "__main__":
    main()
