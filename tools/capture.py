#!/usr/bin/env python3
"""트랙 이미지 캡처 (차선 튜닝·버드아이뷰 확인용). IMX500 모델을 올리지 않아 바로 시작한다.

  python3 tools/capture.py                       # 1초마다 20장 → captures/<시각>/
  python3 tools/capture.py --n 50 --every 0.5
  python3 tools/capture.py --n 1 --out calib/one # 한 장만

저장 파일 (같은 번호끼리 같은 순간):
  y_00001.png    lores Y 평면 (320x240 흑백) = 차선 알고리즘이 실제로 받는 입력 그대로
  rgb_00001.jpg  main 컬러 (640x480)          = 눈으로 확인용
→ python3 tools/lane_debug.py --images captures/<시각> 로 차선 인식 결과를 확인/튜닝.
학습용 객체 이미지는 tools/collect_dataset.py 를 쓴다 (컬러, 변화 감지 저장).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tools.common import ROOT, open_camera  # noqa: E402
from racer.config import load_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20, help="장 수")
    ap.add_argument("--every", type=float, default=1.0, help="간격(s)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-color", action="store_true", help="Y 평면만 저장")
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()
    cfg = load_config()
    out = a.out or os.path.join(ROOT, "captures", time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    cam, _ = open_camera(cfg, a.sim)
    if hasattr(cam, "want_color"):
        cam.want_color = not a.no_color
    cam.start()
    try:
        for _ in range(5):                  # 자동노출 안정화
            cam.capture()
        nxt = time.monotonic()
        for i in range(1, a.n + 1):
            while time.monotonic() < nxt:
                cam.capture()               # 버퍼를 계속 비워 '최신' 프레임 유지
            fr = cam.capture()
            cv2.imwrite(os.path.join(out, f"y_{i:05d}.png"), fr.y)
            main = getattr(cam, "_main", None)
            if main is not None and not a.no_color and main.any():
                cv2.imwrite(os.path.join(out, f"rgb_{i:05d}.jpg"), main, [cv2.IMWRITE_JPEG_QUALITY, 90])
            print(f"\r{i}/{a.n} 저장", end="", flush=True)
            nxt += a.every
    finally:
        cam.stop()
    print(f"\n→ {out}")
    oa = os.path.abspath(out)
    shown = os.path.relpath(oa, ROOT) if oa.startswith(ROOT + os.sep) else oa
    print(f"다음: python3 tools/lane_debug.py --images {shown}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
