#!/usr/bin/env python3
"""IMX500 검출 확인 (화면 없는 Pi OS Lite 용). config 의 모델·라벨·파서를 그대로 쓴다.

  python3 tools/detect_demo.py                    # 20초 동안 1초마다 검출 목록 출력
  python3 tools/detect_demo.py --seconds 60 --save 5
      → captures/detect_<시각>/det_00001.jpg ... (박스를 그린 컬러 이미지, PC 로 복사해서 확인)
  python3 tools/detect_demo.py --set perception.score_threshold=0.3

기본 모델(COCO SSD)이면 사람(person)·정지 표지판(stop)·신호등(traffic_light)이 잡혀야 한다.
처음 실행이면 모델 업로드에 수 분 걸릴 수 있다 (진행률 표시, 이후엔 빠름).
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
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--save", type=int, default=0, help="박스를 그린 이미지를 N장 저장 (1초 간격)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--set", action="append", default=[], help="key.path=value")
    a = ap.parse_args()
    cfg = load_config(overrides=a.set)
    cam, _ = open_camera(cfg, sim=False, perception=True)
    from racer.perception.sources import IMX500Parser
    parser = IMX500Parser(cfg, cam, ROOT)
    out = None
    if a.save:
        out = a.out or os.path.join(ROOT, "captures", time.strftime("detect_%Y%m%d_%H%M%S"))
        os.makedirs(out, exist_ok=True)
    cam.want_color = bool(a.save)
    cam.start()
    print(f"모델: {cfg['camera']['imx500_model']}  preset={cfg['perception']['model_preset']}  "
          f"임계값={parser.thr}  입력={parser.in_w}x{parser.in_h}")
    t0 = time.monotonic()
    nxt = t0 + 1.0
    n_frames = n_inf = saved = 0
    last = []
    try:
        while time.monotonic() - t0 < a.seconds:
            fr = cam.capture()
            n_frames += 1
            if fr.meta is not None:
                n_inf += 1
                last = parser.parse(fr.meta)
            if time.monotonic() >= nxt:
                nxt += 1.0
                desc = ", ".join(f"{d.cls} {d.score:.2f} h={d.box[3]:.0f}px" for d in last) or "(없음)"
                print(f"[{time.monotonic() - t0:5.1f}s] 카메라 {n_frames}fps 추론 {n_inf}/s | {desc}", flush=True)
                if out and saved < a.save:
                    img = cam._main.copy()
                    for d in last:
                        x, y, w, h = (int(v) for v in d.box)
                        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
                        cv2.putText(img, f"{d.cls} {d.score:.2f}", (x, max(12, y - 4)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                    saved += 1
                    cv2.imwrite(os.path.join(out, f"det_{saved:05d}.jpg"), img)
                n_frames = n_inf = 0
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
    if out:
        print(f"→ {out}  ({saved}장)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
