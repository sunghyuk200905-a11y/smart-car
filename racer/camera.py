"""카메라 백엔드 (Raspberry Pi AI Camera = IMX500).

하나의 Picamera2 인스턴스에서
  * lores 스트림 (320x240 YUV420) → Y 평면만 차선 처리에 사용 (색변환·리사이즈 0회)
  * main 스트림 (640x480 BGR)     → 신호등 박스 HSV 검증용, 필요할 때만 복사
  * IMX500 추론 결과 (메타데이터) → 인식 스레드로 비동기 전달
를 받는다. queue=False + buffer_count 최소로 '오래된 프레임'이 쌓이지 않게 한다.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass

import numpy as np


@dataclass
class Frame:
    seq: int
    t: float                 # 캡처(노출) 시각, time.monotonic() 기준 초
    y: np.ndarray            # lores Y 평면 (링버퍼 소유, 다음 몇 프레임 동안 유효)
    c: np.ndarray | None = None  # 색차 U-V+128 (절반 크기). 파란 테이프 검출용
    meta: dict | None = None # IMX500 메타데이터 (추론 출력 포함 시)


class PiCamera:
    def __init__(self, cfg):
        from picamera2 import MappedArray, Picamera2  # noqa: 지연 import (Pi 전용)
        from picamera2.devices import IMX500
        c = cfg["camera"]
        self.cfg = cfg
        self.MappedArray = MappedArray
        self.imx500 = None
        if cfg["perception"]["enabled"]:
            import os
            from .config import ROOT
            model = c["imx500_model"] if os.path.isabs(c["imx500_model"]) else os.path.join(ROOT, c["imx500_model"])
            if not os.path.exists(model):
                print(f"[camera] 경고: IMX500 모델 파일 없음: {model} (docs/03_RASPBERRYPI_GUIDE.md 3·10단계)")
            self.imx500 = IMX500(model)   # Picamera2 보다 먼저 생성해야 함 (펌웨어 업로드)
            cam_num = self.imx500.camera_num
            intr = self.imx500.network_intrinsics
            rate = getattr(intr, "inference_rate", None) if intr is not None else None
            if rate and float(c["fps"]) > float(rate):
                # 공식 예제는 FrameRate = inference_rate 로 맞춘다. 우리는 차선(30fps+) 때문에
                # 카메라 fps 를 유지하고, 추론 결과가 없는 프레임은 인식 스레드가 건너뛴다.
                print(f"[camera] 참고: 모델 inference_rate={rate} < camera.fps={c['fps']}"
                      " → 일부 프레임엔 검출 결과가 없음 (정상, 실기 확인 필요)")
        else:
            cam_num = 0
        self.picam2 = Picamera2(cam_num)
        self.size = tuple(c["lores_size"])
        self.main_size = tuple(c["main_size"])
        config = self.picam2.create_video_configuration(
            main={"size": self.main_size, "format": "RGB888"},
            lores={"size": self.size, "format": "YUV420"},
            controls={"FrameRate": float(c["fps"])},
            buffer_count=int(c["buffer_count"]),
            queue=False,
        )
        if c.get("rotate_180"):
            from libcamera import Transform
            config["transform"] = Transform(hflip=1, vflip=1)
        self.picam2.configure(config)
        w, h = self.size
        # 링버퍼: 소비자(차선·로거)가 처리하는 동안 덮어쓰이지 않도록 4개 순환
        self._bufs = [np.zeros((h, w), np.uint8) for _ in range(4)]
        self._cbufs = [np.zeros((h // 2, w // 2), np.uint8) for _ in range(4)]
        self._u16 = np.zeros((h // 2, w // 2), np.int16)
        self.want_chroma = False      # 파란 테이프 모드(corridor)일 때 True
        self._bi = 0
        self._main = np.zeros((self.main_size[1], self.main_size[0], 3), np.uint8)
        self._main_lock = threading.Lock()
        self.want_color = False       # 인식 스레드가 신호등을 추적 중일 때만 main 복사
        self._main_t = 0.0
        self.seq = 0
        # SensorTimestamp(ns) 는 CLOCK_MONOTONIC 기준 (time.monotonic_ns 와 같은 시계)
        self.ts_offset = 0.0

    def start(self):
        if self.imx500 is not None:
            # 새 모델의 첫 업로드는 수 분 걸릴 수 있음 (이후 카메라 쪽에 캐시됨) → 진행률 표시
            print("[camera] IMX500 모델 업로드 중… (처음 한 번은 몇 분 걸릴 수 있음)")
            try:   # 공식 예제와 같이 start 전에 호출 (진행률 표시 스레드)
                self.imx500.show_network_fw_progress_bar()
            except Exception:
                pass
            self.picam2.start()
        else:
            self.picam2.start()

    def stop(self):
        self.picam2.stop()

    def capture(self) -> Frame:
        req = self.picam2.capture_request()
        try:
            meta = req.get_metadata()
            w, h = self.size
            buf = self._bufs[self._bi]
            chroma = self._cbufs[self._bi] if self.want_chroma else None
            self._bi = (self._bi + 1) % len(self._bufs)
            # 매핑 뷰에서 Y 평면만 한 번 복사 (make_array 는 YUV 전체를 복사하므로 피함)
            with self.MappedArray(req, "lores") as m:
                np.copyto(buf, m.array[:h, :w])
                if chroma is not None:          # I420: Y 아래에 U, V 가 (줄 간격 stride/2) 이어진다
                    a = m.array
                    st = a.shape[1]
                    u = a[h:h + h // 4].reshape(h // 2, st // 2)[:, :w // 2]
                    v = a[h + h // 4:h + h // 2].reshape(h // 2, st // 2)[:, :w // 2]
                    np.subtract(u, v, out=self._u16, dtype=np.int16, casting="unsafe")
                    self._u16 += 128
                    np.clip(self._u16, 0, 255, out=self._u16)
                    np.copyto(chroma, self._u16, casting="unsafe")
            if self.want_color:
                with self.MappedArray(req, "main") as m, self._main_lock:
                    np.copyto(self._main, m.array[:, :, :3])
                    self._main_t = time.monotonic()
        finally:
            req.release()
        ts = meta.get("SensorTimestamp")
        t = ts / 1e9 if ts else time.monotonic()
        self.seq += 1
        has_inf = meta.get("CnnOutputTensor") is not None
        return Frame(seq=self.seq, t=t, y=buf, c=chroma, meta=meta if has_inf else None)

    def color_crop(self, box):
        """box=(x,y,w,h) main 좌표 → BGR crop 복사본 (최근 main 프레임)."""
        x, y, w, h = [int(round(v)) for v in box]
        H, W = self._main.shape[:2]
        x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
        if x1 - x0 < 2 or y1 - y0 < 2:
            return None
        with self._main_lock:
            return self._main[y0:y1, x0:x1].copy()
