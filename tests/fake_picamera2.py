"""picamera2 / IMX500 가짜 모듈 — 실제 API 모양(stride 패딩된 YUV420, SensorTimestamp,
SSD 출력 텐서, convert_inference_coords)을 흉내내어 PiCamera/IMX500Parser 코드 경로를 하드웨어 없이 실행.
프레임 내용은 시뮬레이터 렌더러가 차량 자세에 맞게 그림 → 폐루프."""
import sys
import time
import types

import numpy as np


class _Req:
    def __init__(self, cam, meta, lores, main):
        self.cam, self.meta, self.bufs = cam, meta, {"lores": lores, "main": main}
        self.released = False

    def get_metadata(self):
        return dict(self.meta)

    def release(self):
        self.released = True


class MappedArray:
    def __init__(self, req, stream):
        self.array = req.bufs[stream]

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


class Picamera2:
    uv = None
    render = None          # 테스트가 주입: fn(y_out)
    detections = None      # 테스트가 주입: fn() -> (boxes_yx_norm, scores, classes)

    def __init__(self, num=0):
        self.cfg = None
        self.started = False
        self.n = 0

    def create_video_configuration(self, main, lores, controls, buffer_count, queue):
        assert queue is False and lores["format"] == "YUV420"
        return {"main": main, "lores": lores, "raw": {"size": (2028, 1520)}, "fps": controls["FrameRate"]}

    def configure(self, c):
        self.cfg = c

    def camera_configuration(self):
        return self.cfg

    def start(self):
        self.started = True
        self._next = time.monotonic()

    def stop(self):
        self.started = False

    def capture_request(self):
        fps = self.cfg["fps"]
        d = self._next - time.monotonic()
        if d > 0:
            time.sleep(d)
        self._next += 1.0 / fps
        t_sensor = time.monotonic_ns()
        w, h = self.cfg["lores"]["size"]
        stride = (w + 63) // 64 * 64 + 64          # 실제처럼 stride 패딩
        yuv = np.full((h * 3 // 2, stride), 128, np.uint8)
        y = np.zeros((h, w), np.uint8)
        Picamera2.render(y)
        yuv[:h, :w] = y
        if Picamera2.uv is not None:
            for k, pl in enumerate(Picamera2.uv):    # U, V 평면 (줄 간격 stride/2)
                a = h + k * h // 4
                yuv[a:a + h // 4].reshape(h // 2, stride // 2)[:, :w // 2] = pl
        mw, mh = self.cfg["main"]["size"]
        main = np.zeros((mh, mw, 4), np.uint8)       # 실제 RGB888 도 4바이트 정렬될 수 있음
        main[:, :, :3] = 40
        meta = {"SensorTimestamp": t_sensor, "ScalerCrop": (0, 0, 4056, 3040)}
        self.n += 1
        if self.n % 2 == 0:                         # IMX500 결과는 일부 프레임에만 실림
            meta["CnnOutputTensor"] = Picamera2.detections()
        return _Req(self, meta, yuv, main)


class IMX500:
    def __init__(self, path):
        self.path = path
        self.camera_num = 0
        self.network_intrinsics = None

    def get_input_size(self):
        return (320, 320)

    def get_outputs(self, meta, add_batch=False):
        t = meta.get("CnnOutputTensor")
        if t is None:
            return None
        b, s, c = t
        return [b[None], s[None], c[None], np.array([[len(s)]])]

    def convert_inference_coords(self, coords, meta, picam2):
        y0, x0, y1, x1 = coords
        W, H = picam2.camera_configuration()["main"]["size"]
        return (x0 * W, y0 * H, (x1 - x0) * W, (y1 - y0) * H)


def install():
    m = types.ModuleType("picamera2")
    m.Picamera2, m.MappedArray = Picamera2, MappedArray
    d = types.ModuleType("picamera2.devices")
    d.IMX500 = IMX500
    m.devices = d
    sys.modules["picamera2"] = m
    sys.modules["picamera2.devices"] = d
    if "libcamera" not in sys.modules:          # camera.rotate_180 용 (Pi 밖에는 없음)
        lc = types.ModuleType("libcamera")
        lc.Transform = lambda **k: k
        sys.modules["libcamera"] = lc
    return Picamera2
