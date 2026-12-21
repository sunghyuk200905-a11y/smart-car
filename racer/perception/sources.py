"""검출 결과 소스: IMX500 (실차) / SimDetector (시뮬레이터)."""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np

from ..latest import LatestSlot
from .tracker import Detection, iou


@dataclass
class DetectionFrame:
    t: float                  # 추론 입력 프레임의 캡처 시각
    dets: list


# 모델 프리셋: 출력 텐서 형식이 모델마다 다르다
#  coco_ssd   : /usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk
#               boxes(yx 순서, 정규화된 0~1), scores, classes, num
#  yolo_imx   : tools/train_imx500.py 로 학습·export 한 Ultralytics YOLO (NMS 포함)
#               boxes(xy 순서, 입력 픽셀 단위), scores, classes, n_valid(유효 개수, shape (1,1))
MODEL_PRESETS = {
    "coco_ssd": {"bbox_normalization": False, "bbox_order": "yx"},
    "yolo_imx": {"bbox_normalization": True, "bbox_order": "xy"},
}
# 라벨 파일 이름 → behavior 가 쓰는 이름
# (예전 클래스 이름 red_light 등은 새 이름 light_red 로 자동 변환 → 예전에 학습한 모델도 그대로 동작)
DEFAULT_ALIASES = {"traffic light": "traffic_light", "stop sign": "stop",
                   "red_light": "light_red", "yellow_light": "light_yellow", "green_light": "light_green"}


def load_labels(p, root="."):
    """config 의 labels(dict) 또는 labels_file(한 줄에 하나) → {id: name}. '-' 줄은 빈 id."""
    import os
    f = p.get("labels_file")
    if f:
        path = f if os.path.isabs(f) else os.path.join(root, f)
        with open(path) as fh:
            names = [ln.strip() for ln in fh if ln.strip()]
        aliases = dict(DEFAULT_ALIASES, **(p.get("label_aliases") or {}))
        return {i: aliases.get(n, n) for i, n in enumerate(names) if n != "-"}
    aliases = dict(DEFAULT_ALIASES, **(p.get("label_aliases") or {}))
    return {int(k): aliases.get(v, v) for k, v in p["labels"].items()}


class IMX500Parser:
    """IMX500 메타데이터(CnnOutputTensor) → Detection 목록.
    NMS 는 센서(IMX500) 안에서 끝나 있으므로 여기서는 임계값 필터 + 좌표 변환만 한다
    (점수 필터를 numpy 로 먼저 해서 남은 몇 개만 파이썬 루프)."""

    def __init__(self, cfg, camera, root="."):
        p = cfg["perception"]
        self.imx = camera.imx500
        self.picam2 = camera.picam2
        self.labels = load_labels(p, root)
        self.wanted = {k for k, v in self.labels.items()}
        self.thr = float(p["score_threshold"])
        intr = getattr(self.imx, "network_intrinsics", None)
        preset = MODEL_PRESETS.get(p.get("model_preset") or "", {})

        def pick(key, default):
            if p.get(key) is not None:            # config 명시값 우선
                return p[key]
            if key in preset:
                return preset[key]
            if intr is not None and getattr(intr, key, None) is not None:
                return getattr(intr, key)        # rpk 에 내장된 intrinsics
            return default
        self.bbox_norm = bool(pick("bbox_normalization", False))
        self.bbox_xy = pick("bbox_order", "yx") == "xy"
        self.in_w, self.in_h = self.imx.get_input_size()
        self._inv_hw = np.array([1 / self.in_h, 1 / self.in_w, 1 / self.in_h, 1 / self.in_w], np.float32)

    def parse(self, meta) -> list[Detection]:
        out = self.imx.get_outputs(meta, add_batch=True)
        if out is None:
            return []
        boxes = np.asarray(out[0][0], np.float32)
        scores = np.asarray(out[1][0], np.float32).reshape(-1)
        classes = np.asarray(out[2][0]).reshape(-1).astype(np.int64)
        n = len(scores)
        if len(out) > 3:
            # SSD 계열: out[3] = num_detections, ultralytics IMX export: out[3] = n_valid.
            # 둘 다 원소 1개짜리 '유효 검출 개수' → 앞의 n개만 사용 (나머지는 패딩).
            # 원소가 여러 개인 예외적인 모델이면 개수가 아니므로 무시하고 score 로만 거른다.
            o3 = np.asarray(out[3]).reshape(-1)
            if o3.size == 1:
                n = min(n, int(o3[0]))
        keep = np.flatnonzero(scores[:n] >= self.thr)
        dets = []
        for i in keep:
            name = self.labels.get(int(classes[i]))
            if name is None:
                continue
            b = boxes[i]
            if self.bbox_xy:                      # (x0,y0,x1,y1) → (y0,x0,y1,x1)
                b = b[[1, 0, 3, 2]]
            if self.bbox_norm:                    # 입력 픽셀 좌표 → 0..1 (정사각이 아닐 때도 정확)
                b = b * self._inv_hw
            x, y, w, h = self.imx.convert_inference_coords(tuple(float(v) for v in b), meta, self.picam2)
            dets.append(Detection(name, float(scores[i]), (float(x), float(y), float(w), float(h))))
        return dets


_COLORS_BGR = {"red": (40, 40, 235), "yellow": (30, 210, 235), "green": (80, 220, 60)}


class SimDetector:
    """월드 객체를 카메라 모델로 투영해 IMX500 같은 검출 결과를 생성.
    추론 주기(infer_hz)·지연(infer_latency_ms)·박스 잡음·미검출·오검출을 흉내내어
    트래커/히스테리시스/거리추정/정지 정확도를 하드웨어 없이 검증."""

    def __init__(self, cfg, cam, track, vehicle, seed=1):
        s = cfg["sim"]
        self.cam, self.track, self.veh = cam, track, vehicle
        self.hz = float(s["infer_hz"])
        self.lat = float(s["infer_latency_ms"]) / 1e3
        self.rng = np.random.default_rng(seed)
        self.slot = LatestSlot()
        self.sim_time_fn = time.monotonic
        self.t0 = time.monotonic()
        self._run = False
        self._last_lights = []
        self.p_miss = 0.1
        self.p_false = 0.03
        self.events = []

    def start(self):
        self._run = True
        self.th = threading.Thread(target=self._loop, name="sim_imx500", daemon=True)
        self.th.start()

    def stop(self):
        self._run = False

    def detect(self, t_rel):
        p, th = self.veh.pose()
        dets, lights = [], []
        for ob in self.track.objects:
            if ob.appear_dist > 0 and ob.t_on >= 1e9:
                L = self.track.length
                lap = int(self.veh.progress // L) if self.track.closed else 0
                ahead = (ob.s - self.veh.progress % L) if self.track.closed else ob.s - self.veh.progress
                if lap == ob.lap and 0 < ahead <= ob.appear_dist:
                    ob.t_on, ob.t_off = t_rel, t_rel + ob.duration
                    self.events.append((t_rel, f"sim_{ob.cls}_appear"))
            if not ob.active(t_rel):
                continue
            box, Y = self.cam.project_object(ob, p, th)
            if box is None or Y > 350:
                continue
            if self.rng.random() < self.p_miss:
                continue
            box = tuple(np.asarray(box) + self.rng.normal(0, 1.2, 4))
            if ob.cls == "light":
                col = ob.light_color(t_rel)
                cls = f"light_{col}"
                lights.append((box, col))
            else:
                cls = ob.cls
            dets.append(Detection(cls, 0.8, box))
        if self.rng.random() < self.p_false:
            # 한 프레임짜리 오검출 (트래커의 N프레임 확인이 걸러내야 함)
            W, H = self.cam.main_size
            cls = self.rng.choice(["person", "stop", "light_red"])
            dets.append(Detection(str(cls), 0.5, (self.rng.uniform(0, W - 60), self.rng.uniform(0, H - 80), 40, 60)))
        self._last_lights = lights
        return dets

    def color_crop(self, box):
        """신호등 박스 내부 색 패치 생성 (실차에서는 main 스트림 crop)."""
        best, bi = None, 0.0
        for b, col in self._last_lights:
            v = iou(b, box)
            if v > bi:
                best, bi = col, v
        h, w = max(8, int(box[3])), max(4, int(box[2]))
        patch = np.full((h, w, 3), 30, np.uint8)
        if best is not None and bi > 0.2:
            cy = {"red": 0.2, "yellow": 0.5, "green": 0.8}[best]
            cv2.circle(patch, (w // 2, int(cy * h)), max(2, w // 3), _COLORS_BGR[best], -1)
        return patch

    def _loop(self):
        nxt = time.monotonic()
        while self._run:
            t_cap = time.monotonic()
            dets = self.detect(t_cap - self.t0)
            time.sleep(self.lat)                      # 추론 지연
            self.slot.put(DetectionFrame(t_cap, dets))
            nxt += 1.0 / self.hz
            time.sleep(max(0.0, nxt - time.monotonic()))
