#!/usr/bin/env python3
"""차선 인식 튜닝 (모니터 없는 Pi 에서도: 브라우저로 봄).

라이브 (Pi 카메라):
  python3 tools/lane_debug.py
  → PC 브라우저로  http://<Pi IP>:8080   (카메라 화면 + 버드아이뷰 이진화 + 수치)
  → 파라미터를 바로 바꿔 보기:  http://<Pi IP>:8080/set?lane.adaptive_c=-10&lane.adaptive_block=31
     (화면 아래에 현재 값과 차선 측정 비율이 나온다. 좋은 값은 config.yaml 에 직접 적는다)
저장 이미지 (tools/capture.py 결과, PC 에서도 가능):
  python3 tools/lane_debug.py --images captures/20261220_101500 [--set lane.adaptive_c=-10]
  → 같은 폴더의 debug/ 에 오버레이 PNG + 요약 (측정 비율, 처리시간)

화면 읽는 법:
  왼쪽  = 카메라(lores Y) 위에 찾은 왼쪽/오른쪽 차선(파랑/빨강), 중심선(초록), Pure Pursuit 목표점
  오른쪽 = 버드아이뷰 이진화. 차선 테이프만 흰색이어야 좋다
         흰 점(잡음)이 많으면 adaptive_c 를 더 음수로, 테이프가 끊기면 덜 음수로
"""
from __future__ import annotations

import argparse
import glob
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qsl, urlparse

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tools.common import ROOT, open_camera  # noqa: E402
from racer.config import load_config, set_path  # noqa: E402
from racer.control.steering import PurePursuit  # noqa: E402
from racer.lane.birdseye import load_homography  # noqa: E402
from racer.lane.detector import LaneTracker, poly_eval  # noqa: E402


class LaneView:
    def __init__(self, cfg):
        self.cfg = cfg
        self.size = tuple(cfg["camera"]["lores_size"])
        self.H = load_homography(cfg["camera"], self.size, ROOT)
        self.lt = LaneTracker(cfg, self.H, self.size)
        c = dict(cfg["control"], _cam_y=cfg["camera"]["y_from_rear_axle_cm"])
        self.pp = PurePursuit(c, cfg["vehicle"]["wheelbase_cm"])
        self.n = 0
        self.n_meas = 0
        self.ms = []

    def stats(self):
        p95 = float(np.percentile(self.ms, 95)) if self.ms else 0.0
        return {"frames": self.n, "measured_pct": 100.0 * self.n_meas / max(1, self.n), "ms_p95": p95}

    def _ground_to_img(self, xs, ys):
        pts = np.stack([xs, ys, np.ones_like(xs)], 1) @ self.H.T
        return pts[:, :2] / pts[:, 2:3]

    def process(self, y, t):
        t0 = time.perf_counter()
        st = self.lt.process(y, t, 0.0, 0.0, self.n)
        self.ms.append((time.perf_counter() - t0) * 1e3)
        self.ms = self.ms[-300:]
        self.n += 1
        self.n_meas += int(st.measured)
        return st, self.render(y, st)

    def render(self, y, st):
        d = self.lt.det
        be = d.be
        cam = cv2.cvtColor(y, cv2.COLOR_GRAY2BGR)
        ys = np.linspace(be.y0, be.y1, 25)
        half = 0.5 * d.lane_w
        if st.valid:
            for off, col in ((-half, (255, 120, 0)), (half, (0, 0, 255)), (0.0, (0, 220, 0))):
                xs = poly_eval(st.coef, ys) + off
                p = self._ground_to_img(xs, ys)
                ok = np.isfinite(p).all(1)
                cv2.polylines(cam, [p[ok].astype(np.int32)], False, col, 2 if off == 0 else 1)
            self.pp.compute(st.coef, 50.0)
            tx, ty = self.pp.last_target
            tp = self._ground_to_img(np.array([tx]), np.array([ty]))[0]
            if np.isfinite(tp).all():
                cv2.circle(cam, (int(tp[0]), int(tp[1])), 5, (0, 255, 255), -1)
        bev = cv2.cvtColor(d.bin, cv2.COLOR_GRAY2BGR)
        rows = (be.y1 - ys) / be.cm_per_px_y
        for prev, col in ((d.prev_left, (255, 120, 0)), (d.prev_right, (0, 0, 255))):
            if prev is not None:
                cols = be.x_cm_to_col(poly_eval(prev, ys))
                cv2.polylines(bev, [np.stack([cols, rows], 1).astype(np.int32)], False, col, 1)
        if st.stopline_cm == st.stopline_cm:
            r = int((be.y1 - st.stopline_cm) / be.cm_per_px_y)
            cv2.line(bev, (0, r), (bev.shape[1], r), (0, 255, 255), 1)
        bev = cv2.resize(bev, (int(bev.shape[1] * cam.shape[0] / bev.shape[0]), cam.shape[0]),
                         interpolation=cv2.INTER_NEAREST)
        img = np.hstack([cam, bev])
        bar = np.zeros((70, img.shape[1], 3), np.uint8)
        s = self.stats()
        L = self.cfg["lane"]
        lines = [
            f"mode={st.mode:<6} lat={st.lateral_err_cm:+6.1f}cm head={st.heading_err_deg:+5.1f}deg "
            f"curv={st.curvature * 100:+.2f}/m q={st.quality:.2f} L/R={st.n_left}/{st.n_right}",
            f"measured {s['measured_pct']:.0f}%  lane {s['ms_p95']:.2f}ms p95  "
            f"stopline={'-' if st.stopline_cm != st.stopline_cm else f'{st.stopline_cm:.0f}cm'}",
            f"adaptive_c={L['adaptive_c']} block={L['adaptive_block']} lane_width={L['lane_width_cm']} "
            f"color={L['lane_color']}",
        ]
        for i, tx in enumerate(lines):
            cv2.putText(bar, tx, (6, 18 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        return np.vstack([img, bar])


def run_images(a, cfg):
    files = sorted(glob.glob(os.path.join(a.images, "y_*.png"))) or sorted(glob.glob(os.path.join(a.images, "*.png")))
    if not files:
        raise SystemExit(f"{a.images} 에 y_*.png 가 없습니다 (tools/capture.py 결과 폴더를 지정)")
    out = os.path.join(a.images, "debug")
    os.makedirs(out, exist_ok=True)
    view = LaneView(cfg)
    for i, f in enumerate(files):
        y = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if y.shape[::-1] != view.size:
            y = cv2.resize(y, view.size, interpolation=cv2.INTER_AREA)
        # 정지 이미지 묶음이라 이전 프레임 추적은 의미가 적다 → 매 장 3번 처리해 수렴시킨 결과를 저장
        for k in range(3):
            st, img = view.process(y, i + k * 0.03)
        cv2.imwrite(os.path.join(out, os.path.basename(f).replace("y_", "debug_")), img)
    s = view.stats()
    print(f"{len(files)}장: 측정 성공 {s['measured_pct']:.0f}%, 처리 p95 {s['ms_p95']:.2f} ms → {out}")
    return 0


class Live:
    def __init__(self, cfg, sim):
        self.base_cfg = cfg
        self.cfg = cfg
        self.view = LaneView(cfg)
        self.jpg = None
        self.lock = threading.Lock()
        self.cam, self.ctx = open_camera(cfg, sim)
        self.run = True

    def apply(self, params):
        import copy
        import yaml
        cfg = copy.deepcopy(self.cfg)
        for k, v in params:
            set_path(cfg, k, yaml.safe_load(v))
        view = LaneView(cfg)          # remap 맵 등을 새로 만든다
        with self.lock:
            self.cfg, self.view = cfg, view
        return cfg

    def loop(self):
        self.cam.start()
        veh = self.ctx["vehicle"] if self.ctx else None
        while self.run:
            fr = self.cam.capture()
            if veh is not None:                 # 시뮬: 천천히 트랙을 따라 이동
                with veh.lock:
                    p, th = self.ctx["track"].pose_at((time.monotonic() * 40.0) % (self.ctx["track"].length - 10))
                    veh.p, veh.th = np.array(p), th
            with self.lock:
                _, img = self.view.process(fr.y, fr.t)
            ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                self.jpg = enc.tobytes()
        self.cam.stop()


def run_live(a, cfg):
    live = Live(cfg, a.sim)
    th = threading.Thread(target=live.loop, daemon=True)
    th.start()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/set":
                params = parse_qsl(u.query)
                try:
                    cfg2 = live.apply(params)
                    msg = "적용: " + ", ".join(f"{k}={v}" for k, v in params) + \
                          f"\n현재 lane: adaptive_c={cfg2['lane']['adaptive_c']} block={cfg2['lane']['adaptive_block']}"
                    code = 200
                except Exception as e:  # noqa: BLE001
                    msg, code = f"오류: {e}", 400
                self.send_response(code)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                self.wfile.write(msg.encode())
                return
            if u.path == "/frame.jpg":
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.end_headers()
                self.wfile.write(live.jpg or b"")
                return
            if u.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while live.run:
                        j = live.jpg
                        if j:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + j + b"\r\n")
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write("""<html><body style="background:#222;color:#eee;font-family:sans-serif">
<h3>RC Racer lane_debug</h3><img src="/stream" style="max-width:100%">
<p>파라미터 변경 예: <code>/set?lane.adaptive_c=-10&amp;lane.adaptive_block=31</code></p></body></html>""".encode())

    srv = ThreadingHTTPServer(("0.0.0.0", a.port), H)
    print(f"브라우저로 http://<Pi IP>:{a.port}  (Pi IP 확인: hostname -I)   종료 Ctrl+C")
    try:
        if a.seconds:
            threading.Thread(target=srv.serve_forever, daemon=True).start()
            time.sleep(a.seconds)
        else:
            srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        live.run = False
        th.join(timeout=2)
        srv.server_close()
    s = live.view.stats()
    print(f"\n{s['frames']} 프레임: 측정 성공 {s['measured_pct']:.0f}%, 처리 p95 {s['ms_p95']:.2f} ms")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default=None, help="tools/capture.py 결과 폴더 (없으면 라이브 카메라)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--set", action="append", default=[], help="key.path=value")
    ap.add_argument("--sim", action="store_true", help="(라이브) 시뮬레이터 카메라")
    ap.add_argument("--seconds", type=float, default=None, help="(라이브) 이 시간 후 종료")
    a = ap.parse_args()
    cfg = load_config(None, None, a.set)
    return run_images(a, cfg) if a.images else run_live(a, cfg)


if __name__ == "__main__":
    sys.exit(main())
