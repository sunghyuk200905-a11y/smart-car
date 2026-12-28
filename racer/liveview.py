"""주행 중 실시간 화면: 컬러 카메라 + 차선 + 인식 박스 + 상태, 그리고 정지 버튼 (main.py --view).

제어 스레드와 분리된 저빈도(약 10fps) 그리기 전용. 최신 값을 엿보기만 하므로 주행 지연에 영향을 주지 않는다."""
from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from .config import ROOT
from .lane.birdseye import ground_to_image_h, load_homography
from .lane.detector import poly_eval

PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RC카 화면</title><style>body{margin:0;background:#14181f;color:#eef1f5;font:17px/1.5 "Malgun Gothic",sans-serif;text-align:center;word-break:keep-all}
img{display:block;margin:12px auto 0;width:min(96vw,860px);background:#000;aspect-ratio:4/3}#s{min-height:27px;margin:12px}
button{font:inherit;font-weight:700;background:#c62828;color:#fff;border:0;border-radius:8px;padding:14px 56px;min-height:52px;cursor:pointer}
p{color:#aab3c0;font-size:15px}</style><img id="v" alt="차 카메라 화면"><div id="s" role="status">연결 중</div><button id="b">정지</button>
<p>노랑: 알아본 테이프, 파란 띠: 가려는 길, 빨간 네모: 앞의 물체. 오른쪽 위 지도의 주황색은 끊긴 곳을 이은 선. 스페이스바로도 정지</p><script>
const s=document.getElementById('s'),v=document.getElementById('v');let ok=false;
const stop=()=>fetch('/stop',{method:'POST',headers:{'X-Panel':'1'}});document.getElementById('b').onclick=stop;
addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();stop()}});
setInterval(async()=>{try{const j=await(await fetch('/state')).json();s.textContent=j.text;if(!ok){ok=true;v.src='/stream?'+Date.now()}}
catch(e){s.textContent='주행이 끝났어';ok=false}},400);</script></html>"""


class LiveView:
    def __init__(self, racer, port=8080):
        self.r = racer
        self.stop_ev = threading.Event()
        self.jpg = None
        self.t_go = None                 # 출발 예정 시각 (대기 표시용)
        self._run = True
        cam = racer.cfg["camera"]
        self.H = load_homography(cam, racer.lores, ROOT)
        self.scale = np.array(racer.cfg["camera"]["main_size"], float) / np.array(racer.lores, float)
        self.srv = ThreadingHTTPServer(("0.0.0.0", port), self._handler())
        self.srv.daemon_threads = True
        threading.Thread(target=self.srv.serve_forever, name="view_http", daemon=True).start()
        threading.Thread(target=self._loop, name="view_draw", daemon=True).start()

    def text(self):
        if self.t_go and time.monotonic() < self.t_go:
            s = f"{self.t_go - time.monotonic():.0f}초 뒤 출발! 손 떼고 비켜줘"
            if self.r.no_motor:
                s = "카메라 맞추는 중 (바퀴 꺼짐)"
            if self.r.corr is not None and self.r.corr_out is not None:
                o = self.r.corr_out
                s += (f" · 길 {o.length:.0f}cm 보임" if o.length > 12 else " · 아직 길이 안 보여")
                s += f" · 카메라 각도 {self.r.tilt[0]:.0f}도" if self.r.tilt else " · 카메라 각도 못 맞춤"
            return s
        if self.stop_ev.is_set():
            return "정지했어"
        if self.r.corr is not None:
            why = getattr(self.r, "last_why", None)
            o = self.r.corr_out
            if why is None or o is None:
                return "카메라 준비 중"
            return {"drive": f"길 따라 달리는 중 {self.r.v_plan:.0f}cm/s", "pivot": "제자리에서 도는 중",
                    "obstacle": "앞에 물체가 있어서 멈춤. 치우면 다시 출발해", "recover": "길을 놓쳐서 후진하고 다시 찾는 중", "end": "갈 길이 안 보여서 멈춤", "lost": "파란 테이프가 안 보여서 멈춤",
                    "no_tilt": "두 줄이 잘 안 보여서 출발 못 함. 차를 직선 가운데에 놓아줘",
                    "hw_stop": "아두이노 연결 이상으로 멈춤"}.get(why, "준비 중")
        beh = getattr(self.r, "last_beh", None)
        if beh is None:
            return "카메라 준비 중"
        why = beh.reason or ""
        c = self.r.corner
        if why.startswith("person"):
            return "사람을 보고 " + ("멈춤" if beh.v_limit <= 1 else "천천히 가는 중")
        if why and why != "none":
            return f"표지판이나 신호등 때문에 속도 조절 중 ({why})"
        if c is not None and c.state != "idle":
            return {"approach": "커브로 가는 중", "pivot": "커브 도는 중", "settle": "커브 끝, 차선 찾는 중"}[c.state]
        return f"달리는 중 {self.r.v_plan:.0f}cm/s" if self.r.v_plan > 1 else "길을 못 찾아서 멈춤"

    def draw(self):
        r = self.r
        img = None
        lock = getattr(r.cam, "_main_lock", None)
        if lock is not None:
            r.cam.view_color = True
            with lock:
                img = r.cam._main.copy() if r.cam._main_t else None
        if img is None:
            _, fr = r.frame_slot.peek()
            if fr is None:
                return None
            img = cv2.resize(cv2.cvtColor(fr.y, cv2.COLOR_GRAY2BGR), tuple(r.cfg["camera"]["main_size"]))
        if r.corr is not None:
            return self._draw_corridor(img)
        _, st = r.state_slot.peek()
        if st is not None and st.valid:
            be = r.lane.det.be
            ys = np.linspace(be.y0, be.y1, 25)
            half = 0.5 * r.lane.lane_w
            for off, col, w in ((-half, (255, 120, 0), 3), (half, (0, 0, 255), 3), (0.0, (0, 220, 0), 5)):
                p = np.stack([poly_eval(st.coef, ys) + off, ys, np.ones_like(ys)], 1) @ self.H.T
                p = p[:, :2] / p[:, 2:3] * self.scale
                p = p[np.isfinite(p).all(1) & (np.abs(p) < 5000).all(1)]
                if len(p) > 1:
                    cv2.polylines(img, [p.astype(np.int32)], False, col, w, cv2.LINE_AA)
        for t in list(r.tracker.tracks):
            x, y, w, h = (int(q) for q in t.box)
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 230, 255), 2)
            cv2.putText(img, f"{t.cls} {t.score:.2f}", (x + 3, max(16, y + 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 230, 255), 2)
        return img

    def _draw_corridor(self, img):
        """파란 테이프로 인식한 곳 = 노랑, 가려는 길 = 초록, 향하는 점 = 빨강."""
        r = self.r
        _, fr = r.frame_slot.peek()
        if fr is not None and fr.c is not None:
            m = cv2.resize((fr.c > 128 + r.corr.thr).astype(np.uint8), (img.shape[1], img.shape[0]),
                           interpolation=cv2.INTER_NEAREST)
            m[cv2.resize(r.corr.own, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST) == 0] = 0
            img[m > 0] = img[m > 0] // 2 + np.array([0, 115, 127], np.uint8)
        o = r.corr_out
        if o is not None and len(o.path) > 1:
            H = ground_to_image_h(r.cfg["camera"], r.lores)
            sgn = np.sign(H[2] @ np.array([0, 60, 1.0]))

            def proj(q):
                p = np.column_stack([q, np.ones(len(q))]) @ H.T
                good = p[:, 2] * sgn > 1e-6
                uv = p[:, :2] / np.where(np.abs(p[:, 2:3]) < 1e-9, 1e-9, p[:, 2:3]) * self.scale
                return uv, good & (np.abs(uv) < 5000).all(1)
            blocked = r.obst is not None and r.obst.blocked
            q = o.path[o.path[:, 1] > r.cfg["camera"]["y_from_rear_axle_cm"] + 4][::3]
            if len(q) > 2:                          # 차 폭만 한 띠로 갈 길을 그린다
                t = np.gradient(q, axis=0)
                t /= np.hypot(*t.T)[:, None] + 1e-6
                nrm = np.stack([t[:, 1], -t[:, 0]], 1) * 6.5
                (l, gl), (e, ge) = proj(q - nrm), proj(q + nrm)
                g = gl & ge
                lay = img.copy()
                col = (60, 60, 230) if blocked else (235, 150, 40)
                for i in range(len(q) - 1):
                    if g[i] and g[i + 1]:
                        cv2.fillConvexPoly(lay, np.array([l[i], l[i + 1], e[i + 1], e[i]]).astype(np.int32), col)
                cv2.addWeighted(lay, 0.55, img, 0.45, 0, dst=img)
            if r.obst is not None and r.obst.box is not None:
                uv, g = proj(np.array([r.obst.box]))
                if g[0]:
                    x, y = uv[0].astype(int)
                    cv2.rectangle(img, (x - 45, y - 45), (x + 45, y + 45), (0, 0, 255), 4)
            self._minimap(img, o)
        return img

    def _minimap(self, img, o):
        """오른쪽 위: 차가 기억하는 지도 (흰색 테이프, 주황색 이은 선, 파란 길)."""
        from .corridor import LH, LW, X0, Y1
        k = self.r.corr
        M = k._l2w(Y1)
        M[:, 2] -= 0.5
        t = cv2.warpAffine(k.E, M, (LW, LH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP) > 0.4
        m = np.full((LH, LW, 3), 30, np.uint8)
        v = k.virtual
        if v is not None and v.shape == t.shape:
            m[v > 0] = (0, 150, 255)
        m[t] = (235, 235, 235)
        m = cv2.resize(m, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_NEAREST)
        p = np.stack([(o.path[:, 0] - X0) * 1.5, (Y1 - o.path[:, 1]) * 1.5], 1).astype(np.int32)
        cv2.polylines(m, [p], False, (235, 150, 40), 3, cv2.LINE_AA)
        cx, cy = int(-X0 * 1.5), int(Y1 * 1.5)
        cv2.rectangle(m, (cx - 9, cy - 16), (cx + 9, cy + 16), (90, 220, 90), -1)
        h, w = m.shape[:2]
        img[8:8 + h, img.shape[1] - w - 8:img.shape[1] - 8] = m

    def _loop(self):
        while self._run:
            try:
                img = self.draw()
                if img is not None:
                    ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ok:
                        self.jpg = enc.tobytes()
            except Exception as e:      # 화면 문제로 주행이 멈추면 안 된다
                self.err = e
            time.sleep(0.1)

    def _handler(self):
        me = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _out(self, b, ct, code=200):
                self.send_response(code)
                self.send_header("Content-Type", ct)
                self.send_header("Content-Length", str(len(b)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                if self.path == "/":
                    self._out(PAGE.encode(), "text/html; charset=utf-8")
                elif self.path == "/state":
                    self._out(json.dumps({"text": me.text()}, ensure_ascii=False).encode(), "application/json; charset=utf-8")
                elif self.path == "/frame.jpg":
                    self._out(me.jpg or b"", "image/jpeg")
                elif self.path.startswith("/stream"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                    self.end_headers()
                    try:
                        while me._run:
                            if me.jpg:
                                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + me.jpg + b"\r\n")
                            time.sleep(0.1)
                    except OSError:
                        pass
                else:
                    self._out(b"", "text/plain", 404)

            def do_POST(self):
                if self.path == "/stop" and self.headers.get("X-Panel") == "1":
                    me.stop_ev.set()
                    return self._out(b"{}", "application/json")
                self._out(b"{}", "application/json", 403)
        return H

    def close(self):
        self._run = False
        self.srv.shutdown()
        self.srv.server_close()
