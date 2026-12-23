#!/usr/bin/env python3
"""버튼으로 하나씩 돌리고 O/X 로 체크하는 바퀴 테스트 화면 (PC·휴대폰 브라우저).

  python3 tools/test_panel.py          # Pi 에서 → PC 브라우저로 http://<Pi IP>:8090
  python3 tools/test_panel.py --sim    # 하드웨어 없이 화면만 연습

모든 동작은 정해진 시간 뒤 저절로 멈추고, [정지] 버튼으로 언제든 멈출 수 있다.
체크 결과는 runs/test_results.json 에 저장된다. main.py / manual_drive.py 와 동시에 쓸 수 없다 (시리얼 공유).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.comm.protocol import F_RAW  # noqa: E402
from racer.comm.serial_link import Command, LinkError  # noqa: E402
from racer.config import ROOT, load_config  # noqa: E402
from tools.common import open_link  # noqa: E402

RESULTS = os.path.join(ROOT, "runs", "test_results.json")
WAIT_S = 3.0           # 버튼을 누른 뒤 출발까지
MAX_PWM = 200          # 78 %


def pct(p):
    return min(MAX_PWM, int(round(255 * p / 100)))


def _go(left, right, sec):
    return [(sec, left, right)]


def _tests():
    t = [dict(id="power", n="1", name="모터 전원", ask="빨간 모터 드라이버에 불이 켜졌나? (배터리 스위치 켜기)", run=None)]
    for k, p in enumerate((47, 55, 63, 71), 1):
        v = pct(p)
        t.append(dict(id=f"lv{k}", n=f"2-{k}", name=f"힘 {p}%", ask="4바퀴가 다 돌았나? (앞으로 0.8초 → 쉬고 → 뒤로 0.8초)",
                      run=_go(v, v, 0.8) + _go(0, 0, 1.2) + _go(-v, -v, 0.8)))
    f = pct(71)
    t += [
        dict(id="fwd", n="3", name="직진 0.5초", ask="라인 센서 쪽으로, 똑바로 갔나?", run=_go(f, f, 0.5)),
        dict(id="dist", n="4", name="직진 1초 거리 재기", ask="몇 cm 갔나? 줄자로 재서 적기", run=_go(f, f, 1.0), num="cm"),
        dict(id="right", n="5-1", name="제자리 오른쪽 돌기 0.6초", ask="오른쪽으로 돌았나? 몇 도쯤 돌았는지 적기", run=_go(f, -f, 0.6), num="도"),
        dict(id="left", n="5-2", name="제자리 왼쪽 돌기 0.6초", ask="왼쪽으로 돌았나? 몇 도쯤 돌았는지 적기", run=_go(-f, f, 0.6), num="도"),
    ]
    return t


TESTS = _tests()
BY_ID = {t["id"]: t for t in TESTS}


class Runner:
    def __init__(self, link):
        self.link = link
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()
        self.now = None            # 실행 중인 테스트 id
        self.phase = ""

    def _send(self, left, right):
        # 왼쪽 = v - d, 오른쪽 = v + d (PWM). speed_cms 는 전송 때 ×10 된다
        self.link.send(Command(time.monotonic(), int(round((right - left) / 2)), (left + right) / 20.0, 0.0, flags=F_RAW))

    def _drive(self, left, right, sec):
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            if self.stop_ev.is_set():
                return False
            self._send(left, right)
            time.sleep(0.04)
        return True

    def _job(self, t):
        try:
            self.phase = "wait"
            if not self._drive(0, 0, WAIT_S):
                return
            self.phase = "run"
            for sec, left, right in t["run"]:
                if not self._drive(left, right, sec):
                    return
        finally:                    # 어떤 경우에도 정지 (keepalive 가 마지막 명령을 반복하므로 0 을 확실히 보낸다)
            for _ in range(5):
                self._send(0, 0)
                time.sleep(0.03)
            self.phase = ""
            self.now = None

    def start(self, tid):
        t = BY_ID.get(tid)
        with self.lock:
            if t is None or not t["run"] or self.now:
                return False
            self.stop_ev.clear()
            self.now = tid
        threading.Thread(target=self._job, args=(t,), daemon=True).start()
        return True

    def stop(self):
        self.stop_ev.set()
        self._send(0, 0)

    def state(self):
        s = self.link.status or {}
        return dict(now=self.now, phase=self.phase, link=time.monotonic() - s.get("t", 0.0) < 0.6)


def load_results():
    try:
        with open(RESULTS, encoding="utf8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_result(tid, ok, note):
    r = load_results()
    r[tid] = dict(name=BY_ID[tid]["name"], ok=ok, note=str(note)[:200], time=time.strftime("%m-%d %H:%M:%S"))
    os.makedirs(os.path.dirname(RESULTS), exist_ok=True)
    with open(RESULTS + ".tmp", "w", encoding="utf8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    os.replace(RESULTS + ".tmp", RESULTS)
    return r


PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RC카 테스트</title><style>
body{margin:0;background:#f4f5f7;color:#1c2330;font:16px/1.5 "Malgun Gothic","Apple SD Gothic Neo",sans-serif;word-break:keep-all}
header{position:sticky;top:0;background:#fff;border-bottom:1px solid #d9dde4;padding:12px 16px;z-index:2}
.in{max-width:760px;margin:0 auto}.bar{display:flex;gap:12px;align-items:center}
h1{font-size:19px;margin:0;flex:1}#st{font-size:15px;margin-top:6px;min-height:23px}
button{font:inherit;border-radius:8px;border:1px solid #b9c0cc;background:#fff;color:inherit;padding:9px 16px;min-height:44px;cursor:pointer}
button:focus-visible,input:focus-visible{outline:3px solid #7aa7ff}button:disabled{opacity:.4;cursor:default}
#stop{background:#c62828;border-color:#c62828;color:#fff;font-weight:700;padding:12px 28px}
.go{background:#1f56c5;border-color:#1f56c5;color:#fff;font-weight:700}
main{padding:14px 16px 60px}.tip{background:#fff4d6;border:1px solid #ecd38a;border-radius:8px;padding:10px 14px;margin-bottom:14px}
.t{background:#fff;border:1px solid #d9dde4;border-radius:10px;padding:14px 16px;margin-bottom:10px}
.t.on{border-color:#1f56c5}.t b{font-size:17px}.t p{margin:2px 0 10px;color:#4a5466}
.r{display:flex;gap:8px;flex-wrap:wrap;align-items:center}input{font:inherit;padding:9px;border:1px solid #b9c0cc;border-radius:8px;width:150px;min-height:44px;box-sizing:border-box}
.y{background:#1d7a3e;border-color:#1d7a3e;color:#fff}.n{background:#5b6472;border-color:#5b6472;color:#fff}.res{font-size:14px;color:#4a5466}
</style><header><div class="in"><div class="bar"><h1>RC카 테스트</h1><button id="stop">정지</button></div><div id="st" role="status"></div></div></header>
<main class="in"><div class="tip">실행을 누르면 <b>3초 뒤</b> 움직이고 저절로 멈춰. 차 앞뒤로 50cm를 비우고 손을 떼. 키보드 스페이스바로도 정지할 수 있어.</div><div id="l"></div></main>
<script>
const T=__TESTS__;let R=__RESULTS__;const $=s=>document.querySelector(s);
const post=(p,b)=>fetch(p,{method:'POST',headers:{'X-Panel':'1'},body:JSON.stringify(b||{})}).then(r=>r.json());
const L=$('#l');
for(const t of T){const d=document.createElement('div');d.className='t';d.id='t-'+t.id;
 d.innerHTML=`<b>${t.n}. ${t.name}</b><p>${t.ask}</p><div class="r">${t.run?'<button class="go">실행</button>':''}
 <input placeholder="${t.num?t.num+' 적기':'메모 (선택)'}" aria-label="${t.name} 메모"><button class="ok">됐어</button><button class="no">안 됐어</button><span class="res"></span></div>`;
 L.append(d);const q=s=>d.querySelector(s);
 if(t.run)q('.go').onclick=()=>post('/run',{id:t.id});
 const mark=ok=>post('/check',{id:t.id,ok,note:q('input').value}).then(r=>{R=r;show()});
 q('.ok').onclick=()=>mark(true);q('.no').onclick=()=>mark(false);
 if(R[t.id])q('input').value=R[t.id].note}
function show(){for(const t of T){const d=$('#t-'+t.id),r=R[t.id];d.querySelector('.ok').className='ok'+(r&&r.ok?' y':'');
 d.querySelector('.no').className='no'+(r&&!r.ok?' n':'');d.querySelector('.res').textContent=r?'저장됨 '+r.time:''}}
const stop=()=>post('/stop');$('#stop').onclick=stop;
addEventListener('keydown',e=>{if(e.code==='Space'&&e.target.tagName!=='INPUT'){e.preventDefault();stop()}});
async function tick(){let s;try{s=await (await fetch('/state')).json()}catch(e){$('#st').textContent='파이랑 연결이 끊겼어. 파이가 켜져 있는지 봐줘.';return}
 const t=T.find(x=>x.id===s.now);$('#st').textContent=!s.link?'아두이노 응답이 없어. USB 선을 확인해.':t?(s.phase==='wait'?'곧 움직여! 손 떼: ':'움직이는 중: ')+t.n+'. '+t.name:'준비됐어. 하나씩 실행해봐.';
 document.querySelectorAll('.go').forEach(b=>b.disabled=!!s.now||!s.link);for(const x of T)$('#t-'+x.id).classList.toggle('on',x.id===s.now)}
show();tick();setInterval(tick,300);
</script></html>"""


def make_handler(runner):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _out(self, body, ctype="application/json", code=200):
            b = body.encode() if isinstance(body, str) else json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype + "; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == "/":
                esc = lambda o: json.dumps(o, ensure_ascii=False).replace("<", "\\u003c")  # noqa: E731
                self._out(PAGE.replace("__TESTS__", esc(TESTS)).replace("__RESULTS__", esc(load_results())), "text/html")
            elif self.path == "/state":
                self._out(runner.state())
            else:
                self._out({}, code=404)

        def do_POST(self):
            if self.headers.get("X-Panel") != "1":      # 다른 웹페이지가 몰래 보내는 요청 차단
                return self._out({}, code=403)
            try:
                b = json.loads(self.rfile.read(min(4096, int(self.headers.get("Content-Length") or 0))) or b"{}")
            except ValueError:
                b = {}
            if self.path == "/stop":
                runner.stop()
                self._out({"ok": True})
            elif self.path == "/run":
                self._out({"ok": runner.start(b.get("id"))})
            elif self.path == "/check" and b.get("id") in BY_ID:
                self._out(save_result(b["id"], bool(b.get("ok")), b.get("note", "")))
            else:
                self._out({}, code=404)
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()
    try:
        link, ard = open_link(load_config(), a.sim)
    except LinkError as e:
        print(f"✖ {e}")
        return 2
    link.start()
    runner = Runner(link)
    runner._send(0, 0)
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), make_handler(runner))
    print(f"panel ready: http://<Pi IP>:{a.port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop()
        link.stop()
        if ard:
            ard.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
