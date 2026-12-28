#!/bin/bash
# 자율주행 업그레이드 설치. 지금 쓰는 ~/go, black.py, racer 폴더는 안 바꾼다.
set -e
cd ~/rc_racer
test -f black.py || { echo "black.py 가 없어서 멈춤"; exit 1; }
cat > up.py <<'EOF_FILE'
"""자율주행 업그레이드 (racer 원본은 안 고치고 실행할 때만 덧씌운다).

  python3 up.py home --mode safe --view ...   집 검은 테이프
  python3 up.py blue --mode safe --view ...   학교 파란 테이프 (설정은 config.yaml 그대로)

1) 부드러운 코너: 안쪽 바퀴를 아주 짧게 끊어 밀어서(꺾는 만큼 비율로) 멈춰 돌지 않고 둥글게 돈다
2) 자동 힘 조절: 카메라로 '안 움직인다'를 알아채면 힘을 올리고, 움직이면 천천히 내린다
3) 막힘 정지: 힘을 다 올려도 3초 동안 못 움직이면 끈다
4) 늦은 만큼 미리 계산: 화면이 찍힌 뒤 이미 돈 각도를 빼고 꺾는다
5) 약한 바퀴 보정: 계속 한쪽으로 쏠리면 조금씩 더 꺾어 준다
"""
import math, sys, time
from collections import deque

import cv2
import numpy as np

import black
from racer import camera as C, corridor as K, mapdrive as M, pipeline as P

now = time.monotonic
G = dict(th=2.0,          # 화면이 이만큼 바뀌어야 '움직였다' (출발 대기 중에 스스로 다시 잰다)
         wait=0.45, up=28.0, down=7.0, top=32.0, stuck=3.0,      # 힘: 기다림 s, 올림/내림 cm/s 매초, 최대, 포기 s
         full=24.0, slew=7.0, lag=0.10, ki=0.6, imax=0.35,       # 코너: 이 각도(도)면 안쪽 바퀴 정지, 변화 속도, 늦음 s, 쏠림 보정
         pon=42.0, poff=20.0, cap=46.0, fast=1.5)


class U:
    """한 번 달리는 동안의 상태."""
    R = None
    q = deque(maxlen=12)
    h = deque(maxlen=40)
    home = True

    @classmethod
    def reset(u):
        u.q.clear(); u.h.clear()
        u.mv = u.ok = u.last = u.t = 0.0
        u.add = u.r = u.i = u.acc = 0.0
        u.stop = False
        u.moving = True
        u.still = deque(maxlen=30)
        u.th = G["th"]
        u.d = 0.0


U.reset()


def see(y):
    """화면이 0.35초 전과 달라졌나 → 차가 움직이는 중. 전체 밝기 변화는 뺀다."""
    U.q.append(cv2.resize(y, (80, 60), interpolation=cv2.INTER_AREA).astype(np.int16))
    if len(U.q) < 11:
        return
    e = U.q[-1] - U.q[0]
    U.d = float(np.abs(e - int(e.mean())).mean())
    if U.R is not None and now() < U.R.hold_until:      # 출발 전 = 확실히 멈춰 있음 → 기준 재기
        U.still.append(U.d)
        if len(U.still) > 14:
            U.th = min(3.5, max(1.2, 2.2 * float(np.median(U.still))))
    U.moving = U.d > U.th
    if U.moving:
        U.mv = now()


def _cap(f):
    def cap(s):
        r = f(s)
        see(r.y)
        return r
    return cap


_init = P.Racer.__init__


def init(s, *a, **k):
    U.reset()
    U.R = s
    _init(s, *a, **k)


def turned(out, t):
    """화면이 찍힌 뒤 지금까지 + 바퀴가 반응할 때까지 이미 돌았을 각 (오른쪽 +)."""
    t0 = out.t - G["lag"]
    return sum(w * dt for q, w, dt in U.h if q > t0) * max(out.k_turn, 0.15)


def step(s, out, t):
    if out is None or t - out.t > s.hold or out.blind_cm > s.max_blind:
        s.pivoting, s.why = False, "lost"
        return 0.0, 0.0, 0.0
    if out.length < s.min_path:
        s.pivoting, s.why = False, "end"
        return 0.0, 0.0, 0.0
    dt, U.t = min(0.1, max(0.0, t - U.t)), t
    p = out.path
    d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    tx, ty = s.target = out.target
    a0 = math.atan2(tx, ty)
    a = a0 - max(-0.5, min(0.5, turned(out, t)))
    if s.pivoting:
        if abs(a) < math.radians(G["poff"]) or a * s.side < 0:
            s.pivoting = False
            U.r = s.side * 0.8
    elif abs(a) > math.radians(G["pon"]):
        s.pivoting, s.side = True, (1 if a > 0 else -1)
    if s.pivoting:
        s.why = "pivot"
        w = s.side * s.rate
        return 0.0, -w * s.B / 2, w
    s.why = "drive"
    U.i = max(-G["imax"], min(G["imax"], U.i + G["ki"] * a * dt))
    want = max(-1.0, min(1.0, a / math.radians(G["full"]) + U.i))
    m = G["slew"] * dt
    U.r += max(-m, min(m, want - U.r))
    fx, fy = (float(np.interp(2.0 * s.ld, d, p[:, i])) for i in (0, 1))
    bend = abs(math.atan2(fx - tx, fy - ty)) if d[-1] > 1.3 * s.ld else 0.6
    v = (s.v_slow + (s.v - s.v_slow) * max(0.0, 1.0 - max(bend, 1.5 * abs(a)) / 0.8)) * G["fast"]
    o, i = v, v * (1.0 - abs(U.r))                     # 바깥, 안쪽 바퀴
    l, r = (o, i) if U.r > 0 else (i, o)               # 오른쪽으로 꺾으면 왼쪽이 바깥
    return 0.5 * (l + r), 0.5 * (r - l), (l - r) / s.B


def power(s, v, d, pulse=True):
    """바퀴 명령 → 자동 힘 + 안쪽 바퀴 끊어 밀기. 반환 (v, d, w)."""
    t, R = now(), U.R
    dt, U.last = min(0.1, max(0.0, t - U.last)), t
    l, r = v - d, v + d
    if (abs(l) < 0.05 and abs(r) < 0.05) or t < R.hold_until or R.no_motor or R.hw_stop_reason or R.obst.blocked or (getattr(R, "need_tilt", False) and (getattr(R, "tilt", 1) is None or getattr(R, "_map_pending", 0) > 0)):
        U.ok = t
        U.add = max(0.0, U.add - G["down"] * dt)
        U.h.append((t, 0.0, dt))
        return v, d, -2 * d / s.B
    idle = t - max(U.mv, U.ok)
    if idle > G["stuck"] and U.add >= G["top"] * 0.9 and not U.stop:
        U.stop = True
        print("*** STUCK - STOP ***", flush=True)
        if R.logger:
            R.logger.event(t, "stuck stop")
    if U.stop:
        s.why = "stuck"
        return 0.0, 0.0, 0.0
    U.add = min(G["top"], U.add + G["up"] * dt) if idle > G["wait"] else max(0.0, U.add - G["down"] * dt)
    o = max(abs(l), abs(r))
    lo, inner = (abs(l) >= abs(r)), min(abs(l), abs(r))
    top = min(G["cap"], o + U.add)
    k = inner / o                                      # 안쪽 바퀴가 밀어야 할 비율
    if not pulse:                                      # 지도 주행: 원래 비율 그대로, 힘만 더한다
        n = inner * top / o
    elif v == 0:                                       # 제자리 회전: 양쪽 다 끝까지
        n = top
    else:
        U.acc += k
        n = top if U.acc >= 1.0 - 1e-6 else 0.0
        U.acc -= 1.0 if n else 0.0
    U.h.append((t, (l - r) / s.B, dt))                 # 평균 회전 (끊어 밀기 전)
    a, b = (top, n) if lo else (n, top)
    l, r = math.copysign(a, l), math.copysign(b, r)
    return 0.5 * (l + r), 0.5 * (r - l), (l - r) / s.B


def _boost(f):
    def boost(s, out, v, d):
        return power(s, *f(s, out, v, d)[:2])
    return boost


ORIG = (K.CorridorDriver._step, K.CorridorDriver.boost, M.MapDriver.boost)


def install():
    P.Racer.__init__ = init
    K.CorridorDriver._step = step
    K.CorridorDriver.boost = lambda s, out, v, d: power(s, v, d)
    old = ORIG[2]
    def mb(s, out, v, d):
        if s.on_map:
            return power(s, v, d, False)
        m = abs(v) + abs(d)
        if m > s.wheel:
            v, d = v * s.wheel / m, d * s.wheel / m
        return power(s, v, d)
    M.MapDriver.boost = mb


def uninstall():
    P.Racer.__init__ = _init
    K.CorridorDriver._step, K.CorridorDriver.boost, M.MapDriver.boost = ORIG


HOME = black.S + " lane.corridor.max_blind_cm=25 lane.corridor.recover_tries=0"


def main():
    mode = sys.argv.pop(1) if len(sys.argv) > 1 and sys.argv[1] in ("home", "blue") else "home"
    if mode == "blue":                                  # 학교 트랙: 검은 테이프용 변환을 끈다
        C.PiCamera.capture = black.f
    else:
        for k in HOME.split():
            sys.argv += ["--set", k]
    C.PiCamera.capture = _cap(C.PiCamera.capture)
    if "--sim" in sys.argv:
        from racer.sim import camera as SC
        SC.SimCamera.capture = _cap(SC.SimCamera.capture)
    install()
    try:
        import teslaview
        teslaview.install()
    except Exception as e:                              # 화면이 안 돼도 주행은 된다
        print("view:", e)
    import main as m
    m.main()


if __name__ == "__main__":
    sys.modules["up"] = sys.modules["__main__"]
    main()
EOF_FILE
cat > teslaview.py <<'EOF_FILE'
"""테슬라 느낌의 주행 화면 (--view, http://localhost:8080). 그리기만 하고 주행에는 손대지 않는다."""
import math
import time

import cv2
import numpy as np

from racer import liveview as L

W, H = 800, 500
PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>자율주행</title>
<style>body{margin:0;background:#0d1015;color:#e9edf2;font:17px/1.4 "Noto Sans CJK KR","Malgun Gothic",sans-serif;word-break:keep-all}
main{position:relative;width:min(100vw,900px);margin:0 auto}img{display:block;width:100%;aspect-ratio:8/5}
#sp{position:absolute;left:4%;top:5%;font-size:64px;font-weight:600;line-height:1}#sp small{display:block;font-size:16px;font-weight:400;color:#9aa5b3}
#pw{position:absolute;left:4%;top:30%;width:120px;font-size:15px;color:#9aa5b3}#pw i{display:block;height:6px;border-radius:3px;background:#2a313b;margin-top:6px}
#pw b{display:block;height:6px;border-radius:3px;background:#3d8bff;width:0}#s{min-height:26px;margin:12px 16px;text-align:center}
button{display:block;margin:0 auto 16px;font:inherit;font-weight:700;background:#d32f2f;color:#fff;border:0;border-radius:8px;padding:14px 64px;min-height:52px}</style>
<main><img id="v" alt="차와 길 화면"><div id="sp"><span id="n">0</span><small>cm/s (계산값)</small></div>
<div id="pw"><span id="pt">추가 힘 0%</span><i><b id="pb"></b></i></div></main><div id="s" role="status">연결 중</div><button id="b">정지</button><script>
const $=i=>document.getElementById(i);let ok=false;const stop=()=>fetch('/stop',{method:'POST',headers:{'X-Panel':'1'}});$('b').onclick=stop;
addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();stop()}});
setInterval(async()=>{try{const j=await(await fetch('/state')).json(),a=j.text.split('|');$('s').textContent=a[0];$('n').textContent=a[1];
$('pt').textContent='추가 힘 '+a[2]+'%';$('pb').style.width=a[2]+'%';$('pb').style.background=a[2]>60?'#ffb300':'#3d8bff';
if(!ok){ok=true;$('v').src='/stream?'+Date.now()}}catch(e){$('s').textContent='주행이 끝났어요';ok=false}},300)</script></html>"""

# 차 뒤 위에서 내려다보는 가상 카메라: 바닥(x 오른쪽, y 앞, cm) → 화면
_B, _Z, _P, _F = 52.0, 46.0, math.radians(31), 560.0


def ground():
    c, s = math.cos(_P), math.sin(_P)
    R = np.array([[1, 0, 0], [0, -s, _Z * c - _B * s], [0, c, _B * c + _Z * s]])
    return np.array([[_F, 0, W / 2], [0, _F, H * 0.40], [0, 0, 1]]) @ R


G = ground()


def pt(x, y, z=0.0):
    c, s = math.cos(_P), math.sin(_P)
    x, y, z = (np.asarray(q, float) for q in (x, y, z))
    y = y + _B
    d = np.maximum(y * c + (_Z - z) * s, 5.0)
    return np.stack([W / 2 + _F * x / d, H * .40 + _F * ((_Z - z) * c - y * s) / d], -1)


def _back():
    im = np.zeros((H, W, 3), np.uint8)
    im[:] = np.linspace(34, 15, H)[:, None, None].astype(np.uint8)
    im[..., 0] += 5
    return im


BACK = _back()


def _box(im, x0, x1, y0, y1, z0, z1, col):
    q = lambda *a: np.round(pt(*zip(*a)) * 8).astype(np.int32)
    f = lambda p, k: cv2.fillConvexPoly(im, p, tuple(int(v * k) for v in col), cv2.LINE_AA, 3)
    for x in ((x0,) if x0 > 0 else (x1,) if x1 < 0 else ()):
        f(q((x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)), .55)
    f(q((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)), .7)
    f(q((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)), 1.)


def scene(tape, X0, Y1, path, blocked=False, pivot=False):
    A = G @ np.array([[1, 0, X0 + .5], [0, -1, Y1 - .5], [0, 0, 1.]])
    t = cv2.warpPerspective(tape, A, (W, H), flags=cv2.INTER_LINEAR)
    im = cv2.add(BACK, cv2.cvtColor(cv2.convertScaleAbs(t, alpha=.82), cv2.COLOR_GRAY2BGR))
    p = np.asarray(path, float).reshape(-1, 2)
    p = p[p[:, 1] > 6][::2]
    if len(p) > 3:
        g = np.gradient(p, axis=0)
        g /= np.hypot(*g.T)[:, None] + 1e-6
        n = np.stack([g[:, 1], -g[:, 0]], 1) * 6.0
        l, r = (np.round(pt(*(p + k * n).T) * 8).astype(np.int32) for k in (-1, 1))
        lay = im.copy()
        col = (70, 70, 235) if blocked else (60, 170, 250) if pivot else (255, 140, 50)
        for i in range(len(p) - 1):
            cv2.fillConvexPoly(lay, np.array([l[i], l[i + 1], r[i + 1], r[i]]), col, cv2.LINE_8, 3)
        im = cv2.addWeighted(lay, .72, im, .28, 0)
    for x in (-8.5, 6.):                                                  # 바퀴
        for y in (5., -9.):
            _box(im, x, x + 2.5, y, y + 6, 0, 5, (62, 58, 56))
    _box(im, -6, 6, -10, 12, 2, 7, (226, 222, 218))
    _box(im, -4, 4, -6, 6, 7, 10, (120, 108, 98))
    return im


class View(L.LiveView):
    def text(self):
        import up
        r = self.r
        s = super().text().replace("파란 테이프", "테이프").replace("|", " ")
        if up.U.stop:
            s = "바퀴가 막혀서 멈췄어. 배터리를 끄고 바퀴를 확인해줘"
        elif getattr(r, "last_why", "") == "drive" and up.U.add > 3 and not self.stop_ev.is_set():
            s = "힘이 부족해서 모터 힘을 올리는 중"
        go = getattr(r, "last_why", "") in ("drive", "pivot") and not up.U.stop and time.monotonic() > (self.t_go or 0)
        v = abs(r.v_plan) if go else 0
        return f"{s}|{v:.0f}|{100 * up.U.add / up.G['top']:.0f}"

    def _draw_corridor(self, img):
        from racer.corridor import LH, LW, X0, Y1
        r = self.r
        o, k = r.corr_out, r.corr
        M = k._l2w(Y1)
        M[:, 2] -= .5
        t = cv2.warpAffine(k.E, M, (LW, LH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        t = np.clip((t - .25) * 510, 0, 255).astype(np.uint8)
        im = scene(t, X0, Y1, o.path if o is not None else [], r.obst is not None and r.obst.blocked, getattr(r, "last_why", "") == "pivot")
        im[12:150, W - 196:W - 12] = cv2.resize(img, (184, 138), interpolation=cv2.INTER_AREA)
        cv2.rectangle(im, (W - 197, 11), (W - 12, 150), (90, 84, 78), 1)
        return im


def install():
    L.PAGE = PAGE
    L.LiveView = View
EOF_FILE
cat > ../go2 <<'EOF_FILE'
#!/bin/bash
# 새 코드로 주행 (home). 쓰는 법: ~/go2 [초]   아무 키나 누르면 정지
cd ~/rc_racer
(sleep 4;echo "*** ANY KEY = STOP ***")&
python3 up.py home --mode safe --view --start-delay 3 --duration ${1:-12} "${@:2}" &
p=$!
trap ~/stop INT TERM HUP
while kill -0 $p 2>/dev/null;do read -sn1 -t.3 && ~/stop;done
EOF_FILE
cat > ../go2-school <<'EOF_FILE'
#!/bin/bash
# 새 코드로 주행 (blue). 쓰는 법: ~/go2-school [초]   아무 키나 누르면 정지
cd ~/rc_racer
(sleep 4;echo "*** ANY KEY = STOP ***")&
python3 up.py blue --mode safe --view --start-delay 8 --duration ${1:-30} "${@:2}" &
p=$!
trap ~/stop INT TERM HUP
while kill -0 $p 2>/dev/null;do read -sn1 -t.3 && ~/stop;done
EOF_FILE
chmod +x ~/go2 ~/go2-school
if [ -f ~/stop ] && ! grep -q '|up)' ~/stop; then cp ~/stop ~/stop.old; sed -i 's/(black|main)/(black|main|up)/' ~/stop; fi
grep -q '|up)' ~/stop || { echo "정지 명령(~/stop)을 못 고쳐서 멈춤. go2 를 쓰지 마"; chmod -x ~/go2 ~/go2-school; exit 1; }
if [ -d ~/Desktop ]; then
for k in "GO2:go2" "SCHOOL:go2-school"; do n=${k%%:*}; c=${k##*:}
printf '[Desktop Entry]\nType=Application\nName=%s\nExec=%s/%s\nTerminal=true\n' $n "$HOME" $c > ~/Desktop/$n.desktop; chmod +x ~/Desktop/$n.desktop; done; fi
python3 -c "import up,teslaview; up.install(); teslaview.install(); from racer.pipeline import Racer; print('설치 확인 OK')"
sync
echo "먼저 바퀴 끄고 확인:  ~/go2 12 --no-motor"
