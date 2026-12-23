#!/usr/bin/env python3
"""RC Racer 실행.

  python3 main.py --mode race                 # 실차 (Pi 5 + IMX500 + Arduino)
  python3 main.py --mode race --profile       # 단계별 처리시간 1초마다 출력 + 병목 표시
  python3 main.py --sim --mode race --laps 3  # 시뮬레이터(하드웨어 없이 전체 파이프라인)
  python3 main.py --set control.speed.v_max=120 --set lane.adaptive_c=-10
"""
import argparse
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from racer.config import load_config  # noqa: E402
from racer.pipeline import Racer  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["safe", "race", "debug"], default="safe", help="주행 프로파일")
    ap.add_argument("--config", default=None)
    ap.add_argument("--profile", action="store_true", help="단계별 처리시간 1초마다 출력")
    ap.add_argument("--sim", action="store_true", help="시뮬레이터로 실행")
    ap.add_argument("--track", default="oval", help="시뮬레이터 트랙 (oval | corners | lab | stopline_straight)")
    ap.add_argument("--scenario", default=None, help="(stopline_straight) red_light | stop_sign | person")
    ap.add_argument("--no-objects", action="store_true", help="시뮬레이터 객체(신호등/사람/표지판) 끄기")
    ap.add_argument("--duration", type=float, default=None, help="초")
    ap.add_argument("--laps", type=int, default=None, help="(sim) 이 랩 수 후 종료")
    ap.add_argument("--record", action="store_true", help="lores Y 영상 raw 저장 (replay.py 용)")
    ap.add_argument("--no-log", action="store_true")
    ap.add_argument("--set", action="append", default=[], help="설정 덮어쓰기 key.path=value")
    ap.add_argument("--mock", action="store_true",
                    help="실제 카메라·IMX500 + 가상 아두이노 (모터 없이 인식→판단→명령 경로 확인)")
    ap.add_argument("--no-motor", action="store_true",
                    help="실제 아두이노에 연결하되 모터 ENABLE 을 끔 (바퀴 안 돎)")
    ap.add_argument("--start-delay", type=float, default=0.0,
                    help="출발 전 대기(초). 부팅 자동시작(systemd)에서 손 뗄 시간 확보용")
    ap.add_argument("--view", action="store_true", help="실시간 화면 + 정지 버튼: http://<Pi IP>:8080")
    a = ap.parse_args()
    # systemd stop / kill 은 SIGTERM → KeyboardInterrupt 로 바꿔 Racer.run 의 finally(정지 명령 송신,
    # 로그 닫기)가 반드시 실행되게 한다. (펌웨어 250ms failsafe 는 최후 수단)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    over = list(a.set)
    if a.record:
        over.append("logging.record_video=true")
    cfg = load_config(a.config, a.mode, over)
    r = Racer(cfg, sim=a.sim, profile=a.profile, log=not a.no_log, track=a.track,
              sim_objects=(False if a.no_objects else None), scenario=a.scenario,
              sim_start=({"s0": 60.0} if a.track == "stopline_straight" else None),
              mock=a.mock, no_motor=a.no_motor)
    print(f"[racer] mode={a.mode} sim={a.sim} mock={a.mock} v_max={cfg['control']['speed']['v_max']:.0f}cm/s "
          f"log={r.logger.dir if r.logger else None}")
    view = None
    if a.view:
        from racer.liveview import LiveView
        view = LiveView(r)
        view.t_go = time.monotonic() + a.start_delay
        print("[racer] view: http://<Pi IP>:8080", flush=True)
    stop_when = (lambda _: view.stop_ev.is_set()) if view else None
    if a.start_delay > 0 and view is not None:
        # 화면을 켰으면 카메라는 바로 시작하고, 대기 시간 동안 모터 ENABLE 만 끈다
        print(f"[racer] {a.start_delay:.0f}s 후 출발 (화면은 지금부터)", flush=True)
        r.hold_until = view.t_go
        if a.duration:
            a.duration += a.start_delay
    elif a.start_delay > 0:
        print(f"[racer] {a.start_delay:.0f}s 후 출발", flush=True)
        try:
            time.sleep(a.start_delay)
        except KeyboardInterrupt:
            return
    from racer.comm.serial_link import LinkError
    try:
        r.run(duration=a.duration, laps=a.laps, stop_when=stop_when)
    except LinkError as e:
        print(f"[racer] ✖ {e}", flush=True)
        sys.exit(2)
    mn, avg = r.control_rate_stats()
    print(f"[racer] control rate: min {mn:.0f} Hz / avg {avg:.1f} Hz")
    for k in ("lane", "e2e", "control", "capture", "perception"):
        s = r.prof.stats(k)
        if s:
            print(f"[racer] {k:<10} mean {s['mean']:.2f}  p95 {s['p95']:.2f}  max {s['max']:.2f} ms")
    if a.sim and r.laps:
        print("[racer] laps: " + ", ".join(f"{x:.2f}s" for x in r.laps))
    if r.logger:
        print(f"[racer] log: {r.logger.dir}")


if __name__ == "__main__":
    main()
