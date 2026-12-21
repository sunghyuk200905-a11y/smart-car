"""tools/ 공용: 카메라·아두이노 연결을 실차/시뮬레이터 구분 없이 열기.

--sim 을 주면 하드웨어 없이 같은 도구를 시험할 수 있다 (PC 에서 사용법 연습, 자동 테스트).
"""
from __future__ import annotations

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)


def open_camera(cfg, sim=False, track="oval", perception=False):
    """→ (camera, sim_ctx). camera.start()/capture()/stop() 를 가진다.
    perception=False 면 IMX500 모델을 올리지 않는다 (카메라 단독 사용: 시작이 빠름)."""
    cfg["perception"]["enabled"] = bool(perception)
    if not sim:
        from racer.camera import PiCamera
        return PiCamera(cfg), None
    from racer.sim.camera import SimCamera
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import make_track
    tr = make_track(track, cfg["lane"]["lane_width_cm"], objects=False)
    veh = SimVehicle(cfg, tr, s0=60.0)
    return SimCamera(cfg, tr, veh), {"track": tr, "vehicle": veh}


def open_link(cfg, sim=False):
    """→ (SerialLink, fake_arduino or None). 핸드셰이크까지 끝낸 상태로 반환 (실패 시 LinkError)."""
    from racer.comm.serial_link import SerialLink
    from racer.profiler import Profiler
    ard = None
    if sim:
        from racer.sim.fake_arduino import FakeArduino
        from racer.sim.mock_vehicle import MockVehicle
        ard = FakeArduino(cfg, MockVehicle(cfg))
        ard.start()
        link = SerialLink(cfg, Profiler(), port=ard.port)
    else:
        link = SerialLink(cfg, Profiler())
    try:
        link.handshake()
    except Exception:
        if ard:
            ard.stop()
        raise
    return link, ard
