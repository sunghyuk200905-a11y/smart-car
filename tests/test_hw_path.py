"""실차 코드 경로(Racer(sim=False): PiCamera + IMX500Parser + 실제 SerialLink) 를
가짜 picamera2 + 가상 아두이노(pty) 로 폐루프 실행."""
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tests"))


def test_real_pipeline_with_fake_camera():
    import fake_picamera2
    cam_cls = fake_picamera2.install()
    from racer.config import load_config
    from racer.pipeline import Racer
    from racer.sim.camera import SimCamera
    from racer.sim.fake_arduino import FakeArduino
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import make_track

    cfg = load_config(None, "safe", ["lane.mode=poly", "perception.enabled=true", "camera.y_from_rear_axle_cm=22", "camera.x_offset_cm=0", "camera.pitch_deg=18", "camera.ignore_boxes=[]"])
    tr = make_track("stopline_straight", cfg["lane"]["lane_width_cm"], objects=False)
    veh = SimVehicle(cfg, tr, s0=60.0)
    simcam = SimCamera(cfg, tr, veh)
    simcam.noise_std = 0
    cam_cls.render = lambda y: simcam.render(*veh.pose(), y)
    # COCO 라벨에서 person=0 : 화면 중앙 큰 박스(가까운 사람) → 정지해야 함
    state = {"person": False}

    def dets():
        if state["person"]:
            return (np.array([[0.2, 0.42, 0.95, 0.58]], np.float32), np.array([0.9], np.float32),
                    np.array([0], np.float32))
        return (np.zeros((0, 4), np.float32), np.zeros(0, np.float32), np.zeros(0, np.float32))
    cam_cls.detections = dets
    ard = FakeArduino(cfg, veh)
    ard.start()
    cfg["serial"]["port"] = ard.port
    r = Racer(cfg, sim=False, log=False)
    assert r.parser is not None and r.parser.labels[0] == "person"
    t0 = time.monotonic()
    v_before = None

    def stop_when(rr):
        nonlocal v_before
        el = time.monotonic() - t0
        if el > 2.0 and not state["person"]:
            v_before = veh.v
            state["person"] = True
        return el > 4.5
    try:
        r.run(stop_when=stop_when)
    finally:
        ard.stop()
    mn, avg = r.control_rate_stats()
    e2e = r.prof.stats("e2e")
    lane = r.prof.stats("lane")
    assert mn >= 30, mn
    assert e2e is not None and e2e["p95"] < 50, e2e        # SensorTimestamp 기준
    assert lane["p95"] < 8
    assert v_before > 30, v_before                          # 차선 따라 주행 중이었음
    assert r.behavior.person_state == "stop"
    assert veh.v < 5, veh.v                                 # 사람 앞에서 정지
    assert abs(veh.lat) < 5


def test_mock_mode_runs_without_arduino():
    """main.py --mock: 실제 카메라 경로(가짜 picamera2) + 가상 아두이노. 하드웨어 아두이노 없이 명령까지 흐른다."""
    import fake_picamera2
    cam_cls = fake_picamera2.install()
    from racer.config import load_config
    from racer.pipeline import Racer
    from racer.sim.camera import SimCamera
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import make_track

    cfg = load_config(None, "safe", ["lane.mode=poly", "perception.enabled=true", "camera.y_from_rear_axle_cm=22", "camera.x_offset_cm=0", "camera.pitch_deg=18", "camera.ignore_boxes=[]"])
    tr = make_track("stopline_straight", cfg["lane"]["lane_width_cm"], objects=False)
    veh = SimVehicle(cfg, tr, s0=60.0)
    simcam = SimCamera(cfg, tr, veh)
    cam_cls.render = lambda y: simcam.render(*veh.pose(), y)
    cam_cls.detections = lambda: (np.zeros((0, 4), np.float32), np.zeros(0, np.float32), np.zeros(0, np.float32))
    cfg["serial"]["port"] = "/dev/does-not-exist"        # 실제 포트를 열려고 하면 실패해야 함
    r = Racer(cfg, sim=False, log=False, mock=True, quiet=True)
    t0 = time.monotonic()
    r.run(stop_when=lambda rr: time.monotonic() - t0 > 4.0)
    mn, _ = r.control_rate_stats()
    assert mn >= 30
    assert r.serial.tx_count > 30
    assert r.vehicle.v > 10                                # 가상 차체가 명령대로 가속
    assert not r.alerts
