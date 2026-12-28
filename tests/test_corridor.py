"""파란 테이프 통로 주행: 색 추출, 카메라 각도 자동 보정, 실험실 트랙 완주(전체 파이프라인)."""
import os
import sys
import time

import cv2
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tests"))

from racer.config import load_config as _load  # noqa: E402


def load_config(path, mode, over=()):
    """여기는 지도 없이 달리는 예전 방식(corridor.py) 시험. 지도 주행은 test_mapdrive.py."""
    return _load(path, mode, [*over, "lane.corridor.map.file=null"])


def test_chroma_from_padded_yuv420():
    import fake_picamera2
    cam_cls = fake_picamera2.install()
    from racer.camera import PiCamera
    bgr = np.full((240, 320, 3), (150, 180, 200), np.uint8)     # 골판지
    bgr[:, 100:140] = (140, 65, 35)                            # 파란 테이프
    bgr[:, 200:230] = (40, 40, 40)                             # 검은 이음새·그림자
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420)
    cam_cls.render = lambda y: y.__setitem__(slice(None), i420[:240])
    cam_cls.uv = (i420[240:300].reshape(120, 160), i420[300:].reshape(120, 160))
    try:
        cfg = load_config(None, "safe")
        assert not cfg["perception"]["enabled"]
        cam = PiCamera(cfg)
        assert cam.imx500 is None                              # 사람 인식 모델을 아예 올리지 않는다
        cam.want_chroma = True
        cam.start()
        m = cam.capture().c > 128 + cfg["lane"]["corridor"]["blue_min"]
    finally:
        cam_cls.uv = None
    assert m[:, 52:68].all() and not m[:, :48].any() and not m[:, 72:].any()


@pytest.mark.parametrize("real,configured", [(34, 13), (42, 13)])
def test_lab_track_full_pipeline(real, configured):
    from racer.lane.birdseye import ground_to_image_h
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", [f"camera.pitch_deg={real}", "camera.height_cm=25"])
    r = Racer(cfg, sim=True, track="lab", log=False, quiet=True, sim_start={"s0": 8.0})
    cfg["camera"]["pitch_deg"] = configured                    # 설정이 실제와 달라도 출발 전에 맞춰야 한다
    r.corr.set_homography(ground_to_image_h(cfg["camera"], r.lores))
    t0 = time.monotonic()
    r.hold_until = t0 + 2.0
    goal = r.track.pts[-28]
    moved = []

    def done(rr):
        el = time.monotonic() - t0
        if el < 1.9:
            moved.append(rr.vehicle.v)
        return np.hypot(*(rr.vehicle.pose()[0] - goal)) < 11 or el > 45
    r.run(stop_when=done)
    assert max(moved) == 0                                     # 대기 중에는 움직이지 않는다
    assert abs(r.tilt[0] - real) < 1.5
    assert np.hypot(*(r.vehicle.pose()[0] - goal)) < 13         # 끝까지 감
    assert r.vehicle.off_track == 0


def test_stops_without_tape():
    from racer.pipeline import Racer
    cfg = load_config(None, "safe")
    r = Racer(cfg, sim=True, track="lab", log=False, quiet=True, sim_start={"s0": 8.0})
    r.cam.world[:] = r.cam.floor
    t0 = time.monotonic()
    r.run(stop_when=lambda rr: time.monotonic() - t0 > 2.0)
    assert r.vehicle.progress < 9 and r.last_why == "no_tilt"      # 줄이 안 보이면 출발 자체를 하지 않는다


def test_one_line_start_with_turned_camera():
    """카메라가 오른쪽으로 15도 돌아가 왼쪽 테이프가 안 보여도 각도를 맞추고 첫 코너들을 돈다 (2026-12-28 실차 상황)."""
    from racer.lane.birdseye import ground_to_image_h
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", ["camera.pitch_deg=36", "camera.yaw_deg=15", "camera.x_offset_cm=3",
                                      "lane.corridor.start_corner_deg=90"])
    r = Racer(cfg, sim=True, track="lab", log=False, quiet=True, sim_start={"s0": 8.0})
    cfg["camera"].update(pitch_deg=13.0, yaw_deg=0.0, x_offset_cm=5.0)
    r.corr.set_homography(ground_to_image_h(cfg["camera"], r.lores))
    t0 = time.monotonic()
    r.hold_until = t0 + 2.0
    r.run(stop_when=lambda rr: rr.vehicle.progress > 150 or time.monotonic() - t0 > 30)
    assert r.tilt_one and abs(r.tilt[0] - 36) < 3 and abs(cfg["camera"]["yaw_deg"] - 15) < 4
    assert r.vehicle.progress > 150 and r.vehicle.off_track == 0


def test_bridge_gaps_line_and_corner():
    from racer.corridor import bridge_gaps
    seen = np.ones((130, 120), np.uint8)
    t = np.zeros((130, 120), np.uint8)
    t[5:125, 64:67] = 1                                        # 멀쩡한 오른쪽 줄
    t[5:45, 40:43] = 1
    t[65:125, 40:43] = 1                                       # 왼쪽 줄 가운데 20cm 가 없음
    v = bridge_gaps(t, seen, 42, 20)
    assert v[46:64, 38:45].any(1).all() and not v[:, 48:60].any()      # 끊긴 곳만 잇고 길은 막지 않는다
    t = np.zeros((130, 120), np.uint8)
    t[60:125, 30:33] = 1
    t[40:43, 50:110] = 1                                       # 모서리가 없는 직각
    v = bridge_gaps(t, seen, 42, 20)
    assert v[38:46, 28:36].any() and v[44:58, 28:36].any(1).all()


def test_stops_for_obstacle_and_resumes():
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", ["camera.pitch_deg=36", "camera.x_offset_cm=3", "lane.corridor.start_corner_deg=90"])
    r = Racer(cfg, sim=True, track="lab", log=False, quiet=True, sim_start={"s0": 8.0})
    ob = r.track.pts[90]                                    # 75(첫 코너 직후 오른쪽)는 카메라 시야 밖이라 못 볼 수 있다
    r.cam.boxes = [(ob[0], ob[1], 4.0)]
    t0 = time.monotonic()
    r.hold_until = t0 + 1.5
    seen = []

    def stop(rr):
        if rr.last_why == "obstacle":
            seen.append(time.monotonic())
            if seen[-1] - seen[0] > 1.0 and rr.cam.boxes:
                seen.append(float(np.hypot(*(rr.vehicle.pose()[0] - ob))))
                assert abs(rr.vehicle.v) < 1
                rr.cam.boxes = []                          # 치우면
        return rr.vehicle.progress > 130 or time.monotonic() - t0 > 30
    r.run(stop_when=stop)
    assert seen and r.vehicle.progress > 130               # 멈췄다가 다시 출발해 지나간다
    assert min(s for s in seen) > 16                       # 차 앞끝(약 12cm)이 물체에 닿기 전에 멈춤


def test_recover_reverses_then_gives_up():
    from racer.corridor import CorridorDriver, CorridorOut
    d = CorridorDriver(load_config(None, "safe"))
    y = np.linspace(0, 60, 60)
    good = np.stack([np.zeros(60), y], 1)
    t, log = 0.0, []

    def run(sec, path, length):
        nonlocal t
        for _ in range(int(sec * 50)):
            t += 0.02
            v, _, w = d.step(CorridorOut(t=t, seen=True, path=path, length=length, target=(0.0, 18.0)), t)
            log.append((d.why, v, w))
    run(1.0, np.zeros((0, 2)), 0.0)
    assert all(v == 0 and w == 0 for _, v, w in log)          # 출발 전에 길이 없으면 움직이지 않는다
    run(2.0, good, 60.0)
    log.clear()
    run(1.0, np.zeros((0, 2)), 0.0)
    assert min(v for _, v, _ in log) < -10                    # 달리다 길을 놓치면 후진
    run(0.5, good, 60.0)
    assert log[-1][0] == "drive" and log[-1][1] > 0           # 다시 보이면 바로 출발
    run(40.0, np.zeros((0, 2)), 0.0)
    assert log[-1][1:] == (0.0, 0.0)                          # 끝내 못 찾으면 멈춘다


def test_sharp_corner_is_not_a_gap():
    """뾰족한 모서리를 끊긴 줄로 보고 맞은편 벽까지 이어 출구를 막으면 안 된다 (2026-12-28 16:22 실차 상황)."""
    from racer.corridor import bridge_gaps
    seen = np.ones((130, 120), np.uint8)
    t = np.zeros((130, 120), np.uint8)
    cv2.polylines(t, [np.array([[50, 125], [50, 50], [15, 85]])], False, 1, 2)      # 안쪽 줄: 뾰족한 모서리
    cv2.polylines(t, [np.array([[72, 125], [72, 30], [41, 30], [5, 66]])], False, 1, 2)
    assert not bridge_gaps(t, seen, 42, 20)[33:47, 35:65].any()


def test_sharp_track_full_pipeline():
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", ["camera.pitch_deg=30", "camera.yaw_deg=4", "camera.x_offset_cm=-1"])
    r = Racer(cfg, sim=True, track="sharp", log=False, quiet=True, sim_start={"s0": 5.0})
    goal, t0 = r.track.pts[-25], time.monotonic()
    r.hold_until = t0 + 2.0
    r.run(stop_when=lambda rr: np.hypot(*(rr.vehicle.pose()[0] - goal)) < 13 or time.monotonic() - t0 > 40)
    assert np.hypot(*(r.vehicle.pose()[0] - goal)) < 14 and r.vehicle.off_track == 0


def test_line_cut_by_view_edge_continues():
    from racer.corridor import bridge_gaps
    seen = np.ones((130, 120), np.uint8)
    seen[:, :50] = 0                                           # 왼쪽은 아직 못 본 곳
    t = np.zeros((130, 120), np.uint8)
    t[60:63, 52:110] = 1
    v = bridge_gaps(t, seen, 42, 20)
    assert v[58:65, 36:50].any(0).all()                        # 화면 밖으로 나간 줄은 곧게 이어진다고 본다


def test_boost_only_when_wheels_are_weak():
    from racer.corridor import CorridorDriver, CorridorOut
    d = CorridorDriver(load_config(None, "safe"))
    d.why = "pivot"
    assert d.boost(CorridorOut(k_go=0.9, k_turn=0.9), 25.0, 10.0)[:2] == (25.0, 10.0)
    v, t, _ = d.boost(CorridorOut(k_go=0.5, k_turn=0.3), 20.0, 10.0)
    assert 37 < v < 39 and t == 20.0                           # 최대 2배


def test_weak_wheels_still_finish_sharp_corner():
    """실제로는 명령의 30%(직진), 18%(회전)만 움직여도 첫 코너를 돈다 (2026-12-28 18:00 실차 기록)."""
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", ["camera.pitch_deg=36", "camera.x_offset_cm=0", "sim.open_loop_speed_error=0.3",
                                      "sim.track_width_error=1.67"])
    r = Racer(cfg, sim=True, track="sharp", log=False, quiet=True, sim_start={"s0": 5.0})
    goal, t0 = r.track.pts[-25], time.monotonic()
    r.hold_until = t0 + 2.0
    r.run(stop_when=lambda rr: np.hypot(*(rr.vehicle.pose()[0] - goal)) < 13 or time.monotonic() - t0 > 40)
    assert np.hypot(*(r.vehicle.pose()[0] - goal)) < 14 and r.vehicle.off_track == 0
    assert r.corr.k_go < 0.45 and r.corr.k_turn < 0.35


def test_learns_weak_right_wheel_and_saves_map(tmp_path):
    """오른쪽 바퀴가 약하고 반응이 늦어도 비율을 바로 배우고, 달린 지도를 저장한다 (2026-12-28 18:36 실차)."""
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", ["camera.pitch_deg=36", "camera.x_offset_cm=0", "sim.open_loop_speed_error=0.4",
                                      "sim.track_width_error=1.43", "sim.right_wheel_gain=0.5", "sim.sensor_latency_ms=60"])
    r = Racer(cfg, sim=True, track="sharp", log=False, quiet=True, sim_start={"s0": 5.0})
    r.vehicle.tau = 0.3
    goal, t0 = r.track.pts[-25], time.monotonic()
    r.hold_until = t0 + 2.0
    r.run(stop_when=lambda rr: np.hypot(*(rr.vehicle.pose()[0] - goal)) < 13 or time.monotonic() - t0 > 40)
    assert np.hypot(*(r.vehicle.pose()[0] - goal)) < 14 and r.vehicle.off_track == 0
    assert r.corr.bias > 0.002 and r.corr.k_turn > 0.12
    r.corr.save_map(str(tmp_path))
    assert (tmp_path / "map.png").exists() and (tmp_path / "map.npz").exists()


def test_fit_tilt_with_ragged_tape_at_the_side():
    """줄이 화면 옆으로 나가는 끝이 울퉁불퉁해도 두 줄로 각도를 맞춘다 (2026-12-28 18:58 실차: no_tilt)."""
    from racer.corridor import fit_camera_tilt
    cfg = load_config(None, "safe")
    m = np.zeros((240, 320), np.uint8)
    cv2.fillPoly(m, [np.array([[78, 0], [87, 0], [2, 158], [0, 158], [0, 124]])], 1)
    cv2.fillPoly(m, [np.array([[148, 0], [153, 0], [319, 155], [319, 200], [313, 200]])], 1)
    m[200:207, 316:318] = 1                                    # 끝의 부스러기
    r = fit_camera_tilt((113 + 60 * m).astype(np.uint8), dict(cfg["camera"], yaw_deg=0.0), (320, 240), 22.0, 18.0)
    assert r is not None and 28 < r[0] < 45 and r[2] < 1.0
