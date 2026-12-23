"""단위 테스트: python3 -m pytest -q tests"""
import math
import os
import shutil
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from racer.comm.protocol import (CMD_LEN, FeedbackParser, decode_cmd, encode_cmd, encode_fb)  # noqa: E402
from racer.config import load_config  # noqa: E402
from racer.control.speed import SpeedPlanner, stop_profile_speed  # noqa: E402
from racer.control.steering import PurePursuit, ServoCal, SteerLimiter  # noqa: E402
from racer.lane.kalman import LaneKF, offset_poly, shift_poly  # noqa: E402
from racer.latest import LatestSlot  # noqa: E402
from racer.perception.tracker import Detection, IoUTracker  # noqa: E402
from racer.perception.verify import DistanceTable, LightColorVerifier  # noqa: E402


@pytest.fixture(scope="module")
def cfg():
    return load_config(None, None, ["lane.mode=poly", "perception.enabled=true", "camera.y_from_rear_axle_cm=22", "camera.x_offset_cm=0", "camera.pitch_deg=18", "camera.ignore_boxes=[]"])


# ---------------------------------------------------------------- protocol
def test_cmd_roundtrip():
    for seq, steer, spd in [(0, 1500, 0), (255, 1100, -1500), (17, 1900, 32767)]:
        assert decode_cmd(encode_cmd(seq, steer, spd, 1)) == (seq, steer, spd, 1)


def test_cmd_corruption_detected():
    p = bytearray(encode_cmd(5, 1500, 100, 1))
    p[5] ^= 0x10
    assert decode_cmd(p) is None


def test_feedback_parser_resync():
    fb = encode_fb(3, 1500, 98765, 7400, 1, 2, 2, 0)
    junk = b"\x00\xA5\x13" + fb[:7]
    par = FeedbackParser()
    out = par.feed(junk) + par.feed(fb[7:] + fb + b"\xA5")
    assert len(out) >= 1
    assert out[-1]["speed"] == 150.0 and out[-1]["odom"] == 9876.5 and abs(out[-1]["batt"] - 7.4) < 1e-9


@pytest.mark.skipif(shutil.which("g++") is None, reason="g++ 없음")
def test_c_protocol_matches_python(tmp_path):
    exe = tmp_path / "proto"
    subprocess.check_call(["g++", "-O1", "-o", str(exe), os.path.join(ROOT, "tests", "proto_c_check.cpp")])
    pkts = [encode_cmd(9, 1611, -321, 5), encode_cmd(200, 1100, 2500, 1)]
    bad = bytearray(encode_cmd(1, 1500, 0, 1)); bad[6] ^= 1
    stream = b"\x11\xA5" + pkts[0] + bytes(bad) + pkts[1]
    out = subprocess.run([str(exe)], input=stream.hex(), capture_output=True, text=True).stdout.split("\n")
    assert out[0] == "CMD 9 1611 -321 5"
    assert out[1] == "CMD 200 1100 2500 1"
    assert out[2] == "CRCERR 1"
    fb_c = bytes.fromhex(out[3].split()[1])
    assert fb_c == encode_fb(7, -1234, 123456, 7400, 3, 2, 2, 1)


# ---------------------------------------------------------------- lane math
def test_shift_poly_circle_invariant():
    """원 위를 따라 한 프레임(5cm) 이동해도 차량좌표 경로는 거의 그대로여야 함.
    (잔차는 강체변환 오차가 아니라 2차식이 원을 근사하는 표현 오차 — R=200 에서 < 0.3cm)"""
    R = 200.0
    ys = np.array([50.0, 80.0, 110.0])
    xs = R - np.sqrt(R * R - ys * ys)
    from racer.lane.kalman import poly_from_points
    c = poly_from_points(ys, xs)
    ds = 5.0
    c2 = shift_poly(c, ds, ds / R, ys)
    x_new = c2[0] + c2[1] * ys + c2[2] * ys ** 2
    assert np.max(np.abs(x_new - xs)) < 0.3
    # 직선 주행 + 회전 없음 → 직선 경로는 그대로
    assert np.allclose(shift_poly(np.array([3.0, 0.0, 0.0]), 10.0, 0.0, ys), [3.0, 0, 0], atol=1e-9)


def test_offset_poly_straight():
    c = np.array([5.0, 0.0, 0.0])
    assert np.allclose(offset_poly(c, 22.5), [27.5, 0, 0], atol=1e-9)


def test_kf_gating_and_reset():
    kf = LaneKF([10, 10, 10], [1, 1, 1], gate_chi2=9.0, reset_after_rejects=3)
    kf.update([0, 0, 0])
    for _ in range(5):
        kf.predict(0, 0, 0.03)
        kf.update([0.2, 0, 0])
    assert abs(kf.x[0] - 0.2) < 0.1
    # 큰 점프: 처음 두 번은 거부, 세 번째에 리셋
    assert not kf.update([60, 0, 0])
    assert not kf.update([60, 0, 0])
    assert kf.update([60, 0, 0])
    assert abs(kf.x[0] - 60) < 1e-6


# ---------------------------------------------------------------- control
def test_pure_pursuit_circle(cfg):
    """반경 R 원 경로 위에서 PP 곡률 = 1/R."""
    c = dict(cfg["control"], _cam_y=22.0, target_fov_half_deg=89)
    pp = PurePursuit(c, 26.0)
    R = 200.0
    from racer.lane.kalman import poly_from_points
    ys = np.array([30.0, 60.0, 90.0])
    coef = poly_from_points(ys, R - np.sqrt(R * R - ys ** 2))
    d = pp.compute(coef, 0.0)
    assert abs(math.tan(math.radians(d)) / 26.0 - 1 / R) / (1 / R) < 0.05


def test_steer_limiter_rate():
    lim = SteerLimiter(300.0, 1.0, 26.0)
    assert abs(lim(20.0, 0.01) - 3.0) < 1e-9


def test_speed_planner_curve_slower(cfg):
    spc = dict(cfg["control"]["speed"], v_max=160.0)   # 하드웨어 상한(max_speed_cms)과 무관하게 플래너만 검사
    sp = SpeedPlanner(spc, 42.0)
    straight = sp.curve_limit(np.array([0, 0, 0.0]))
    from racer.lane.kalman import poly_from_points
    ys = np.array([50.0, 70.0, 90.0])
    R = 60.0                                                     # sqrt(300*60)=134 < v_max
    curve = sp.curve_limit(poly_from_points(ys, R - np.sqrt(R * R - ys * ys + 0j).real))
    assert straight == spc["v_max"]
    assert curve < straight


def test_stop_profile_monotonic(cfg):
    c = cfg["control"]["stop"]
    v = [stop_profile_speed(d, 0.0, c) for d in (200, 100, 50, 10, 4, 0.5)]
    assert all(a >= b for a, b in zip(v, v[1:])) and v[-1] == 0.0


def test_servo_cal_nonlinear():
    sc = ServoCal({"table": [[-26, 1100], [0, 1500], [10, 1650], [26, 1900]], "min_us": 1100,
                   "max_us": 1900, "center_us": 1500})
    assert sc.to_us(0) == 1500 and sc.to_us(5) == 1575 and sc.to_us(99) == 1900
    assert abs(sc.to_deg(1650) - 10) < 1e-9


# ---------------------------------------------------------------- perception
def test_tracker_confirm_and_hysteresis():
    tr = IoUTracker(0.3, confirm_frames=3, max_misses=2)
    d = [Detection("stop", 0.9, (100, 100, 40, 40))]
    tr.update(d, 0); tr.update(d, 1)
    assert not tr.tracks[0].confirmed
    tr.update(d, 2)
    assert tr.tracks[0].confirmed
    tid = tr.tracks[0].id
    tr.update([], 3); tr.update([], 4)            # 2번 놓쳐도 유지
    assert tr.tracks and tr.tracks[0].id == tid
    tr.update([], 5)
    assert not tr.tracks


def test_single_false_positive_never_confirmed():
    tr = IoUTracker(0.3, confirm_frames=3, max_misses=2)
    tr.update([Detection("person", 0.5, (10, 10, 30, 60))], 0)
    for k in range(1, 5):
        tr.update([], k)
    assert not any(t.confirmed for t in tr.tracks)


def test_hsv_verifier(cfg):
    import cv2
    v = LightColorVerifier(cfg["perception"]["traffic_light"]["hsv"])
    for col, bgr in (("red", (30, 30, 230)), ("green", (60, 220, 50)), ("yellow", (20, 200, 230))):
        patch = np.full((40, 20, 3), 25, np.uint8)
        cv2.circle(patch, (10, 20), 7, bgr, -1)
        assert v.classify(patch)[0] == col
    assert v.classify(np.full((40, 20, 3), 90, np.uint8))[0] is None


def test_distance_table():
    dt = DistanceTable({"stop": [[20, 200], [40, 100], [80, 50]]})
    assert dt.distance("stop", 40) == 100
    assert abs(dt.distance("stop", 10) - 400) < 1e-6      # 1/h 외삽
    assert dt.distance("stop", 60) == 75


# ---------------------------------------------------------------- infra
def test_latest_slot_drops_old():
    s = LatestSlot()
    for i in range(5):
        s.put(i)
    seq, item = s.get(0, 0.1)
    assert item == 4 and seq == 5
    assert s.get(seq, 0.01) == (seq, None)


def test_latest_slot_wakeup_latency():
    s = LatestSlot()
    got = []

    def consumer():
        seq, it = s.get(0, 1.0)
        got.append(time.perf_counter() - it)
    th = threading.Thread(target=consumer); th.start()
    time.sleep(0.05)
    s.put(time.perf_counter())
    th.join()
    assert got[0] < 0.005


# ---------------------------------------------------------------- lane on rendered frames
def test_lane_accuracy_and_speed(cfg):
    from racer.lane.birdseye import ground_to_image_h
    from racer.lane.detector import LaneTracker
    from racer.sim.camera import SimCamera
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import make_track
    tr = make_track("oval", cfg["lane"]["lane_width_cm"], objects=False)
    cam = SimCamera(cfg, tr, SimVehicle(cfg, tr))
    size = tuple(cfg["camera"]["lores_size"])
    lt = LaneTracker(cfg, ground_to_image_h(cfg["camera"], size), size)
    buf = np.zeros(size[::-1], np.uint8)
    errs, times = [], []
    for i, s in enumerate(np.arange(0, tr.length, 5.0)):
        p, th = tr.pose_at(s)
        cam.render(p, th, buf)
        k = tr.curvature[int(s)]
        t0 = time.perf_counter()
        st = lt.process(buf, i / 30, 5.0, math.degrees(math.atan(26 * k)), i)
        times.append(time.perf_counter() - t0)
        if i > 3:
            assert st.valid
            # 차량이 중심선 위·접선 방향 → 원 경로의 y_ref 지점 x ≈ k*y^2/2 (직선이면 0)
            y = lt.y_ref
            errs.append(abs(st.lateral_err_cm - (k * y * y / 2 if abs(k) > 0 else 0.0)))
    assert np.median(errs) < 2.0
    assert np.percentile(times, 95) < 0.008


def test_light_hsv_only_class(cfg):
    """색 없는 'traffic_light' 클래스: HSV 빨강이 N프레임 연속이면 정지 목표 생성."""
    import cv2
    from racer.perception.behavior import Behavior, StopLineEstimator
    from racer.perception.tracker import Track
    p = cfg["perception"]
    b = Behavior(cfg, DistanceTable({"traffic_light": [[20, 200], [80, 50]]}),
                 LightColorVerifier(p["traffic_light"]["hsv"]),
                 StopLineEstimator(cfg["lane"]["stopline"]["correction_table"], 34.0))
    patch = np.full((40, 20, 3), 25, np.uint8)
    cv2.circle(patch, (10, 10), 7, (30, 30, 230), -1)
    tr = Track(1, "traffic_light", (300, 100, 20, 40), 0.9, hits=5, confirmed=True)
    for k in range(4):
        b.update([tr], k * 0.05, 0.0, lambda box: patch)
    assert b.light_state == "red" and "light" in b.targets


def test_imx500_parser_presets(cfg, tmp_path):
    """SSD(정규화 yx + num_detections) 와 ultralytics IMX export(픽셀 xy + n_valid) 둘 다 같은 박스."""
    import copy
    sys.path.insert(0, os.path.join(ROOT, "tests"))
    import fake_picamera2 as fp
    from racer.perception.sources import IMX500Parser

    class Cam:
        imx500 = fp.IMX500("x")
        picam2 = fp.Picamera2()
    Cam.picam2.configure({"main": {"size": (640, 480)}})

    W, H = Cam.picam2.camera_configuration()["main"]["size"]
    names = ["person", "stop", "slow"]
    lab = tmp_path / "labels.txt"
    lab.write_text("\n".join(names) + "\n")

    def run(preset, outs):
        c = copy.deepcopy(cfg)
        c["perception"].update(model_preset=preset, labels_file=str(lab), bbox_normalization=None, bbox_order=None)
        Cam.imx500.get_outputs = lambda meta, add_batch=False: outs
        return IMX500Parser(c, Cam, ROOT).parse({})

    # SSD: (y0,x0,y1,x1) 0..1, 4번째 = 유효 개수 1 → 두 번째 박스는 무시돼야 함
    ssd = [np.array([[[0.25, 0.5, 0.75, 1.0], [0, 0, 0.1, 0.1]]]), np.array([[0.9, 0.9]]),
           np.array([[1, 0]]), np.array([[1]])]
    # YOLO IMX: (x0,y0,x1,y1) 입력 픽셀(320), 4번째 = n_valid (1,1). 2번째 박스는 패딩
    yolo = [np.array([[[160, 80, 320, 240], [0, 0, 32, 32]]]), np.array([[0.9, 0.1]]),
            np.array([[1, 0]]), np.array([[1]])]
    d_ssd, d_yolo = run("coco_ssd", ssd), run("yolo_imx", yolo)
    assert len(d_ssd) == 1 and len(d_yolo) == 1
    for d in (d_ssd[0], d_yolo[0]):
        assert d.cls == "stop"
        assert np.allclose(d.box, (0.5 * W, 0.25 * H, 0.5 * W, 0.5 * H), atol=1e-3)


def test_diff_steer_field_signed():
    """차동 구동: steer 필드에 음수 속도차가 2의 보수로 실리고 펌웨어처럼 int16 으로 복원된다."""
    from racer.comm.protocol import F_DIFF, F_ENABLE
    for d in (-150, -1, 0, 1, 150, -32768, 32767):
        pkt = encode_cmd(5, d, 800, F_ENABLE | F_DIFF)
        _, steer_u16, speed, flags = decode_cmd(pkt)
        assert (steer_u16 - 65536 if steer_u16 >= 32768 else steer_u16) == d
        assert speed == 800 and flags & F_DIFF


def _fork_run(cfg, bias):
    from racer.lane.birdseye import ground_to_image_h
    from racer.lane.detector import LaneTracker
    from racer.sim.camera import SimCamera
    from racer.sim.vehicle import SimVehicle
    from racer.sim.world import make_track
    size = tuple(cfg["camera"]["lores_size"])
    cams = {}
    lt = LaneTracker(cfg, ground_to_image_h(cfg["camera"], size), size)
    lt.set_bias(bias)
    buf = np.zeros(size[::-1], np.uint8)
    st = None
    for i in range(40):
        w = 45.0 + min(40.0, i * 1.5)          # 갈림길: 두 선이 점점 벌어짐 (45 → 85 cm)
        if w not in cams:
            tr = make_track("stopline_straight", w, objects=False)
            c = SimCamera(cfg, tr, SimVehicle(cfg, tr, s0=60))
            c.noise_std = 0
            cams[w] = (tr, c)
        tr, c = cams[w]
        p, th = tr.pose_at(100)
        c.render(p, th, buf)
        st = lt.process(buf, i / 30, 0.0, 0.0, i)
    return st


def test_fork_bias_selects_branch(cfg):
    """좌/우 표지판(lane bias): 갈림길에서 지시한 쪽 선을 따라간다 (P7)."""
    left, right = _fork_run(cfg, "left"), _fork_run(cfg, "right")
    assert left.valid and right.valid
    assert left.lateral_err_cm < -8 and right.lateral_err_cm > 8, (left.lateral_err_cm, right.lateral_err_cm)


def test_handshake_errors(cfg):
    """아두이노 무응답 / 구동 방식 불일치 → 시작 전에 LinkError (P4)."""
    import copy
    import os as _os
    import serial
    from racer.comm.serial_link import LinkError, SerialLink
    from racer.profiler import Profiler
    from racer.sim.fake_arduino import FakeArduino
    from racer.sim.mock_vehicle import MockVehicle
    # 1) 무응답: 아무도 읽지 않는 pty
    m, sl = _os.openpty()
    try:
        link = SerialLink(cfg, Profiler(), ser=serial.Serial(_os.ttyname(sl), 1000000, timeout=0.02))
        with pytest.raises(LinkError, match="응답 없음"):
            link.handshake(timeout=0.4)
    finally:
        _os.close(m)
        _os.close(sl)
    # 2) config=differential, 펌웨어=ackermann
    c2 = copy.deepcopy(cfg)
    c2["vehicle"]["drive"] = "ackermann"
    ard = FakeArduino(c2, MockVehicle(c2))
    ard.start()
    try:
        link = SerialLink(cfg, Profiler(), port=ard.port)
        with pytest.raises(LinkError, match="불일치"):
            link.handshake(timeout=1.0)
        # 3) 정상
        ard.diff = True
        link.parser.buf.clear()
        fb = link.handshake(timeout=1.0)
        assert fb["flags"] & 0x08
    finally:
        ard.stop()
