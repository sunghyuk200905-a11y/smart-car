"""아는 트랙 지도 위에서 검은 점선 따라가기 (racer/mapdrive.py)."""
import os
import sys
import time

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from racer.config import load_config  # noqa: E402


def start(s0=430.0, extra=(), lateral=1.0):
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", ["camera.pitch_deg=35", "camera.yaw_deg=8", "camera.roll_deg=3", "camera.x_offset_cm=0",
                                      "sim.sensor_latency_ms=40", *extra])
    r = Racer(cfg, sim=True, track="real", log=False, quiet=True, sim_start={"s0": s0, "lateral0": lateral, "heading_err_deg": 3.0})
    cfg["camera"].update(pitch_deg=13.0, yaw_deg=0.0, roll_deg=0.0, x_offset_cm=5.0)
    r.hold_until = time.monotonic() + 3.5
    return r


@pytest.mark.parametrize("go,width,right", [(0.4, 1.6, 0.7), (1.0, 1.0, 1.0)])
def test_follows_dashes_without_stopping(go, width, right):
    r = start(extra=[f"sim.open_loop_speed_error={go}", f"sim.track_width_error={width}", f"sim.right_wheel_gain={right}"])
    t0, lat, why = r.hold_until, [], set()

    def stop(rr):
        if time.monotonic() > t0 + 0.5:
            lat.append(abs(getattr(rr.vehicle, "lat", 0.0)))
            why.add(rr.last_why)
        return rr.vehicle.progress > 430 + 230 or time.monotonic() - t0 > 60
    r.run(stop_when=stop)
    assert r.corr.mode == "map" and r.vehicle.progress > 430 + 230      # 45도, 지그재그, 90도 코너를 지난다
    assert r.vehicle.off_track == 0 and np.percentile(lat, 95) < 4.5
    assert why <= {"drive", "pivot"}


def test_stops_for_obstacle_on_map():
    r = start(extra=["sim.open_loop_speed_error=0.6"])
    ob = r.track.pts[490]
    r.cam.boxes = [(ob[0], ob[1], 4.0)]
    t0, n = r.hold_until, []

    def stop(rr):
        if rr.last_why == "obstacle":
            n.append(float(np.hypot(*(rr.vehicle.pose()[0] - ob))))
        return len(n) > 30 or time.monotonic() - t0 > 25
    r.run(stop_when=stop)
    assert len(n) > 30 and min(n) > 16


def test_wheel_commands_stay_in_range():
    from racer.corridor import CorridorOut
    from racer.mapdrive import MapDriver
    d = MapDriver(load_config(None, "safe"))
    a = np.linspace(0, 1.5, 91)
    p = np.stack([40 * (1 - np.cos(a)), 40 * np.sin(a)], 1)
    for kg, kt in ((1.0, 1.0), (0.3, 0.15)):
        v, dd, w = d.step(CorridorOut(t=0.0, seen=True, path=p, length=90.0, k_go=kg, k_turn=kt, on_map=True), 0.0)
        assert abs(v) + abs(dd) <= 28.01 and v > 0 and w > 0       # 한쪽 바퀴도 한계를 넘지 않아야 꺾인다


def test_random_scene_is_not_the_track():
    """트랙이 아닌 곳(옷, 책상)을 비추면 지도에서 찾았다고 하지 않는다 (2026-12-28 20:40 실차)."""
    from racer.pipeline import Racer
    r = Racer(load_config(None, "safe"), sim=True, track="real", log=False, quiet=True, sim_start={"s0": 430.0})
    rng = np.random.default_rng(0)
    for i in range(12):
        import cv2
        c = np.full((120, 160), 108, np.uint8)
        for _ in range(5):
            q = rng.integers(0, [160, 120], (4, 2)).astype(np.int32)
            cv2.fillPoly(c, [cv2.convexHull(q)[:, 0]], 165)
        for _ in range(2):
            r._find_on_map(c)
        assert r.corr.mode == "free"
