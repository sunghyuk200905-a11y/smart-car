"""직각 커브: 시뮬 트랙에서 오른쪽·왼쪽 커브를 폐루프로 통과하는지 (바닥 밝음 + 어두운 테이프)."""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


@pytest.mark.parametrize("width,speed_err", [(45, 0.9), (30, 0.75)])
def test_right_angle_corners(width, speed_err):
    from racer.config import load_config
    from racer.pipeline import Racer
    cfg = load_config(None, "safe", [f"lane.lane_width_cm={width}", "lane.lane_color=black",
                                     f"sim.open_loop_speed_error={speed_err}"] + ["lane.mode=poly", "perception.enabled=true", "camera.y_from_rear_axle_cm=22", "camera.x_offset_cm=0", "camera.pitch_deg=18", "camera.ignore_boxes=[]"])
    r = Racer(cfg, sim=True, track="corners", sim_objects=False, log=False, quiet=True, sim_start={"s0": 280.0})
    t0 = time.monotonic()
    r.run(stop_when=lambda rr: rr.corner.done >= 2 and rr.vehicle.progress > 660 or time.monotonic() - t0 > 35)
    assert r.corner.done == 2                     # 오른쪽 1번, 왼쪽 1번
    assert r.vehicle.progress > 660               # 두 번째 커브를 지나 계속 간다
    assert r.vehicle.off_track == 0


def test_no_corner_on_oval():
    from racer.config import load_config
    from racer.pipeline import Racer
    r = Racer(load_config(None, "safe", ["lane.mode=poly", "perception.enabled=true", "camera.y_from_rear_axle_cm=22", "camera.x_offset_cm=0", "camera.pitch_deg=18", "camera.ignore_boxes=[]"]), sim=True, track="oval", sim_objects=False, log=False, quiet=True)
    t0 = time.monotonic()
    r.run(stop_when=lambda rr: time.monotonic() - t0 > 14)
    assert r.corner.done == 0 and r.corner.state == "idle"
    assert r.vehicle.off_track == 0 and r.vehicle.progress > 400
