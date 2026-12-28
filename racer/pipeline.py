"""전체 파이프라인 (스레드 구성).

  [capture] --frame(maxlen=1)--> [lane] --LaneState(maxlen=1)--> [control] --Command(maxlen=1)--> [serial_tx]
      \\--IMX500 meta(maxlen=1)--> [perception] --(Behavior, lock)--^             [serial_rx] → odom/status
                                                                                  [logger]   (비동기 CSV)
왜 multiprocessing 이 아니라 스레드인가:
  OpenCV(remap/adaptiveThreshold/resize)와 numpy 연산은 GIL 을 놓고 C 에서 돌기 때문에
  스레드로도 코어를 나눠 쓴다. 프로세스로 나누면 프레임(76KB)을 매번 직렬화/공유메모리
  복사해야 하고 단계 간 깨우기 지연이 커서 e2e 지연이 오히려 늘어난다.
  모든 단계는 '이벤트 구동'(새 데이터가 오면 즉시 깨어남)이라 폴링 지연이 없다.
"""
from __future__ import annotations

import math
import os
import threading
import time
from collections import deque

import cv2
import numpy as np

from .comm.protocol import F_ENABLE, FB_ENC_FAULT, FB_ENCODER, FB_VBAT
from .comm.serial_link import Command, SerialLink
from .config import ROOT
from .control.speed import SpeedPlanner
from .control.steering import PurePursuit, ServoCal, Stanley, SteerLimiter
from .lane.birdseye import load_homography
from .lane.detector import LaneState, LaneTracker
from .lane.kalman import shift_poly
from .latest import LatestSlot
from .perception.behavior import Behavior, StopLineEstimator
from .perception.sources import DetectionFrame
from .perception.tracker import IoUTracker
from .perception.verify import DistanceTable, LightColorVerifier
from .profiler import Profiler


def tune_opencv():
    # 단계마다 이미 전용 스레드가 있으므로 OpenCV 내부 병렬화는 끔:
    # 160x160 같은 작은 영상에서 내부 스레드풀 동기화 비용이 연산보다 크고,
    # 우리 스레드끼리 코어를 두고 경쟁해 지연 지터(p95)가 커진다.
    cv2.setNumThreads(1)
    cv2.setUseOptimized(True)


class Racer:
    def __init__(self, cfg, sim=False, profile=False, log=True, track="oval", sim_objects=None,
                 sim_start=None, tag="", quiet=False, scenario=None, mock=False, no_motor=False):
        """sim: 가상 트랙·카메라·아두이노 / mock: 실제 카메라 + 가상 아두이노(모터 없음)
        no_motor: 실제 아두이노지만 ENABLE 을 끈 명령만 보냄 (바퀴 안 돎, 측정·점검용)"""
        tune_opencv()
        self.cfg = cfg
        self.sim = sim
        self.mock = mock and not sim
        self.no_motor = no_motor
        self.hold_until = 0.0            # 이 시각까지는 모터 ENABLE 을 끄고 기다린다 (화면·인식은 동작)
        V = cfg["vehicle"]
        self.diff = V.get("drive", "ackermann") == "differential"
        self.track_w = float(V.get("track_width_eff_cm", 20.0))
        self.diff_max = float(V.get("diff_max_ratio", 0.9))
        self.v_hw = float(V.get("max_speed_cms") or 1e9)
        self.profile = profile
        self.quiet = quiet
        self.prof = Profiler()
        cam_cfg = cfg["camera"]
        self.lores = tuple(cam_cfg["lores_size"])
        self.bumper = float(cfg["vehicle"]["rear_axle_to_front_bumper_cm"])
        self.wheelbase = float(cfg["vehicle"]["wheelbase_cm"])
        self.perception_on = bool(cfg["perception"]["enabled"])

        # --- 센서 / 액추에이터 ------------------------------------------------
        self.sim_ctx = None
        if sim:
            # 시뮬레이터 카메라 모델로 만든 거리/정지선 보정표 (실차용 calib/distance_tables.yaml 과 분리)
            simtab = os.path.join(ROOT, "calib", "distance_tables_sim.yaml")
            if os.path.isfile(simtab):
                import yaml
                with open(simtab) as f:
                    d = yaml.safe_load(f) or {}
                cfg["perception"]["distance_tables"].update(d.get("distance_tables", {}))
                if "stopline_correction" in d:
                    cfg["lane"]["stopline"]["correction_table"] = d["stopline_correction"]
            from .sim.camera import SimCamera
            from .sim.fake_arduino import FakeArduino
            from .sim.vehicle import SimVehicle
            from .sim.world import make_track
            from .perception.sources import SimDetector
            objs = cfg["sim"]["objects"] if sim_objects is None else sim_objects
            self.track = make_track(track, cfg["lane"]["lane_width_cm"], objects=objs, scenario=scenario)
            ss = sim_start or {}
            self.vehicle = SimVehicle(cfg, self.track, **ss)
            self.ard = FakeArduino(cfg, self.vehicle)
            self.cam = SimCamera(cfg, self.track, self.vehicle)
            self.simdet = SimDetector(cfg, self.cam, self.track, self.vehicle) if self.perception_on else None
            self.serial = SerialLink(cfg, self.prof, port=self.ard.port)
            self.laps = []
            self._lap_t0 = None
            self.ard.on_step = self._sim_step
            self.parser = None
        else:
            from .camera import PiCamera
            self.cam = PiCamera(cfg)
            if self.mock:
                from .sim.fake_arduino import FakeArduino
                from .sim.mock_vehicle import MockVehicle
                self.vehicle = MockVehicle(cfg)
                self.ard = FakeArduino(cfg, self.vehicle)
                self.serial = SerialLink(cfg, self.prof, port=self.ard.port)
            else:
                self.serial = SerialLink(cfg, self.prof)
            self.parser = None
            if self.perception_on:
                from .perception.sources import IMX500Parser
                self.parser = IMX500Parser(cfg, self.cam, ROOT)

        # --- 알고리즘 -----------------------------------------------------------
        H = load_homography(cam_cfg, self.lores, ROOT)
        self.lane = LaneTracker(cfg, H, self.lores)
        c = cfg["control"]
        c = dict(c, _cam_y=cam_cfg["y_from_rear_axle_cm"])
        self.steer_ctl = PurePursuit(c, self.wheelbase) if c["steering"] == "pure_pursuit" else Stanley(c, self.wheelbase)
        self.limiter = SteerLimiter(c["steer_rate_dps"], c["steer_lpf_alpha"], cfg["vehicle"]["max_steer_deg"])
        self.planner = SpeedPlanner(c["speed"], self.lane.y_ref, cfg["lane"]["bev_y_range_cm"][1])
        self.servo = ServoCal(cfg["servo"])
        p = cfg["perception"]
        self.corner = self.corner_det = None
        if self.diff and cfg["lane"].get("corner", {}).get("enabled"):
            from .corner import CornerDetector, CornerDriver
            self.corner_det = CornerDetector(cfg, self.lane.det)
            self.corner = CornerDriver(cfg)
        self.stopline_est = StopLineEstimator(cfg["lane"]["stopline"]["correction_table"], self.bumper)
        self.behavior = Behavior(cfg, DistanceTable(p["distance_tables"]),
                                 LightColorVerifier(p["traffic_light"]["hsv"]), self.stopline_est)
        self.tracker = IoUTracker(**p["tracker"])

        # --- 슬롯 / 상태 --------------------------------------------------------
        self.frame_slot = LatestSlot()
        self.state_slot = LatestSlot()
        self.infer_slot = self.simdet.slot if (sim and self.simdet) else LatestSlot()
        # 파란 테이프 통로 주행 (lane.mode: corridor)
        self.corr = self.corr_drv = self.obst = None
        self.tilt = None                         # (pitch, roll, 오차) 자동 보정 결과
        self.tilt_one = False                    # True = 한 줄만 보고 맞춘 각도 (두 줄이 보이면 바꾼다)
        self.corr_out = None
        self.need_tilt = bool(cfg["lane"].get("corridor", {}).get("auto_tilt")) and not cam_cfg.get("homography_file")
        if self.diff and cfg["lane"].get("mode", "poly") == "corridor":
            from .corridor import CorridorDriver, CorridorTracker
            mp = (cfg["lane"]["corridor"].get("map") or {}).get("file")
            mp = mp and os.path.join(ROOT, mp)
            if mp and os.path.exists(mp):
                from .mapdrive import MapDriver, MapTracker
                self.corr, self.corr_drv = MapTracker(cfg, H, self.lores, mp), MapDriver(cfg)
            else:
                self.corr, self.corr_drv = CorridorTracker(cfg, H, self.lores), CorridorDriver(cfg)
            self.corr_map = hasattr(self.corr, "locate")
            self._map_pending = 5 if self.corr_map else 0
            from .obstacle import ObstacleWatch
            self.obst = ObstacleWatch(cfg, self.corr)
            self.corner = self.corner_det = None
            self.cam.want_chroma = True
        self._motion = deque([(0.0, 0.0, 0.0)], maxlen=200)   # (t, 누적 이동 cm, 누적 회전 rad) 명령 기준
        self.steer_deg = 0.0
        self.v_plan = 0.0
        self._run = False
        self.threads = []
        self.logger = None
        if log and cfg["logging"]["enabled"]:
            from tools.logger import RunLogger
            self.logger = RunLogger(os.path.join(ROOT, cfg["logging"]["dir"]), cfg["_mode"] + ("_sim" if sim else ""),
                                    cfg, cfg["logging"]["record_video"], tag=tag)
        self.serial.on_send = None
        self.control_ticks = 0
        self.fresh_ticks = 0
        self._ctl_times = deque(maxlen=40000)   # 최근 ~10분 (60Hz) — 무한히 늘지 않게
        self.alerts = []                          # (t, 메시지) 주행 중 경고 (링크 끊김, 엔코더 고장, 저전압)
        self._alert_last = {}
        self._batt_low_since = {"warn": None, "stop": None}
        pw = cfg.get("power", {}) or {}
        self.batt_warn = float(pw.get("warn_v", 0.0))
        self.batt_stop = float(pw.get("stop_v", 0.0))
        self.link_timeout = float(cfg["serial"].get("link_timeout_s", 0.5))
        self.hw_stop_reason = None

    # ------------------------------------------------------------------ sim
    def _sim_step(self, sim_t):
        v = self.vehicle
        if not self.track.closed:
            return
        lap = int(v.progress // self.track.length)
        if v.v > 1.0 and self._lap_t0 is None:
            self._lap_t0 = time.monotonic()
        if lap > len(self.laps) and self._lap_t0 is not None:
            now = time.monotonic()
            prev = self._lap_t0 + sum(self.laps)
            self.laps.append(now - prev)
            if not self.quiet:
                print(f"[sim] LAP {len(self.laps)}: {self.laps[-1]:.2f}s  (max |lat| so far {v.max_lat:.1f}cm)")

    # ------------------------------------------------------------------ threads
    def _capture_loop(self):
        prof = self.prof
        while self._run:
            fr = self.cam.capture()
            t_now = time.monotonic()
            prof.add_ms("capture", (t_now - fr.t) * 1e3)   # 노출(센서 타임스탬프) → 사용자공간 도착
            self.frame_slot.put(fr)
            if fr.meta is not None and self.parser is not None:
                self.infer_slot.put(fr)
            if hasattr(self.cam, "want_color"):
                self.cam.want_color = self.behavior.want_color or getattr(self.cam, "view_color", False)
            if self.logger and self.logger.record_video:
                self.logger.frame(fr.seq, fr.t, fr.y)

    def _lane_loop(self):
        last = 0
        last_odom = None
        prof = self.prof
        while self._run:
            seq, fr = self.frame_slot.get(last, 0.5)
            if fr is None:
                continue
            if last and seq - last > 1:
                prof.count("frames_skipped", seq - last - 1)
            last = seq
            t0 = time.perf_counter()
            odom_f = self.serial.odom.at(fr.t)
            ds = 0.0 if last_odom is None else max(0.0, odom_f - last_odom)
            last_odom = odom_f
            turning = self.corner is not None and self.corner.turning
            if turning:      # 제자리 회전 중에는 이전 프레임 예측이 틀리므로 매번 새로 찾는다
                self.lane.kf.reset()
                self.lane.det.prev_left = self.lane.det.prev_right = None
                self.corner_det.forget()
            st = self.lane.process(fr.y, fr.t, ds, self.steer_deg, fr.seq)
            if self.corner is not None:
                if turning:
                    self.corner.lane_seen(st)
                else:
                    line = self.corner_det.lane_line(st, ds, self.steer_deg, self.wheelbase)
                    if line is not None:
                        self.corner.observe(self.corner_det.detect(*line), odom_f, line)
            if st.stopline_cm == st.stopline_cm:   # not NaN
                self.stopline_est.add(st.stopline_cm, odom_f, fr.t)
            st.proc_ms = (time.perf_counter() - t0) * 1e3
            prof.add_ms("lane", st.proc_ms)
            self.state_slot.put(st)

    # ---------------------------------------------------------- 파란 테이프 통로
    def _motion_at(self, t):
        h = list(self._motion)
        ts = [x[0] for x in h]
        return float(np.interp(t, ts, [x[1] for x in h])), float(np.interp(t, ts, [x[2] for x in h]))

    def _fit_tilt(self, blue):
        from .corridor import fit_camera_one_line, fit_camera_tilt
        from .lane.birdseye import ground_to_image_h
        cam = self.cfg["camera"]
        if cam.get("homography_file"):
            return
        r = fit_camera_tilt(blue, dict(cam, yaw_deg=0.0), self.lores, self.corr.w, self.corr.thr, self.corr.own)
        if r and (r[2] >= 1.0 or abs(r[1]) > 4.0 or abs(r[3]) > 30.0):
            r = None
        one = r is None
        if one and (self.tilt is None or self.tilt_one) and self.cfg["lane"]["corridor"].get("one_line_start"):
            z = fit_camera_one_line(blue, cam, self.lores, self.corr.thr, self.corr.own,
                                    float(self.cfg["lane"]["corridor"].get("start_corner_deg", 90.0)))
            if z and z[2] < 4.0:                 # 길 가운데 = 보이는 줄에서 차선 폭의 절반
                r = (z[0], z[1], z[2], z[3], z[5] - (0.5 if z[5] > 0 else -0.5) * self.corr.w)
        if r is None or not (self.tilt is None or self.tilt_one or r[2] < self.tilt[2] + 0.5):
            return
        self.tilt, self.tilt_one = r, one
        # 차는 길 가운데에 나란히 놓였다고 본다 → 남는 방향·옆 위치 차이는 카메라가 달린 모양 때문
        cam["pitch_deg"], cam["roll_deg"], cam["yaw_deg"] = r[0], r[1], r[3]
        cam["x_offset_cm"] = float(np.clip(-r[4], -10.0, 10.0))
        self.corr.set_homography(ground_to_image_h(cam, self.lores))
        if self.logger:
            self.logger.event(time.monotonic(), f"tilt{1 if one else 2} pitch={r[0]:.1f} roll={r[1]:.1f} yaw={r[3]:.1f} "
                                                f"x={cam['x_offset_cm']:.1f} err={r[2]:.2f}")

    def _find_on_map(self, blue):
        """출발 전: 아는 트랙 지도에서 내 자리를 찾는다. 두 줄로 각도를 못 맞췄어도 지도로 맞춰 본다."""
        from .lane.birdseye import ground_to_image_h
        k, cam = self.corr, self.cfg["camera"]
        if not hasattr(k, "locate"):
            return
        keep = dict(cam)
        best, xo = None, float(self.cfg["lane"]["corridor"]["map"].get("x_offset_cm", 0.0))
        trial = [(dict(pitch_deg=36.0, roll_deg=0.0, yaw_deg=0.0), True, (-7.0, -3.5, 0.0, 3.5))]
        if self.tilt is not None:                            # 두 줄로 맞춘 각도에서도 찾아보고, 더 잘 맞는 쪽을 쓴다
            trial.append((dict(pitch_deg=cam["pitch_deg"], roll_deg=float(np.clip(cam["roll_deg"], -1.5, 1.5)), yaw_deg=cam["yaw_deg"]), False, (0.0, 3.0)))
        for c, free, dps in trial:
            cam.update(c, x_offset_cm=xo)
            k.set_homography(ground_to_image_h(cam, self.lores))
            for home in ((False, True) if k.home is not None else (False,)):   # 평소 출발 자리는 점수가 조금 나빠도 먼저 믿는다
                z = k.locate(blue, free or home, dps, home=home)
                q = k.q
                if home and z is not None and z[2] > 0.85:
                    q -= 5.0
                if z is not None and (best is None or q < best[0]):
                    best = (q, z, dict(cam, roll_deg=float(cam["roll_deg"]) + k.dr_best))
        r = best[1] if best else None
        if best:
            cam.update(best[2])
            k.set_homography(ground_to_image_h(cam, self.lores))
        was = k.mode
        if self._map_pending and time.monotonic() > self.hold_until:
            self._map_pending -= 1                               # 출발 시각이 지나면 몇 번만 더 찾아보고, 못 찾으면 예전 방식으로 간다
        if r is None:
            cam.update(keep)
            k.set_homography(ground_to_image_h(cam, self.lores))
            k.mode, k.pose0, self._map_last = "free", None, None
        else:
            x, dp, inl, err = r
            i = int(np.argmin(np.hypot(*(k.map.line - x[:2]).T)))
            a = (x[2] - k.map.straight(i, x[2]) + math.pi) % (2 * math.pi) - math.pi      # 차는 길과 나란히 놓였다 → 남는 각은 카메라가 옆을 본 것
            if abs(a) > math.pi / 2:
                a -= math.copysign(math.pi, a)
            c, s = math.cos(x[2] - a), math.sin(x[2] - a)
            cam["pitch_deg"], cam["yaw_deg"] = float(cam["pitch_deg"] + dp), float(cam["yaw_deg"] + math.degrees(a))
            k.set_homography(ground_to_image_h(cam, self.lores))
            uv = k._pixels(blue)
            x2, dp2, inl, err = k._refine(uv, (x[0], x[1], x[2] - a), (6, 6, 0.02, 1.0), 8, True, 0.0, 100.0)
            # 트랙이 아닌 곳에서 우연히 맞는 것을 거른다: 카메라 각도가 말이 되고, 두 번 연속 같은 자리여야 믿는다
            sane = abs(cam["yaw_deg"]) < 24 and 20 < cam["pitch_deg"] < 48 and abs(cam["roll_deg"]) < 8 and inl > 0.8 and k.frac > 0.5 and k.looks_like_tape(blue)
            last, self._map_last = getattr(self, "_map_last", None), (x2.copy() if sane else None)
            if sane and last is not None and np.hypot(*(last[:2] - x2[:2])) < 8 and abs(last[2] - x2[2]) < 0.2:
                k.mode, k.pose0, k.dp, k.fit = "map", x2, dp2, (inl, err)
                self.tilt = (cam["pitch_deg"], cam["roll_deg"], err, cam["yaw_deg"], 0.0)
                self._map_pending = 0
            else:                                                # 아직 못 믿음 → 다음에 다시
                cam.update(keep)
                k.set_homography(ground_to_image_h(cam, self.lores))
                k.mode, k.pose0 = "free", None
        if self.logger and (r is not None or was != k.mode):
            self.logger.event(time.monotonic(), f"map {k.mode}" + (f" at={i}cm match={inl:.2f} err={err:.2f} pitch={cam['pitch_deg']:.1f} yaw={cam['yaw_deg']:.1f} roll={cam['roll_deg']:.1f} q={best[0]:.2f}" if r is not None else ""))

    def _corridor_lane_loop(self):
        last, prev, t_fit, moving = 0, None, -1e9, False
        auto = bool(self.cfg["lane"]["corridor"].get("auto_tilt", True))
        while self._run:
            seq, fr = self.frame_slot.get(last, 0.5)
            if fr is None or fr.c is None:
                continue
            if last and seq - last > 1:
                self.prof.count("frames_skipped", seq - last - 1)
            last = seq
            waiting = time.monotonic() < self.hold_until
            if not moving:                      # 대기 중: 차를 옮겨 놓을 수 있으므로 지도를 매번 새로 시작
                if auto and (waiting or self.tilt is None or self._map_pending) and time.monotonic() - t_fit > 1.0:
                    c_ = fr.c.copy()
                    self._fit_tilt(c_)
                    self._find_on_map(c_)
                    t_fit = time.monotonic()
                self.corr.reset()
                self.obst.reset()
                prev = None
                moving = not waiting and not (self.need_tilt and self.tilt is None) and not (auto and self._map_pending)
            t0 = time.perf_counter()
            cur = self._motion_at(fr.t)
            ds, dth = (0.0, 0.0) if prev is None else (cur[0] - prev[0], cur[1] - prev[1])
            prev = cur
            out = self.corr.process(fr.c, fr.t, ds, dth, fr.seq, fr.y) if self.corr_map else self.corr.process(fr.c, fr.t, ds, dth, fr.seq)
            self.obst.update(fr.y, out.path)
            out.proc_ms = (time.perf_counter() - t0) * 1e3
            self.prof.add_ms("lane", out.proc_ms)
            self.corr_out = out
            self.state_slot.put(out)

    def _corridor_control_loop(self):
        """길 → 바퀴 명령. 사람·표지판·신호등 구분은 없음. 정지 조건: 길 없음, 길 위의 물체, 하드웨어 이상, 정지 버튼."""
        period = 1.0 / float(self.cfg["control"]["min_hz"])
        last_seq, out = 0, None
        t_prev = time.monotonic()
        v = ve = we = odo = rot = 0.0
        why_prev = None
        while self._run:
            seq, new = self.state_slot.get(last_seq, period)
            t_wake = time.perf_counter()
            now = time.monotonic()
            dt = min(0.1, now - t_prev)
            t_prev = now
            fresh = new is not None
            if fresh:
                last_seq, out = seq, new
            vt, d, w = self.corr_drv.step(out, now)
            vt, d, w = self.corr_drv.boost(out, vt, d)
            hw_stop = self._check_hardware(now)
            holding = now < self.hold_until
            no_tilt = self.need_tilt and (self.tilt is None or self._map_pending > 0)      # 각도를 모르면 바닥 위치가 틀리므로 출발하지 않는다
            if hw_stop or holding or no_tilt:
                vt = d = w = 0.0
                self.corr_drv.pivoting = False
            seen_ob = self.obst.dist is not None
            blocked = self.obst.blocked and not (hw_stop or holding or no_tilt)
            if blocked:                          # 길 위에 물체 → 치울 때까지 정지
                vt = d = w = 0.0
                self.corr_drv.pivoting = False
            elif seen_ob and vt > self.corr_drv.v_slow:
                f = self.corr_drv.v_slow / vt
                vt, d, w = vt * f, d * f, w * f
            if hw_stop or holding or no_tilt or blocked:
                self.corr_drv.reset_recover()
            if vt > v and vt > 0:                # 출발만 부드럽게, 감속은 바로
                nv = min(vt, max(v + 120.0 * dt, 10.0))
                d, w = d * nv / vt, w * nv / vt
                v = nv
            else:
                v = vt
            off = self.no_motor or hw_stop or holding
            us = int(round(d * 10))
            self.serial.send(Command(out.t if out else now, us, v, 0.0, fresh=fresh, flags=0 if off else F_ENABLE))
            # 명령대로 움직였다고 볼 때의 이동·회전 (모터 반응 0.12s). 실제 비율은 지도가 보정
            a = min(1.0, dt / 0.12)
            ve += ((0.0 if off else v) - ve) * a
            we += ((0.0 if off else w) - we) * a
            odo += ve * dt
            rot += we * dt
            self._motion.append((now, odo, rot))
            self.v_plan = v
            self.last_why = why = "hold" if holding else "hw_stop" if hw_stop else "no_tilt" if no_tilt else "obstacle" if blocked else self.corr_drv.why
            ctl_ms = (time.perf_counter() - t_wake) * 1e3
            self.prof.add_ms("control", ctl_ms)
            self.control_ticks += 1
            self._ctl_times.append(now)
            if self.logger:
                if why != why_prev:
                    self.logger.event(now, f"drive:{why}" + (f" path={out.length:.0f}cm" if out else ""))
                o = out
                row = {"t": now, "frame_seq": o.seq if o else 0, "fresh": int(fresh), "lane_mode": why,
                       "lane_valid": int(bool(o and o.seen)), "lat_err": o.target[0] if o else 0.0,
                       "head_err": math.degrees(math.atan2(*o.target)) if o else 0.0, "curv": 0.0,
                       "quality": 0.0, "n_left": o.n_tape if o else 0, "n_right": round(o.length) if o else 0,
                       "stopline": float("nan"), "steer_deg": math.degrees(w), "steer_us": us, "v_plan": v,
                       "v_cmd": v, "v_meas": self.serial.odom.latest()[2], "odom": odo,
                       "batt": self.serial.status.get("batt", 0.0), "behavior": why,
                       "lookahead": self.corr.k_go, "kmax": self.corr.k_turn,
                       "lat_lane_ms": getattr(o, "proc_ms", 0.0), "lat_control_ms": ctl_ms,
                       "age_ms": (now - o.t) * 1e3 if o else 0.0}
                if self.sim:
                    row.update(sim_lat=getattr(self.vehicle, "lat", 0.0), sim_progress=self.vehicle.progress,
                               lap=len(self.laps))
                self.logger.log(row)
            why_prev = why

    def _perception_loop(self):
        last = 0
        prof = self.prof
        crop_fn = self.simdet.color_crop if self.sim else self.cam.color_crop
        while self._run:
            seq, item = self.infer_slot.get(last, 0.5)
            if item is None:
                continue
            last = seq
            t0 = time.perf_counter()
            if isinstance(item, DetectionFrame):
                t_f, dets = item.t, item.dets
            else:
                t_f, dets = item.t, self.parser.parse(item.meta)
            tracks = self.tracker.update(dets, t_f)
            odom_f = self.serial.odom.at(t_f)
            self.behavior.update(tracks, t_f, odom_f, crop_fn)
            prof.add_ms("perception", (time.perf_counter() - t0) * 1e3)
            prof.add_ms("infer_age", (time.monotonic() - t_f) * 1e3)

    def _control_loop(self):
        c = self.cfg["control"]
        period = 1.0 / float(c["min_hz"])
        lost_speed = float(c["speed"]["lost_speed"])
        last_seq = 0
        st: LaneState | None = None
        coef = np.zeros(3)
        t_prev = time.monotonic()
        odom_at_state = 0.0
        prof = self.prof
        while self._run:
            seq, new = self.state_slot.get(last_seq, period)
            t_wake = time.perf_counter()
            now = time.monotonic()
            dt = min(0.1, now - t_prev)
            t_prev = now
            _, _, v_meas = self.serial.odom.latest()
            odom_now = self.serial.odom.at(now)
            fresh = new is not None
            if fresh:
                last_seq = seq
                st = new
                coef = st.coef
                odom_at_state = self.serial.odom.at(st.t)
            elif st is not None:
                # 새 프레임이 없으면 칼만 모델로 현재 시점까지 외삽 (제어 주기 유지)
                ds = max(0.0, odom_now - odom_at_state)
                dth = ds * math.tan(math.radians(self.steer_deg)) / self.wheelbase
                coef = shift_poly(st.coef, ds, dth)
            beh = self.behavior.query(now, odom_now, v_meas)
            self.last_beh = beh
            self.lane.set_bias(beh.bias)
            valid = st is not None and st.valid and (now - st.t) < self.lane.hold_s + 0.1
            if valid:
                k_steer = math.tan(math.radians(self.steer_deg)) / self.wheelbase   # 실제 그리는 원의 곡률
                v_curve = self.planner.curve_limit(coef, k_steer)
                target = self.steer_ctl.compute(coef, max(self.v_plan, v_meas), self.planner.last_kmax)
            else:
                target = self.steer_deg
                v_curve = lost_speed
            v_target = min(v_curve * beh.speed_scale, beh.v_limit)
            if self.corner is not None and self.corner.v_max > 0:
                v_target = min(v_target, self.corner.v_max)
            hw_stop = self._check_hardware(now)
            if hw_stop:
                v_target = 0.0
            holding = now < self.hold_until
            if holding:
                v_target = 0.0
                self.planner.v = 0.0
            v_cmd = self.planner.step(v_target, dt)
            if beh.v_limit < v_cmd:          # 정지 프로파일은 이미 매끄러우므로 그대로 따름
                v_cmd = beh.v_limit
                self.planner.v = v_cmd
            self.v_plan = v_cmd
            pivot_d = None
            if self.corner is not None and not holding:
                act = self.corner.step(now, dt, odom_now, v_meas)
                if act is not None:
                    if hw_stop:
                        act = ("stop", 0.0)
                    if act[0] == "limit":
                        # 꺾인 곳의 테이프가 곡선 피팅을 흐트러뜨리므로, 커브 전 직선 차선을 기억해 그 선을 따라간다
                        line = self.corner.line_at(odom_now, self.steer_deg, self.wheelbase)
                        target = self.steer_ctl.compute(line, v_cmd, 0.0)
                        v_cmd = min(act[1], beh.v_limit, max(v_cmd, act[1]))
                    else:                # pivot / stop: 전진 0
                        v_cmd = 0.0
                        target = 0.0
                        self.limiter.out = 0.0
                        pivot_d = act[1]
                        if beh.v_limit <= 0.0 or hw_stop:
                            pivot_d = 0.0
                    self.planner.v = min(self.planner.v, v_cmd)
                    self.v_plan = v_cmd
            steer = self.limiter(target, dt)
            self.steer_deg = steer
            if self.diff:
                # 같은 Pure Pursuit 곡률 κ = tan(δ)/L 을 좌우 바퀴 속도차로: ω = v·κ, d = ω·B/2
                # 왼쪽 = v - d, 오른쪽 = v + d → 오른쪽으로 돌려면(δ>0) 왼쪽이 빨라야 하므로 d = -v·κ·B/2
                kappa = math.tan(math.radians(steer)) / self.wheelbase
                r = min(self.diff_max, abs(kappa) * self.track_w / 2.0)   # |d| / v
                # 바깥 바퀴 = v(1+r) 가 모터 최고속도를 넘으면 회전량이 깎여 커브를 못 돈다
                # → 중심 속도를 낮춰 바깥 바퀴가 한계 안에 들어오게 (회전 우선)
                if v_cmd * (1.0 + r) > self.v_hw:
                    v_cmd = self.v_hw / (1.0 + r)
                    self.planner.v = min(self.planner.v, v_cmd)
                    self.v_plan = v_cmd
                d = -math.copysign(r, kappa) * v_cmd
                if pivot_d is not None:
                    d = pivot_d
                us = int(round(d * 10))                 # mm/s
            else:
                us = self.servo.to_us(steer)
            t_frame = st.t if st is not None else now
            cmd = Command(t_frame, us, v_cmd, steer, fresh=fresh,
                          flags=0 if (self.no_motor or hw_stop or holding) else F_ENABLE)
            self.serial.send(cmd)
            ctl_ms = (time.perf_counter() - t_wake) * 1e3
            prof.add_ms("control", ctl_ms)
            prof.count("ctl_fresh" if fresh else "ctl_predicted")
            self.control_ticks += 1
            self._ctl_times.append(now)
            if self.logger:
                row = {
                    "t": now, "frame_seq": st.frame_seq if st else 0, "fresh": int(fresh),
                    "lane_mode": st.mode if st else "none", "lane_valid": int(valid),
                    "lat_err": float(coef[0] + coef[1] * self.lane.y_ref + coef[2] * self.lane.y_ref ** 2),
                    "head_err": st.heading_err_deg if st else 0.0, "curv": st.curvature if st else 0.0,
                    "quality": st.quality if st else 0.0, "n_left": st.n_left if st else 0,
                    "n_right": st.n_right if st else 0,
                    "stopline": st.stopline_cm if st else float("nan"),
                    "steer_deg": steer, "steer_us": us, "v_plan": v_cmd, "v_cmd": v_cmd, "v_meas": v_meas,
                    "odom": odom_now, "batt": self.serial.status.get("batt", 0.0), "behavior": beh.reason,
                    "lookahead": getattr(self.steer_ctl, "last_ld", 0.0), "kmax": self.planner.last_kmax,
                    "lat_lane_ms": st.proc_ms if st else 0.0, "lat_control_ms": ctl_ms,
                    "age_ms": (now - t_frame) * 1e3,
                }
                if self.sim:
                    row["sim_lat"] = getattr(self.vehicle, "lat", 0.0)
                    row["sim_progress"] = self.vehicle.progress
                    row["lap"] = len(self.laps)
                self.logger.log(row)
                for ev in self.behavior.pop_events():
                    self.logger.event(now, ev)
                while self.corner is not None and self.corner.events:
                    self.logger.event(now, self.corner.events.pop(0))

    # ------------------------------------------------------------------ hardware watch
    def _alert(self, now, key, msg, every=2.0):
        if now - self._alert_last.get(key, -1e9) >= every:
            self._alert_last[key] = now
            self.alerts.append((now, msg))
            if self.logger:
                self.logger.event(now, f"alert:{key} {msg}")
            if not self.quiet:
                print(f"[racer] ⚠ {msg}", flush=True)

    def _check_hardware(self, now) -> bool:
        """아두이노 상태 회신 감시. True = 지금은 정지해야 함."""
        stt = self.serial.status
        stop = False
        if not stt or now - stt.get("t", 0.0) > self.link_timeout:
            self._alert(now, "link", f"아두이노 상태 회신 끊김 (>{self.link_timeout:.1f}s) — USB 케이블/전원 확인. 정지")
            stop = True
        else:
            fl = stt.get("flags", 0)
            if fl & FB_ENC_FAULT:
                self._alert(now, "enc", "엔코더 고장 감지 → 아두이노가 모터를 차단함. 엔코더 배선 확인 "
                                        "(엔코더가 없으면 펌웨어 HAS_ENCODER 0)")
                stop = True
            if fl & FB_VBAT:
                v = float(stt.get("batt", 0.0))
                for key, thr in (("warn", self.batt_warn), ("stop", self.batt_stop)):
                    if thr > 0 and v < thr:
                        self._batt_low_since[key] = self._batt_low_since[key] or now
                    else:
                        self._batt_low_since[key] = None
                if self._batt_low_since["stop"] and now - self._batt_low_since["stop"] > 5.0:
                    self._alert(now, "batt_stop", f"배터리 {v:.2f}V < {self.batt_stop}V (5초) → 정지. 충전/교체하세요", 10)
                    stop = True
                elif self._batt_low_since["warn"] and now - self._batt_low_since["warn"] > 5.0:
                    self._alert(now, "batt_warn", f"배터리 전압 낮음 {v:.2f}V < {self.batt_warn}V", 10)
        self.hw_stop_reason = stop
        return stop

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._run = True
        if self.sim or self.mock:
            self.ard.start()
        try:
            fb = self.serial.handshake()      # 아두이노 응답·구동 모드 확인 (실패 시 LinkError)
        except Exception:
            self._run = False
            if self.sim or self.mock:
                self.ard.stop()
            if self.logger:
                self.logger.close()
            raise
        if not self.quiet:
            print(f"[racer] 아두이노 OK: {getattr(self.serial, 'port_name', '?')} "
                  f"drive={'differential' if self.diff else 'ackermann'} "
                  f"encoder={'있음' if fb['flags'] & FB_ENCODER else '없음(개루프)'} "
                  f"batt={fb['batt']:.2f}V{'' if fb['flags'] & FB_VBAT else '(공칭값)'}"
                  f"{' [모터 출력 끔]' if self.no_motor else ''}{' [MOCK: 가상 아두이노]' if self.mock else ''}",
                  flush=True)
        if self.sim and self.simdet:
            self.simdet.start()
        self.cam.start()
        self.serial.start()
        specs = [("capture", self._capture_loop), ("lane", self._lane_loop), ("control", self._control_loop)]
        if self.corr is not None:
            specs = [("capture", self._capture_loop), ("lane", self._corridor_lane_loop),
                     ("control", self._corridor_control_loop)]
        if self.perception_on and self.corr is None:
            specs.append(("perception", self._perception_loop))
        for name, fn in specs:
            th = threading.Thread(target=fn, name=name, daemon=True)
            th.start()
            self.threads.append(th)

    def stop(self):
        self._run = False
        for s in (self.frame_slot, self.state_slot, self.infer_slot):
            s.close()
        for th in self.threads:
            th.join(timeout=1.0)
        self.serial.stop()
        self.cam.stop()
        if self.sim and self.simdet:
            self.simdet.stop()
        if self.sim or self.mock:
            self.ard.stop()
        if self.logger:
            if self.corr is not None:
                try:
                    self.corr.save_map(self.logger.dir)
                except Exception as e:                       # 지도 저장 실패가 정지를 막으면 안 된다
                    print('map save failed:', e)
            self.logger.close()

    def control_rate_stats(self):
        """1초 창 단위 제어 주기(Hz): 최소/평균."""
        ts = np.array(self._ctl_times)
        if len(ts) < 10:
            return 0.0, 0.0
        t0, t1 = ts[0] + 1.0, ts[-1]
        rates = [np.count_nonzero((ts >= a) & (ts < a + 1.0)) for a in np.arange(t0, t1 - 1.0, 0.5)]
        return (float(min(rates)) if rates else 0.0), float(len(ts) / (ts[-1] - ts[0]))

    def run(self, duration=None, laps=None, stop_when=None):
        self.start()
        t0 = time.monotonic()
        last_rep = t0
        try:
            while True:
                time.sleep(0.05)
                now = time.monotonic()
                if self.profile and now - last_rep >= 1.0:
                    last_rep = now
                    print(self.prof.report())
                    if self.sim:
                        print(f"  sim: v={self.vehicle.v:.0f}cm/s lat={getattr(self.vehicle, 'lat', 0):+.1f}cm "
                              f"laps={len(self.laps)} beh={getattr(self, 'last_beh', None) and self.last_beh.reason}")
                    print("-" * 52)
                if duration and now - t0 >= duration:
                    break
                if laps and self.sim and len(self.laps) >= laps:
                    break
                if stop_when and stop_when(self):
                    break
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()
