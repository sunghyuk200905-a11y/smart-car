"""시뮬레이터 차량.

  ackermann    : 키네마틱 자전거 모델 + 속도 제한이 있는 서보
  differential : 스키드 스티어. 좌/우 바퀴 속도가 각각 1차 지연으로 목표를 따라가고
                 회전율 ω = (v_R - v_L) / B_true. B_true = 유효 윤거 × sim.track_width_error
                 (캘리브레이션이 틀린 상황을 흉내낼 수 있다)
공통: 아두이노 휠속도 제어를 흉내낸 1차 지연 모터, 엔코더 양자화 오도메트리."""
from __future__ import annotations

import math
import threading

import numpy as np


class SimVehicle:
    def __init__(self, cfg, track, s0=0.0, lateral0=0.0, heading_err_deg=0.0):
        V = cfg["vehicle"]
        self.L = float(V["wheelbase_cm"])
        self.max_steer = float(V["max_steer_deg"])
        self.diff = V.get("drive", "ackermann") == "differential"
        self.B = float(V.get("track_width_eff_cm", 20.0)) * float(cfg.get("sim", {}).get("track_width_error", 1.0))
        self.v_max_hw = float(V.get("max_speed_cms") or 1e9)
        self.target_d = 0.0          # differential: 좌우 속도차 d (cm/s), 왼쪽 = v - d, 오른쪽 = v + d
                                     # (d > 0 = 오른쪽 바퀴가 빠름 = 왼쪽으로 회전)
        self.vl = self.vr = 0.0
        # 엔코더 없는 차체 모사: 실제 바퀴 속도 = 명령 × open_loop_speed_error (배터리·마찰로 모델과 다름),
        # 아두이노가 회신하는 속도/오도메트리는 '오차 없는 모델' 추정값 → 실제와 점점 어긋난다
        sc = cfg.get("sim", {})
        self.encoder = bool(sc.get("encoder", True))
        self.k_err = 1.0 if self.encoder else float(sc.get("open_loop_speed_error", 1.0))
        self.wheel_cap = float(sc.get("wheel_cap_cms", V.get("wheel_cap_cms", 1e9) if getattr(track, "image", None) is not None else 1e9))
        self.k_right = float(sc.get("right_wheel_gain", 1.0))      # 오른쪽 바퀴가 약한 정도 (1 = 정상)
        self.v_est = 0.0
        self.odom_est = 0.0
        self.track = track
        p, th = track.pose_at(s0)
        r = np.array([-math.sin(th), math.cos(th)])
        self.p = np.array(p, float) + lateral0 * r
        self.th = th + math.radians(heading_err_deg)
        self.v = 0.0
        self.steer = 0.0
        self.target_v = 0.0
        self.target_steer = 0.0
        self.odom = 0.0
        self.lock = threading.Lock()
        # 아두이노 PID 폐루프 응답 근사: 시정수 tau, 가감속 한계
        self.tau = 0.12
        self.a_max = 600.0
        self.servo_rate = 500.0      # deg/s (일반 서보 0.12s/60°)
        self.enc_cm = 0.25           # 엔코더 1틱 = 0.25cm
        self._enc_acc = 0.0
        self.track_idx, _ = track.nearest(self.p)
        self.progress = float(s0)    # 누적 트랙 진행거리 (시작점 s0 기준)
        self.max_lat = 0.0
        self.off_track = 0

    def _lag(self, v, target, dt):
        target = max(-self.v_max_hw, min(self.v_max_hw, target))
        dv = (target - v) / self.tau * dt
        dv = max(-self.a_max * dt, min(self.a_max * dt, dv))
        return v + dv

    def step(self, dt):
        with self.lock:
            k = self.k_err
            self.v_est = self._lag(self.v_est, self.target_v, dt)
            self.odom_est += self.v_est * dt
            if self.diff:
                cap = self.wheel_cap                             # 바퀴마다 전압 한계에서 잘린다 (펌웨어 V_MAX_OUT)
                tl, tr = (max(-cap, min(cap, q)) for q in (self.target_v - self.target_d, self.target_v + self.target_d))
                self.vl = self._lag(self.vl, k * tl, dt)
                self.vr = self._lag(self.vr, k * self.k_right * tr, dt)
                self.v = 0.5 * (self.vl + self.vr)
                ds = self.v * dt
                # 왼쪽 바퀴가 빠르면 오른쪽으로 돈다 (월드 θ 증가 = 시계방향 = 오른쪽)
                self.th += (self.vl - self.vr) / self.B * dt
            else:
                nv = self._lag(self.v, k * self.target_v, dt)
                self.v = max(0.0, nv) if self.target_v >= 0 else nv
                ds_ = self.servo_rate * dt
                self.steer += max(-ds_, min(ds_, self.target_steer - self.steer))
                self.steer = max(-self.max_steer, min(self.max_steer, self.steer))
                ds = self.v * dt
                self.th += ds * math.tan(math.radians(self.steer)) / self.L
            self.p = self.p + ds * np.array([math.cos(self.th), math.sin(self.th)])
            self._enc_acc += ds
            ticks = math.floor(self._enc_acc / self.enc_cm)
            self._enc_acc -= ticks * self.enc_cm
            self.odom += ticks * self.enc_cm
            k, lat = self.track.nearest(self.p, self.track_idx)
            n = len(self.track.pts)
            dk = k - self.track_idx
            if self.track.closed:
                if dk < -n / 2:
                    dk += n
                elif dk > n / 2:
                    dk -= n
            self.progress += dk
            self.track_idx = k
            self.lat = lat
            self.max_lat = max(self.max_lat, abs(lat))
            if abs(lat) > 0.5 * self.track.lane_width:
                self.off_track += 1

    def pose(self):
        with self.lock:
            return self.p.copy(), self.th

    def reported(self):
        """아두이노가 Pi 로 회신하는 (속도, 오도메트리): 엔코더 있으면 실측, 없으면 모델 추정."""
        if self.encoder:
            return self.v, self.odom
        return self.v_est, self.odom_est
