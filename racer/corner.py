"""직각 커브: 앞을 막는 가로 테이프(바깥 벽)와 한쪽만 끊긴 차선을 찾아 → 접근 → 제자리 회전 → 다시 차선 추종.

기존 차선 추종은 2차 곡선 + Pure Pursuit (최소 회전반경 약 53cm) 라 90도로 꺾인 테이프 길은 돌 수 없다.
스키드 스티어 차체는 제자리에서 돌 수 있으므로 (v=0, 좌우 반대 회전) 별도 동작으로 처리한다.

  검출(차선 스레드): BEV 이진 영상을 차선 방향으로 회전시킨 격자에서
      벽 = 통로 폭을 가로로 거의 다 막은 줄
      벽 바로 앞에서 왼쪽/오른쪽 선 중 하나만 있음 → 없는 쪽으로 꺾인 길
      (양쪽 다 있으면 정지선/막다른 길, 양쪽 다 없으면 T자 → 커브로 보지 않는다)
  실행(제어 스레드): idle → approach(커브 중심까지) → pivot(회전) → settle(정지 후 차선 재확인) → idle
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .lane.detector import poly_eval
from .lane.kalman import shift_poly


@dataclass
class CornerObs:
    side: int            # +1 오른쪽, -1 왼쪽
    dist_cm: float       # 차체 회전 중심 → 커브 중심(새 차선의 중심선)까지 남은 거리


class CornerDetector:
    def __init__(self, cfg, det):
        c = cfg["lane"]["corner"]
        self.det = det
        self.w = float(cfg["lane"]["lane_width_cm"])
        self.wall_fill = float(c["wall_fill"])
        half = 0.5 * self.w
        be = det.be
        self.s = np.arange(be.y0 + 1.0, be.y1 - 1.0, 1.0)               # 진행 방향 (1cm 간격)
        self.u = np.arange(-half - 7.0, half + 7.5, 1.0)                # 가로 방향 (차선 중심 = 0)
        self.inner = np.abs(self.u) < 0.75 * half
        tol = min(6.0, 0.25 * self.w)
        self.left = np.abs(self.u + half) <= tol
        self.right = np.abs(self.u - half) <= tol
        self.rows = (0.8 * self.w, 0.22 * self.w)                        # 벽 앞 이 구간에서 옆 선 유무를 본다

        self.forget()

    def forget(self):
        self._mem = None
        self._age = 0.0

    def lane_line(self, st, ds, steer_deg, wheelbase):
        """커브 검출에 쓸 직선 차선 중심선 (x0, 기울기).
        꺾인 곳이 보이기 시작하면 2차 피팅이 망가지므로, 양쪽 선이 나란하던 마지막 직선을 이동량만큼 옮겨 쓴다."""
        L, R = self.det.prev_left, self.det.prev_right
        if L is not None and R is not None and st.measured:
            be = self.det.be
            ya, yb = be.y0 + 3.0, 0.5 * (be.y0 + be.y1)
            wa, wb = (poly_eval(R, y) - poly_eval(L, y) for y in (ya, yb))
            if abs(wa - self.w) < 0.12 * self.w and abs(wb - self.w) < 0.12 * self.w:
                xa, xb = (0.5 * (poly_eval(R, y) + poly_eval(L, y)) for y in (ya, yb))
                m = (xb - xa) / (yb - ya)
                if abs(m) < 0.4:
                    self._mem, self._age = np.array([xa - m * ya, m, 0.0]), 0.0
                    return float(self._mem[0]), float(m)
        if self._mem is None:
            return None
        self._age += ds
        if self._age > 80.0:
            self.forget()
            return None
        self._mem = shift_poly(self._mem, ds, ds * math.tan(math.radians(steer_deg)) / wheelbase)
        self._mem[2] = 0.0
        return float(self._mem[0]), float(self._mem[1])

    def detect(self, x0, slope) -> CornerObs | None:
        """x0, slope: 차선 중심선 x = x0 + slope*y (cm)."""
        be = self.det.be
        psi = math.atan(slope)
        cs, sn = math.cos(psi), math.sin(psi)
        S, U = self.s[:, None], self.u[None, :]
        col = np.rint(be.x_cm_to_col(x0 * cs * cs + S * sn + U * cs)).astype(np.int32)
        row = np.rint((be.y1 - (S * cs - U * sn)) * be.H / (be.y1 - be.y0) - 0.5).astype(np.int32)
        ok = (col >= 0) & (col < be.W) & (row >= 0) & (row < be.H)
        P = np.zeros(col.shape, bool)
        P[ok] = self.det.bin[row[ok], col[ok]] > 0
        D = P.copy()                                                      # 벽이 살짝 비스듬해도 잡히게 앞뒤 1cm 합침
        D[1:] |= P[:-1]
        D[:-1] |= P[1:]
        full = np.flatnonzero(D[:, self.inner].mean(axis=1) >= self.wall_fill)
        if not len(full):
            return None
        k = full[0]
        e = k
        while e + 1 in full:
            e += 1
        sw = 0.5 * (self.s[k] + self.s[e])                               # 테이프 중심
        a = int(np.searchsorted(self.s, sw - self.rows[0]))
        b = int(np.searchsorted(self.s, sw - self.rows[1]))
        if b - a < 8:
            return None
        nl = P[a:b, self.left].any(axis=1).mean()
        nr = P[a:b, self.right].any(axis=1).mean()
        if nl >= 0.6 and nr <= 0.35:
            side = 1
        elif nr >= 0.6 and nl <= 0.35:
            side = -1
        else:
            return None
        return CornerObs(side, float(sw - 0.5 * self.w))


class CornerDriver:
    def __init__(self, cfg):
        c = cfg["lane"]["corner"]
        self.confirm = int(c["confirm_frames"])
        self.v_max = float(c.get("max_speed", 0) or 0)     # 최고속도 근처에서는 바깥 바퀴가 포화돼 조향이 안 먹는다
        self.v_app = float(c["approach_speed"])
        self.creep = float(c["creep_speed"])
        self.a = float(c["decel"])
        self.rate = float(c["pivot_dps"])
        self.min_deg = float(c["min_deg"])
        self.max_deg = float(c["max_deg"])
        self.head_ok = float(c["accept_heading_deg"])
        self.lat_ok = float(c["accept_lateral_frac"]) * float(cfg["lane"]["lane_width_cm"])
        self.settle = float(c["settle_s"])
        self.stop_early = float(c["stop_early_cm"])
        self.B = float(cfg["vehicle"].get("track_width_eff_cm", 20.0))
        self.state = "idle"
        self.side = 0
        self.votes = 0
        self._obs = []                 # (odom, 벽까지 거리) 접근 중 관측
        self.scale = 1.0               # 실제 이동거리 / 아두이노 추정 (엔코더가 없어 배터리에 따라 다르다)
        self.angle = 0.0
        self.good = 0
        self.t0 = 0.0
        self.done = 0                 # 완료한 커브 수
        self.events = []
        self._new_line = None          # (coef, odom) 차선 스레드가 갱신
        self._line = np.zeros(3)
        self._line_odom = 0.0

    def line_at(self, odom, steer_deg, wheelbase):
        """커브 전 직선 차선 중심선을 현재 차체 위치 기준으로."""
        if self._new_line is not None:
            (x0, m), self._line_odom = self._new_line
            self._line = np.array([x0, m, 0.0])
            self._new_line = None
        ds = max(0.0, odom - self._line_odom)
        if ds > 0:
            self._line = shift_poly(self._line, ds, ds * math.tan(math.radians(steer_deg)) / wheelbase)
            self._line_odom = odom
        return self._line

    @property
    def turning(self):
        return self.state in ("pivot", "settle")

    def _add(self, odom, dist):
        obs = (self._obs + [(odom, dist)])[-60:]
        o, d = np.array(obs).T
        if len(obs) >= 6 and o[-1] - o[0] > 12.0:      # 벽이 가까워지는 속도로 실제 이동거리 배율을 추정
            k = -np.polyfit(o - o[0], d, 1)[0]
            self.scale = float(min(1.3, max(0.6, k)))
        self._obs = obs

    def remaining(self, odom):
        o, d = np.array(self._obs[-5:]).T              # 최근 5번 평균으로 잡음 줄임
        return float((d - self.scale * (odom - o)).mean())

    # ---- 차선 스레드 -------------------------------------------------
    def observe(self, obs: CornerObs | None, odom, line):
        if self.turning:
            return
        if obs is None:
            if self.state == "idle":
                self.votes = max(0, self.votes - 1)
            return
        if self.state == "approach":
            if obs.side == self.side:      # 가까워질수록 정확 → 계속 갱신
                self._new_line = (line, odom)
                self._add(odom, obs.dist_cm)
            return
        if obs.side != self.side:
            self.side, self.votes = obs.side, 0
        if self.votes == 0:
            self._obs = []
        self.votes += 1
        self._add(odom, obs.dist_cm)
        if self.votes >= self.confirm:
            self._new_line = (line, odom)
            self.state = "approach"
            self.events.append(f"corner_{'right' if self.side > 0 else 'left'} d={obs.dist_cm:.0f}")

    def lane_seen(self, st):
        """회전 중 새 차선이 정면에 들어왔는지."""
        if self.state != "pivot":
            return
        hit = st.measured and abs(st.heading_err_deg) < self.head_ok and abs(st.lateral_err_cm) < self.lat_ok
        self.good = self.good + 1 if hit and self.angle >= self.min_deg else 0

    # ---- 제어 스레드 -------------------------------------------------
    def step(self, now, dt, odom, v_meas):
        """반환: None(평소 주행) | ('limit', v) | ('pivot', d_cm_s) | ('stop', 0)"""
        if self.state == "approach":
            rem = self.remaining(odom) - self.stop_early
            if rem > 0.5:
                return "limit", max(self.creep, min(self.v_app, math.sqrt(2 * self.a * rem)))
            self.state, self.angle, self.good, self.t0 = "pivot", 0.0, 0, now
        if self.state == "pivot":
            if abs(v_meas) > 6.0 and self.angle == 0.0 and now - self.t0 < 0.4:
                return "stop", 0.0
            self.angle += self.rate * dt
            if self.good >= 2 or self.angle >= self.max_deg:
                self.events.append(f"corner_done cmd={self.angle:.0f}deg {'lane' if self.good >= 2 else 'max'}")
                self.state, self.t0 = "settle", now
                self.done += 1
                return "stop", 0.0
            return "pivot", -self.side * math.radians(self.rate) * self.B / 2.0
        if self.state == "settle":
            if now - self.t0 < self.settle:
                return "stop", 0.0
            self.state, self.votes, self.side = "idle", 0, 0
        return None
