"""속도 계획 (랩타임 핵심).

1) 곡률 기반 최고속도: v_k = sqrt(a_lat_max / |κ|)
2) 곡률 추정 = 구간 '헤딩 변화량 / 호 길이'.
   2차식의 점 곡률 2c2/(1+s^2)^1.5 은 원호를 근사한 2차식에서 기울기가 큰 곳일수록 크게
   틀린다 (R=60 원을 0.06 으로, R=95 를 0.027 로 추정 — 실제 0.017, 0.011).
   헤딩 변화 방식은 같은 피팅에서 R=60~1000 모두 5% 이내 (tests 참고).
   보이는 구간을 가까운 반/전체로 나눠 계산 → 커브가 앞쪽에서 시작될 때도 감지.
3) 미리보기: 거리 y 에서 곡률 제한 v_k 가 필요하면 지금 속도는
       v_now <= sqrt(v_k^2 + 2 * a_decel * (y - y_ref))
   → 커브 '진입 전'에 미리 감속, 커브 '탈출'하면 곡률이 줄어 즉시 가속.
4) 현재 조향 곡률(실제 차가 그리는 원)로도 제한 → 커브 안에서의 안전장치.
5) 출력 속도는 a_accel / a_decel 로 변화율 제한.
6) 정지 프로파일: 목표 정지점까지 거리 d 에 대해 v <= sqrt(2 a_brake d_eff)
   (d_eff = d - v*지연보정) 로 급정거 없이 정확한 위치에 멈춤.
"""
from __future__ import annotations

import math

import numpy as np


class SpeedPlanner:
    def __init__(self, c_speed, y_ref, y_far=None):
        self.vmax = float(c_speed["v_max"])
        self.vmin = float(c_speed["v_min"])
        self.alat = float(c_speed["a_lat_max"])
        self.aacc = float(c_speed["a_accel"])
        self.adec = float(c_speed["a_decel"])
        self.preview = float(c_speed["preview_cm"])
        self.y_ref = y_ref
        y_end = min(y_ref + self.preview, y_far if y_far else y_ref + self.preview)
        # (시작, 끝) 구간들: 가까운 반, 먼 반, 전체
        mid = 0.5 * (y_ref + y_end)
        self.spans = [(y_ref, mid), (mid, y_end), (y_ref, y_end)]
        self.v = 0.0
        self.last_kmax = 0.0

    @staticmethod
    def span_curvature(c, ya, yb, n=12):
        ys = np.linspace(ya, yb, n)
        s = c[1] + 2.0 * c[2] * ys
        ds = np.sqrt(1.0 + s * s)
        L = float(np.sum(0.5 * (ds[1:] + ds[:-1]) * np.diff(ys)))
        return abs(float(np.arctan(s[-1]) - np.arctan(s[0]))) / max(L, 1e-6)

    def curve_limit(self, coef, steer_kappa=0.0) -> float:
        v = self.vmax
        kmax = 0.0
        for ya, yb in self.spans:
            k = self.span_curvature(coef, ya, yb)
            kmax = max(kmax, k)
            vk = math.sqrt(self.alat / max(k, 1e-9))
            v = min(v, math.sqrt(vk * vk + 2.0 * self.adec * (ya - self.y_ref)))
        self.last_kmax = kmax
        if steer_kappa:
            v = min(v, math.sqrt(self.alat / max(abs(steer_kappa), 1e-9)))
        return max(self.vmin, min(self.vmax, v))

    def step(self, v_target, dt) -> float:
        dv = v_target - self.v
        lim = (self.aacc if dv > 0 else self.adec) * dt
        self.v += max(-lim, min(lim, dv))
        if v_target <= 0.0 and self.v < 3.0:
            self.v = 0.0
        return self.v

    def reset(self, v=0.0):
        self.v = v


def stop_profile_speed(d_cm, v_now, c_stop) -> float:
    """정지점까지 남은 거리 d → 허용 속도. d<=tol 이면 0."""
    a = float(c_stop["a_brake"])
    d_eff = d_cm - v_now * float(c_stop["latency_comp_s"])
    if d_eff <= float(c_stop["tol_cm"]):
        return 0.0
    v = math.sqrt(2.0 * a * d_eff)
    if d_eff < float(c_stop["creep_dist_cm"]):
        v = min(v, float(c_stop["creep_speed"]))
    return v
