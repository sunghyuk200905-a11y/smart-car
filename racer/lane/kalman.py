"""차선 중심선 칼만 필터.

중심선 x(y) = c0 + c1*y + c2*y^2 (차량좌표 cm, y=전방, x=오른쪽).

상태를 '계수'가 아니라 '보이는 영역 안 3개 거리(ys)에서의 중심선 x 값'으로 둔다.
  * 계수 공간(y=0 기준)은 원호를 2차식으로 근사할 때 c0/c1/c2 가 강하게 상관되고
    외삽 오차가 커서, 게이트(이상치 판정)가 정상 측정까지 거부하는 문제가 있었다.
  * 점 공간은 단위가 cm 로 직관적이고, 측정잡음/게이트를 거리별로 줄 수 있다.
예측: 차량이 ds 전진·dθ(+오른쪽) 회전 → 점들을 '정확한' 강체변환 후 재보간
  (소각 근사는 곡선에서 프레임당 수 cm 씩 누적 드리프트가 생겨 사용하지 않음)
"""
from __future__ import annotations

import math

import numpy as np


def _vander(ys):
    ys = np.asarray(ys, float)
    return np.stack([np.ones_like(ys), ys, ys * ys], axis=-1)


def poly_from_points(ys, xs):
    return np.linalg.solve(_vander(ys), xs)


def shift_poly(c, ds: float, dtheta: float, ys=(50.0, 80.0, 110.0)):
    """경로 계수를 차량 이동(ds, dθ) 후의 차량좌표로 변환 (순수 함수)."""
    ys = np.asarray(ys, float)
    if ds == 0.0 and dtheta == 0.0:
        return np.array(c, float)
    x = c[0] + c[1] * ys + c[2] * ys * ys
    h = 0.5 * dtheta                       # 원호 이동의 현(chord) 방향
    px = x - ds * math.sin(h)
    py = ys - ds * math.cos(h)
    cs, sn = math.cos(dtheta), math.sin(dtheta)
    xr = px * cs - py * sn                 # 차량이 오른쪽으로 돌면 점들은 왼쪽으로 회전
    yr = px * sn + py * cs
    return poly_from_points(yr, xr)


def offset_poly(c, d: float, ys=(50.0, 80.0, 110.0)):
    """곡선을 법선 방향(+오른쪽)으로 d 만큼 평행이동한 곡선의 계수.
    한쪽 차선만 보일 때 중심선 = 차선 ± 폭/2 를 '법선 방향'으로 계산 (커브에서 정확)."""
    ys = np.asarray(ys, float)
    x = c[0] + c[1] * ys + c[2] * ys * ys
    s = c[1] + 2 * c[2] * ys
    n = 1.0 / np.sqrt(1.0 + s * s)
    return poly_from_points(ys - d * s * n, x + d * n)


class LaneKF:
    def __init__(self, q, r, gate_chi2=16.0, reset_after_rejects=4, ys=(50.0, 80.0, 110.0)):
        self.q = np.asarray(q, float)           # cm^2/s  (점별)
        self.r = np.asarray(r, float)           # cm^2    (점별)
        self.gate = gate_chi2
        self.reset_after = reset_after_rejects
        self.ys = np.asarray(ys, float)
        self.V = _vander(self.ys)
        self.s = np.zeros(3)                    # 상태: ys 에서의 x
        self.P = np.eye(3) * 1e4
        self.initialized = False
        self.rejects = 0

    @property
    def x(self):
        """계수 형태 [c0, c1, c2]"""
        return np.linalg.solve(self.V, self.s)

    def predict(self, ds: float, dtheta: float, dt: float):
        if not self.initialized:
            return
        self.s = self.V @ shift_poly(self.x, ds, dtheta, self.ys)
        # 이동거리·시간에 비례하는 불확실성 증가 (먼 점일수록 큼)
        self.P = self.P + np.diag(self.q * (max(dt, 1e-3) + abs(ds) / 100.0))

    def update(self, z_coef, quality: float = 1.0) -> bool:
        z = self.V @ np.asarray(z_coef, float)
        R = np.diag(self.r / max(quality, 0.05))
        if not self.initialized:
            self.s, self.P = z, R * 2.0
            self.initialized = True
            return True
        y = z - self.s
        S = self.P + R
        Si = np.linalg.inv(S)
        if float(y @ Si @ y) > self.gate:
            self.rejects += 1
            if self.rejects >= self.reset_after:   # 계속 거부 = 실제 상황 변화 → 재초기화
                self.s, self.P = z, R * 2.0
                self.rejects = 0
                return True
            return False
        self.rejects = 0
        K = self.P @ Si
        self.s = self.s + K @ y
        self.P = (np.eye(3) - K) @ self.P
        return True

    def reset(self):
        self.initialized = False
        self.rejects = 0
