"""조향: Pure Pursuit (기본) / Stanley (옵션) + 변화율 제한 + 서보 캘리브레이션 테이블."""
from __future__ import annotations

import math

import numpy as np
import yaml

from ..lane.detector import poly_eval


class PurePursuit:
    """look-ahead 거리 Ld = clip(Ld_min + k*v) — 빠를수록 멀리 봐서 고속 직진 안정성↑,
    느릴수록 가까이 봐서 커브 추종성↑."""

    def __init__(self, c, wheelbase):
        self.ld_min = float(c["lookahead_min_cm"])
        self.k = float(c["lookahead_gain_s"])
        self.ld_max = float(c["lookahead_max_cm"])
        # 목표점이 카메라 시야(±fov_half) 밖이면 그 값은 다항식 '외삽'이라 믿을 수 없음
        # → 급커브에서 안쪽으로 파고들다 차선 소실 (시뮬 180cm/s 에서 확인). 시야 안으로 Ld 를 줄인다.
        self.fov_half = math.radians(float(c.get("target_fov_half_deg", 27.0)))
        self.cam_y = float(c.get("_cam_y", 22.0))
        self.L = wheelbase
        self.last_ld = self.ld_min
        self.last_target = (0.0, 0.0)

    def _target(self, coef, ld):
        # 경로 위에서 원점(뒷축)과의 거리가 ld 인 점: y = sqrt(ld^2 - x(y)^2) 고정점 반복 (3회면 충분)
        y = ld
        for _ in range(3):
            x = poly_eval(coef, y)
            y = math.sqrt(max(ld * ld - x * x, 1.0))
        return poly_eval(coef, y), y

    def compute(self, coef, v, kmax=0.0) -> float:
        ld = min(self.ld_max, max(self.ld_min, self.ld_min + self.k * v))
        x, y = self._target(coef, ld)
        for _ in range(4):
            if abs(math.atan2(x, y - self.cam_y)) <= self.fov_half or ld <= self.ld_min:
                break
            ld = max(self.ld_min, ld * 0.85)
            x, y = self._target(coef, ld)
        kappa = 2.0 * x / (ld * ld)           # = 2 sin(α)/Ld
        self.last_ld = ld
        self.last_target = (x, y)
        return math.degrees(math.atan(self.L * kappa))


class Stanley:
    def __init__(self, c, wheelbase):
        self.k = float(c["stanley_k"])
        self.soft = float(c["stanley_soft"])
        self.L = wheelbase

    def compute(self, coef, v, kmax=0.0) -> float:
        y = self.L                              # 앞바퀴 축
        e = poly_eval(coef, y)
        psi = math.atan(coef[1] + 2 * coef[2] * y)
        return math.degrees(psi + math.atan2(self.k * e, self.soft + v))


class SteerLimiter:
    """변화율 제한 + 1차 저역통과 → 서보 떨림/과도한 전류 방지."""

    def __init__(self, rate_dps, alpha, max_deg):
        self.rate = rate_dps
        self.alpha = alpha
        self.max = max_deg
        self.out = 0.0

    def __call__(self, target, dt):
        target = max(-self.max, min(self.max, target))
        f = self.out + self.alpha * (target - self.out)
        step = self.rate * max(dt, 0.0)
        self.out += max(-step, min(step, f - self.out))
        return self.out


class ServoCal:
    """조향각(deg) → 펄스폭(us). 테이블 선형보간으로 서보/링키지 비선형성 보정."""

    def __init__(self, s):
        tab = np.array(sorted(s["table"]), float)
        self.deg = tab[:, 0]
        self.us = tab[:, 1]
        self.min_us = int(s["min_us"])
        self.max_us = int(s["max_us"])
        self.center = int(s["center_us"])

    def to_us(self, deg) -> int:
        u = float(np.interp(deg, self.deg, self.us))
        return int(min(self.max_us, max(self.min_us, round(u))))

    def to_deg(self, us) -> float:
        order = np.argsort(self.us)
        return float(np.interp(us, self.us[order], self.deg[order]))

    @staticmethod
    def save(path, center, min_us, max_us, table):
        with open(path, "w") as f:
            yaml.safe_dump({"center_us": int(center), "min_us": int(min_us), "max_us": int(max_us),
                            "table": [[float(a), int(b)] for a, b in table]}, f)
