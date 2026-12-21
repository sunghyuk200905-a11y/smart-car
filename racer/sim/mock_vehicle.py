"""--mock 용 가상 차체: 트랙 없이 명령만 받아 속도/오도메트리를 만든다.
실제 카메라·IMX500 은 그대로 쓰고 아두이노만 가상(FakeArduino)으로 바꿔서,
모터를 돌리지 않고 인식→판단→명령 경로를 실차에서 확인할 때 쓴다."""
from __future__ import annotations

import threading


class MockVehicle:
    def __init__(self, cfg):
        V = cfg["vehicle"]
        self.diff = V.get("drive", "ackermann") == "differential"
        self.v_max_hw = float(V.get("max_speed_cms") or 1e9)
        self.lock = threading.Lock()
        self.v = 0.0
        self.odom = 0.0
        self.target_v = 0.0
        self.target_d = 0.0
        self.target_steer = 0.0
        self.tau = 0.15
        self.lat = 0.0
        self.progress = 0.0
        self.max_lat = 0.0

    def step(self, dt):
        with self.lock:
            tv = max(-self.v_max_hw, min(self.v_max_hw, self.target_v))
            self.v += (tv - self.v) * min(1.0, dt / self.tau)
            self.odom += self.v * dt
            self.progress = self.odom

    def reported(self):
        return self.v, self.odom
