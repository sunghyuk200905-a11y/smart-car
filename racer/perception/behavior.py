"""인식 결과 → 주행 제약(속도 제한, 정지 목표점, 갈림길 방향) 상태머신.

모든 '정지 목표'는 오도메트리 좌표(누적 주행거리 cm, 앞범퍼 기준)로 저장한다.
  목표 위치 = odom(프레임 캡처 시각) + 측정거리
→ 객체가 화면에서 사라지거나(정지선이 범퍼 밑으로 들어감) 인식이 느려도
  엔코더 오도메트리로 남은 거리를 계속 정확히 계산 → ±5cm 정지.
인식 스레드가 update(), 제어 스레드가 query() 를 호출 (락으로 보호).
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from ..control.speed import stop_profile_speed


@dataclass
class BehaviorOut:
    v_limit: float = float("inf")
    speed_scale: float = 1.0
    bias: str | None = None
    reason: str = ""
    stop_dist: float = float("nan")   # 가장 가까운 정지점까지 남은 거리


class StopLineEstimator:
    """정지선 위치(오도메트리 좌표)를 여러 프레임 측정으로 융합. 가까울수록 가중치↑."""

    def __init__(self, correction_table, bumper_offset):
        t = np.array(sorted(correction_table), float)
        self.meas, self.true = t[:, 0], t[:, 1]
        self.bumper = bumper_offset
        self.pos = None
        self.wsum = 0.0
        self.t_last = 0.0
        self.n = 0
        self.lock = threading.Lock()

    def correct(self, y_meas):
        return float(np.interp(y_meas, self.meas, self.true, left=y_meas + self.true[0] - self.meas[0],
                               right=y_meas + self.true[-1] - self.meas[-1]))

    def add(self, y_axle_cm, odom_frame, t):
        d_bumper = self.correct(y_axle_cm) - self.bumper
        p = odom_frame + d_bumper
        w = 1.0 / (1.0 + max(d_bumper, 0.0) / 30.0)
        with self.lock:
            if self.pos is None or abs(p - self.pos) > 25.0 or t - self.t_last > 2.0:
                self.pos, self.wsum, self.n = p, w, 1
            else:
                self.wsum = 0.85 * self.wsum + w       # 오래된 측정은 천천히 잊음
                self.pos += (p - self.pos) * w / self.wsum
                self.n += 1
            self.t_last = t

    def get(self, odom_now, t_now):
        with self.lock:
            if self.pos is None or self.n < 2:
                return None
            if odom_now > self.pos + 15.0 or t_now - self.t_last > 6.0:
                return None
            return self.pos


@dataclass
class StopTarget:
    pos: float                # 앞범퍼 정지 지점 (odom cm)
    reason: str
    hold_s: float = 0.0       # 정지 후 유지 시간 (0 = 외부 조건으로 해제)
    hold_until: float = 0.0
    done: bool = False
    use_stopline: bool = True
    anchor: float = 0.0       # 기준 물체 위치 (odom, 정지선 탐색 범위 기준)
    offset: float = 0.0       # 정지선이 없을 때: pos = anchor - offset
    track_id: int = -1
    wsum: float = 0.0         # anchor 융합 가중치 합

    def refine(self, anchor_meas, d):
        """같은 물체의 새 측정으로 위치 갱신. 멀리서 본 박스 높이 거리는 오차가 크므로
        (시뮬: 300cm 에서 +40cm) 가까운 측정일수록 큰 가중치."""
        w = 1.0 / (1.0 + (max(d, 0.0) / 50.0) ** 2)
        if self.wsum == 0.0:
            self.anchor, self.wsum = anchor_meas, w
        else:
            self.wsum += w
            self.anchor += (anchor_meas - self.anchor) * w / self.wsum
        self.pos = self.anchor - self.offset


class Behavior:
    def __init__(self, cfg, dist_table, verifier, stopline_est: StopLineEstimator):
        p = cfg["perception"]
        self.cfg = p
        self.c_stop = cfg["control"]["stop"]
        self.a_dec = float(cfg["control"]["speed"]["a_decel"])
        self.dist = dist_table
        self.verifier = verifier
        self.sl = stopline_est
        self.main_w = cfg["camera"]["main_size"][0]
        self.lock = threading.Lock()
        self.signs = p["signs"]
        self.sl_search = float(cfg["lane"]["stopline"].get("search_before_cm", 150.0))
        self.light_cls = p["traffic_light"]["classes"]
        self.tl = p["traffic_light"]
        self.pc = p["person"]
        # 상태
        self.targets: dict[str, StopTarget] = {}
        self.handled_ids: set[int] = set()
        self.cooldown: dict[str, float] = {}
        self.slow_until = 0.0
        self.slow_scale = 1.0
        self.bias, self.bias_until = None, 0.0
        self.person_state = "clear"
        self.person_clear_cnt = 0
        self.person_resume_t = 0.0
        self.light_state = None
        self.light_vote, self.light_vote_n = None, 0
        self.light_last_seen = 0.0
        self.light_conflicts = 0
        self.events: list[str] = []
        self.want_color = False

    # ------------------------------------------------------------------ perception thread
    def update(self, tracks, t, odom_frame, crop_fn):
        with self.lock:
            self._update(tracks, t, odom_frame, crop_fn)

    def _event(self, s):
        self.events.append(s)

    def _update(self, tracks, t, odom_frame, crop_fn):
        person_seen = False
        light_tracks = []
        for tr in tracks:
            if not tr.confirmed or tr.misses > 0:
                continue
            d = self.dist.distance(tr.cls, tr.box[3])
            tr.info["dist"] = d
            if tr.cls == "person":
                cx = (tr.box[0] + tr.box[2] / 2) / self.main_w
                lo, hi = self.cfg["roi_x_frac"]
                if lo <= cx <= hi:
                    person_seen = True
                    self._person(d, t, odom_frame)
            elif tr.cls in self.light_cls:
                light_tracks.append((d, tr))
            elif tr.cls in self.signs:
                self._sign(tr, d, t, odom_frame)
        self.want_color = bool(light_tracks) or any(tr.cls in self.light_cls for tr in tracks)
        if light_tracks:
            d, tr = min(light_tracks, key=lambda x: x[0])
            self._light(tr, d, t, odom_frame, crop_fn)
        # 사람 해제 히스테리시스
        if not person_seen and self.person_state != "clear":
            self.person_clear_cnt += 1
            if self.person_clear_cnt >= self.pc["clear_frames"] and self.person_resume_t == 0.0:
                self.person_resume_t = t + self.pc["resume_delay_s"]
        if self.person_resume_t and t >= self.person_resume_t:
            self.person_state = "clear"
            self.person_resume_t = 0.0
            self.targets.pop("person", None)
            self._event("person_clear")
        # 신호등 소실 처리: 접근 중 놓친 경우만 해제. 정지선에 멈춰 대기 중이면(목표 근처) 계속 대기
        # → 빨간불에서 신호등이 시야 밖으로 나갔다고 출발하는 사고 방지
        if self.light_state in ("red", "yellow") and t - self.light_last_seen > self.tl["lost_release_s"]:
            tg = self.targets.get("light")
            waiting = tg is not None and tg.pos - odom_frame < 15.0
            if not waiting:
                self._event("light_lost_release")
                self.light_state = None
                self.targets.pop("light", None)

    def _person(self, d, t, odom_frame):
        self.person_clear_cnt = 0
        self.person_resume_t = 0.0
        pos = odom_frame + d - self.pc["stop_gap_cm"]
        if d < self.pc["stop_dist_cm"]:
            if self.person_state != "stop":
                self._event(f"person_stop d={d:.0f}")
            self.person_state = "stop"
            cur = self.targets.get("person")
            # 사람이 다가올 수 있으므로 더 가까운 쪽으로만 갱신
            if cur is None or pos < cur.pos:
                self.targets["person"] = StopTarget(pos, "person", use_stopline=False)
        elif d < self.pc["slow_dist_cm"] and self.person_state == "clear":
            self.person_state = "slow"
            self._event(f"person_slow d={d:.0f}")

    def _light(self, tr, d, t, odom_frame, crop_fn):
        self.light_last_seen = t
        model_col = self.light_cls[tr.cls]
        crop = crop_fn(tr.box) if crop_fn else None
        hsv_col, ratios = self.verifier.classify(crop)
        tr.info["hsv"] = hsv_col
        if model_col == "hsv":
            # 색 구분 없는 모델(예: COCO 'traffic light'): 색은 HSV 로만 판정, N프레임 일관성으로 확인
            if hsv_col is None:
                return
            model_col = hsv_col
        if crop is not None and hsv_col != model_col:
            # 이중 확인 실패 → 상태 변경 없음 (오인식 방지)
            self.light_conflicts += 1
            self.light_vote_n = 0
            return
        if crop is None:
            return
        tg = self.targets.get("light")
        if tg is not None and model_col == self.light_state:
            tg.refine(odom_frame + d, d)
        if model_col == self.light_vote:
            self.light_vote_n += 1
        else:
            self.light_vote, self.light_vote_n = model_col, 1
        if self.light_vote_n >= self.tl["confirm_frames"] and self.light_state != model_col:
            prev = self.light_state
            self.light_state = model_col
            self._event(f"light {prev}->{model_col} d={d:.0f}")
            if model_col == "green":
                self.targets.pop("light", None)
            else:
                anchor = odom_frame + d
                stop_pos = anchor - self.tl["stop_before_cm"]
                if model_col == "yellow":
                    v = self._v_now
                    if stop_pos - odom_frame < v * v / (2 * self.a_dec):
                        self._event("yellow_pass")      # 안전하게 못 멈추면 통과
                        return
                tg = StopTarget(stop_pos, "light", offset=self.tl["stop_before_cm"], track_id=tr.id)
                tg.refine(anchor, d)
                self.targets["light"] = tg

    def _sign(self, tr, d, t, odom_frame):
        sc = self.signs[tr.cls]
        tg = self.targets.get("sign_stop")
        if tg is not None and tg.track_id == tr.id and tg.hold_until == 0.0:
            tg.refine(odom_frame + d, d)
        if tr.id in self.handled_ids or d > sc.get("trigger_dist_cm", 80) or t < self.cooldown.get(tr.cls, 0):
            return
        self.handled_ids.add(tr.id)
        self.cooldown[tr.cls] = t + sc.get("cooldown_s", 5.0)
        act = sc["action"]
        self._event(f"sign {tr.cls} id={tr.id} d={d:.0f}")
        if act == "stop":
            tg = StopTarget(0.0, "stop_sign", hold_s=sc.get("hold_s", 2.0),
                            offset=sc.get("stop_before_cm", 25), track_id=tr.id)
            tg.refine(odom_frame + d, d)
            self.targets["sign_stop"] = tg
        elif act == "slow":
            self.slow_until = t + sc.get("duration_s", 3.0)
            self.slow_scale = sc.get("speed_scale", 0.5)
        elif act == "turn":
            self.bias = sc.get("side")
            self.bias_until = t + sc.get("duration_s", 2.5)

    # ------------------------------------------------------------------ control thread
    _v_now = 0.0

    def query(self, t, odom_now, v_now) -> BehaviorOut:
        out = BehaviorOut()
        with self.lock:
            self._v_now = v_now
            reasons = []
            if t < self.slow_until:
                out.speed_scale = min(out.speed_scale, self.slow_scale)
                reasons.append("slow_sign")
            if self.person_state == "slow":
                out.speed_scale = min(out.speed_scale, self.pc["slow_speed_scale"])
                reasons.append("person_slow")
            if t < self.bias_until:
                out.bias = self.bias
            sl = self.sl.get(odom_now, t) if self.sl else None
            mlim = self.c_stop["stopline_margin_cm"]
            for key, tg in list(self.targets.items()):
                pos = tg.pos
                # 기준 물체 근처에 정지선이 보이면 정지선 기준으로 정밀 정지
                if tg.use_stopline and sl is not None and tg.anchor - self.sl_search <= sl <= tg.anchor + 10:
                    pos = sl - mlim
                    tg.pos = pos
                d = pos - odom_now
                if tg.hold_s:
                    if tg.hold_until == 0.0 and d < 3.0 and v_now < 3.0:
                        tg.hold_until = t + tg.hold_s
                        self.events.append(f"{tg.reason}_hold")
                    if tg.hold_until and t >= tg.hold_until:
                        self.targets.pop(key)
                        self.events.append(f"{tg.reason}_release")
                        continue
                v = stop_profile_speed(d, v_now, self.c_stop) if not tg.hold_until or t < tg.hold_until else 0.0
                if d < -25.0 and not tg.hold_s and key != "person":
                    # 이미 한참 지나침 (예: 노란불 통과 판단 후) → 목표 폐기
                    self.targets.pop(key)
                    continue
                if v < out.v_limit:
                    out.v_limit = v
                    out.stop_dist = d
                reasons.append(f"{tg.reason}:{d:.0f}")
            out.reason = ",".join(reasons)
        return out

    def pop_events(self):
        with self.lock:
            ev, self.events = self.events, []
        return ev
