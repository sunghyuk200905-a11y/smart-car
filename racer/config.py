"""설정 로딩: config.yaml + 주행 프로파일(safe/race/debug) + CLI --set 덮어쓰기."""
from __future__ import annotations

import copy
import os
from typing import Any

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Cfg(dict):
    """dict 이지만 cfg.lane.n_bands 처럼 속성 접근 가능."""

    def __getattr__(self, k: str) -> Any:
        try:
            v = self[k]
        except KeyError as e:
            raise AttributeError(k) from e
        return Cfg(v) if isinstance(v, dict) and not isinstance(v, Cfg) else v

    def __setattr__(self, k, v):
        self[k] = v


def deep_merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _to_cfg(d):
    if isinstance(d, dict):
        return Cfg({k: _to_cfg(v) for k, v in d.items()})
    return d


def set_path(d: dict, dotted: str, value: Any) -> None:
    keys = dotted.split(".")
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = value


def parse_overrides(items) -> list[tuple[str, Any]]:
    """['control.speed.v_max=120', ...] -> [(path, value)] (값은 YAML 로 파싱)."""
    out = []
    for it in items or []:
        k, _, v = it.partition("=")
        out.append((k.strip(), yaml.safe_load(v)))
    return out


def load_config(path: str | None = None, mode: str | None = None, overrides=None) -> Cfg:
    path = path or os.path.join(ROOT, "config.yaml")
    with open(path) as f:
        raw = yaml.safe_load(f)
    profiles = raw.pop("profiles", {}) or {}
    if mode:
        if mode not in profiles:
            raise ValueError(f"unknown profile '{mode}', choose from {list(profiles)}")
        raw = deep_merge(raw, profiles[mode])
    raw["_mode"] = mode or "default"

    # 캘리브레이션 파일이 있으면 덮어씀
    sc = os.path.join(ROOT, raw["servo"].get("calibration_file") or "")
    if raw["servo"].get("calibration_file") and os.path.isfile(sc):
        with open(sc) as f:
            raw["servo"] = deep_merge(raw["servo"], yaml.safe_load(f) or {})
    dt = raw["perception"].get("distance_tables_file")
    if dt and os.path.isfile(os.path.join(ROOT, dt)):
        with open(os.path.join(ROOT, dt)) as f:
            data = yaml.safe_load(f) or {}
        raw["perception"]["distance_tables"].update(data.get("distance_tables", {}))
        if "stopline_correction" in data:
            raw["lane"]["stopline"]["correction_table"] = data["stopline_correction"]

    veh = raw["vehicle"]
    dc = veh.get("calibration_file")
    if dc and os.path.isfile(os.path.join(ROOT, dc)):        # tools/calibrate_drive.py 결과
        with open(os.path.join(ROOT, dc)) as f:
            raw["vehicle"] = deep_merge(veh, yaml.safe_load(f) or {})

    for k, v in parse_overrides(overrides) if overrides and isinstance(overrides[0], str) else (overrides or []):
        set_path(raw, k, v)
    # 하드웨어 최고속도가 모든 프로파일의 상한 (TT 모터 키트에 race v_max 200 을 그대로 주면
    # 개루프 오도메트리가 실제보다 앞서 정지 위치가 틀어진다)
    vmax_hw = raw["vehicle"].get("max_speed_cms")
    if vmax_hw:
        sp = raw["control"]["speed"]
        sp["v_max"] = min(float(sp["v_max"]), float(vmax_hw))
        sp["v_min"] = min(float(sp["v_min"]), sp["v_max"])
    if raw["vehicle"].get("drive", "ackermann") not in ("ackermann", "differential"):
        raise ValueError("vehicle.drive 는 ackermann 또는 differential")
    return _to_cfg(raw)
