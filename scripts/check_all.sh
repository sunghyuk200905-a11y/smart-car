#!/usr/bin/env bash
# 주행 전 전체 점검 → 항목별 PASS / FAIL / WARN.  (Pi 에서 실행)
#
#   bash scripts/check_all.sh            # 전체 (성능 측정 포함 약 30초, 모터는 돌지 않음)
#   bash scripts/check_all.sh --fast     # 성능 측정 생략 (약 5초)
#   bash scripts/check_all.sh --sim      # 하드웨어 없이 (PC 연습용: 카메라/펌웨어 항목은 SKIP)
#
# 종료 코드: FAIL 이 하나라도 있으면 1.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
export PATH="$HOME/.local/bin:$PATH"
FAST=0; SIM=0
for a in "$@"; do
    case "$a" in
        --fast) FAST=1 ;;
        --sim) SIM=1 ;;
        -h|--help) sed -n 2,8p "$0"; exit 0 ;;
        *) echo "알 수 없는 옵션: $a"; exit 2 ;;
    esac
done

NP=0; NF=0; NW=0; LOG="$(mktemp)"
trap 'rm -f "$LOG"' EXIT
pass() { echo "  PASS  $*"; NP=$((NP + 1)); }
fail() { echo "  FAIL  $*"; NF=$((NF + 1)); }
warn() { echo "  WARN  $*"; NW=$((NW + 1)); }
skip() { echo "  SKIP  $*"; }

echo "== 1. 전원 / 발열"
if [[ $SIM == 1 ]] || ! command -v vcgencmd >/dev/null; then skip "vcgencmd 없음 (Pi 아님)"
else
    th=$(vcgencmd get_throttled | cut -d= -f2)
    if [[ $th == 0x0 ]]; then pass "전압 부족/스로틀 이력 없음 (get_throttled=0x0)"
    else fail "get_throttled=$th → 5V 5A 전원/케이블 확인 (0x50000=과거 저전압, 0x50005=지금 저전압)"; fi
    t=$(vcgencmd measure_temp | grep -o '[0-9.]*' | head -1)
    if awk "BEGIN{exit !($t < 75)}"; then pass "SoC 온도 ${t}°C"; else warn "SoC 온도 ${t}°C (쿨러 확인)"; fi
fi

echo "== 2. 카메라 (IMX500)"
if [[ $SIM == 1 ]]; then skip "--sim"
elif ! command -v rpicam-hello >/dev/null; then fail "rpicam-hello 없음 → bash scripts/setup_pi.sh"
else
    rpicam-hello --list-cameras >"$LOG" 2>&1
    if grep -qi imx500 "$LOG"; then pass "카메라 인식: $(grep -i -m1 imx500 "$LOG" | sed 's/^ *//')"
    else fail "IMX500 이 목록에 없음 → 케이블 방향/커넥터(Pi 5 는 22핀 좁은 커넥터) 확인 후 재부팅"; sed 's/^/        /' "$LOG" | head -5; fi
fi
if systemctl is-active --quiet rc_racer 2>/dev/null; then
    fail "rc_racer 서비스가 실행 중 → 카메라/시리얼을 점유함: sudo systemctl stop rc_racer"
fi

echo "== 3. 파일 (펌웨어 / 모델 / 라벨 / 캘리브레이션)"
pyc() {   # 파이썬 점검 출력을 보여주고 PASS/FAIL/WARN 줄 수를 합산
    python3 - "$SIM" >"$LOG" 2>&1
    cat "$LOG"
    NP=$((NP + $(grep -c '^  PASS' "$LOG"))); NF=$((NF + $(grep -c '^  FAIL' "$LOG"))); NW=$((NW + $(grep -c '^  WARN' "$LOG")))
    if grep -q '^Traceback' "$LOG"; then NF=$((NF + 1)); echo "  FAIL  점검 스크립트 오류 (위 Traceback)"; fi
}
pyc <<'PY'
import os, sys
sys.path.insert(0, os.getcwd())
from racer.config import load_config, ROOT
sim = sys.argv[1] == "1"
cfg = load_config()
def out(kind, msg): print(f"  {kind:<5} {msg}")
def ab(p): return p if os.path.isabs(p) else os.path.join(ROOT, p)
if not sim:
    for f in ("/lib/firmware/imx500_loader.fpk", "/lib/firmware/imx500_firmware.fpk"):
        ok = os.path.exists(f)
        out("PASS" if ok else "FAIL", f + ("" if ok else " 없음 → sudo apt install imx500-all"))
    m = ab(cfg["camera"]["imx500_model"])
    out("PASS" if os.path.exists(m) else "FAIL", f"모델 {m}" + ("" if os.path.exists(m) else " 없음 (config camera.imx500_model)"))
lf = cfg["perception"].get("labels_file")
if lf:
    p = ab(lf)
    if os.path.exists(p):
        n = sum(1 for _ in open(p))
        out("PASS", f"라벨 {lf} ({n}줄, model_preset={cfg['perception']['model_preset']})")
    else:
        out("FAIL", f"라벨 {lf} 없음 (config perception.labels_file)")
v = cfg["vehicle"]
if v["drive"] == "differential":
    cal = ab(v.get("calibration_file") or "calib/drive_cal.yaml")
    if os.path.exists(cal):
        out("PASS", f"구동 보정 {os.path.relpath(cal, ROOT)} (B={v['track_width_eff_cm']}cm, max={v['max_speed_cms']}cm/s)")
    else:
        out("WARN", f"{v.get('calibration_file')} 없음 → 기본값 사용 중. tools/calibrate_drive.py 로 보정 권장")
PY

echo "== 4. 아두이노 (포트 / 응답 / 구동 방식)"
pyc <<'PY'
import os, sys
sys.path.insert(0, os.getcwd())
sim = sys.argv[1] == "1"
from racer.config import load_config
from racer.comm.serial_link import find_port, LinkError
from racer.comm.protocol import FB_ENCODER, FB_VBAT, FB_ENC_FAULT
from tools.common import open_link
cfg = load_config()
def out(kind, msg): print(f"  {kind:<5} {msg}")
if not sim:
    try:
        port = find_port(cfg["serial"]["port"])
    except RuntimeError as e:
        out("FAIL", str(e)); sys.exit(0)
    real = os.path.realpath(port)
    ok = os.access(real, os.R_OK | os.W_OK)
    out("PASS" if ok else "FAIL", f"포트 {port} → {real}" + ("" if ok else "  권한 없음 → sudo usermod -aG dialout $USER 후 재부팅"))
    if not ok:
        sys.exit(0)
try:
    link, ard = open_link(cfg, sim)
except LinkError as e:
    out("FAIL", str(e).replace("\n", "\n        ")); sys.exit(0)
fb = link.status
out("PASS", f"아두이노 응답 OK ({link.port_name}, {link.baud} bps)")
out("PASS", f"구동 방식 일치: config={cfg['vehicle']['drive']} = 펌웨어")
enc = bool(fb["flags"] & FB_ENCODER)
out("PASS", f"엔코더: {'있음' if enc else '없음 (개루프)'}  /  CRC 오류 {fb['ard_crc_err']}")
if fb["flags"] & FB_ENC_FAULT:
    out("FAIL", "엔코더 고장 플래그 → 배선 확인 (docs/01_HARDWARE_WIRING.md)")
if fb["flags"] & FB_VBAT:
    b, w = fb["batt"], cfg["power"]["warn_v"]
    out("PASS" if b >= w else "WARN", f"모터 배터리 {b:.2f} V (경고 기준 {w} V)")
link.stop()
link.ser.close()
if ard:
    ard.stop()
PY

echo "== 5. 소프트웨어 테스트"
if python3 -m pytest -q tests >"$LOG" 2>&1; then pass "pytest $(tail -1 "$LOG")"
else fail "pytest 실패: $(tail -1 "$LOG")  (python3 -m pytest -q tests 로 자세히)"; fi

echo "== 6. 성능 (모터 정지 상태)"
if [[ $FAST == 1 ]]; then skip "--fast"
else
    if [[ $SIM == 1 ]]; then BENCH=(python3 benchmark.py --quick); else BENCH=(python3 benchmark.py --hw --quick --no-motor); fi
    "${BENCH[@]}" >"$LOG" 2>&1; rc=$?
    grep -E '^(lane_ms_p95|e2e_ms_p95|control_hz_min|cpu_percent|rss_mb|stop_err_cm_max) ' "$LOG" | sed 's/^/        /'
    if [[ $rc == 0 ]]; then pass "benchmark OVERALL PASS (${BENCH[*]})"
    else fail "benchmark 실패 (rc=$rc) → ${BENCH[*]} 를 직접 실행해 확인"; tail -3 "$LOG" | sed 's/^/        /'; fi
fi

echo
echo "================ PASS $NP / FAIL $NF / WARN $NW"
[[ $NF == 0 ]] && echo "점검 통과" || echo "FAIL 항목을 먼저 해결하세요 (docs/03_RASPBERRYPI_GUIDE.md ❌ 문제 해결)"
exit $(( NF > 0 ? 1 : 0 ))
