#!/usr/bin/env bash
# 아두이노 펌웨어 컴파일 + 업로드 (Pi 에서 arduino-cli 사용).
#
#   bash scripts/upload_arduino.sh                  # 포트 자동 검색 후 컴파일 + 업로드
#   bash scripts/upload_arduino.sh --port /dev/ttyUSB0
#   bash scripts/upload_arduino.sh --compile-only   # 아두이노 없이 컴파일만 (문법/설정 확인)
#
# 먼저: bash scripts/setup_pi.sh (arduino-cli, arduino:avr 코어, Servo 라이브러리 설치)
# 옵션(구동 방식/엔코더 등)은 arduino/rc_racer/rc_racer.ino 맨 위 #define 을 고친 뒤 다시 실행.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKETCH="$ROOT/arduino/rc_racer"
FQBN="arduino:avr:uno"
export PATH="$HOME/.local/bin:$PATH"
PORT=""; COMPILE_ONLY=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --port|-p) PORT="$2"; shift 2 ;;
        --compile-only) COMPILE_ONLY=1; shift ;;
        -h|--help) sed -n 2,9p "$0"; exit 0 ;;
        *) echo "알 수 없는 옵션: $1"; exit 2 ;;
    esac
done

command -v arduino-cli >/dev/null || { echo "[FAIL] arduino-cli 없음 → bash scripts/setup_pi.sh"; exit 1; }
echo "== 설정 (rc_racer.ino)"
grep -E '^#define (BAUD|DRIVE_DIFF|HAS_ENCODER|HAS_VBAT|INVERT_LEFT|INVERT_RIGHT) ' "$SKETCH/rc_racer.ino" | sed 's#//.*##; s/^/   /'

echo "== 1/2 컴파일 ($FQBN)"
if arduino-cli compile --fqbn "$FQBN" "$SKETCH"; then echo "[ OK ] 컴파일"
else echo "[FAIL] 컴파일 — 위 오류 확인 (Servo.h 없음 → arduino-cli lib install Servo)"; exit 1; fi
[[ $COMPILE_ONLY == 1 ]] && exit 0

if [[ -z $PORT ]]; then
    PORT=$(cd "$ROOT" && python3 -c "from racer.comm.serial_link import find_port; print(find_port('auto'))" 2>/dev/null) \
        || { echo "[FAIL] 아두이노 포트를 찾지 못함 → USB(데이터 케이블) 확인, arduino-cli board list"; exit 1; }
fi
echo "   포트: $PORT"
# 주행 서비스가 포트를 잡고 있으면 업로드 실패 → 잠시 멈춤
if systemctl is-active --quiet rc_racer 2>/dev/null; then
    echo "   rc_racer 서비스 정지 (포트 사용 중)"; sudo systemctl stop rc_racer
fi
echo "== 2/2 업로드"
if arduino-cli upload -p "$PORT" --fqbn "$FQBN" "$SKETCH"; then echo "[ OK ] 업로드"
else
    echo "[FAIL] 업로드 — 확인: 다른 프로그램이 포트 사용 중? dialout 그룹? 보드 종류(Uno 호환/CH340)?"
    echo "       arduino-cli board list 로 포트·보드 확인"
    exit 1
fi
echo
echo "다음: 시리얼 모니터 단독 테스트 (docs/02_ARDUINO_GUIDE.md 4단계)"
echo "  arduino-cli monitor -p $PORT --config baudrate=1000000"
