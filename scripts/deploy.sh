#!/usr/bin/env bash
# PC → Pi 코드 동기화 (rsync over SSH) 후 필요하면 서비스 재시작.  [PC 에서 실행: Linux / macOS / WSL]
#
#   bash scripts/deploy.sh pi@racer.local               # 코드만 복사 (~/rc_racer)
#   bash scripts/deploy.sh pi@racer.local --restart     # 복사 + rc_racer 서비스 재시작
#   bash scripts/deploy.sh pi@racer.local --dry-run     # 무엇이 바뀌는지만 보기
#   DEST_DIR=/home/pi/rc_racer bash scripts/deploy.sh pi@racer.local
#
# Pi 에서 만든 파일(calib/, runs/, captures/, datasets/, models/racer_imx/)은 덮어쓰거나 지우지 않는다.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ $# -ge 1 && $1 != -* ]] || { sed -n 2,9p "$0"; exit 2; }
HOST="$1"; shift
DEST_DIR="${DEST_DIR:-rc_racer}"     # 상대경로 = Pi 사용자 홈 기준
RESTART=0; DRY=()
for a in "$@"; do
    case "$a" in
        --restart) RESTART=1 ;;
        --dry-run) DRY=(--dry-run) ;;
        *) echo "알 수 없는 옵션: $a"; exit 2 ;;
    esac
done
command -v rsync >/dev/null || { echo "[FAIL] PC 에 rsync 없음 (sudo apt install rsync)"; exit 1; }

echo "== 1/3 연결 확인: $HOST"
ssh -o ConnectTimeout=5 "$HOST" true || { echo "[FAIL] SSH 접속 실패 → 주소/사용자/네트워크 확인 (docs/03 2단계)"; exit 1; }
echo "[ OK ] SSH"

echo "== 2/3 동기화 → $HOST:$DEST_DIR"
rsync -az --delete "${DRY[@]}" --itemize-changes \
    --exclude '.git/' --exclude '__pycache__/' --exclude '*.pyc' --exclude '.pytest_cache/' \
    --exclude 'runs/' --exclude 'captures/' --exclude 'datasets/' --exclude 'calib/' \
    --exclude 'models/racer_imx/' --exclude 'models/train/' \
    "$ROOT/" "$HOST:$DEST_DIR/"
# calib/ 의 저장소 기본 파일만 (Pi 에서 만든 보정 파일은 그대로 둠)
rsync -az --ignore-existing "${DRY[@]}" "$ROOT/calib/" "$HOST:$DEST_DIR/calib/"
echo "[ OK ] 동기화"

echo "== 3/3 서비스"
if [[ $RESTART == 1 && ${#DRY[@]} == 0 ]]; then
    if ssh "$HOST" "systemctl list-unit-files rc_racer.service >/dev/null 2>&1 && sudo systemctl restart rc_racer && systemctl is-active rc_racer"; then
        echo "[ OK ] rc_racer 재시작 (로그: ssh $HOST journalctl -u rc_racer -f)"
    else
        echo "[FAIL] 재시작 실패 — 서비스 설치 여부 확인: bash scripts/setup_pi.sh --service"; exit 1
    fi
else
    echo "재시작 안 함 (--restart 로 재시작)"
fi
