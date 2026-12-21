#!/usr/bin/env bash
# Raspberry Pi 5 (Raspberry Pi OS Trixie 64-bit, Lite 권장) 초기 설정.
#
#   bash scripts/setup_pi.sh              # 패키지 + 권한 + arduino-cli + 성능 설정
#   bash scripts/setup_pi.sh --upgrade    # 위 + apt full-upgrade (처음 한 번 권장)
#   bash scripts/setup_pi.sh --service    # 위 + 부팅 자동시작 서비스 설치 (활성화는 직접)
#
# 여러 번 실행해도 안전(idempotent). 단계마다 [ OK ] / [FAIL] 을 출력하고 끝에 요약을 보여준다.
# 실패한 단계가 있어도 나머지 단계는 계속 진행한다. 끝나면 재부팅 1회 (sudo reboot).
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USER_NAME="${SUDO_USER:-$USER}"
USER_HOME="$(getent passwd "$USER_NAME" | cut -d: -f6)"
CLI_DIR="$USER_HOME/.local/bin"
export PATH="$CLI_DIR:$PATH"

DO_UPGRADE=0; DO_SERVICE=0
for a in "$@"; do
    case "$a" in
        --upgrade) DO_UPGRADE=1 ;;
        --service) DO_SERVICE=1 ;;
        -h|--help) sed -n 2,9p "$0"; exit 0 ;;
        *) echo "알 수 없는 옵션: $a"; exit 2 ;;
    esac
done

RESULTS=(); FAILS=0; NEED_REBOOT=0
step() {   # step "이름" 함수
    local name="$1"; shift
    echo; echo "=== $name"
    if "$@"; then RESULTS+=("[ OK ] $name"); else RESULTS+=("[FAIL] $name"); FAILS=$((FAILS + 1)); fi
}

# ---------------------------------------------------------------- 단계들
s_os() {
    . /etc/os-release
    echo "OS: $PRETTY_NAME  /  커널 $(uname -r)  /  $(uname -m)"
    [[ "$(uname -m)" == "aarch64" ]] || { echo "64-bit OS 가 아님 → Raspberry Pi OS (64-bit) 로 다시 설치"; return 1; }
    [[ "${VERSION_CODENAME:-}" == "trixie" ]] || echo "참고: 이 가이드는 trixie 기준 (현재 ${VERSION_CODENAME:-?}). 대부분 그대로 동작함"
    grep -q "Raspberry Pi 5" /proc/device-tree/model 2>/dev/null && echo "보드: $(tr -d '\0' </proc/device-tree/model)" \
        || echo "참고: Raspberry Pi 5 가 아님 ($(tr -d '\0' </proc/device-tree/model 2>/dev/null))"
    return 0
}

s_apt() {
    sudo apt update || return 1
    if [[ $DO_UPGRADE == 1 ]]; then sudo apt full-upgrade -y || return 1; fi
    local before; before=$(dpkg -s imx500-all >/dev/null 2>&1 && echo y || echo n)
    # picamera2/IMX500 은 apt 로만 설치 (pip 의 picamera2 는 IMX500 장치 지원이 없을 수 있음)
    sudo apt install -y python3-picamera2 python3-opencv python3-munkres python3-numpy python3-yaml \
        python3-serial python3-psutil python3-matplotlib python3-pytest \
        imx500-all imx500-tools git rsync curl || return 1
    # Lite/Desktop 모두 보통 rpicam-apps(-lite) 가 이미 있음. 없을 때만 lite 설치 (두 패키지는 서로 충돌)
    command -v rpicam-hello >/dev/null || sudo apt install -y rpicam-apps-lite || return 1
    [[ $before == n ]] && NEED_REBOOT=1   # imx500-all 새로 설치 → 재부팅 필요 (공식 문서)
    return 0
}

s_groups() {
    local changed=0
    for g in dialout video; do
        if grep -qx "$g" <<<"$(id -nG "$USER_NAME" | tr ' ' '\n')"; then echo "$USER_NAME 는 이미 $g 그룹"
        else sudo usermod -aG "$g" "$USER_NAME" && changed=1 && echo "$USER_NAME → $g 그룹 추가"; fi
    done
    [[ $changed == 1 ]] && NEED_REBOOT=1
    return 0
}

s_arduino_cli() {
    if ! command -v arduino-cli >/dev/null; then
        mkdir -p "$CLI_DIR"
        # 공식 설치 스크립트 (arduino-cli docs/installation.md). BINDIR 로 설치 위치 지정
        curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR="$CLI_DIR" sh || return 1
    fi
    grep -q '.local/bin' "$USER_HOME/.bashrc" 2>/dev/null || echo 'export PATH="$HOME/.local/bin:$PATH"' >> "$USER_HOME/.bashrc"
    arduino-cli version || return 1
    arduino-cli core update-index || return 1
    grep -q '^arduino:avr ' <<<"$(arduino-cli core list)" || arduino-cli core install arduino:avr || return 1
    # 펌웨어가 #include <Servo.h> 를 쓰므로 Servo 라이브러리 필요 (arduino-cli 는 IDE 와 달리 기본 포함 아님)
    grep -q '^Servo ' <<<"$(arduino-cli lib list 2>/dev/null)" || arduino-cli lib install Servo || return 1
    arduino-cli core list | grep arduino:avr
}

s_memory() {
    # 1GB 모델: 학습/컴파일 같은 큰 작업 때 OOM 방지용 스왑 확인.
    # Pi 5 는 GPU 메모리를 미리 떼어두지 않음(gpu_mem 설정 없음, CMA 자동) → 따로 할 일 없음.
    local mem swap
    mem=$(awk '/MemTotal/{print int($2/1024)}' /proc/meminfo)
    swap=$(awk '/SwapTotal/{print int($2/1024)}' /proc/meminfo)
    echo "RAM ${mem}MB, 스왑 ${swap}MB"
    swapon --show 2>/dev/null || true
    if (( swap >= 900 )); then echo "스왑 충분"; return 0; fi
    if [[ -f /etc/dphys-swapfile ]]; then
        sudo sed -i 's/^#\?CONF_SWAPSIZE=.*/CONF_SWAPSIZE=1024/' /etc/dphys-swapfile
        sudo systemctl restart dphys-swapfile && echo "dphys-swapfile 1024MB 로 설정"
    else
        # Trixie 는 rpi-swap(zram 등) 을 쓸 수 있음. 설정 방식이 다르므로 자동 변경하지 않음 (실기 확인 필요)
        echo "스왑 ${swap}MB < 900MB 이지만 dphys-swapfile 없음 → 주행에는 문제 없음 (RSS < 400MB)."
        echo "필요하면 수동: sudo fallocate -l 1G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile"
    fi
    if [[ "$(systemctl get-default)" == graphical.target ]]; then
        echo "참고: 데스크톱 부팅 중 → 1GB 에서는 콘솔 부팅 권장: sudo raspi-config nonint do_boot_behaviour B1"
    fi
    return 0
}

s_governor() {
    sudo tee /etc/systemd/system/cpu-performance.service >/dev/null <<'UNIT'
[Unit]
Description=Set CPU governor to performance
[Service]
Type=oneshot
ExecStart=/bin/sh -c 'for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do echo performance > "$g"; done'
[Install]
WantedBy=multi-user.target
UNIT
    sudo systemctl daemon-reload && sudo systemctl enable --now cpu-performance.service || return 1
    echo "governor: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor)"
}

s_wifi() {
    command -v nmcli >/dev/null || { echo "nmcli 없음 → 건너뜀"; return 0; }
    while IFS=: read -r name type; do
        [[ $type == 802-11-wireless ]] || continue
        sudo nmcli con mod "$name" 802-11-wireless.powersave 2 && echo "Wi-Fi 절전 끔: $name"
    done < <(nmcli -t -f NAME,TYPE con show)
    return 0
}

s_camera_cfg() {
    local cfg=/boot/firmware/config.txt
    [[ -f $cfg ]] || { echo "$cfg 없음"; return 1; }
    if grep -q '^camera_auto_detect=0' "$cfg"; then
        echo "camera_auto_detect=0 이 설정돼 있음 → AI Camera 자동 인식 안 됨. 1 로 변경"
        sudo sed -i 's/^camera_auto_detect=0/camera_auto_detect=1/' "$cfg" && NEED_REBOOT=1
    else
        echo "camera_auto_detect 기본값(1) OK"
    fi
    return 0
}

s_verify() {
    local ok=0
    python3 -c "import picamera2, cv2, numpy, yaml, serial, psutil; from picamera2.devices import IMX500; print('python 패키지 OK (cv2', cv2.__version__ + ')')" || ok=1
    for f in /lib/firmware/imx500_loader.fpk /lib/firmware/imx500_firmware.fpk; do
        [[ -f $f ]] && echo "OK $f" || { echo "없음 $f"; ok=1; }
    done
    ls /usr/share/imx500-models/*.rpk >/dev/null 2>&1 && echo "OK 기본 모델 $(ls /usr/share/imx500-models/*.rpk | wc -l)개" || { echo "없음 /usr/share/imx500-models"; ok=1; }
    command -v imx500-package >/dev/null && echo "OK imx500-package" || { echo "없음 imx500-package"; ok=1; }
    return $ok
}

s_service() {
    sed -e "s#@ROOT@#$ROOT#g" -e "s#@USER@#$USER_NAME#g" "$ROOT/scripts/rc_racer.service" \
        | sudo tee /etc/systemd/system/rc_racer.service >/dev/null || return 1
    sudo systemctl daemon-reload || return 1
    echo "설치만 함 (부팅하자마자 차가 출발하지 않도록 활성화는 직접)"
    echo "  활성화: sudo systemctl enable rc_racer     지금 실행: sudo systemctl start rc_racer"
    echo "  로그:   journalctl -u rc_racer -f"
}

# ---------------------------------------------------------------- 실행
step "1. OS 확인" s_os
step "2. apt 패키지 (picamera2, opencv, munkres, imx500-all, imx500-tools)" s_apt
step "3. 사용자 그룹 (dialout=아두이노, video=카메라)" s_groups
step "4. arduino-cli + arduino:avr 코어 + Servo 라이브러리" s_arduino_cli
step "5. 메모리/스왑 (1GB 모델)" s_memory
step "6. CPU governor = performance" s_governor
step "7. Wi-Fi 절전 끄기 (SSH 끊김 방지)" s_wifi
step "8. 카메라 자동 인식 설정" s_camera_cfg
step "9. 설치 결과 검증" s_verify
[[ $DO_SERVICE == 1 ]] && step "10. 자동시작 서비스 설치" s_service

echo; echo "================ 요약"
printf '%s\n' "${RESULTS[@]}"
if [[ $NEED_REBOOT == 1 ]]; then echo; echo ">>> 재부팅 필요:  sudo reboot   (그룹/IMX500 펌웨어 적용)"; fi
if (( FAILS > 0 )); then echo; echo "실패 ${FAILS}개 — 위 로그에서 [FAIL] 단계의 메시지를 확인 후 다시 실행"; exit 1; fi
echo; echo "모두 성공. 다음: docs/03_RASPBERRYPI_GUIDE.md 의 다음 단계"
