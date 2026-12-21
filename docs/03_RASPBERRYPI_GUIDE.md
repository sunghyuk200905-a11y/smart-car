# 03. 라즈베리파이 가이드 (OS 설치 → 카메라 → 수동 주행 → 자율 주행 → 자동 시작)

> 대상: Raspberry Pi 5 (1GB) + Raspberry Pi AI Camera(IMX500), **Raspberry Pi OS Lite (64-bit), Trixie**.
> 표기: **[PC]** = 내 컴퓨터의 터미널(Windows 는 PowerShell), **[Pi]** = Pi 에 SSH 로 접속한 터미널.
> 이전 문서: [02 아두이노](02_ARDUINO_GUIDE.md) · 다음 문서: [04 PC 학습](04_PC_TRAINING_GUIDE.md) · [05 대회 당일](05_RACE_DAY_CHECKLIST.md)
> 아래 `<user>` 는 1단계에서 정한 사용자 이름, `racer.local` 은 정한 호스트 이름이다.

> 출처: 카메라·IMX500 절차는 Raspberry Pi 공식 문서(AI Camera, Camera software)와 picamera2 예제의 원문(GitHub)을 2026-12 기준으로 대조했다. 하드웨어가 없는 환경에서 만든 문서라 **"실기 확인 필요"** 표시가 있는 출력은 실제와 글자가 조금 다를 수 있다.

---

## ⚠️ 결정 필요 사항 (이 문서에 영향을 주는 것)

| # | 질문 | 이 문서의 가정 |
|---|---|---|
| D10 ✅ | PC 운영체제 | **Windows** → PowerShell 의 `ssh`/`scp` (기본 내장). `deploy.sh` 는 WSL2 에서만 |
| D11 | 이 코드를 GitHub 등에 올려 두었나? | 아니라고 가정 → 5단계에서 PC 에서 복사(`scp`). 올렸다면 `git clone` |
| D7 | 대회 규칙 (표지판 의미, 정지 시간 등) | 11단계 동작이 `config.yaml perception.signs` 기본값 기준 |

---

## 1단계. Raspberry Pi Imager 로 OS 설치 (SSH · Wi-Fi · 사용자 미리 설정)

**목적:** 모니터·키보드 없이 바로 SSH 로 접속할 수 있는 SD 카드를 만든다.

**실행 명령어:** [PC]
1. https://www.raspberrypi.com/software/ 에서 **Raspberry Pi Imager** 설치 후 실행.
2. 장치: **Raspberry Pi 5** → OS: **Raspberry Pi OS (other) → Raspberry Pi OS Lite (64-bit)** → 저장소: microSD (16 GB 이상, A2 등급 권장).
3. 설정(사용자 지정) 화면에서:
   * 호스트 이름: `racer`
   * 사용자 이름/비밀번호: 원하는 값 (이 문서의 `<user>`)
   * Wi-Fi: SSID, 비밀번호, 국가 `KR`
   * 지역: `Asia/Seoul`
   * **SSH 사용** (비밀번호 인증 또는 공개 키)
4. 쓰기 → 완료 후 SD 카드를 Pi 에 꽂고 전원을 넣는다 (카메라·아두이노는 꽂아 둬도 된다).

> 1GB 모델에서는 **Lite**(데스크톱 없음)를 권장한다. 데스크톱이 메모리를 수백 MB 쓴다.

**예상 결과:** 첫 부팅에 1~2분. Pi 의 초록 LED 가 깜빡이다 안정된다.

✅ **확인 방법:** [PC]
```bash
ping racer.local
```
→ 응답이 온다 (Windows 는 4번 보내고 끝남, macOS/Linux 는 Ctrl+C 로 종료).

❌ **문제 해결:**
* `ping` 응답 없음 → 2~3분 더 기다린다. Wi-Fi 이름/비밀번호/국가를 다시 확인하고 SD 카드를 다시 쓴다. 공유기 관리 화면에서 `racer` 의 IP 를 찾아 `racer.local` 대신 IP 를 쓴다.
* 5 GHz 전용 공유기 이름에 연결이 안 된다 → 국가 설정(KR)이 있어야 5 GHz 채널이 열린다.

---

## 2단계. SSH 접속 · 업데이트 · 1GB 메모리 최적화

**목적:** Pi 에 접속하고, 최신 패키지로 올리고, 메모리 상태를 확인한다.

**실행 명령어:**
[PC]
```bash
ssh <user>@racer.local
```
(처음 접속 시 `yes` 입력, 그다음 비밀번호)

[Pi]
```bash
sudo apt update && sudo apt full-upgrade -y
```
```bash
free -h
```
```bash
swapon --show
```
```bash
systemctl get-default
```

* **스왑:** 5단계의 `setup_pi.sh` 가 확인한다 (900 MB 미만이고 `dphys-swapfile` 이 있으면 1 GB 로 설정, 없으면 수동 명령을 안내). 주행 프로그램 자체는 약 110 MB 만 쓰므로 스왑이 없어도 달린다. 스왑은 `apt` 업그레이드·대용량 설치 중 메모리 부족을 막는 용도다.
* **GPU 메모리:** Pi 5 는 GPU 메모리를 미리 떼어 두는 설정(`gpu_mem`)이 없다 (필요할 때 자동 할당). 따로 할 일이 없다.
* **데스크톱:** `systemctl get-default` 가 `graphical.target` 이면 데스크톱 OS 를 설치한 것이다. 콘솔 부팅으로 바꾼다:
```bash
sudo raspi-config nonint do_boot_behaviour B1
```

**예상 결과:** `free -h` 의 `Mem: total` 이 약 `0.9Gi` 대 (1GB 모델). 업그레이드는 몇 분 걸린다.

✅ **확인 방법:** `full-upgrade` 가 오류 없이 끝나고 프롬프트(`<user>@racer:~ $`)로 돌아온다. `systemctl get-default` = `multi-user.target`.

❌ **문제 해결:**
* `ssh: Could not resolve hostname racer.local` (Windows) → `racer.local` 대신 IP 주소. 또는 Bonjour/mDNS 가 없는 환경이다.
* `Permission denied (publickey…)` → Imager 에서 비밀번호 인증을 켰는지 확인.
* 업그레이드 중 `dpkg was interrupted` → `sudo dpkg --configure -a` 후 다시 실행.

---

## 3단계. IMX500 펌웨어 설치 · 재부팅 · 카메라 인식 확인

**목적:** AI Camera 를 쓰는 데 필요한 펌웨어(`imx500_loader.fpk`, `imx500_firmware.fpk`)와 기본 모델(`/usr/share/imx500-models/`)을 설치한다.

**실행 명령어:** [Pi]
```bash
sudo apt install -y imx500-all
```
```bash
sudo reboot
```
(재부팅 후 다시 `ssh <user>@racer.local`)
```bash
rpicam-hello --list-cameras
```

**예상 결과:** (형식 예시, **실기 확인 필요**)
```
Available cameras
-----------------
0 : imx500 [4056x3040 10-bit RGGB] (/base/axi/pcie@1000120000/rp1/i2c@88000/imx500@1a)
    Modes: 'SRGGB10_CSI2P' : 2028x1520 [30.02 fps - ...]
                             4056x3040 [10.00 fps - ...]
```

✅ **확인 방법:** 목록에 **`imx500`** 이 있다. 그리고:
```bash
ls /usr/share/imx500-models/ | head
```
→ `imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk` 가 보인다.

❌ **문제 해결:**
* `No cameras available!` → 전원을 끄고(`sudo poweroff`, 전원 분리) 케이블을 다시 꽂는다: Pi 5 쪽은 **좁은 22핀**, 끝까지 넣고 잠금. 접점 방향 확인 ([01 가이드 7단계](01_HARDWARE_WIRING.md)).
* `rpicam-hello: command not found` → `sudo apt install -y rpicam-apps-lite` (Lite) 후 재시도.
* `/boot/firmware/config.txt` 에 `camera_auto_detect=0` 이 있다 → `=1` 로 바꾸고 재부팅 (5단계 `setup_pi.sh` 가 자동으로 고친다).

### 여기까지 성공하면 다음으로 (카메라가 목록에 보임)

---

## 4단계. 기본 모델 검출 데모 (사람 인식)

**목적:** IMX500 안에서 신경망이 실제로 돌아가는지, 사람(person)을 잡는지 확인한다.

> **처음 한 번은 모델을 카메라에 올리는 데 몇 분 걸릴 수 있다 (정상).** 진행률이 표시되고, 이후에는 카메라에 캐시되어 빠르다.

**실행 명령어:** [Pi]

(a) 화면 없이 (Lite) — 5초 영상을 찍어 박스가 그려졌는지 PC 에서 본다 (**실기 확인 필요**: 박스가 영상에 그려지는지):
```bash
rpicam-vid -t 5s -n --post-process-file /usr/share/rpi-camera-assets/imx500_mobilenet_ssd.json --framerate 30 -o ~/person.h264
```
[PC]
```bash
scp <user>@racer.local:~/person.h264 .
```
→ VLC 등으로 `person.h264` 재생. 카메라 앞에 사람이 서 있으면 `person` 박스가 보인다.

(b) 모니터를 Pi 에 연결한 경우 (공식 문서의 명령):
```bash
rpicam-hello -t 0s --post-process-file /usr/share/rpi-camera-assets/imx500_mobilenet_ssd.json --viewfinder-width 1920 --viewfinder-height 1080 --framerate 30
```

(c) **숫자로 확인 (권장)** — 5단계에서 코드를 받은 뒤 실행할 수 있다. 이 프로젝트의 파서를 그대로 쓰므로 가장 확실하다:
```bash
cd ~/rc_racer && python3 tools/detect_demo.py --seconds 20
```

**예상 결과:**
* (a)/(b): 처음이면 `Network Firmware Upload` 진행률이 100% 까지 오른 뒤 시작.
* (c): 1초마다 한 줄. 카메라 앞에 사람이 있으면
```
[  3.0s] 카메라 30fps 추론 26/s | person 0.83 h=310px
```
  (추론 횟수는 기본 SSD 모델의 inference_rate 근처, **실기 확인 필요**)

✅ **확인 방법:** 사람이 화면에 들어오면 `person` 이, 나가면 `(없음)` 이 나온다.

❌ **문제 해결:**
* 진행률이 오래 멈춘 것 같다 → 처음에는 수 분 걸릴 수 있다. 5분 이상 진전이 없으면 Ctrl+C, 재부팅 후 다시.
* `Device or resource busy` / `Pipeline handler in use` → 카메라를 다른 프로그램이 쓰고 있다 (`main.py`, `rc_racer` 서비스 등). `sudo systemctl stop rc_racer`.
* 검출이 전혀 없다 → 조명이 어둡지 않은지, 사람이 화면에 충분히 크게(전신) 들어오는지. `--set perception.score_threshold=0.3` 으로 낮춰 본다.

### 여기까지 성공하면 다음으로 (검출 데모가 동작함 — (c) 는 5단계 뒤에 해도 됨)

---

## 5단계. 코드 배포 · 시스템 패키지 설치

**목적:** 이 저장소를 Pi 의 `~/rc_racer` 에 두고, 필요한 패키지를 **시스템(apt)** 으로 설치한다.

**실행 명령어:**

코드 복사 — 셋 중 하나:
* (A) [PC] 저장소 폴더가 있는 곳에서:
```bash
scp -r rc_racer <user>@racer.local:~/
```
* (B) [PC] Linux/macOS/WSL 이면 (이후 수정도 이걸로):
```bash
bash rc_racer/scripts/deploy.sh <user>@racer.local
```
* (C) [Pi] GitHub 등에 올려 두었다면 (D11):
```bash
git clone <저장소 URL> ~/rc_racer
```

패키지 설치 [Pi]:
```bash
cd ~/rc_racer
```
```bash
bash scripts/setup_pi.sh
```
설치가 끝나면 (요약에 "재부팅 필요" 가 나오면):
```bash
sudo reboot
```

> **pip 가 아니라 apt 로 설치하는 이유:** `picamera2` 와 IMX500 지원(`picamera2.devices.IMX500`)은 Raspberry Pi OS 의 `python3-picamera2` 패키지로 설치해야 한다.
> 가상환경(venv)을 꼭 써야 한다면 반드시 시스템 패키지를 보이게 만든다:
> `python3 -m venv --system-site-packages ~/venv` → `source ~/venv/bin/activate` (이 문서의 명령은 venv 없이 `python3` 기준)

`setup_pi.sh` 가 하는 일 (여러 번 실행해도 안전):

| 단계 | 내용 |
|---|---|
| 1 | OS / 64-bit / 보드 확인 |
| 2 | `python3-picamera2 python3-opencv python3-munkres python3-numpy python3-yaml python3-serial python3-psutil python3-matplotlib python3-pytest imx500-all imx500-tools git rsync curl` |
| 3 | `dialout`(아두이노), `video`(카메라) 그룹 |
| 4 | arduino-cli + `arduino:avr` 코어 + `Servo` 라이브러리 (`~/.local/bin`) |
| 5 | 스왑 확인 (1GB) |
| 6 | CPU governor = performance (지연 튐 방지) |
| 7 | Wi-Fi 절전 끄기 (SSH 끊김 방지) |
| 8 | `camera_auto_detect` 확인 |
| 9 | 설치 결과 검증 (파이썬 import, 펌웨어 파일, 모델, `imx500-package`) |

옵션: `--upgrade` (full-upgrade 포함), `--service` (13단계).

**예상 결과:** 끝에 요약
```
================ 요약
[ OK ] 1. OS 확인
[ OK ] 2. apt 패키지 (picamera2, opencv, munkres, imx500-all, imx500-tools)
...
[ OK ] 9. 설치 결과 검증
```

✅ **확인 방법:** 재부팅 후 [Pi]
```bash
cd ~/rc_racer && python3 -m pytest -q tests
```
→ `26 passed`. 그리고 4단계 (c) `python3 tools/detect_demo.py` 가 동작한다.

❌ **문제 해결:**
* `[FAIL]` 이 있다 → 그 단계 바로 위의 출력이 원인이다. 고친 뒤 `bash scripts/setup_pi.sh` 를 다시 실행 (이미 된 단계는 건너뜀).
* `[FAIL] 4. arduino-cli …` → 인터넷 연결 확인. 아두이노를 PC 에서 올릴 거라면(방법 A) 무시해도 된다.
* `pytest` 실패 → 출력의 마지막 줄과 실패한 테스트 이름을 확인. `ModuleNotFoundError` 면 2번 단계 패키지가 빠진 것.

### 여기까지 성공하면 다음으로 (pytest 26 passed)

---

## 6단계. dialout 그룹 · 아두이노 연결 확인

**목적:** 일반 사용자 권한으로 아두이노 시리얼 포트를 열 수 있게 하고, 펌웨어가 응답하는지 확인한다.

**실행 명령어:** [Pi]
```bash
groups
```
```bash
ls -l /dev/serial/by-id/
```
펌웨어를 아직 안 올렸다면 → [02 가이드 방법 B 3단계](02_ARDUINO_GUIDE.md):
```bash
bash scripts/upload_arduino.sh
```
연결 점검:
```bash
bash scripts/check_all.sh --fast
```

**예상 결과:**
* `groups` 에 `dialout` 과 `video` 가 있다.
* `/dev/serial/by-id/usb-Arduino…` (CH340 이면 `usb-1a86_USB_Serial…`) → `../../ttyACM0` (또는 `ttyUSB0`).
* `check_all.sh` 의 4번 항목:
```
== 4. 아두이노 (포트 / 응답 / 구동 방식)
  PASS  포트 /dev/serial/by-id/usb-Arduino... → /dev/ttyACM0
  PASS  아두이노 응답 OK (/dev/serial/by-id/usb-Arduino..., 1000000 bps)
  PASS  구동 방식 일치: config=differential = 펌웨어
  PASS  엔코더: 없음 (개루프)  /  CRC 오류 0
  PASS  모터 배터리 8.21 V (경고 기준 6.8 V)
```

✅ **확인 방법:** 4번 항목이 모두 `PASS`. (6번 성능 항목은 `--fast` 라 SKIP)

❌ **문제 해결:**
| 메시지 | 조치 |
|---|---|
| `groups` 에 dialout 없음 | `sudo usermod -aG dialout $USER` → `sudo reboot` |
| `아두이노 시리얼 장치를 찾지 못했습니다` | 데이터용 USB 케이블인지, 다른 USB 포트, `dmesg | tail` 에 `ttyACM0`/`ch341` 이 나오는지 |
| `아두이노 응답 없음 …` | 펌웨어 업로드 여부, `BAUD`(펌웨어) = `serial.baud`(config), 시리얼 모니터 창 닫기 |
| `구동 방식 불일치 …` | 펌웨어 `DRIVE_DIFF` 와 config `vehicle.drive` 맞추기 |

### 여기까지 성공하면 다음으로 (아두이노 PASS)

---

## 7단계. 수동 주행 (`tools/manual_drive.py`) + 구동 캘리브레이션

**목적:** 키보드로 차를 움직여 방향·안전장치를 확인하고, 실제 속도와 회전 특성을 측정해 저장한다.

**실행 명령어:** [Pi] — **처음에는 바퀴를 띄운 상태**, 모터 배터리 ON.

(a) 방향 확인
```bash
python3 tools/manual_drive.py
```
키: `w`/`s` 속도 ±10 cm/s, `a`/`d` 왼쪽/오른쪽, `space` 정지, `x` 송신 멈춤/재개, `q` 종료.

(b) 안전장치(failsafe) 확인: `w` 두세 번 → 바퀴가 돌 때 `x` → **0.25초 안에 바퀴가 멈추고** 상태 줄에 `FAILSAFE` → 다시 `x` 로 재개 → `q`.

(c) 모터·배선만 따로 볼 때 (PWM 직접):
```bash
python3 tools/manual_drive.py --raw --max 200
```

(d) **바닥에서** 구동 캘리브레이션 (2 m 이상 빈 공간, 줄자). 각 명령은 차를 움직인 뒤 측정 거리를 묻는다:
```bash
python3 tools/calibrate_drive.py speed --pwm 120 --seconds 2
```
→ PWM `80, 120, 160, 200, 255` 로 각각 2번씩 반복.
```bash
python3 tools/calibrate_drive.py turn --speed 40 --ratio 0.3 --seconds 10
```
```bash
python3 tools/calibrate_drive.py turn --speed 40 --ratio 0.3 --seconds 10 --left
```
→ 차체 중심이 그린 원의 **지름(cm)** 을 입력.
```bash
python3 tools/calibrate_drive.py fit
```
→ `calib/drive_cal.yaml` 저장 + 펌웨어용 `KV`, `KS` 출력 → `rc_racer.ino` 에 반영 후 `bash scripts/upload_arduino.sh`.

**예상 결과:** (a) 시작 시
```
연결: /dev/serial/by-id/usb-Arduino...  drive=differential  cm/s max=80
w/s 속도, a/d 조향, space 정지, x 송신 멈춤(failsafe 확인), q 종료

cmd v=  +20 d=+0        | fb v= +18.7cm/s odom=   12.3cm batt= 8.21V [DIFF,VBAT]
```
(엔코더가 없으면 `fb v` 는 펌웨어 모델의 **추정값**이다)

✅ **확인 방법:**
* `w` → 4바퀴 앞으로, `s` 로 0 이하 → 뒤로, `a` → 오른쪽 바퀴가 더 빠름(왼쪽으로 도는 방향).
* `x` 후 0.25초 안에 정지, `FAILSAFE` 표시.
* `fit` 후 `cat calib/drive_cal.yaml` 에 `track_width_eff_cm`, `max_speed_cms` 가 있다.

❌ **문제 해결:**
* `a` 를 눌렀는데 오른쪽으로 돈다 → 좌우 모터 묶음이 바뀌었다 ([01 가이드 3단계](01_HARDWARE_WIRING.md)).
* 앞으로가 뒤로 간다 → 양쪽 다 반대: 펌웨어 `INVERT_LEFT 1`, `INVERT_RIGHT 1` 또는 모터 선 교체.
* 바닥에서 한쪽으로 휜다 → 좌우 모터 편차 (TT 모터는 흔함). 자율 주행에서는 차선 피드백이 보정한다. 심하면 모터 교체.
* `calibrate_drive.py` 가 "differential 이 아님" 이라며 거부 → config `vehicle.drive` 확인.

### 여기까지 성공하면 다음으로 (방향·failsafe OK, drive_cal.yaml 생성)

---

## 8단계. 트랙 이미지 캡처 (`tools/capture.py`)

**목적:** 실제 트랙·조명에서 카메라가 보는 화면을 저장해 차선 튜닝(9단계)에 쓴다.

**실행 명령어:** [Pi] 차를 트랙 차선 가운데에 놓고 (직선, 커브, 정지선 앞 등 위치를 바꿔 가며):
```bash
python3 tools/capture.py --n 20 --every 1.0
```
캡처하는 20초 동안 차를 손으로 여러 위치로 옮긴다. 결과를 PC 로 가져오려면 [PC]:
```bash
scp -r <user>@racer.local:~/rc_racer/captures ./
```

**예상 결과:**
```
20/20 저장
→ /home/<user>/rc_racer/captures/20261220_101500
다음: python3 tools/lane_debug.py --images captures/20261220_101500
```

✅ **확인 방법:** 폴더에 `y_00001.png`(차선 알고리즘 입력, 320×240 흑백)와 `rgb_00001.jpg`(컬러)가 있고, 이미지 아래쪽에 차선 두 줄이 보인다.

❌ **문제 해결:**
* 차선이 이미지에 안 보이거나 아래가 잘린다 → 카메라 숙임 각 조정 ([01 가이드 7단계](01_HARDWARE_WIRING.md)).
* 이미지가 너무 어둡다/하얗다 → 조명 확인. 자동노출이라 첫 몇 장은 버려진다 (코드가 5장 버림).

---

## 9단계. 차선 튜닝 (`tools/lane_debug.py`)

**목적:** 트랙 테이프만 흰색으로 남도록 이진화 값을 맞추고, 카메라 위치 설정(높이·각도)이 맞는지 확인한다.

**실행 명령어:**

(a) 라이브 [Pi]:
```bash
python3 tools/lane_debug.py
```
→ [PC] 브라우저로 `http://racer.local:8080`
→ 값 바꿔 보기: `http://racer.local:8080/set?lane.adaptive_c=-10&lane.adaptive_block=31`

(b) 저장 이미지 [Pi 또는 PC]:
```bash
python3 tools/lane_debug.py --images captures/20261220_101500 --set lane.adaptive_c=-10
```
(폴더 이름은 8단계 출력 그대로)

좋은 값을 찾으면 `config.yaml` 의 `lane:` 아래 값을 직접 고친다:
```bash
nano config.yaml
```

**예상 결과:**
* (a) 왼쪽: 카메라 화면 위에 왼쪽/오른쪽 차선(파랑/빨강), 중심선(초록), Pure Pursuit 목표점. 오른쪽: 버드아이뷰 이진화. 아래: 현재 값과 측정 비율.
* (b) `20장: 측정 성공 100%, 처리 p95 1.2 ms → captures/…/debug` (숫자는 이미지마다 다름)

✅ **확인 방법:**
* 버드아이뷰에서 **테이프만 흰색**, 바닥 얼룩·반사광은 검은색.
* 직선 트랙에서 버드아이뷰의 두 차선이 **평행한 세로선**이다 (기울어진 V 자면 `camera.pitch_deg`/`height_cm` 이 실제와 다름).
* 측정 성공 비율 90 % 이상.

❌ **문제 해결:**
| 증상 | 조치 |
|---|---|
| 흰 점(잡음)이 많다 | `lane.adaptive_c` 를 더 음수로 (-15 → -20) |
| 테이프가 끊겨 보인다 | `adaptive_c` 를 덜 음수로 (-15 → -10) |
| 테이프가 굵게 번진다 / 가는 테이프가 사라진다 | `lane.adaptive_block` (홀수, 테이프 폭의 3~5배) |
| 차선이 V 자로 모인다 / 벌어진다 | `camera.pitch_deg` 를 실측값으로 (V 로 모이면 각도를 실제보다 작게 적은 것) |
| 차선 폭이 45 cm 와 다르게 측정된다 | `lane.lane_width_cm` 실측, `camera.height_cm` 재측정 |
| 검은 테이프 트랙 | `lane.lane_color: black` |
| 브라우저 접속 안 됨 | 같은 Wi-Fi 인지, 주소의 `:8080`, Pi 에서 프로그램이 실행 중인지 |

### 여기까지 성공하면 다음으로 (측정 성공 90 % 이상, 직선이 평행)

---

## 10단계. 커스텀 모델 패키징 (`packerOut.zip` → `network.rpk`)

**목적:** [04 가이드](04_PC_TRAINING_GUIDE.md)에서 PC 로 학습·변환한 모델을 IMX500 에 올릴 수 있는 `.rpk` 로 만든다. **기본 COCO 모델로 달릴 거라면 이 단계는 건너뛴다** (사람·정지 표지판·신호등만 인식, 신호등 색은 HSV 로 판정).

**실행 명령어:**
[PC] (04 가이드 결과 폴더 `models/racer_imx/` 에서)
```bash
scp models/racer_imx/packerOut.zip models/racer_imx/labels.txt <user>@racer.local:~/rc_racer/models/racer_imx/
```
(Pi 에 폴더가 없으면 먼저 [Pi] `mkdir -p ~/rc_racer/models/racer_imx`)

[Pi]
```bash
cd ~/rc_racer
```
```bash
imx500-package -i models/racer_imx/packerOut.zip -o models/racer_imx
```
`config.yaml` 세 줄을 바꾼다 (`nano config.yaml`):
```yaml
camera:
  imx500_model: models/racer_imx/network.rpk
perception:
  model_preset: yolo_imx
  labels_file: models/racer_imx/labels.txt
```
확인 (처음 로드는 수 분):
```bash
python3 tools/detect_demo.py --seconds 30 --save 5
```
새 모델은 박스 크기가 달라지므로 거리표를 다시 만든다 (물체를 앞범퍼에서 D cm 앞에 두고, 30~300 cm 사이 6~8 지점):
```bash
python3 tools/calibrate_distance.py collect --cls stop --dist 50
```
```bash
python3 tools/calibrate_distance.py fit
```

**예상 결과:** `models/racer_imx/network.rpk` 생성. `detect_demo` 에 `light_red`, `stop`, `left` 등 학습한 이름이 나온다.

✅ **확인 방법:**
```bash
ls -l models/racer_imx/network.rpk
```
그리고 `detect_demo` 가 표지판·신호등을 맞는 이름으로 잡는다. `calib/distance_tables.yaml` 생성.

❌ **문제 해결:**
* `imx500-package: command not found` → `sudo apt install -y imx500-tools`.
* 이름이 엉뚱하게 나온다 (예: 빨간불이 `stop`) → `labels.txt` 순서가 학습 순서와 다르다. 04 가이드가 만든 `labels.txt` 를 그대로 쓴다 (config `perception.labels` 순서와 같음).
* 박스 위치가 이상하다 → `perception.model_preset: yolo_imx` 인지 확인.

---

## 11단계. 실행: `--mock` → `--no-motor` → 바퀴 띄움 → safe 주행

**목적:** 위험이 낮은 순서로 전체 파이프라인(카메라 → 차선·인식 → 판단 → 명령)을 확인하고 실제로 달린다.

**실행 명령어:** [Pi]

(a) **mock** — 실제 카메라·인식, 아두이노는 가상 (아두이노가 없어도 됨, 모터 안 돎):
```bash
python3 main.py --mock --mode safe --duration 30 --profile
```
(b) **no-motor** — 실제 아두이노와 통신, 모터 ENABLE 끔:
```bash
python3 main.py --no-motor --mode safe --duration 20
```
(c) **바퀴 띄우고** 실제 구동:
```bash
python3 main.py --mode safe --duration 10
```
(d) **트랙에서** safe 주행 (5초 뒤 출발, Ctrl+C 로 정지):
```bash
python3 main.py --mode safe --start-delay 5
```
(e) 주행 기록 분석 (PC 로 가져가서 봐도 됨):
```bash
python3 tools/analyze_run.py runs/20261220_103000_safe
```
(폴더 이름은 (d) 종료 시 출력되는 `[racer] log: …`)

(f) safe 가 안정되면 race:
```bash
python3 main.py --mode race --start-delay 5
```

**예상 결과:** 시작 시 (실차)
```
[racer] mode=safe sim=False mock=False v_max=80cm/s log=runs/20261220_103000_safe
[racer] 아두이노 OK: /dev/serial/by-id/usb-Arduino... drive=differential encoder=없음(개루프) batt=8.21V
```
`--profile` 이면 1초마다 단계별 처리시간 표. 종료 시 `control rate`, `e2e` 등 요약과 `[racer] log: runs/…`.
키트의 `vehicle.max_speed_cms` 가 80 이라 safe/race 모두 `v_max=80` 근처로 잘린다 (race 는 가속·코너 속도가 더 공격적).

✅ **확인 방법:**
* (a) 카메라 앞 1 m 안에 사람이 서 있으면 `runs/<시각>_safe/events.csv` 에 `person_slow d=…` / `person_stop d=…` 가 기록된다. 예외 없이 30초 후 종료.
* (b) `⚠` 경고 없이 종료.
* (d) 차선 가운데를 따라 한 바퀴. `analyze_run` 의 횡오차 그래프가 ±15 cm 안.

❌ **문제 해결:**
| 증상 | 조치 |
|---|---|
| `✖ 아두이노 응답 없음 …` | 6단계. (a) mock 은 아두이노가 필요 없다 |
| `[racer] ⚠ 아두이노 상태 회신 끊김 …` | 주행 중 USB 통신 끊김 → 케이블 고정, 전원(`vcgencmd get_throttled`) |
| 차가 지그재그로 흔들린다 | `control.lookahead_min_cm` ↑ (50 → 60), `control.steer_rate_dps` ↓ |
| 커브에서 바깥으로 밀린다 | `control.speed.a_lat_max` ↓, 또는 `vehicle.track_width_eff_cm` 재보정 (7단계 turn) |
| 직선에서 한쪽으로 쏠린다 | 9단계 차선 중심이 맞는지, 카메라가 좌우 중앙·정면을 보는지 |
| 정지선을 지나쳐 선다 | `control.stop.latency_comp_s` ↑ (0.06 → 0.1). 엔코더가 없으면 오차가 클 수 있다 (D2) |
| 카메라 busy | 다른 `main.py`/`lane_debug.py`/서비스 종료 |

설정은 파일을 고치지 않고 한 번만 바꿔 볼 수도 있다: `--set control.speed.a_lat_max=150`

### 여기까지 성공하면 다음으로 (트랙 한 바퀴 완주)

---

## 12단계. 성능 측정 (`benchmark.py`)

**목적:** 목표(e2e < 50 ms, 제어 ≥ 30 Hz, 차선 < 8 ms, CPU < 70 %, RSS < 400 MB)를 Pi 에서 실측한다.

**실행 명령어:** [Pi]
```bash
python3 benchmark.py --hw --no-motor
```
전체 점검 한 번에:
```bash
bash scripts/check_all.sh
```

**예상 결과:** 표와 `OVERALL: PASS`, 결과 파일 `runs/benchmark_<시각>.json`.
```
metric                     value      target    result
lane_ms_p95                 x.xx         < 8      PASS
e2e_ms_p95                 xx.xx        < 50      PASS
...
OVERALL: PASS
```
(`--hw` 에서는 정지 정확도(`stop_err_cm_max`) 항목이 없다 — 시뮬레이터 전용. 실차 정지 정확도는 11단계에서 줄자로 잰다.)
실차 e2e 에는 카메라 센서 readout 이 들어가 시뮬레이터(약 2.5 ms)보다 훨씬 크다 (**실기 확인 필요**, 예상 20~35 ms).

✅ **확인 방법:** `OVERALL: PASS`. `check_all.sh` 마지막 줄 `FAIL 0`.

❌ **문제 해결:**
* `cpu_percent` FAIL → 다른 프로그램(`lane_debug.py` 등) 종료, `scripts/setup_pi.sh` 의 governor 단계 확인.
* `e2e_ms_p95` FAIL → `vcgencmd measure_temp` (80 °C 근처면 쿨러), `vcgencmd get_throttled`.
* 모터를 돌리며 재려면 (바퀴 띄움, 경고 후 5초 카운트다운): `python3 benchmark.py --hw --mode safe`

---

## 13단계. 부팅 자동 시작 (systemd) + 로그

**목적:** 전원만 넣으면 주행 프로그램이 시작되게 한다 (대회용). 시작 후 **10초 대기**한 뒤 출발한다.

**실행 명령어:** [Pi]
```bash
bash scripts/setup_pi.sh --service
```
```bash
sudo systemctl start rc_racer
```
```bash
journalctl -u rc_racer -f
```
(Ctrl+C 는 로그 보기만 끝낸다. 주행 정지는 아래)
```bash
sudo systemctl stop rc_racer
```
부팅 때마다 자동 시작:
```bash
sudo systemctl enable rc_racer
```
모드/대기 시간 바꾸기:
```bash
sudo systemctl edit rc_racer
```
→ 열린 편집기에 아래 두 줄을 넣고 저장:
```ini
[Service]
Environment=RACER_ARGS=--mode race --start-delay 5
```
자동 시작 끄기:
```bash
sudo systemctl disable rc_racer
```

**예상 결과:** `journalctl` 에 `[racer] mode=safe …`, `[racer] 10s 후 출발`, `[racer] 아두이노 OK …`. `stop` 하면 정지 명령을 보내고 로그를 닫은 뒤 종료.

✅ **확인 방법:**
```bash
systemctl is-active rc_racer
```
→ `active` (실행 중). 주행 기록은 `~/rc_racer/runs/<시각>_<mode>/`.

❌ **문제 해결:**
* 바로 `failed` → `journalctl -u rc_racer -n 50` 에 원인 (대부분 아두이노 응답 없음 / 카메라 busy).
* 수동 테스트(`main.py`, `lane_debug.py`, `upload_arduino.sh`) 전에는 **항상** `sudo systemctl stop rc_racer` (카메라·시리얼을 서비스가 쥐고 있음).
* 로그가 SD 카드를 채운다 → `runs/` 의 오래된 폴더를 PC 로 옮기고 지운다 ([05 체크리스트](05_RACE_DAY_CHECKLIST.md)).

### 여기까지 성공하면 → [05. 대회 당일 체크리스트](05_RACE_DAY_CHECKLIST.md)
