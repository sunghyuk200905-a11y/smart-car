# 02. 아두이노 가이드 (펌웨어 설정 · 업로드 · 단독 테스트)

> 펌웨어: `arduino/rc_racer/rc_racer.ino` + `protocol.h` (Arduino Uno, 100 Hz 모터 제어, Pi 와 바이너리 통신).
> 이전 문서: [01 배선](01_HARDWARE_WIRING.md) · 다음 문서: [03 라즈베리파이](03_RASPBERRYPI_GUIDE.md)
> 표기: **[PC]** = 내 컴퓨터에서, **[Pi]** = 라즈베리파이 SSH 터미널에서.

> ⚠️ **안전: 이 문서의 모든 모터 테스트는 차를 받침대에 올려 바퀴를 띄운 상태에서 한다.**
> 비상 정지 = 모터 배터리 스위치 OFF.

---

## ⚠️ 결정 필요 사항 (이 문서에 영향을 주는 것)

| # | 질문 | 이 문서의 가정 → 펌웨어 설정 |
|---|---|---|
| D1 ✅ | 모터 드라이버 | L298N + TT 1:48 → 핀 상수 그대로 |
| D2 ✅ | 휠 엔코더 | 없음 → `HAS_ENCODER 0` |
| D3 ✅ | 배터리 전압 측정 회로 | 있음 → `HAS_VBAT 1` (기본값) |
| D5 ✅ | 아두이노 | 정품 Uno (`/dev/ttyACM0`, 드라이버 설치 불필요) |

---

## 업로드 방법 두 가지 — 하나만 고르면 된다

| | 방법 A: Arduino IDE (PC) | 방법 B: arduino-cli (Pi) |
|---|---|---|
| 언제 | 처음 해 보는 경우, PC 에 아두이노를 꽂을 수 있을 때 | 아두이노가 이미 차에 꽂혀 있을 때, 대회장에서 수정할 때 |
| 장점 | 화면으로 확인, 시리얼 모니터가 편함 | 케이블을 다시 꽂을 필요 없음, 스크립트 한 줄 |
| 준비 | Arduino IDE 2.x 설치 | [03 가이드 5단계](03_RASPBERRYPI_GUIDE.md)의 `scripts/setup_pi.sh` 가 설치해 줌 |

---

## 0단계. 펌웨어 옵션 확인 (`rc_racer.ino` 맨 위)

**목적:** 내 차의 하드웨어와 펌웨어 설정을 맞춘다. **틀리면 차가 움직이지 않거나 폭주할 수 있다.**

**실행 명령어:**
[PC] 또는 [Pi] 텍스트 편집기로 `arduino/rc_racer/rc_racer.ino` 를 연다. Pi 에서는:
```bash
nano ~/rc_racer/arduino/rc_racer/rc_racer.ino
```
맨 위 `#define` 들을 아래 표와 비교한다.

| 옵션 | 기본값 | 바꿔야 할 때 |
|---|---|---|
| `BAUD` | `1000000UL` | 통신이 불안정할 때만 `115200UL` (+ `config.yaml` `serial.baud: 115200`) |
| `DRIVE_DIFF` | `1` | 4륜 키트 = 1. 서보 조향 RC카 = 0 (+ `config.yaml` `vehicle.drive: ackermann`) |
| `HAS_ENCODER` | `0` | **엔코더가 실제로 연결된 경우에만 1.** 엔코더 없이 1 이면 모터가 꺼진다(고장 감지) |
| `ENC_QUADRATURE` | `0` | A/B 2채널 엔코더면 1 |
| `HAS_VBAT` | `1` | 01 가이드 6단계 분압 회로를 **아직 안 달았으면 0** |
| `INVERT_LEFT` / `INVERT_RIGHT` | `0` | 4단계 테스트에서 한쪽이 거꾸로 돌면 1 |

**예상 결과:** 이 차(L298N, 엔코더 없음, 분압 회로 있음)는 **아무것도 바꾸지 않는다.**

✅ **확인 방법:** `DRIVE_DIFF` 값과 `config.yaml` 의 `vehicle.drive` 가 짝이 맞는다 (1 ↔ `differential`, 0 ↔ `ackermann`). Pi 프로그램이 시작할 때도 자동으로 확인한다.

❌ **문제 해결:** 어떤 값이 맞는지 모르겠다 → 기본값 그대로 두고 진행한다. 기본값은 이 키트(이미지 기준)에 맞춰져 있다.

---

## 방법 A — Arduino IDE (PC)

### A-1단계. IDE 설치와 프로젝트 열기

**목적:** PC 에서 펌웨어를 컴파일·업로드할 준비를 한다.

**실행 명령어:** [PC]
1. https://www.arduino.cc/en/software 에서 **Arduino IDE 2.x** 를 설치한다.
2. 이 저장소를 PC 에 받는다 (ZIP 다운로드 후 압축 해제 또는 `git clone`).
3. IDE 에서 **파일 → 열기** → `rc_racer/arduino/rc_racer/rc_racer.ino`.
   (폴더 이름 `rc_racer` 와 파일 이름 `rc_racer.ino` 가 같아야 한다. 이름을 바꾸지 말 것)

**예상 결과:** 탭 2개(`rc_racer.ino`, `protocol.h`)가 열린다.

✅ **확인 방법:** 탭에 `protocol.h` 가 보인다.

❌ **문제 해결:** "스케치는 같은 이름의 폴더 안에 있어야 합니다" → 폴더 구조를 `arduino/rc_racer/rc_racer.ino` 그대로 유지한다.

### A-2단계. 라이브러리 → 컴파일 → 업로드

**목적:** 펌웨어를 아두이노에 올린다.

**실행 명령어:** [PC]
1. **라이브러리:** 펌웨어는 `Servo` 라이브러리를 쓴다 (IDE 에 기본 포함). 없다는 오류가 나면 **도구 → 라이브러리 관리** 에서 `Servo` (by Arduino) 설치.
2. **도구 → 보드 → Arduino AVR Boards → Arduino Uno**.
3. 아두이노를 USB 로 PC 에 꽂고 **도구 → 포트** 에서 선택 (Windows `COM3` 등, macOS `/dev/cu.usbmodem…`, Linux `/dev/ttyACM0` 또는 `/dev/ttyUSB0`).
4. **✓(확인)** 버튼 → 컴파일.
5. **→(업로드)** 버튼 → 업로드.

**예상 결과:** 아래쪽 출력 창에 `스케치는 프로그램 저장 공간 9000 바이트(27%)를 사용…` 정도, 업로드 후 `avrdude done. Thank you.` (IDE 버전에 따라 문구가 다를 수 있음).

✅ **확인 방법:** 오류(빨간 글씨) 없이 업로드 완료. 아두이노의 TX/RX LED 가 잠깐 깜빡였다.

❌ **문제 해결:**
* `Servo.h: No such file or directory` → 1번 (라이브러리 설치).
* 포트가 안 보인다 → 데이터용 USB 케이블인지 확인. CH340 호환보드는 Windows/macOS 에 CH340 드라이버가 필요할 수 있다.
* `avrdude: stk500_getsync(): not in sync` → 보드 종류(Uno)·포트 확인. 시리얼 모니터 창이 열려 있으면 닫는다. 오래된 호환보드는 **도구 → 프로세서 → ATmega328P (Old Bootloader)** 가 필요할 수 있다.

→ 업로드가 끝나면 **4단계(단독 테스트)** 로 간다. IDE 의 **도구 → 시리얼 모니터**를 쓴다.

---

## 방법 B — arduino-cli (Pi)

> `scripts/setup_pi.sh` ([03 가이드 5단계](03_RASPBERRYPI_GUIDE.md))를 이미 실행했다면 1단계는 끝난 상태다. 바로 2단계로.
> 이 단계들은 이 저장소를 만든 환경에서 arduino-cli 다운로드가 막혀 있어 **실기 확인 필요** (펌웨어 자체는 avr-g++ 로 컴파일 확인함).

### 1단계. arduino-cli + AVR 코어 + Servo 라이브러리 설치

**목적:** Pi 에서 Uno 용 펌웨어를 빌드할 도구를 설치한다.

**실행 명령어:** [Pi]
```bash
mkdir -p ~/.local/bin
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh
```
```bash
echo 'export PATH="$HOME/.local/bin:$PATH"' >> ~/.bashrc && source ~/.bashrc
```
```bash
arduino-cli core update-index
```
```bash
arduino-cli core install arduino:avr
```
```bash
arduino-cli lib install Servo
```

**예상 결과:** 마지막 줄들에 `Platform arduino:avr@1.8.x installed`, `Servo@1.x.x installed` 비슷한 문구.

✅ **확인 방법:**
```bash
arduino-cli core list
```
→ `arduino:avr` 줄이 보인다.

❌ **문제 해결:**
* `arduino-cli: command not found` → `source ~/.bashrc` 를 했는지, `ls ~/.local/bin/arduino-cli` 가 있는지.
* 다운로드 실패 → Pi 인터넷 연결 확인 (`ping -c 3 downloads.arduino.cc`).

### 2단계. 컴파일

**목적:** 설정한 옵션으로 펌웨어가 빌드되는지 확인한다 (아두이노 없이도 가능).

**실행 명령어:** [Pi]
```bash
cd ~/rc_racer
```
```bash
bash scripts/upload_arduino.sh --compile-only
```
(직접 하려면: `arduino-cli compile --fqbn arduino:avr:uno arduino/rc_racer`)

**예상 결과:**
```
== 설정 (rc_racer.ino)
   #define BAUD 1000000UL
   #define DRIVE_DIFF 1
   ...
Sketch uses 9000 bytes (27%) of program storage space. ...
[ OK ] 컴파일
```

✅ **확인 방법:** `[ OK ] 컴파일` 이 출력된다.

❌ **문제 해결:** `Servo.h: No such file or directory` → `arduino-cli lib install Servo`. 그 외 오류 → 0단계에서 고친 줄의 오타(세미콜론 등) 확인.

### 3단계. 업로드

**목적:** 아두이노에 펌웨어를 올린다.

**실행 명령어:** [Pi] 아두이노를 Pi 의 USB 포트에 꽂고:
```bash
arduino-cli board list
```
```bash
bash scripts/upload_arduino.sh
```
(직접 하려면: `arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno arduino/rc_racer` — 포트는 `board list` 결과로)

**예상 결과:** `board list` 에 `/dev/ttyACM0 … Arduino Uno` (CH340 호환보드는 `/dev/ttyUSB0 … Unknown` 일 수 있음 — 정상). 스크립트 끝에 `[ OK ] 업로드`.

✅ **확인 방법:** `[ OK ] 업로드` 후 다음 안내 문구(`arduino-cli monitor …`)가 나온다.

❌ **문제 해결:**
* `Permission denied: /dev/ttyACM0` → `dialout` 그룹 ([03 가이드 6단계](03_RASPBERRYPI_GUIDE.md)) 후 재로그인.
* `Device or resource busy` → 다른 프로그램(main.py, 시리얼 모니터, rc_racer 서비스)이 포트를 쓰고 있다. 스크립트는 rc_racer 서비스만 자동으로 멈춘다.
* 업로드 시간 초과 (CH340) → 케이블을 다시 꽂고 재시도. 그래도 안 되면 방법 A 로 PC 에서 올린다.

---

## 4단계. 시리얼 모니터 단독 테스트 (바퀴를 띄운 상태)

**목적:** Pi 없이 아두이노 + 모터 드라이버 + 모터 배선이 맞는지 확인한다. 펌웨어는 **Pi 의 바이너리 명령을 받기 전까지** 사람이 치는 글자 명령을 받는다.

**실행 명령어:**
* 방법 A [PC]: IDE **도구 → 시리얼 모니터**, 오른쪽 아래 **1000000 baud**, 줄 끝 **Newline**.
* 방법 B [Pi]:
```bash
arduino-cli monitor -p /dev/ttyACM0 --config baudrate=1000000
```
  (또는 `python3 -m serial.tools.miniterm /dev/ttyACM0 1000000`, 종료는 Ctrl+])

모터 배터리 스위치를 **ON** 하고, 아래 글자를 하나 입력 → Enter. 각 동작은 **1.5초 뒤 스스로 멈춘다.**

| 입력 | 기대 동작 (스키드 스티어) | 기대 동작 (서보 조향, `DRIVE_DIFF 0`) |
|---|---|---|
| `h` | 도움말 출력 | 같음 |
| `p` | `fw=2 drive=DIFF enc=0 vbat=8.21V(meas) ticksL=0 ticksR=0 enc_fault=0` (vbat 는 멀티미터 값 ±0.2 V) | `drive=SERVO` |
| `f` | **바퀴 4개 모두 앞으로** 1.5초 → `auto stop (timeout)` | 모터 앞으로 |
| `b` | 4개 모두 **뒤로** | 모터 뒤로 |
| `l` | **오른쪽 바퀴가 더 빨리** 앞으로 (차가 왼쪽으로 도는 방향) | 서보 왼쪽 |
| `r` | **왼쪽 바퀴가 더 빨리** 앞으로 | 서보 오른쪽 |
| `c` | 정지 (스키드 스티어에는 서보 없음) | 서보 중앙 |
| `s` | 즉시 정지 `stop` | 같음 |

**예상 결과:** 처음 연결하면(아두이노 리셋) 아래 안내가 보인다.
```
RC_RACER test mode (Pi not connected). Line ending: Newline
 f=forward b=backward l=left r=right c=center/straight s=stop p=status h=help
 each motion command stops by itself after 1.5 s (timeout check)
```
(실제 첫 줄 내용은 **실기 확인 필요** — 위 문구는 펌웨어 소스에서 가져옴)

✅ **확인 방법:** 표의 동작과 일치한다. 특히 `f` 에서 4바퀴가 모두 앞으로 돈다.

❌ **문제 해결:**
| 증상 | 원인 → 조치 |
|---|---|
| 아무 글자도 안 나온다 | 보레이트가 1000000 인지, 줄 끝 Newline 인지. 모니터 창을 닫았다 다시 연다 (리셋 → 안내 재출력) |
| 글자가 깨져 나온다 | 보레이트 불일치 → 모니터를 1000000 으로 |
| `test f` 는 나오는데 바퀴가 안 돈다 | 모터 배터리 스위치, ENA/ENB 점퍼 제거 후 D5/D6 연결, 공통 GND |
| 한쪽 바퀴들만 반대로 돈다 | 그쪽 모터 선 두 가닥 교체 (또는 `INVERT_LEFT`/`INVERT_RIGHT` 1 → 다시 업로드) |
| `l` 에서 왼쪽 바퀴가 더 빠르다 | 좌우 모터 묶음이 바뀜 → OUT1/2 ↔ OUT3/4 교체 |
| 같은 쪽 앞·뒤 바퀴가 반대 | 그 모터 하나의 두 선 교체 |
| 바퀴가 아주 느리거나 떨기만 한다 | 배터리 잔량. TT 모터는 PWM 150/255 이하에서 힘이 약할 수 있음 (정상) |
| `enc_fault=1` | `HAS_ENCODER 1` 인데 엔코더 신호가 없다 → 0단계에서 0 으로 |

---

## 5단계. 자동 정지(타임아웃) 확인

**목적:** 통신이 끊기면 차가 스스로 서는지 확인한다. 실제 주행 중 Pi 가 멈춰도 차가 폭주하지 않게 하는 핵심 안전장치다.

**실행 명령어:** 4단계 모니터에서
1. `f` Enter → 아무것도 입력하지 않고 기다린다.
2. 모니터를 닫는다 (Pi 쪽 테스트 준비).

**예상 결과:** 1.5초 뒤 바퀴가 서고 `auto stop (timeout)` 출력.
Pi 와 연결된 뒤의 실제 주행 모드에서는 **0.25초**(`FAILSAFE_MS`) 동안 명령이 없으면 정지한다 → [03 가이드 7단계](03_RASPBERRYPI_GUIDE.md)의 `x` 키로 확인.

✅ **확인 방법:** 1.5초 안에 정지. 정지 후 다시 돌지 않는다.

❌ **문제 해결:** 멈추지 않는다 → 즉시 모터 스위치 OFF. 업로드된 펌웨어가 이 저장소의 것인지(`p` 출력에 `fw=2`) 확인하고 다시 업로드.

---

## 6단계. 설정·캘리브레이션 값을 config 에 기록

**목적:** 펌웨어 설정과 Pi 설정을 맞추고, 실측 보정값을 넣는다.

**실행 명령어:** [Pi]
1. 지금 확인할 것 (`config.yaml`):
```bash
grep -n "drive:\|baud:\|port:" ~/rc_racer/config.yaml
```
→ `drive: differential` (펌웨어 `DRIVE_DIFF 1`), `baud: 1000000` (펌웨어 `BAUD`), `port: auto`.
2. 나중에 할 것 ([03 가이드 7단계](03_RASPBERRYPI_GUIDE.md)): 바닥 주행으로 `tools/calibrate_drive.py` 를 돌리면
   * `calib/drive_cal.yaml` 에 유효 윤거·최고속도가 **자동 저장**되고 (config 에 손댈 필요 없음),
   * 펌웨어용 `KV`, `KS` 값이 **화면에 출력**된다 → `rc_racer.ino` 의 `const float KV = …;` `const float KS = …;` 를 고치고 **3단계(업로드)를 다시** 한다.

**예상 결과:** 세 값이 펌웨어와 일치한다.

✅ **확인 방법:** Pi 에서 `python3 tools/manual_drive.py` 를 실행했을 때 `아두이노 OK … drive=differential` 비슷한 줄이 나오고 오류가 없다 (03 가이드 7단계).

❌ **문제 해결:**
* `구동 방식 불일치: config vehicle.drive=… 펌웨어 DRIVE_DIFF=…` → 둘 중 하나를 고쳐서 맞춘다 (펌웨어를 고쳤으면 다시 업로드).
* `아두이노 응답 없음` → 보레이트 불일치 / 포트 점유 / 펌웨어 미업로드. 오류 메시지의 1)~4) 를 차례로 확인.

---

### 여기까지 성공하면 다음으로 → [03. 라즈베리파이 가이드](03_RASPBERRYPI_GUIDE.md)
