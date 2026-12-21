# RC Racer — Raspberry Pi 5 + IMX500 + Arduino 자율주행 (대회용)

4륜 아두이노 스마트카 키트(스키드 스티어) 또는 서보 조향 RC카를 **Raspberry Pi 5 + AI Camera(IMX500) + Arduino Uno** 로 자율주행시킨다.
차선 인식 + Pure Pursuit, 신호등·정지 표지판·사람 정지, 표지판(감속/좌·우) 처리, 바이너리 시리얼 통신, 캘리브레이션·튜닝 도구, 성능 자동 판정(`benchmark.py`)을 포함한다.
하드웨어 없이도 **시뮬레이터**(가상 카메라 + pty 가상 시리얼 위의 가상 아두이노)에서 실제와 같은 코드 경로를 폐루프로 돌릴 수 있다.

## 📚 문서 (이 순서로 읽는다)

| 순서 | 문서 | 내용 | 걸리는 시간(대략) |
|---|---|---|---|
| 0 | [docs/00_CODE_MAP.md](docs/00_CODE_MAP.md) | 파일 역할, 데이터 흐름, `config.yaml` 전 항목, 핀·패킷 표, 문제 목록, **결정 필요 사항** | 읽기 20분 |
| 1 | [docs/01_HARDWARE_WIRING.md](docs/01_HARDWARE_WIRING.md) | 배선표 (아두이노 ↔ L298N ↔ 모터), 전원 분리, 카메라 장착, 전원 투입 전 체크 | 1~2시간 |
| 2 | [docs/02_ARDUINO_GUIDE.md](docs/02_ARDUINO_GUIDE.md) | 펌웨어 옵션, IDE / arduino-cli 업로드, 시리얼 모니터 단독 테스트, 자동 정지 확인 | 30분 |
| 3 | [docs/03_RASPBERRYPI_GUIDE.md](docs/03_RASPBERRYPI_GUIDE.md) | OS 설치 → 카메라 → 수동 주행 → 차선 튜닝 → 자율 주행 → 자동 시작 (13단계) | 반나절 |
| 4 | [docs/04_PC_TRAINING_GUIDE.md](docs/04_PC_TRAINING_GUIDE.md) | (선택) 커스텀 IMX500 모델: 수집 → Roboflow → 병합 → 학습 → export → 검증 | 하루 |
| 5 | [docs/05_RACE_DAY_CHECKLIST.md](docs/05_RACE_DAY_CHECKLIST.md) | 대회 당일: 배터리, 재보정, 조명 튜닝, 프로파일, 비상 정지, 로그 백업 | — |
| + | [docs/HARDWARE_UPGRADES.md](docs/HARDWARE_UPGRADES.md) | 효과 순 하드웨어 업그레이드 (엔코더, 광각 카메라 …) | — |

각 단계는 **목적 / 실행 명령어([PC]·[Pi]) / 예상 결과 / ✅ 확인 방법 / ❌ 문제 해결** 로 되어 있고, 끝의 "여기까지 성공하면 다음으로" 를 통과해야 다음 단계로 간다.
하드웨어 없이 만든 문서라 실제 출력과 다를 수 있는 곳은 **"실기 확인 필요"** 로 표시했다.

## ⚡ 빠른 시작

**PC 에서 하드웨어 없이 (시뮬레이터)** — Python 3.10+:
```bash
pip install opencv-python-headless numpy pyyaml pyserial psutil matplotlib pytest
```
```bash
python3 main.py --sim --mode race --laps 3 --profile
```
```bash
python3 benchmark.py
```
```bash
python3 -m pytest -q tests
```
도구도 `--sim` 으로 연습할 수 있다: `python3 tools/manual_drive.py --sim`, `python3 tools/lane_debug.py --sim` (브라우저 `http://localhost:8080`).

**실차 (요약 — 자세한 것은 위 문서 1→2→3):**
```bash
bash scripts/setup_pi.sh
```
```bash
bash scripts/upload_arduino.sh
```
```bash
bash scripts/check_all.sh
```
```bash
python3 tools/manual_drive.py
```
```bash
python3 main.py --mode safe --start-delay 5
```

## 기본 하드웨어 설정 (바꾸면 두 곳을 같이)

| 항목 | 펌웨어 `arduino/rc_racer/rc_racer.ino` | Pi `config.yaml` |
|---|---|---|
| 구동 방식 | `DRIVE_DIFF 1` (스키드 스티어) | `vehicle.drive: differential` |
| 통신 속도 | `BAUD 1000000UL` | `serial.baud: 1000000` |
| 엔코더 | `HAS_ENCODER 0` (없음) | (자동: 펌웨어가 알려 줌) |
| 배터리 측정 | `HAS_VBAT 1` (A0 분압 10k/4.7k) | `power.warn_v: 6.8`, `stop_v: 6.4` |
| 모터 드라이버 | L298N: 왼쪽 D5/D7/D8, 오른쪽 D6/D11/D12 | — |

```
rc_racer/
├── main.py                 실행 (--mode safe|race|debug, --sim, --mock, --no-motor, --start-delay, --set k=v)
├── benchmark.py            성능 목표 자동 측정 → PASS/FAIL (+ JSON). --hw --no-motor 로 실차 측정
├── config.yaml             전체 파라미터 + 주행 프로파일 3종
├── racer/
│   ├── pipeline.py         스레드 구성 (capture / lane / perception / control / serial) + 하드웨어 경고
│   ├── camera.py           Picamera2: lores Y 평면 + main(BGR) + IMX500 메타데이터
│   ├── lane/               BEV(remap 캐시) · 슬라이딩윈도우/search-around-poly · 칼만 · 정지선 · 갈림길 선택
│   ├── perception/         IMX500 파서 · IoU 트래커 · HSV 검증 · 거리 테이블 · 행동 상태머신
│   ├── control/            Pure Pursuit / Stanley · 곡률 속도계획 · 정지 프로파일 · 서보 보정
│   ├── comm/               바이너리 프로토콜(CRC-8) · 포트 자동 검색 · 핸드셰이크 · TX/RX 스레드
│   └── sim/                트랙/카메라 렌더러 · 차량 모델(애커먼/스키드) · 가상 아두이노(pty) · mock 차량
├── arduino/rc_racer/       펌웨어 (100Hz, 스키드/서보, 엔코더 유무, failsafe, 시리얼 모니터 테스트 모드)
├── tools/                  manual_drive · calibrate_drive · capture · lane_debug · detect_demo · analyze_run · replay
│                           · calibrate_distance · calibrate_birdseye · calibrate_servo · collect_dataset · merge_dataset · train_imx500
├── scripts/                setup_pi.sh · upload_arduino.sh · check_all.sh · deploy.sh · rc_racer.service
├── calib/                  캘리브레이션 결과 (distance_tables_sim.yaml 은 시뮬레이터 전용)
├── tests/                  pytest 26개 (C 펌웨어 ↔ Python 프로토콜, 실차 코드 경로(가짜 Picamera2), IMX500 출력 형식, 스키드 스티어, 핸드셰이크)
└── docs/                   00~05 가이드 + HARDWARE_UPGRADES.md
```

## 1. 측정 결과

`python3 benchmark.py` 결과 (시뮬레이터, race 프로파일, **스키드 스티어 + 엔코더 없음 + 속도 모델 10 % 오차**를 모사, **x86 개발 PC** — Pi 5 에서 재측정 필요):

| 목표 | 기준 | 측정 | 판정 |
|---|---|---|---|
| 차선 처리 1프레임 | < 8 ms | p95 **1.2 ms** | PASS |
| 캡처 → 시리얼 송신 | < 50 ms | p95 **2.5 ms** (소프트웨어 구간) | PASS* |
| 제어 루프 | ≥ 30 Hz | **60 Hz** (1초 창 최소 59) | PASS |
| CPU | < 70 % | **1.4 %** (4코어 대비) | PASS |
| 메모리 | < 400 MB | **111 MB** RSS | PASS |
| 정지 위치 오차 | ±5 cm | 신호등 +2, 정지표지판 +2, 사람 −4 cm (시뮬레이터. 실차 엔코더 없이는 실기 확인 필요) | PASS |
| 랩타임 (시뮬 오벌 12.4 m) | — | 키트(최고 80 cm/s) race **16.2 s**, 최대 횡오차 4.1 cm (서보 조향 RC카 설정이면 200 cm/s 에서 6.4 s) | — |

\* **Pi 5 에서 예상되는 값:** Cortex-A76 은 이 PC 대비 2~3배 느리다고 보면 차선 처리 약 1~4 ms, CPU 약 5% 이하다.
  e2e 는 시뮬레이터에서 '프레임 도착 → 송신' 만 잰다. 실차 `benchmark.py --hw` 는 libcamera `SensorTimestamp`
  (센서 readout 시작) 기준이라 **센서 readout(30fps 에서 약 20~30 ms)** 이 포함된다. 예상치는 30~40 ms 로 목표 안이지만
  여유가 크지 않다. 이 구간의 병목은 소프트웨어가 아니라 IMX500 의 30fps 상한이다
  → 해결책은 [HARDWARE_UPGRADES.md](docs/HARDWARE_UPGRADES.md) #2.

`--profile` 출력 예 (1초마다):
```
stage            rate    mean     p95     max  (ms)
capture         29.9/s   0.68    0.91    1.08
control         59.8/s   0.22    0.32    0.36
e2e             29.9/s   1.87    2.29    3.16  OK
infer_age       19.9/s  45.25   45.31   45.64
lane            29.9/s   0.86    1.19    1.67  OK
perception      19.9/s   0.03    0.04    0.04
serial_tx       59.8/s   0.04    0.06    0.07
bottleneck → lane (p95 1.19 ms)
```

## 2. 아키텍처와 최적화 포인트

```
[capture] ─frame(maxlen=1)→ [lane] ─LaneState(maxlen=1)→ [control] ─Command(maxlen=1)→ [serial_tx] → Arduino
    └─IMX500 meta(maxlen=1)→ [perception] → Behavior(lock) ─┘          [serial_rx] ← 속도/오도메트리/배터리
```
* **스레드 + 이벤트 구동.** 각 단계는 새 데이터가 오면 즉시 깨어나고(폴링 없음), 메일박스는 최신 1개만 유지한다.
  OpenCV·numpy 는 GIL 을 놓고 C 로 돌기 때문에 multiprocessing 의 프레임 직렬화·깨우기 지연 없이 코어를 나눠 쓴다.
* **카메라:** lores 320x240 YUV420 의 **Y 평면만** `MappedArray` 에서 한 번 복사한다 (색변환·리사이즈 0회, `make_array` 의 전체 복사 회피).
  `queue=False`, `buffer_count=3` 로 오래된 프레임이 쌓이지 않게 한다. main(BGR)은 신호등을 추적 중일 때만 복사한다.
* **BEV:** 변환 맵을 미리 계산하고 `convertMaps(CV_16SC2)` 고정소수점 `remap` 으로 처리한다 (warpPerspective 대비 원근 나눗셈 없음, 리사이즈 포함).
* **할당 없는 루프:** BEV·이진영상·밴드 히스토그램 버퍼를 재사용한다 (`dst=`). 밴드 히스토그램은 `INTER_AREA` 리사이즈 한 번으로 만든다.
* **search-around-poly:** 직전 다항식(차량 이동만큼 강체변환) 주변 ±5 cm 만, 16개 밴드를 한 번에 벡터화 탐색한다.
  놓친 쪽만 슬라이딩 윈도우로 재획득한다.
* `cv2.setNumThreads(1)`: 작은 영상에서는 OpenCV 내부 스레드풀 동기화 비용이 연산보다 크고, 우리 스레드와 코어를 다퉈 p95 지터가 생긴다.
* **IMX500 비동기:** 추론 결과는 별도 스레드가 파싱·트래킹한다. 제어 루프는 기다리지 않는다.
* **제어 ≥ 30 Hz 보장:** 새 프레임이 25 ms 안에 안 오면 칼만 모델로 현재 시점까지 외삽해 명령을 보낸다 (프레임 30 Hz + 예측 = 60 Hz).

### 차선 인식
* 버드아이뷰 → 적응형 이진화 → 밴드 히스토그램 → 슬라이딩 윈도우 / search-around-poly → 가중 2차 피팅이다.
* 출력은 횡방향 오차, 헤딩 오차, 곡률이다.
* **칼만 필터:** 상태 = 보이는 영역 안 3개 거리에서의 중심선 x (cm).
  처음에는 계수(c0,c1,c2) 상태를 썼는데, 원호를 근사한 2차식에서 계수끼리 강하게 상관돼 커브에서 정상 측정이 게이트에 거부됐다
  (커브의 35% 가 hold 상태). 점 상태 + 정확한 강체변환 예측으로 바꾼 뒤 커브 오차는 1.8 → 0.23 cm 가 됐다.
* 한쪽 차선만 보이면 **법선 방향**으로 폭/2 만큼 평행이동해 중심선을 만든다 (커브에서 정확).
* 차선을 놓치면 오도메트리 + 조향 기반 예측으로 0.5초 유지한다. 그 뒤에는 정지한다.
* **정지선:** 차선 사이 통로의 가로줄 행을 찾아 BEV 미터 좌표로 거리를 잰다 (시뮬 측정 bias −0.4 cm, std 0.2 cm).

### 제어 (랩타임)
* **Pure Pursuit:** `Ld = clip(50 + 0.3·v)`. 목표점이 카메라 시야(±27°) 밖이면 Ld 를 줄인다.
  → 시야 밖 목표점은 다항식 외삽값이라 급커브에서 안쪽으로 파고들다 차선을 놓쳤다 (180 cm/s). 이를 수정해 200 cm/s 에서도 안정하다.
  곡률로 Ld 를 줄이는 방식도 시험했지만, 잡음 곡률 때문에 Ld 가 흔들려 진동해서 버렸다.
* Stanley 는 옵션이다 (`control.steering: stanley`). 조향에는 변화율 제한과 LPF 가 걸린다.
* **곡률 기반 속도계획:** 곡률 = 구간 헤딩 변화 / 호 길이다 (2차식 점 곡률은 R=60 을 0.06 으로 3.6배 과대추정).
  미리보기 구간에서 `v ≤ sqrt(v_k² + 2·a_dec·d)` 로 커브 진입 전에 감속하고, 탈출하면 즉시 가속한다. 현재 조향 곡률로도 한 번 더 제한한다.
* **정지 프로파일:** `v = sqrt(2·a·(d − v·지연))` 를 쓴다. 목표점은 오도메트리 좌표로 저장해 물체가 시야에서 사라져도 정확히 멈춘다.
  멀리서 본 박스 거리는 오차가 커서(300 cm 에서 +40 cm) **가까운 측정일수록 가중치를 크게** 융합한다.
  근처에 정지선이 보이면 정지선 기준으로 바꾼다.

### 인식 안정화
* IoU 트래커로 ID 를 유지한다. `confirm_frames=3` 연속 확인 후 상태를 바꾸고, `max_misses=4` 의 히스테리시스를 둔다. 단발 오검출은 무시된다 (테스트로 확인).
* 표지판은 ID 별로 한 번만 처리하고 클래스별 쿨다운을 둔다. 정지형 표지판은 제동거리보다 멀리서 트리거해야 한다
  (70 cm 트리거 + 200 cm/s → +10 cm 지나침 → 300 cm 로 수정).
* **신호등 이중 확인:** 모델 클래스와 박스 내부 HSV 색이 일치할 때만 투표한다. 불일치하면 상태를 유지하고 카운트한다.
  색 없는 COCO `traffic light` 클래스는 `hsv` 매핑으로 HSV 단독 판정 + N프레임 일관성을 쓴다.
  빨간불에서 정지선에 대기 중일 때는 신호등이 시야 밖이어도 출발하지 않는다.
* 사람: 경로 위(화면 가로 15~85%)에 있으면 거리 140 cm 에서 감속, 80 cm 에서 '사람 앞 35 cm' 에 정지한다.
  사람이 6번 연속 안 보이고 0.6 s 가 지나면 재출발한다.

### 통신
* 10바이트 바이너리 명령(헤더·seq·조향·속도 mm/s·flags·CRC-8)과 19바이트 피드백을 쓴다.
  1 Mbps 에서 송신 0.1 ms (텍스트 @115200 의 약 1/13)이다. CRC 는 1~3비트 오류 100% 검출.
* 아두이노: `String` 미사용, 바이트 단위 상태머신 파서, micros 스케줄러로 100 Hz 고정 주기(밀림 시 overrun 카운트).
  휠속도 PID + 피드포워드 + **duty = V/Vbat 전압보상**, 250 ms failsafe, 50 Hz 상태 회신.
  ATmega328P 빌드: flash 약 9.0 KB (27.5%), RAM 378 B, `-Wall -Wextra` 경고 0 (옵션 조합 5종).
* 스키드 스티어: 같은 10바이트 패킷에서 `F_DIFF` 플래그가 켜지면 조향 필드 = 좌우 속도차 d (mm/s, 부호 있음).
  시작 시 핸드셰이크로 아두이노 응답·구동 방식 일치를 확인한다 (불일치/무응답이면 원인 후보를 출력하고 종료).

## 3. 주행 프로파일 (`config.yaml` → `profiles`)
| | v_max | a_lat_max | 기타 |
|---|---|---|---|
| `safe` | 90 cm/s | 180 | Ld 최소 55 cm — 완주 우선 |
| `race` | 200 cm/s | 380 | 가감속·조향 변화율 상향, 미리보기 110 cm |
| `debug` | 60 cm/s | — | 영상 녹화 자동 ON |

모든 v_max 는 `vehicle.max_speed_cms`(키트 기본 80 cm/s, `tools/calibrate_drive.py fit` 이 실측값으로 갱신)로 잘린다.

## 4. 알려진 한계 / 주의
* **엔코더가 없는 키트**는 속도·주행거리를 펌웨어 모델로 추정한다. 시뮬레이터(모델 오차 10 %)에서는 정지 오차 4 cm 였지만,
  실제 바닥·배터리 상태에 따라 더 커질 수 있다 (**실기 확인 필요**). 정밀 정지가 중요하면 엔코더를 단다 ([HARDWARE_UPGRADES.md](docs/HARDWARE_UPGRADES.md) #1).
* 스키드 스티어는 회전할 때 바퀴가 미끄러진다. 유효 윤거를 `calibrate_drive.py turn` 으로 실측해야 Pure Pursuit 가 정확하다.
* 시뮬레이터 차량은 타이어 횡미끄러짐이 없는 모델이다. 시뮬 랩타임은 상한이고, 실제 `a_lat_max` 는 트랙에서 찾아야 한다.
* 단일 IMX500 의 틸트 18° 는 차선(근거리 사각 42 cm)과 표지판의 절충값이다.
  **신호등은 정지선에서도 시야(±33°) 안에 보이는 위치**여야 초록불 재출발이 된다 (정지선 뒤 ~90 cm 이상 권장).
* 좌/우 표지판은 "갈림길에서 해당 쪽 차선 따라가기"로 구현돼 있다. 차선이 끊기는 교차로 회전은 없다 (대회 규칙 확인 필요 — 00_CODE_MAP D7).
* 기본 COCO 모델은 person / stop sign / traffic light(색은 HSV) 까지만 된다. slow/left/right 는 커스텀 모델(04 가이드)이 필요하다.
* 2차 다항식은 반경이 아주 작은 커브(R < 60 cm)를 근사하는 데 한계가 있다.
