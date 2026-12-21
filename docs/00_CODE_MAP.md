# 00. 코드 지도 (Code Map)

> 이 문서는 저장소를 처음 보는 사람이 **어떤 파일이 무엇을 하고, 데이터가 어디로 흐르며, 어떤 값을 바꾸면 무엇이 달라지는지** 파악하도록 정리한 것이다.
> 분석 기준: 2026-12-20 저장소 상태. 승인된 수정(P0~P15, 스키드 스티어 모드) 반영 후 갱신: pytest 26개 통과, 시뮬레이터 벤치마크 OVERALL PASS, 펌웨어 fw2 경고 없이 컴파일.
> 읽는 순서: 이 문서 → [01 배선](01_HARDWARE_WIRING.md) → [02 아두이노](02_ARDUINO_GUIDE.md) → [03 라즈베리파이](03_RASPBERRYPI_GUIDE.md) → [04 PC 학습](04_PC_TRAINING_GUIDE.md) → [05 대회 당일](05_RACE_DAY_CHECKLIST.md)

---

## 📷 사용자 제공 차체 이미지 분석 (2026-12-20)

사용자가 보낸 제품 상세 이미지("4륜 스마트카 / 아두이노 교육용")를 확인했다. 원본 해상도가 169×2000 px 라 **글자는 읽을 수 없었고**, 사진으로 보이는 것만 적는다.

| 항목 | 이미지에서 보이는 것 | 코드에 주는 영향 |
|---|---|---|
| 구동 방식 | 노란 TT 기어모터 4개, 앞바퀴 조향 링크 없음 → **좌우 바퀴 속도 차로 도는 스키드 스티어(탱크식)** | ✅ `vehicle.drive: differential` + 펌웨어 `DRIVE_DIFF 1` 로 지원 (P0 해결) |
| 서보 | 작은 서보 1개 — 초음파 센서 좌우 회전용으로 보임 (조향용 아님) | 조향 서보 캘리브레이션 도구는 이 차에 해당 없음 |
| 모터 드라이버 | 빨간 모듈 1개 (L298N 계열로 추정, **모델명 확인 필요**) | 펌웨어 기본값 = L298N 2채널 (좌 ENA/IN1/IN2, 우 ENB/IN3/IN4) |
| 엔코더 | TT 모터에 엔코더가 보이지 않음 | 펌웨어 기본값 `HAS_ENCODER 0` (개루프 속도 모델). 정지 정확도 ±5 cm 는 실기 확인 필요 → 엔코더 추가 권장 |
| 배터리 | 18650 2개용 홀더로 보임 (7.4 V) | Pi 5 는 별도 5 V 5 A 전원 필요 (이 배터리 홀더에 직결 불가) |
| 기타 모듈 | 아두이노 Uno + 센서 실드, 라인트레이싱 IR 센서, 초음파, 블루투스, IR 리모컨 | 대회 로직에는 쓰지 않음. 초음파는 사람 정지의 보조 센서로 쓸 수 있음 (선택) |
| 크기 | 약 182 × 213 × 145 mm (숫자 일부 판독 불확실) | 카메라 높이·윤거(좌우 바퀴 간격)는 실측 필요 |

---

## ⚠️ 결정 필요 사항 (추측하지 않고 질문으로 남김)

> 사용자가 "Approve all fixes" 로 **스키드 스티어 키트 사용(D0)** 과 P0~P15 수정을 승인했다. D6(클래스 이름 `light_*`)·D9(새 도구)는 그에 따라 해결됐다.
> 2차 답변(2026-12-20): **D1 = L298N + TT 기어모터 1:48 (스키드 스티어) 확정, D2 = 엔코더 없음, D3 = 분압 회로 있음 → `HAS_VBAT 1`, D5 = 정품 Uno, D10 = Windows.** D7(대회 규칙)은 아직 미정.
> 아래는 남은 항목과 확정 항목이다. 코드는 **오른쪽 열의 가정**으로 동작하며, 답이 다르면 표시된 곳만 바꾸면 된다.

| # | 질문 | 왜 필요한가 | 지금의 가정 (바꿀 곳) |
|---|---|---|---|
| D1 ✅ | 모터 드라이버 | — | **확정: L298N + TT 기어모터(1:48) 4개, 스키드 스티어.** ENA/ENB 점퍼 제거 |
| D2 ✅ | 휠 엔코더 | 정지 정확도 ±5 cm 는 실기 확인 필요 | **확정: 없음** (`HAS_ENCODER 0`) |
| D3 ✅ | 배터리 전압 측정 | 저전압 경고/정지, 전압 보상 | **확정: A0 분압 회로(10kΩ/4.7kΩ) 있음** → `HAS_VBAT 1` |
| D4 | **구동 배터리 사양은?** (18650 2개 직렬 = 7.4 V 공칭으로 보임) | `VBAT_NOMINAL`, `power.warn_v/stop_v` | 18650 ×2 (만충 8.4 V, 경고 6.8 V, 정지 6.4 V) |
| D5 ✅ | 아두이노 보드 | — | **확정: 정품 Uno** (`/dev/ttyACM0`, 자동 검색, 1 Mbps) |
| D7 ❓ | **대회 규칙 (아직 미정):** 좌/우 표지판 의미(갈림길 선택 / 교차로 회전), 정지 표지판 정지 시간, 신호등·정지선 위치, 사람 통과 후 재출발 조건 | 교차로 회전(차선이 끊기는 구간)은 구현돼 있지 않다 | 갈림길에서 해당 쪽 선 따라가기, 정지 2초 (`perception.signs`) |
| D8 | **차선 테이프:** 색, 폭, 차선 간 거리, 바닥 재질 | `lane.lane_color`, `adaptive_block`, `lane_width_cm` | 흰색, 차선 중심 간 45 cm |
| D10 ✅ | PC 운영체제 | — | **확정: Windows.** 접속은 PowerShell `ssh`/`scp`, `deploy.sh` 는 WSL2 에서, 학습은 Colab(또는 WSL2) |

---

## 1. 실행 진입점

| 명령 | 기기 | 하는 일 |
|---|---|---|
| `python3 main.py --mode safe\|race\|debug` | Pi | 실차 주행 (카메라 + IMX500 + 시리얼). 시작 시 아두이노 핸드셰이크 |
| `python3 main.py --mock` | Pi | 실제 카메라·인식 + **가상 아두이노** (모터 출력 없음, 아두이노 없어도 됨) |
| `python3 main.py --no-motor` | Pi | 실제 아두이노와 통신하지만 ENABLE 을 끔 (바퀴 안 돎) |
| `python3 main.py --sim --mode race --laps 3` | PC/Pi | 하드웨어 없이 전체 파이프라인 (가상 트랙, 가상 아두이노) |
| `python3 benchmark.py [--hw] [--quick] [--mode M] [--seconds S]` | PC/Pi | 성능 목표 측정 → PASS/FAIL + `runs/benchmark_*.json` |
| `python3 -m pytest -q tests` | PC/Pi | 단위 테스트 + 가짜 Picamera2 로 실차 코드 경로 테스트 (26개) |
| `tools/*.py` | 표 §2 | 캘리브레이션, 로그 분석, 재생, 데이터 수집, 학습 |
| `arduino/rc_racer/rc_racer.ino` | Arduino | 100 Hz 저수준 제어 펌웨어 |
| `scripts/setup_pi.sh [--upgrade] [--service]` | Pi | apt 패키지, 권한, arduino-cli, 스왑, CPU governor, 자동시작 서비스 (단계별 OK/FAIL) |
| `scripts/upload_arduino.sh [--port P] [--compile-only]` | Pi | arduino-cli 로 펌웨어 컴파일 + 업로드 |
| `scripts/check_all.sh [--fast] [--sim]` | Pi | 전원·카메라·파일·아두이노·테스트·성능 PASS/FAIL |
| `scripts/deploy.sh user@host [--restart] [--dry-run]` | PC | rsync 로 코드 동기화 (+ 서비스 재시작) |

`main.py` 옵션: `--mode`, `--config`, `--profile`, `--sim`, `--track oval|stopline_straight`, `--scenario red_light|stop_sign|person`, `--no-objects`, `--duration`, `--laps`, `--record`, `--no-log`, `--set key.path=value` (여러 번), `--mock`, `--no-motor`, `--start-delay`.

---

## 2. 파일별 역할

### 루트
| 파일 | 역할 |
|---|---|
| `main.py` | 진입점. 설정 로드 → `Racer` 생성 → `run()`. SIGTERM 을 받으면 정지 명령을 보내고 종료한다 |
| `benchmark.py` | ① 차선 처리 시간 ② 파이프라인(e2e, Hz, CPU, RSS) ③ 시뮬 정지 정확도(신호등/표지판/사람) ④ 프로토콜 → PASS/FAIL |
| `config.yaml` | 모든 파라미터 + 프로파일 3종 (§4) |
| `requirements.txt` | pip 의존성 (Pi 에서는 apt 패키지 권장) |

### `racer/` (주행 코어)
| 파일 | 핵심 클래스/함수 | 역할 |
|---|---|---|
| `config.py` | `load_config(path, mode, overrides)`, `ROOT` | YAML 로드 → 프로파일 병합 → `--set` 덮어쓰기 → `calib/servo_cal.yaml`, `calib/distance_tables.yaml` 반영 |
| `pipeline.py` | `Racer` | 스레드 구성, 제어 루프, 로깅, 수명주기(start/stop/run) |
| `camera.py` | `PiCamera`, `Frame` | Picamera2: lores 320×240 YUV420 의 Y 평면, main 640×480 RGB888(필요할 때만), IMX500 메타데이터 |
| `latest.py` | `LatestSlot` | maxlen=1 메일박스. 항상 최신 값만 남겨 지연이 쌓이지 않는다 |
| `profiler.py` | `Profiler` | 단계별 처리시간, p95, 병목 표시 (`--profile`) |
| `lane/birdseye.py` | `load_homography`, remap 캐시 | 해석적 카메라 모델 또는 `calib/homography.npy` → 버드아이뷰 맵 |
| `lane/detector.py` | `LaneDetector`, `LaneTracker`, `LaneState` | 적응형 이진화 → 히스토그램 → 슬라이딩윈도우/search-around-poly → 2차식 → 칼만 → 횡오차·헤딩오차·곡률, 정지선 검출, 좌/우 bias |
| `lane/kalman.py` | `LaneKF`, `shift_poly`, `offset_poly` | 3점 상태 칼만 필터 + 차량 이동에 따른 정확한 강체 변환 예측 |
| `control/steering.py` | `PurePursuit`, `Stanley`, `SteerLimiter`, `ServoCal` | 조향각 계산, 변화율 제한 + LPF, 각도 → 서보 µs 비선형 테이블 |
| `control/speed.py` | `SpeedPlanner`, `stop_profile_speed` | 곡률 기반 속도계획(전방 미리보기), 정지 감속 프로파일 |
| `comm/protocol.py` | `encode_cmd`, `FeedbackParser`, `crc8` | 바이너리 패킷 (펌웨어 `protocol.h` 와 바이트 단위 동일, 테스트로 교차검증) |
| `comm/serial_link.py` | `SerialLink`, `Command`, `OdomHistory` | TX 스레드(최신 명령 즉시 송신 + 20 Hz keepalive), RX 스레드(피드백 파싱), 오도메트리 보간 |
| `perception/sources.py` | `IMX500Parser`, `SimDetector`, `load_labels`, `MODEL_PRESETS` | IMX500 출력 텐서 → `Detection`. COCO SSD / YOLO-IMX 형식 모두 지원 |
| `perception/tracker.py` | `IoUTracker`, `Detection`, `Track` | IoU 매칭, N프레임 확인, 미검출 허용 |
| `perception/verify.py` | `LightColorVerifier`, `DistanceTable` | 신호등 박스 HSV 색 이중확인, 박스 높이 → 거리 |
| `perception/behavior.py` | `Behavior`, `StopTarget`, `StopLineEstimator` | 상태머신: 정지/감속/회전 bias/사람 회피 정지, 정지 목표를 오도메트리 좌표로 고정하고 갱신 |
| `sim/world.py` | `make_track` | 가상 트랙(oval, stopline_straight) + 객체(신호등/표지판/사람) |
| `sim/camera.py` | `SimCamera` | 트랙을 카메라 모델로 렌더링 (실제와 같은 lores Y) |
| `sim/vehicle.py` | `SimVehicle` | 키네마틱 자전거 모델 (타이어 미끄러짐 없음) |
| `sim/fake_arduino.py` | `FakeArduino` | pty 가상 시리얼에서 펌웨어 프로토콜·failsafe 를 흉내 |

### `tools/`
| 파일 | 기기 | 사용법 요약 |
|---|---|---|
| `common.py` | (모듈) | 도구 공용: `open_camera()`, `open_link()` (`--sim` 이면 가상 카메라/아두이노) |
| `manual_drive.py` | Pi | 키보드 수동 주행 `w/s/a/d/space/x/q`, `--raw` PWM 모드, `--max`, `--step`, `--script`, `--sim` |
| `calibrate_drive.py` | Pi | (스키드 스티어) `speed --pwm 120 --seconds 2` / `turn --speed 40 --ratio 0.3 --seconds 4` / `fit` → `calib/drive_cal.yaml` |
| `detect_demo.py` | Pi | 화면 없이 IMX500 검출 확인: 1초마다 검출 목록, `--save 5` 박스 그린 이미지 |
| `merge_dataset.py` | PC | Roboflow 등 YOLO export 병합 + 클래스 id 를 config 순서로 재매핑 (`--map 이름=새이름`) |
| `capture.py` | Pi | `--n 20 --every 1.0` → `captures/<시각>/y_*.png (+ rgb_*.jpg)` |
| `lane_debug.py` | Pi/PC | 라이브: 브라우저 `http://<pi>:8080` (`/set?lane.adaptive_c=-10`) / `--images DIR` 오프라인 |
| `logger.py` | (모듈) | `runs/<시각>_<mode>/log.csv, events.csv, frames.y8, meta.yaml` 비동기 기록 |
| `analyze_run.py` | PC/Pi | `python3 tools/analyze_run.py runs/<run>` → `analysis.png` + 요약 |
| `replay.py` | PC/Pi | `python3 tools/replay.py runs/<run> --sweep lane.adaptive_c=-8,-12` (녹화본으로 차선 파라미터 비교) |
| `calibrate_servo.py` | Pi | (ackermann 전용) `interactive` → `point --us 1300 --diameter 182 [--left]` → `fit` → `calib/servo_cal.yaml` |
| `calibrate_distance.py` | Pi | `collect --cls stop --dist 50` 반복 → `stopline --dist 60` → `fit` → `calib/distance_tables.yaml` (`sim` 은 시뮬 전용 표) |
| `calibrate_birdseye.py` | Pi(+PC) | `capture` → `solve --img ... --ground ...` → `check` → `calib/homography.npy` |
| `collect_dataset.py` | Pi | `--seconds 120 --every 0.3` → `datasets/raw/<시각>/img_*.jpg` |
| `train_imx500.py` | PC | `--data datasets/racer --check` / 학습 + IMX export → `models/racer_imx/packerOut.zip, labels.txt` / `--verify <*_imx_model>` CPU 검증 |

### 기타
| 경로 | 역할 |
|---|---|
| `arduino/rc_racer/rc_racer.ino`, `protocol.h` | 펌웨어 (§5) |
| `scripts/*.sh`, `scripts/rc_racer.service` | Pi 설정, 업로드, 점검, 배포, systemd |
| `racer/sim/mock_vehicle.py` | `--mock` / 도구 `--sim` 용 가상 차량 (모터 없음) |
| `calib/distance_tables_sim.yaml` | 시뮬레이터 전용 거리표 (실차는 로드하지 않음) |
| `models/coco_labels.txt` | 기본 COCO SSD 모델 라벨 (person=0, traffic light=9, stop sign=12) |
| `tests/` | `test_core.py`(단위, C↔Python 프로토콜, IMX500 출력 형식), `test_hw_path.py`(가짜 Picamera2 로 실차 경로 폐루프), `fake_picamera2.py`, `proto_c_check.cpp` |
| `docs/HARDWARE_UPGRADES.md` | 효과 순 하드웨어 업그레이드 목록 |
| `docs/01~05_*.md` | 단계별 가이드 (배선, 아두이노, Pi, PC 학습, 대회 당일) |

---

## 3. 데이터 흐름

```
 IMX500 센서 (30 fps)
   │  한 번의 capture_request 에
   │   ├─ lores 320x240 YUV420 ──Y 평면 복사(76 KB)──▶ frame_slot (maxlen=1)
   │   ├─ main 640x480 RGB888 ──(신호등 추적 중일 때만 복사)──▶ color_crop()
   │   └─ CnnOutputTensor (센서 내부 NMS 완료) ──▶ infer_slot (maxlen=1)
   ▼
[capture 스레드] PiCamera.capture()  ── t = SensorTimestamp (e2e 기준 시각)
   │
   ├──▶ [lane 스레드] LaneTracker.process(Y, t, ds=오도메트리 이동량, steer)
   │        BEV remap → adaptiveThreshold → 밴드 히스토그램 → 창 탐색 → 2차식 → 칼만
   │        → LaneState{lat_err, head_err, curvature, poly, stopline_y, quality, measured}
   │        ──▶ state_slot (maxlen=1)
   │
   └──▶ [perception 스레드] IMX500Parser.parse(meta) → IoUTracker → HSV 검증 → DistanceTable
            → Behavior.update()  (StopTarget 은 오도메트리 좌표로 고정, 정지선 보이면 그 위치로 보정)
            ──(lock)──▶ 제어 스레드가 읽는 BehaviorOut{speed_cap, stop_pos, bias, reason}

[control 스레드]  새 LaneState 가 오면 즉시, 없으면 min_hz(40 Hz) 로 예측 기반
   PurePursuit(Ld = f(v), FOV 제한) → SteerLimiter → ServoCal(µs)
   SpeedPlanner(곡률 미리보기) ∧ 정지 프로파일 ∧ behavior 제한 → 목표 속도(cm/s)
   ──▶ Command ──▶ cmd_slot (maxlen=1)

[serial_tx 스레드]  10 B CMD 패킷(1 Mbps, 0.1 ms) 즉시 송신, 50 ms 동안 새 명령 없으면 재송신
   e2e = 송신 시각 − 프레임 SensorTimestamp
        │ USB-CDC
        ▼
[Arduino 100 Hz]  파싱(논블로킹) → 서보 µs 출력 → 속도 PID + 피드포워드 → 전압 보상 → 모터 PWM
                   250 ms 동안 유효 패킷이 없으면 failsafe(정지 + 조향 중앙)
        │ 50 Hz 19 B FB 패킷
        ▼
[serial_rx 스레드]  실제 속도, 오도메트리(→ OdomHistory 로 프레임 시각 보간), 배터리, 에러 카운트
                    → lane(ds) · behavior(정지 위치) · logger 가 사용
```

---

## 4. `config.yaml` 전체 항목

단위: 거리 cm, 속도 cm/s, 가속도 cm/s², 각도 deg, 시간 s. 좌표: 원점 = 뒷바퀴 축 중앙(ackermann) / 앞뒤 축의 중간(differential), x = 오른쪽(+), y = 전방(+).
`calib/drive_cal.yaml`(구동 보정), `calib/servo_cal.yaml`, `calib/distance_tables.yaml` 이 있으면 해당 값을 덮어쓴다.
"튜닝 방향"은 **올리면(↑) 어떻게 되는지** 적었다.

### 4.1 `vehicle`
| 키 | 기본값 | 의미 | 튜닝 방향 |
|---|---|---|---|
| `wheelbase_cm` | 26.0 | 앞뒤 축 거리 | 실측값 그대로. 틀리면 Pure Pursuit 조향량이 비례해서 틀어진다 |
| `rear_axle_to_front_bumper_cm` | 34.0 | 뒷축 → 앞범퍼 거리 | 실측. 정지 위치 기준점이다 (±1 cm 가 그대로 정지 오차가 된다) |
| `drive` | differential | `differential`(4륜 키트, 좌우 속도차) / `ackermann`(서보 조향) | 펌웨어 `DRIVE_DIFF` 와 같아야 함 (시작 시 자동 확인) |
| `max_steer_deg` | 26.0 | ackermann: 서보 최대 조향각 / differential: 가상 조향각 한계 | 서보 캘리브레이션 결과 좌우 한계 중 작은 쪽 |
| `track_width_eff_cm` | 20.0 | (differential) 유효 윤거 B. 좌우 속도차 d = v·κ·B/2 | `calibrate_drive.py turn/fit` 결과. 크면 덜 돌고, 작으면 과하게 돈다 |
| `max_speed_cms` | 80.0 | 하드웨어 최고속도. **모든 프로파일의 v_max 상한** | `calibrate_drive.py fit` 이 실측 최고속도 × 0.9 로 기록 |
| `diff_max_ratio` | 0.9 | 좌우 속도차 / 주행속도 상한 | 1 이상이면 안쪽 바퀴가 역회전 (제자리 회전에 가까움) |
| `calibration_file` | calib/drive_cal.yaml | 있으면 위 vehicle 값을 덮어씀 | — |

### 4.2 `camera`
| 키 | 기본값 | 의미 | 튜닝 방향 |
|---|---|---|---|
| `main_size` | [640, 480] | IMX500 박스 좌표계, HSV 검증용 | ↑ 메모리·복사 시간 ↑. 바꾸면 거리표를 다시 만들어야 한다 |
| `lores_size` | [320, 240] | 차선용 Y 평면 | ↑ 원거리 해상도 ↑, 처리 시간 ↑ |
| `fps` | 30 | 프레임레이트 | IMX500 은 2028×1520 모드에서 최대 30. 모델 inference_rate(기본 SSD 26) 보다 높으면 일부 프레임엔 검출이 없음 (시작 시 안내 출력) |
| `buffer_count` | 3 | libcamera 버퍼 수 | ↑ 프레임 드롭 ↓, 지연 ↑. 3 유지 권장 |
| `hfov_deg` | 66.0 | 수평 화각 | AI Camera 사양값. 호모그래피 캘리브레이션 시 무시된다 |
| `height_cm` | 18.0 | 렌즈 바닥 높이 | **실측 필수**. 해석적 BEV 정확도를 결정한다 |
| `pitch_deg` | 18.0 | 아래로 숙인 각 | ↑ 근거리 차선 잘 보임, 표지판·신호등 시야 ↓ |
| `y_from_rear_axle_cm` | 22.0 | 렌즈의 뒷축 기준 전방 위치 | 실측 |
| `homography_file` | null | `calib/homography.npy` 경로 | 캘리브레이션 후 지정하면 해석적 모델 대신 사용 |
| `imx500_model` | `/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk` | IMX500 에 올릴 `.rpk` | 커스텀 모델이면 `models/racer_imx/network.rpk` |

### 4.3 `lane`
| 키 | 기본값 | 의미 | 튜닝 방향 |
|---|---|---|---|
| `bev_size` | [160, 160] | BEV 이미지 W,H (px) | ↑ 정밀도 ↑, 처리 시간 ↑ |
| `bev_x_range_cm` | [-60, 60] | BEV 좌우 범위 | 급커브에서 차선이 BEV 밖으로 나가면 넓힌다 |
| `bev_y_range_cm` | [42, 122] | BEV 전방 범위 (뒷축 기준) | 시작값은 카메라 사각 이후. 끝값 ↑ = 더 멀리 봄(노이즈 ↑) |
| `lane_color` | white | 테이프 색 (white/black) | 트랙에 맞춤 |
| `adaptive_block` | 25 | 적응형 이진화 블록(px, 홀수) | 테이프 폭(px)의 3~5배 |
| `adaptive_c` | -15 | 주변보다 이만큼 밝아야 차선 | 더 음수 = 엄격 (반사광·얼룩 오검출 ↓, 흐린 테이프 놓침 ↑) |
| `n_bands` | 16 | 슬라이딩 윈도우 개수 | ↑ 커브 추종 ↑, 처리 시간 ↑ |
| `window_margin_cm` | 9.0 | 초기 탐색 창 반폭 | ↑ 놓친 차선 재포착 ↑, 오검출 ↑ |
| `search_margin_cm` | 5.0 | 직전 다항식 주변 탐색 반폭 | 빠른 커브에서 놓치면 ↑ |
| `min_band_pixels` | 4 | 창 유효 최소 픽셀 | ↑ 노이즈 ↓ |
| `min_bands` | 4 | 차선 하나 피팅에 필요한 최소 창 수 | ↑ 신뢰도 ↑, 소실 ↑ |
| `lane_width_cm` | 45.0 | 좌우 차선 중심 간 거리 | **실측 필수**. 한쪽 차선만 보일 때 중심 추정에 쓴다 |
| `lane_width_tol_cm` | 12.0 | 차선 폭 허용 오차 | ↑ 관대 |
| `hold_time_s` | 0.5 | 소실 시 예측 유지 시간 | ↑ 짧은 끊김에 강함, 잘못된 예측을 오래 따라감 |
| `kalman.q` | [30, 60, 120] | 프로세스 노이즈 (가까움/중간/멂) | ↑ 반응 빠름, 떨림 ↑ |
| `kalman.r` | [1, 2, 5] | 측정 노이즈 | ↑ 부드러움, 지연 ↑ |
| `kalman.gate_chi2` | 20.0 | 이상치 거부 게이트 | ↓ 엄격 |
| `kalman.reset_after_rejects` | 4 | 연속 거부 후 리셋 | — |
| `stopline.enabled` | true | 정지선 검출 | — |
| `stopline.min_fill` | 0.55 | 차선 사이에서 가로줄이 차지해야 할 비율 | ↓ 흐린 정지선도 검출, 오검출 ↑ |
| `stopline.min_rows` | 2 | 최소 행 수 | — |
| `stopline.side_margin_cm` | 6.0 | 차선 테이프에서 띄우는 여백 | — |
| `stopline.search_before_cm` | 150.0 | 신호등/표지판 앞 이 거리 안의 정지선을 정지 기준으로 사용 | 정지선과 신호등 간격에 맞춤 |
| `stopline.correction_table` | [[40,40],[80,80],[120,120]] | 측정 → 실제 거리 | `calibrate_distance.py stopline/fit` 결과 |

### 4.4 `perception`
| 키 | 기본값 | 의미 | 튜닝 방향 |
|---|---|---|---|
| `enabled` | true | 인식 사용 | false 면 IMX500 을 로드하지 않음 (차선만) |
| `score_threshold` | 0.45 | 검출 점수 하한 | ↑ 오검출 ↓, 미검출 ↑ |
| `model_preset` | coco_ssd | 출력 형식 (`coco_ssd` 정규화 yx / `yolo_imx` 픽셀 xy) | 모델에 맞춤 |
| `labels_file` | models/coco_labels.txt | 라벨 파일 (한 줄 한 클래스, `-` = 빈 id) | 커스텀 모델이면 `models/racer_imx/labels.txt` |
| `label_aliases` | {} | 라벨 이름 → behavior 이름 | `traffic light→traffic_light`, `stop sign→stop` 은 기본 포함 |
| `bbox_normalization` / `bbox_order` | null | 프리셋 대신 강제할 때 | 보통 null |
| `labels` | {0: person, 1: light_red, 2: light_yellow, 3: light_green, 4: stop, 5: slow, 6: left, 7: right} | labels_file 이 없을 때 id→이름. **학습 클래스 순서의 기준** | 클래스 추가 시 여기 추가 |
| `roi_x_frac` | [0.15, 0.85] | 사람: 이 가로 범위 안이면 경로 위로 판단 | 좁히면 옆 사람에 반응 ↓ |
| `tracker.iou_threshold` | 0.25 | 같은 객체 판정 IoU | — |
| `tracker.confirm_frames` | 3 | 연속 N프레임 확인 후 인정 | ↑ 오검출 ↓, 반응 지연 ↑ (IMX500 ~20 Hz 기준 1프레임 = 50 ms) |
| `tracker.max_misses` | 4 | 미검출 허용 프레임 | ↑ 깜빡임에 강함 |
| `signs.<이름>` | stop/slow/left/right | `action`(stop/slow/turn), `trigger_dist_cm`, `hold_s`, `cooldown_s`, `stop_before_cm`, `speed_scale`, `duration_s`, `side` | 대회 규칙(D7)에 맞춤. 새 표지판은 항목 추가만 하면 된다 |
| `traffic_light.classes` | light_red/light_yellow/light_green/traffic_light:hsv (옛 이름 red_light 등도 자동 변환) | 클래스 → 색 (`hsv` = 색은 HSV 로 판정) | — |
| `traffic_light.confirm_frames` | 3 | 색 확정 프레임 | — |
| `traffic_light.stop_before_cm` | 35 | 정지선이 안 보일 때 신호등 앞 정지 거리 | — |
| `traffic_light.lost_release_s` | 3.0 | 빨간불 정지 중 신호등이 사라지면 재출발까지 시간 | 정지선에서 신호등이 보이지 않는 배치면 ↑ |
| `traffic_light.hsv.*` | min_ratio 0.08, min_s 90, min_v 120, red/yellow/green H 범위 | 박스 안 색 비율 검증 | 조명에 맞춰 재조정 (대회 당일) |
| `person.slow_dist_cm` / `stop_dist_cm` / `stop_gap_cm` | 140 / 80 / 35 | 감속 시작 / 정지 판단 / 사람 앞 정지 간격 | — |
| `person.slow_speed_scale` | 0.4 | 감속 비율 | — |
| `person.clear_frames` / `resume_delay_s` | 6 / 0.6 | 사람이 사라진 후 재출발 조건 | ↑ 안전 ↑, 시간 손실 ↑ |
| `distance_tables.<클래스>` | [[박스높이px, 거리cm], …] | 박스 높이 → 거리 | `calibrate_distance.py` 로 실측해 교체 |
| `distance_tables_file` | calib/distance_tables.yaml | 있으면 위 표를 덮어씀 | — |

### 4.5 `control`
| 키 | 기본값 | 의미 | 튜닝 방향 |
|---|---|---|---|
| `steering` | pure_pursuit | `pure_pursuit` / `stanley` | 저속 정밀은 stanley 도 시도 |
| `lookahead_min_cm` | 50.0 | Ld 최소 (BEV 시작 42 cm 보다 커야 함) | ↑ 부드러움, 커브 안쪽 파고듦 |
| `lookahead_gain_s` | 0.30 | Ld = min + gain·v | ↑ 고속 안정 ↑, 코너 진입 늦음 |
| `lookahead_max_cm` | 95.0 | Ld 최대 | BEV 끝(122)보다 작게 |
| `target_fov_half_deg` | 27.0 | 목표점이 이 각도 밖이면 Ld 축소 | 카메라 반화각(33°)보다 작게 |
| `stanley_k` / `stanley_soft` | 2.0 / 15.0 | Stanley 이득 / 저속 연화 | — |
| `steer_rate_dps` | 450.0 | 조향(가상 조향각) 변화율 제한 | ↑ 반응 ↑, 떨림 ↑. ackermann 은 서보 속도 이하 |
| `steer_lpf_alpha` | 0.6 | 저역통과 (1 = 없음) | ↓ 부드러움, 지연 ↑ |
| `min_hz` | 40.0 | 새 프레임이 없어도 이 주기로 명령 송신 | — |
| `speed.v_max` / `v_min` | 160 / 35 | 최고 / 최저 주행 속도 | 프로파일에서 덮어씀 |
| `speed.a_lat_max` | 300.0 | 허용 횡가속도 → 커브 속도 v=√(a/κ) | **랩타임 핵심**. 미끄러지기 직전 값이 최적 |
| `speed.a_accel` / `a_decel` | 220 / 350 | 가속 / 감속 한계 | — |
| `speed.preview_cm` | 90.0 | 미리 감속할 전방 거리 | ↑ 커브 전 일찍 감속 |
| `speed.lost_speed` | 0.0 | 차선 완전 소실 시 속도 | 0 = 정지 (안전) |
| `stop.a_brake` | 160.0 | 정지 프로파일 감속도 | ↑ 늦게 제동 (오버슈트 위험) |
| `stop.creep_speed` / `creep_dist_cm` | 14 / 5 | 마지막 접근 저속 | — |
| `stop.tol_cm` | 1.0 | 정지 판정 허용 오차 | — |
| `stop.latency_comp_s` | 0.06 | 명령 → 실제 반영 지연 보상 | 계속 지나치면 ↑ |
| `stop.stopline_margin_cm` | 3.0 | 정지선 앞 이 거리에 앞범퍼가 멈춤 | 대회 규칙에 맞춤 |

### 4.6 `servo` / `serial` / `power` / `logging` / `sim`
| 키 | 기본값 | 의미 | 튜닝 방향 |
|---|---|---|---|
| `servo.*` | | **ackermann 전용** (differential 이면 무시) | |
| `servo.calibration_file` | calib/servo_cal.yaml | 있으면 아래 값을 덮어씀 | — |
| `servo.center_us` / `min_us` / `max_us` | 1500 / 1100 / 1900 | 중앙 / 한계 펄스 | `calibrate_servo.py interactive` |
| `servo.table` | [[-26,1100] … [26,1900]] | 조향각 → 펄스 비선형 표 | `calibrate_servo.py fit` |
| `serial.port` | auto | 아두이노 장치. auto = `/dev/serial/by-id` → `ttyACM*` → `ttyUSB*` | 장치가 여러 개면 `/dev/ttyACM0` 처럼 고정 |
| `serial.handshake_s` | 4.0 | 시작 시 첫 응답 대기 (Uno 리셋 ~1.6 s 흡수) | 응답 없음 오류가 잦으면 ↑ |
| `serial.link_timeout_s` | 0.5 | 주행 중 회신이 끊기면 경고 + 정지 | — |
| `serial.baud` | 1000000 | 통신 속도 | 펌웨어 `BAUD` 와 같아야 함. 불안정하면 둘 다 115200 |
| `serial.keepalive_hz` | 20.0 | 새 명령 없을 때 재송신 주기 | failsafe(250 ms)보다 충분히 빠르게 |
| `power.warn_v` / `stop_v` | 6.8 / 6.4 | 5초 이상 이 전압 미만이면 경고 / 정지 (펌웨어 `HAS_VBAT 1` 일 때만) | 배터리 종류(D4)에 맞춤 |
| `logging.dir` / `enabled` / `record_video` | runs / true / false | 로그 위치 / 사용 / Y raw 녹화 | 녹화는 SD 쓰기 부하 → 튜닝 주행에서만 |
| `sim.*` | track, world_px_per_cm, noise_std, sensor_latency_ms, infer_hz, infer_latency_ms, objects, track_width_error 1.0, encoder false, open_loop_speed_error 0.9 | 시뮬레이터 전용 (보정 오차·엔코더 없음 모사) | 실차에 영향 없음 |

### 4.7 `profiles` (`--mode` 로 선택, 위 기본값을 덮어씀)
| 프로파일 | 덮어쓰는 값 |
|---|---|
| (공통) | 모든 v_max 는 `vehicle.max_speed_cms`(키트 기본 80) 로 잘린다 → 키트에서는 safe/race 차이가 주로 가속도·횡가속도 |
| `safe` | v_max 90, a_lat_max 180, a_accel 120, lookahead_min 55 |
| `race` | v_max 200, a_lat_max 380, a_accel 300, a_decel 450, preview 110, lookahead_gain 0.28, steer_rate 600 |
| `debug` | v_max 60, record_video true |

---

## 5. 아두이노 펌웨어 추출표 (fw 2)

### 5.1 핀 (`rc_racer.ino` 상단) — 기본 = 스키드 스티어 + L298N
| 상수 | 핀 | 연결 (L298N) | 비고 |
|---|---|---|---|
| `PIN_PWM_L` | D5 | ENA (**점퍼 제거**) | 왼쪽 모터 속도. Timer0 980 Hz |
| `PIN_L1` / `PIN_L2` | D7 / D8 | IN1 / IN2 | 왼쪽 방향. 둘 다 HIGH = 단락 제동 |
| `PIN_PWM_R` | D6 | ENB (**점퍼 제거**) | 오른쪽 모터 속도. Timer0 980 Hz |
| `PIN_R1` / `PIN_R2` | D11 / D12 | IN3 / IN4 | 오른쪽 방향 |
| `PIN_SERVO` | D9 | — | **ackermann 전용** 조향 서보 (Servo 라이브러리, Timer1) |
| `PIN_ESC` | D10 | — | ackermann + `MOTOR_ESC 1` 일 때만 |
| `PIN_ENC_L` / `PIN_ENC_R` | D2 / D3 | — | 엔코더 A (INT0/INT1), `HAS_ENCODER 1` 일 때만 |
| `PIN_ENC_LB` / `PIN_ENC_RB` | D4 / A1 | — | 엔코더 B, `ENC_QUADRATURE 1` 일 때만 |
| `PIN_VBAT` | A0 | — | 배터리 분압 (10k/4.7k), `HAS_VBAT 1` 일 때만 |

ackermann(`DRIVE_DIFF 0`)이면 모터 1채널(왼쪽 핀 D5/D7/D8) + 서보 D9 를 쓴다.

### 5.2 컴파일 옵션 / 상수
| 이름 | 기본값 | 의미 |
|---|---|---|
| `BAUD` | 1000000 | `config.yaml serial.baud` 와 같아야 함 |
| `DRIVE_DIFF` | 1 | 1 = 스키드 스티어 (좌우 2채널), 0 = 서보 조향 + 모터 1채널. config `vehicle.drive` 와 같아야 함 |
| `HAS_ENCODER` | 0 | 0 = 개루프 (피드포워드 + 모델로 속도/주행거리 추정), 1 = 휠속도 PI |
| `ENC_QUADRATURE` | 0 | 1 = A/B 2채널로 방향 판별 |
| `HAS_VBAT` | 1 | 1 = A0 분압 실측 (저전압 경고/정지 + 전압 보상), 0 = 공칭 전압 `VBAT_NOMINAL` 7.4 V |
| `MOTOR_ESC` | 0 | (ackermann) 1 = ESC 서보 펄스 |
| `INVERT_LEFT` / `INVERT_RIGHT` | 0 / 0 | 바퀴가 반대로 돌면 1 (또는 모터 선 두 가닥 교체) |
| `MM_PER_TICK` | 2.5 | (엔코더) 바퀴 둘레 / (PPR × 기어비) — 실측 |
| `KV`, `KS` | 0.0090 V/(mm/s), 1.2 V | 모터 피드포워드. `calibrate_drive.py fit` 이 출력하는 값으로 교체 |
| `KP`, `KI` | 0.004, 0.02 | (엔코더) 속도 PI |
| `V_MAX_OUT` / `BRAKE_V` | 8.0 V / 3.0 V | 최대 인가 전압 / 역전압 제동 한계 |
| `TAU_OPEN` | 0.15 s | (엔코더 없음) 모터 응답 시정수 모델 |
| `ENC_FAULT_V` / `ENC_FAULT_US` | 2.0 V / 300 ms | 이 전압 이상인데 펄스가 없으면 엔코더 고장 → 모터 차단 (ENABLE 끈 명령으로 해제) |
| `TEST_PWM` / `TEST_MS` | 150 / 1500 ms | 시리얼 모니터 테스트 출력 / 자동 정지 시간 |
| `FAILSAFE_MS` | 250 | 유효 패킷이 없으면 정지 |
| `PERIOD_US` | 10000 | 100 Hz 제어 주기 |

**시리얼 모니터 테스트 모드:** 부팅 후 첫 바이너리 패킷을 받기 전까지 줄바꿈(Newline) 문자 명령을 받는다: `f` 전진, `b` 후진, `l` 왼쪽 제자리 회전, `r` 오른쪽, `c` 서보 중앙(ackermann), `s` 정지, `p` 상태, `h` 도움말. 각 동작은 1.5초 뒤 스스로 멈춘다.

### 5.3 패킷 형식 (리틀엔디언, CRC-8 poly 0x07 init 0, type 바이트부터 CRC 직전까지)

**CMD (Pi → Arduino, 10 바이트)**
| 오프셋 | 크기 | 필드 | 값 |
|---|---|---|---|
| 0 | 1 | 헤더 | `0xA5` |
| 1 | 1 | 헤더 | `0x5A` |
| 2 | 1 | type | `0x01` |
| 3 | 1 | seq | 0~255 순환 |
| 4 | 2 | steer | ackermann: 서보 펄스 µs (u16) / **`F_DIFF`: 좌우 속도차 d mm/s (i16)**, 왼쪽 = v − d, 오른쪽 = v + d (d > 0 → 좌회전) |
| 6 | 2 | speed (i16) | 목표 속도 mm/s (`F_RAW` 면 PWM -255..255, diff 에서 steer = PWM 차) |
| 8 | 1 | flags | `0x01` ENABLE, `0x02` BRAKE(예약, 펌웨어 미사용), `0x04` RAW, `0x08` DIFF |
| 9 | 1 | crc8 | 바이트 2~8 |

CMD 의 DIFF 플래그와 펌웨어 `DRIVE_DIFF` 가 다르면 펌웨어는 모터를 멈춘다. Pi 는 시작 시 FB 의 DIFF 플래그로 미리 확인해 "구동 방식 불일치" 오류를 낸다.

**FB (Arduino → Pi, 19 바이트, 50 Hz)**
| 오프셋 | 크기 | 필드 | 단위 |
|---|---|---|---|
| 0–1 | 2 | 헤더 `A5 5A` | |
| 2 | 1 | type `0x81` | |
| 3 | 1 | seq (마지막 수신 CMD 의 seq 반향) | 첫 바이너리 CMD 를 받은 뒤부터 송신 |
| 4 | 2 | speed (i16) | mm/s (좌우 평균. 엔코더 없으면 모델 추정값) |
| 6 | 4 | odom (i32) | mm |
| 10 | 2 | batt (u16) | mV |
| 12 | 2 | crc_err (u16) | 누적 |
| 14 | 2 | timeouts (u16) | failsafe 진입 횟수 |
| 16 | 1 | flags | `0x01` FAILSAFE, `0x02` ENCODER, `0x04` ENC_FAULT, `0x08` DIFF, `0x10` VBAT(측정값 유효) |
| 17 | 1 | overruns (u8) | 100 Hz 주기 밀림 횟수 |
| 18 | 1 | crc8 | 바이트 2~17 |

**Pi ↔ 아두이노 형식 일치 여부:** 일치한다. `tests/test_core.py::test_c_protocol_matches_python` 이 `protocol.h` 를 g++ 로 컴파일해 Python 인코더와 바이트 단위로 비교한다. 펌웨어는 ATmega328P(Uno)용으로 5가지 옵션 조합 모두 경고 없이 컴파일된다 (기본값: 플래시 약 9,000 B / 27.5 %, RAM 378 B). arduino-cli 로의 컴파일은 이 환경에서 다운로드가 막혀 avr-g++ 로 대신 확인했다 (실기 확인 필요).

---

## 6. 문제 목록 (심각도 순)

심각도: **치명** = 차가 폭주하거나 다칠 수 있음, 또는 차가 아예 주행할 수 없음 · **높음** = 요청한 가이드/환경에서 동작하지 않음 · **중간** = 동작하지만 디버깅이 어렵거나 조건부 오동작 · **낮음** = 정리·일관성.

> **상태 (2026-12-20): P0~P15 모두 승인 후 수정 완료.** 각 행의 '제안하는 수정' 이 실제로 반영된 내용이다. P7 은 갈림길 테스트(`test_fork_bias_selects_branch`)까지만 — 교차로 회전은 대회 규칙(D7) 확인 전이라 미구현.

| # | 심각도 | 위치 | 문제 | 수정 (✅ 완료) |
|---|---|---|---|---|
| P0 ✅ | **치명** (키트 사용 시) | 조향 전체 (`control/steering.py`, `pipeline.py`, 펌웨어, 프로토콜) | 코드는 **서보로 앞바퀴를 꺾는 차**를 전제한다 (Pure Pursuit 출력 = 조향각 → 서보 µs, 펌웨어 모터 1채널). 이미지의 4륜 키트는 **좌우 바퀴 속도 차로 회전**하므로 이대로는 직진밖에 못 한다 | **차동 구동 모드 추가**: `vehicle.drive: ackermann \| differential`. Pure Pursuit 곡률 κ 는 그대로 쓰고, 좌우 속도 `v_L = v(1 − κ·B/2)`, `v_R = v(1 + κ·B/2)` (B = 유효 윤거, 미끄러짐 때문에 실측 윤거보다 큼 → 캘리브레이션 도구로 측정). CMD 패킷에 차동 모드 플래그를 추가하고(길이 유지: steer 필드 = 좌우 차이), 펌웨어는 L298N 2채널(ENA/IN1/IN2 + ENB/IN3/IN4) 구동. 시뮬레이터 차량 모델과 테스트도 차동 구동으로 추가 |
| P1 ✅ | **치명** | `rc_racer.ino` `HAS_ENCODER 1` | 엔코더가 없거나 선이 빠지면 측정 속도가 계속 0 이어서 PI 적분이 약 0.6초 만에 `V_MAX_OUT`(8 V, duty 100 %)까지 차오른다. **차가 최대 속도로 튀어 나간다.** 기본값이 1 이라 엔코더 없는 사용자는 그대로 겪는다 | 엔코더 고장 감지: 출력 > 2 V 인데 300 ms 동안 펄스가 없으면 모터 정지 + FB 플래그 `0x04 ENC_FAULT`. Pi 쪽은 이 플래그를 로그·경고로 띄운다. 가이드에서 엔코더 유무를 첫 결정으로 둔다 |
| P2 ✅ | **높음** | `benchmark.py --hw` | `--mode` 기본값이 `race` 라서 Pi 에서 `--hw` 를 실행하면 **실제 모터가 race 속도(200 cm/s)로 돈다**. 경고나 카운트다운도 없다 | `--hw` 일 때 기본 `safe`, "바퀴를 띄우세요" 경고 + 5초 카운트다운, `--no-motor`(속도 0 송신) 옵션 |
| P3 ✅ | **높음** | `rc_racer.ino` `readBattery` | 분압 회로가 없으면 A0 가 떠 있다. 낮게 읽히면 `vbat` 가 5 V 로 고정돼 같은 명령에 최대 1.6배 출력이 나가고, 높게 읽히면 차가 거의 안 움직인다 | `HAS_VBAT` 옵션 (0 이면 공칭 전압 `VBAT_NOMINAL` 고정), 측정값이 범위(5.5~13 V) 밖이면 공칭값 사용 |
| P4 ✅ | **높음** | Pi 측 전체 | 아두이노가 응답하지 않아도(보레이트 불일치, 포트 틀림, 펌웨어 미업로드) 파이프라인은 조용히 돈다. 차는 서 있는데 원인이 안 보인다. 또 Uno 는 포트를 열 때 리셋돼 약 1.5초 동안 명령을 받지 못한다 | `Racer.start()` 에서 첫 FB 패킷을 최대 3초 기다리고, 없으면 원인 후보를 출력하고 종료. 주행 중 FB 가 0.5초 끊기면 경고 |
| P5 ✅ | **높음** | `setup_pi.sh`, `README.md`, `requirements.txt` | Bookworm 기준으로 작성됐다. 사용자가 확인한 최신 사항(Trixie Lite, `python3-munkres`, 1GB 스왑, 첫 모델 로딩 수 분)이 반영되지 않았다. 단계별 성공/실패 출력도 없다 | 2단계에서 공식 문서와 대조해 갱신 |
| P6 ✅ | **높음** | 요청한 가이드 vs 코드 | 가이드가 쓰기로 한 `tools/manual_drive.py`, `tools/capture.py`, `tools/lane_debug.py`, `main.py --mock`, `scripts/upload_arduino.sh`, `deploy.sh`, `check_all.sh` 가 **없다** | 새로 만든다 (D9 확인 후). `--mock` = 실제 카메라·인식, 아두이노는 가상(모터 출력 없음) |
| P7 ◑ | 중간 | `perception/behavior.py` `turn` | 좌/우 표지판은 "갈림길에서 해당 쪽 차선을 따라가기"(lane bias)로만 구현되어 있다. **시뮬레이터에 갈림길 트랙이 없어 검증되지 않았다**. 차선이 끊기는 교차로 회전은 없다 | 대회 규칙(D7) 확인 후 결정. 최소한 갈림길 시뮬 트랙 + 테스트 추가 |
| P8 ✅ | 중간 | `serial.port` 고정 | CH340 호환보드는 `/dev/ttyUSB0`, USB 를 다시 꽂으면 번호가 바뀔 수 있다 | `serial.port: auto` (ttyACM*/ttyUSB* 자동 탐색, `/dev/serial/by-id` 우선) |
| P9 ✅ | 중간 | 펌웨어 / Pi | 배터리 저전압 경고·정지가 없다 (LiPo 과방전 위험) | Pi 가 FB 배터리 값이 임계(2S 기준 6.6 V) 아래로 5초 지속되면 경고 후 safe 감속. 임계값은 D4 에 따름 |
| P10 ✅ | 중간 | `pipeline.py` `_ctl_times` | 제어 시각 리스트가 무한히 커진다 (1시간 ≈ 21만 개, 수 MB). 1GB Pi 에서 장시간 켜두면 불리하다 | 최근 120초만 보관 (deque) |
| P11 ✅ | 낮음 | `collect_dataset.py` docstring | 존재하지 않는 `--drive` 옵션을 설명한다 | 설명 삭제 (또는 `manual_drive.py` 로 대체) |
| P12 ✅ | 낮음 | `config.yaml` | `camera.backend`, `camera.timestamp_clock` 은 어디에서도 읽지 않는다 | 삭제 또는 "설명용" 명시 |
| P13 ✅ | 낮음 | 펌웨어 `F_BRAKE` | Pi 프로토콜에 정의돼 있으나 펌웨어가 무시한다 | 문서에 "예약됨" 명시 |
| P14 ✅ | 낮음 | 클래스 이름 | 요청한 `light_red/…` 와 코드의 `red_light/…` 가 다르다 | D6 결정에 따라 통일 (alias 로 둘 다 허용 가능) |
| P15 ✅ | 낮음 | `train_imx500.py` | `--imgsz` 기본 640, README 예시는 320. 공식 문서 권장값과 대조 필요 | 공식 문서 기본 640 유지(IMX500 메모리 7.17/8 MB), 기본 모델 yolo11n.pt, `--verify` 추가, val 300장 미만 경고 |
| P16 ✅ | 낮음 | 주석/README | YOLO IMX export 의 4번째 출력을 'NMS 인덱스'로 설명 | Ultralytics 소스 확인: `n_valid`(유효 개수, (1,1)). 파서 동작은 원래 맞았고 주석·테스트만 고침 |
| P17 ✅ | 낮음 | `racer/camera.py` | 새 모델 첫 업로드에 수 분 걸리는데 진행 표시가 없음 | 공식 예제처럼 `imx500.show_network_fw_progress_bar()` 호출, inference_rate 안내 |

**문제 아님으로 확인한 것:**
- Pi ↔ 아두이노 패킷 형식, 단위(cm/s ↔ mm/s ×10), CRC: 일치 (테스트로 검증).
- 서보 한계: Pi 1100~1900 ⊂ 펌웨어 1000~2000. 일치.
- Uno 핀 충돌: Servo 라이브러리가 Timer1 을 써서 D9/D10 의 analogWrite 가 막히지만, 모터 PWM 은 D5/D6(Timer0)라 충돌하지 않는다. D11(Timer2 PWM)은 IN3 디지털 출력으로만 쓴다.
- 기본 COCO 라벨(`models/coco_labels.txt`)은 공식 `imx500-models` 저장소의 라벨과 한 줄씩 일치 (person=0, traffic light=9, stop sign=12).
- TODO/FIXME 주석: 0건.

**하드웨어 없이 검증할 수 없는 부분 (실기 확인 필요):** Pi 5 에서의 실제 e2e(센서 readout 포함), IMX500 추론 주기, 1 Mbps USB 안정성(보드별), 키트 모터 드라이버 실제 배선, 좌우 모터 회전 방향, 유효 윤거·피드포워드 `KV/KS`, 엔코더 없는 정지 정확도(±5 cm 목표), 실제 트랙 조명에서의 차선 임계값, arduino-cli 설치/업로드, Trixie 의 스왑 방식.
