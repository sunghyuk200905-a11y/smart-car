# 05. 대회 당일 체크리스트

> 대회장에서 위에서부터 순서대로. 각 항목은 **목적 / 명령어 / 예상 결과 / ✅ 확인 / ❌ 문제 해결** 순.
> 표기: **[PC]** 노트북, **[Pi]** SSH 터미널. 이전 문서: [03 라즈베리파이](03_RASPBERRYPI_GUIDE.md)

---

## ⚠️ 결정 필요 사항 (이 문서에 영향을 주는 것)

| # | 질문 | 이 문서의 가정 |
|---|---|---|
| D7 | 대회 규칙: 정지 표지판 정지 시간, 정지선 앞 허용 거리, 재출발 조건, 출발 방식(버튼/신호) | 정지 2초 (`perception.signs.stop.hold_s`), 정지선 앞 3 cm (`control.stop.stopline_margin_cm`), 자동 시작 10초 대기 |
| D4 | 배터리 종류·개수 | 18650 2개 직렬, 예비 1세트 이상 |

---

## 출발 전날 / 가방 체크

- [ ] 충전된 모터 배터리 (18650) **2세트 이상**, 충전기
- [ ] Pi 전원 (5V 5A), 예비 USB-C 케이블, 아두이노 USB 케이블(데이터용) 예비
- [ ] 노트북 + 이 저장소 최신본, 휴대용 공유기 또는 휴대폰 핫스팟 (대회장 Wi-Fi 를 믿지 않는다 — Pi 의 Wi-Fi 설정에 미리 추가)
- [ ] 줄자, 각도계(휴대폰), 멀티미터, 드라이버, 케이블 타이, 절연 테이프, 받침대(바퀴 띄우기용)
- [ ] 로그 백업용 USB 메모리 또는 노트북 저장 공간

---

## 1. 배터리

**목적:** 전압이 떨어지면 속도가 느려지고(개루프) 정지 거리가 달라진다. 항상 같은 상태로 달린다.

**명령어:** 멀티미터 또는 [Pi] (분압 회로로 자동 측정):
```bash
cd ~/rc_racer && bash scripts/check_all.sh --fast
```

**예상 결과:** 18650 2개 직렬 만충 **8.2~8.4 V**. `check_all.sh` 에 `PASS  모터 배터리 8.20 V`. 주행 중 6.8 V 미만 5초 → 경고, 6.4 V 미만 5초 → 자동 정지 (`power.warn_v/stop_v`)

✅ **확인:** 7.6 V 이상에서 출발. 런 사이마다 재고, **7.2 V 이하면 교체**.

❌ **문제 해결:** 배터리마다 속도가 달라 보인다 → 엔코더가 없으면(D2) 정상. 보정(2번)은 **대회용 배터리 상태와 비슷할 때** 한다.

---

## 2. 캘리브레이션 재확인

**목적:** 운반 중 충격으로 카메라 각도가 바뀌었거나 바닥 재질이 달라 회전 특성이 바뀌었을 수 있다.

**명령어:** [Pi]
```bash
sudo systemctl stop rc_racer
```
```bash
python3 tools/capture.py --n 5 --every 1.0
```
```bash
python3 tools/lane_debug.py --images captures/<방금 폴더>
```
회전 특성 (대회 바닥에서, 공간이 허락하면):
```bash
python3 tools/calibrate_drive.py turn --speed 40 --ratio 0.3 --seconds 10
```
```bash
python3 tools/calibrate_drive.py fit
```

**예상 결과:** 측정 성공 90 % 이상, 직선 차선이 버드아이뷰에서 평행.

✅ **확인:**
- [ ] 카메라 높이·각도를 줄자/각도계로 재서 `config.yaml` 값과 같다 (`camera.height_cm`, `camera.pitch_deg`).
- [ ] 차선 폭 실측 = `lane.lane_width_cm`.
- [ ] 앞범퍼 위치 = `vehicle.rear_axle_to_front_bumper_cm` (정지 정확도 기준점).

❌ **문제 해결:** 바닥이 미끄러워 원 지름이 커졌다 → `fit` 이 `calib/drive_cal.yaml` 을 갱신하므로 그대로 쓰면 된다. 이전 값으로 돌리려면 `calib/drive_samples.csv` 에서 오늘 줄을 지우고 `fit` 다시.

---

## 3. 조명에 맞춰 차선 임계값 다시 튜닝

**목적:** 대회장 조명(형광등 반사, 창가 햇빛, 그림자)은 연습장과 다르다. 차선 이진화 값이 가장 자주 바뀌는 설정이다.

**명령어:** [Pi]
```bash
python3 tools/lane_debug.py
```
[PC] 브라우저 `http://racer.local:8080` → 트랙 여러 위치(밝은 곳, 그림자, 반사)에 차를 놓으며:
`http://racer.local:8080/set?lane.adaptive_c=-12`
신호등 색 판정이 불안하면 (기본 COCO 모델 사용 시):
```bash
python3 tools/detect_demo.py --seconds 30 --save 5
```

**예상 결과:** 모든 위치에서 버드아이뷰에 테이프만 흰색.

✅ **확인:** 찾은 값을 `config.yaml` 의 `lane.adaptive_c` / `lane.adaptive_block` 에 적고 저장. 신호등이 HSV 판정이면 `perception.traffic_light.hsv` 의 `min_s`, `min_v` 확인.

❌ **문제 해결:**
| 증상 | 조치 |
|---|---|
| 반사광이 차선으로 잡힘 | `adaptive_c` 더 음수, 카메라 각도를 반사 방향에서 살짝 틀기 |
| 그림자 경계가 차선으로 잡힘 | `adaptive_block` ↑ |
| 신호등 색이 안 잡힘 | `perception.traffic_light.hsv.min_v` ↓ (어두운 신호등), `min_s` ↓ |

---

## 4. safe / race 프로파일 선택

**목적:** 완주가 우선인지 기록이 우선인지에 따라 프로파일을 고른다.

| 프로파일 | 특징 | 언제 |
|---|---|---|
| `safe` | 가속·코너 속도 낮음 (`a_lat_max 180`, `a_accel 120`), look-ahead 길게 | 첫 런, 트랙이 낯설 때, 미끄러운 바닥 |
| `race` | 가속·코너 공격적 (`a_lat_max 380`, `a_accel 300`) | safe 로 완주한 뒤 |

(키트는 `vehicle.max_speed_cms`(기본 80, 보정 후 실측값)가 상한이라 최고속도는 같고, 코너·가속이 다르다)

**명령어:** [Pi] 연습 런:
```bash
python3 main.py --mode safe --start-delay 5
```
```bash
python3 main.py --mode race --start-delay 5
```
한 값만 바꿔 보기 (파일 수정 없이):
```bash
python3 main.py --mode race --start-delay 5 --set control.speed.a_lat_max=300
```
대회 런에 쓸 프로파일을 서비스에 지정:
```bash
sudo systemctl edit rc_racer
```
```ini
[Service]
Environment=RACER_ARGS=--mode race --start-delay 5
```

**예상 결과:** 연습 런 완주. 종료 시 `[racer] log: runs/…`.

✅ **확인:**
```bash
python3 tools/analyze_run.py runs/<방금 폴더>
```
→ 횡오차가 ±15 cm 안, 차선 소실 구간 없음.

❌ **문제 해결:** race 에서 코너를 벗어난다 → `--set control.speed.a_lat_max=` 를 380 → 300 → 250 으로 낮춰 가며 확인 후 `config.yaml` `profiles.race` 에 반영.

---

## 5. 출발 직전 최종 점검

**목적:** 모든 하드웨어·소프트웨어가 정상인지 한 번에 확인한다.

**명령어:** [Pi]
```bash
bash scripts/check_all.sh
```

**예상 결과:** 마지막 줄 `PASS n / FAIL 0 / WARN …` 과 `점검 통과`.

✅ **확인:**
- [ ] `check_all.sh` FAIL 0
- [ ] `get_throttled=0x0` (전원 정상)
- [ ] 모터 배터리 만충, 스위치 OFF 상태로 출발선에 놓기
- [ ] 바퀴·카메라 고정 나사, 케이블 타이
- [ ] 서비스 상태: 자동 시작을 쓸 거면 `sudo systemctl enable rc_racer`, 손으로 시작할 거면 `disable`

❌ **문제 해결:** FAIL 항목의 메시지대로 ([03 가이드](03_RASPBERRYPI_GUIDE.md) 해당 단계의 ❌). 시간이 없으면 우선순위: 아두이노 > 카메라 > 성능.

---

## 6. 비상 정지 방법 (팀원 모두 숙지)

**목적:** 차가 트랙을 벗어나거나 사람·물체에 부딪히려 할 때 확실하게 멈춘다.

| 방법 | 동작 | 반응 시간 |
|---|---|---|
| **모터 배터리 스위치 OFF** | 모터 전원 차단 | 즉시 (가장 확실) |
| 차를 들어 올림 | 바퀴가 공회전 | 즉시 |
| [Pi] `sudo systemctl stop rc_racer` | 정지 명령 송신 후 종료 | 1초 이내 |
| 직접 실행 중이면 Ctrl+C | 정지 명령 송신 후 종료 | 1초 이내 |
| 아두이노 USB 분리 / Pi 다운 | 아두이노 failsafe: 명령이 0.25초 끊기면 정지 | 0.25초 |

✅ **확인:** 연습 런에서 한 번씩 실제로 해 본다 (특히 스위치 위치를 손이 기억하도록).

---

## 7. 런 사이

- [ ] 배터리 전압 (1번), 필요하면 교체
- [ ] `runs/` 의 방금 로그 확인: `python3 tools/analyze_run.py runs/<폴더>`
- [ ] 설정을 바꿨다면 무엇을 바꿨는지 메모 (어느 런에서 어떤 값이었는지) — `runs/<폴더>/meta.yaml` 에 그 런의 설정이 저장된다

---

## 8. 로그 백업

**목적:** 대회 기록·튜닝 근거를 남기고, SD 카드 공간을 확보한다.

**명령어:** [PC]
```bash
scp -r <user>@racer.local:~/rc_racer/runs ./runs_$(date +%Y%m%d)
```
(Windows PowerShell 이면 `./runs_backup` 처럼 이름을 직접 적는다)
보정 파일도 함께:
```bash
scp -r <user>@racer.local:~/rc_racer/calib ./calib_backup
```
백업 확인 후 [Pi] 공간 확보:
```bash
df -h ~
```
```bash
du -sh ~/rc_racer/runs/*
```

**예상 결과:** PC 에 `runs_YYYYMMDD/` 폴더.

✅ **확인:** PC 쪽 폴더에 각 런의 `log.csv`, `events.csv`, `meta.yaml` 이 있다.

❌ **문제 해결:** SD 카드가 가득 찼다 (`df` 사용률 95 % 이상) → 백업한 `runs/` 의 오래된 폴더 삭제 (`rm -r ~/rc_racer/runs/<폴더>`). `record_video` 를 켠 런(debug 프로파일)이 특히 크다.
