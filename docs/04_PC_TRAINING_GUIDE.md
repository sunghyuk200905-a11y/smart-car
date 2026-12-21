# 04. PC 학습 가이드 (커스텀 IMX500 모델: 신호등 색 · 표지판)

> 목표: `person, light_red, light_yellow, light_green, stop, slow, left, right` 8개 클래스를 IMX500 위에서 직접 검출하는 모델을 만든다.
> **필수 아님.** 기본 COCO 모델만으로도 사람·정지 표지판·신호등(색은 HSV 판정)은 동작한다. `slow/left/right` 표지판이 대회에 있으면 이 문서가 필요하다.
> 이전 문서: [03 라즈베리파이](03_RASPBERRYPI_GUIDE.md) (이 문서의 결과는 03 가이드 **10단계**에서 사용)
> 표기: **[PC]** = 학습용 PC(Linux / WSL2) 터미널, **[Colab]** = Google Colab 셀 (명령 앞에 `!`), **[Pi]** = 라즈베리파이.

> 출처: Ultralytics "Sony IMX500 Export" 문서와 `ultralytics/utils/export/imx.py` 원문(GitHub, 2026-12)을 대조했다. 이 저장소를 만든 환경에는 GPU 가 없어 **학습 전체는 실행해 보지 않았다** (x86 CPU 에서 소형 모델 export 까지 확인). "실기 확인 필요" 표시 참고.

---

## ⚠️ 결정 필요 사항 (이 문서에 영향을 주는 것)

| # | 질문 | 이 문서의 가정 |
|---|---|---|
| D10 ✅/❓ | PC 운영체제 (Windows 확정) / NVIDIA GPU 유무 (미확인) | **Colab**(무료 GPU) 권장, GPU 가 있으면 WSL2 |
| D7 | 대회에 나오는 표지판·신호등의 실제 모양 (사진) | 위 8개 클래스. 다른 표지판이 있으면 `config.yaml perception.labels` 와 `signs` 에 추가 |

---

## IMX500 export 의 제약 (공식 문서 기준)

| 항목 | 값 |
|---|---|
| 운영체제 | **Linux 만** (Windows → WSL2 또는 Colab) |
| Python | **3.10 ~ 3.12** |
| Java | **17 이상** (변환기가 사용) |
| 지원 모델 | **YOLO11n, YOLOv8n** (n 크기만) — 기본값 `yolo11n.pt` |
| 양자화 | **INT8 만**. 캘리브레이션 이미지 = 데이터셋의 val 분할 (**300장 이상 권장**) |
| 입력 크기 | 기본 640 (IMX500 메모리 8 MB 중 약 7.2 MB 사용). 704 까지 가능, 1280 은 실패 |
| 결과물 | `packerOut.zip` (Pi 에서 `.rpk` 로 패키징), `labels.txt`, `model_imx.onnx`(PC 검증용) |
| 고정되는 값 | `conf`(0.25), `iou`(0.5), `max_det`(500) 이 모델 안 NMS 에 들어간다 |

---

## 1단계. 학습 환경 준비

**목적:** export 제약(Linux, Python 3.10~3.12, Java 17+)을 만족하는 환경을 만든다.

**실행 명령어:** 아래 셋 중 하나.

**(A) Google Colab — Windows, GPU 없음 (권장)**
1. https://colab.research.google.com → 새 노트북 → **런타임 → 런타임 유형 변경 → GPU**.
2. 셀에서:
```bash
!python --version
```
→ `Python 3.10`~`3.12` 여야 한다 (Colab 버전이 3.13 이상이면 (B) 사용, **실기 확인 필요**).
```bash
!apt-get -qq install -y openjdk-17-jre-headless
```
```bash
!python -m pip install -U pip
```
```bash
!pip install "torch>=2.9,<2.12" torchvision ultralytics pyyaml "model-compression-toolkit>=2.4.1" "edge-mdt-cl~=1.1.0" "edge-mdt-tpc>=1.2.0" "pydantic<2.12" "imx500-converter[pt]==3.19.2" "pulp<4"
```
3. 이 저장소를 ZIP 으로 올려 푼다 (왼쪽 파일 패널 → 업로드):
```bash
!unzip -q rc_racer.zip -d /content
```
```bash
%cd /content/rc_racer
```
   이후 단계의 `python3 …`, `unzip …` 명령은 Colab 에서 **앞에 `!` 를 붙여** 실행한다. Colab 은 세션이 끝나면 파일이 사라지므로 결과물(`models/racer_imx/`)은 바로 내려받는다.

**(B) WSL2 Ubuntu 24.04 — Windows, (NVIDIA GPU 가 있으면 더 좋음)**
[PC] PowerShell(관리자):
```bash
wsl --install -d Ubuntu-24.04
```
재부팅 후 Ubuntu 터미널에서:
```bash
sudo apt update && sudo apt install -y python3-venv python3-pip openjdk-21-jre-headless unzip
```
```bash
python3 -m venv ~/imx && source ~/imx/bin/activate
```
```bash
python -m pip install -U pip
```
```bash
pip install "torch>=2.9,<2.12" torchvision ultralytics pyyaml "model-compression-toolkit>=2.4.1" "edge-mdt-cl~=1.1.0" "edge-mdt-tpc>=1.2.0" "pydantic<2.12" "imx500-converter[pt]==3.19.2" "pulp<4"
```

**(C) Linux PC** — (B) 의 `sudo apt …` 부터 같다 (Debian 12 는 `openjdk-17-jre-headless`).

> `pip install -U pip` 를 먼저 하는 이유: pip 24.0~25.0 은 이 의존성 조합을 풀지 못하는 경우가 있다 (공식 문서). 버전 고정 이유: torch 2.12 이상이면 Sony 변환 패키지 설치가 실패한다 (이 저장소에서 확인한 조합).

**예상 결과:** 설치가 오류 없이 끝난다 (수 분).

✅ **확인 방법:**
```bash
python -c "import ultralytics, torch; print(ultralytics.__version__, torch.__version__)"
```
```bash
java -version
```
→ torch `2.9`~`2.11`, Java `17` 이상.

❌ **문제 해결:**
* `ResolutionImpossible` / 의존성 충돌 → pip 업그레이드를 했는지, 새 venv 에서 다시.
* `java: command not found` → Java 설치 줄을 다시 실행.

---

## 2단계. 이미지 수집 (Pi 카메라로, 실제 트랙에서)

**목적:** 실제 대회 카메라·조명·화각과 같은 이미지를 모은다 (인터넷 사진만 쓰면 실제 트랙에서 검출률이 떨어진다).

**실행 명령어:** [Pi] (`sudo systemctl stop rc_racer` 먼저)
```bash
cd ~/rc_racer && python3 tools/collect_dataset.py --seconds 120 --every 0.3
```
수집하는 동안 차를 손으로 밀며 표지판·신호등·사람(인형)과의 거리(30~300 cm), 각도(좌/정면/우), 조명을 바꾼다. 클래스별로 여러 번 반복한다.
[PC] 가져오기:
```bash
scp -r <user>@racer.local:~/rc_racer/datasets/raw ./raw
```

**예상 결과:** `datasets/raw/<시각>/img_00001.jpg …` (640×480 컬러, 변화가 없는 프레임은 자동으로 건너뜀).

✅ **확인 방법:** 클래스당 **150장 이상 (이상적으로 400장+)** 에 해당 물체가 보인다. 신호등은 빨강/노랑/초록 각각 따로 충분히, 꺼진 상태도. 물체 없는 배경 사진 약 10%.

❌ **문제 해결:** 카메라 busy → `sudo systemctl stop rc_racer`, 다른 `main.py` 종료.

---

## 3단계. Roboflow 라벨링

**목적:** 이미지마다 물체 위치(박스)와 클래스 이름을 표시한다.

**실행 명령어:** [PC] 웹 브라우저
1. https://roboflow.com 가입 → **New Project → Object Detection**.
2. `raw` 이미지 업로드.
3. 클래스 이름을 **정확히 이 철자로** 만든다: `person`, `light_red`, `light_yellow`, `light_green`, `stop`, `slow`, `left`, `right`.
4. 박스를 그린다 (물체에 딱 맞게, 가려진 부분은 보이는 만큼).
5. **Generate → 분할 Train/Valid** (예: 80/20). **Augmentation 에서 Flip(좌우 반전)을 넣지 않는다** — `left`/`right` 표지판 의미가 뒤바뀐다. 색조(Hue) 변경도 넣지 않는다 — 신호등 색이 섞인다.
6. **Export → Format: YOLOv8 (또는 YOLO11)** → ZIP 다운로드.

**예상 결과:** `racer.v1i.yolov8.zip` 같은 파일. 안에 `data.yaml`, `train/`, `valid/`.

✅ **확인 방법:** ZIP 안 `data.yaml` 의 `names` 에 8개 이름이 철자 그대로 있다 (순서는 알파벳순이어도 된다 — 4단계에서 맞춘다).

❌ **문제 해결:** 이름을 잘못 만들었다 (예: `red_light`) → Roboflow 에서 고치거나, 4단계에서 `--map red_light=light_red` 로 바꾼다.

---

## 4단계. 데이터 합치기 + 클래스 순서 맞추기

**목적:** Roboflow export(여러 개 가능)를 `datasets/racer` 하나로 합치고, 클래스 id 를 **`config.yaml perception.labels` 순서**로 바꾼다.
(Roboflow 는 이름을 알파벳순으로 번호를 매기므로 그대로 쓰면 `left` 가 0번이 되는 등 이름이 뒤바뀐다.)

**실행 명령어:** [PC] 또는 [Colab] (저장소 폴더에서)
```bash
unzip -q racer.v1i.yolov8.zip -d exports/v1
```
```bash
python3 tools/merge_dataset.py exports/v1 --out datasets/racer --clean
```
(export 가 여러 개면 `exports/v1 exports/v2 …` 를 이어서 적는다. 이름이 다르면 `--map 원래이름=light_red`)
```bash
python3 tools/train_imx500.py --data datasets/racer --check --no-export
```

**예상 결과:**
```
[0] exports/v1
    입력 클래스: ['left', 'light_green', 'light_red', 'light_yellow', 'person', 'right', 'slow', 'stop']
    → left:0→6, light_green:1→3, light_red:2→1, ...
→ datasets/racer: train 1200장, val 300장
...
classes: ['person', 'light_red', 'light_yellow', 'light_green', 'stop', 'slow', 'left', 'right']
  0 person         train   410  val  102
  ...
→ datasets/racer/racer_data.yaml
```

✅ **확인 방법:** `--check` 출력에 `데이터셋 오류를 먼저 고치세요` 가 없다. 클래스별 train ≥ 150, val ≥ 1, val 이미지 합계 300장 이상.

❌ **문제 해결:**
* `config 에 없는 클래스 (라벨 버림)` → 철자 확인 또는 `--map`.
* `경고: '…' 학습 라벨 …개 (< 150)` → 그 클래스 이미지를 더 모은다 (2단계).

---

## 5단계. 학습 + IMX500 export

**목적:** YOLO11n 을 우리 데이터로 학습하고, IMX500 용 INT8 모델(`packerOut.zip`)로 변환한다.

**실행 명령어:** [PC] 또는 [Colab]
```bash
python3 tools/train_imx500.py --data datasets/racer --epochs 120
```
(YOLOv8n 으로 하려면 `--model yolov8n.pt`. GPU 메모리가 부족하면 `--batch 8`)

이미 다른 곳에서 학습한 가중치만 변환:
```bash
python3 tools/train_imx500.py --data datasets/racer --export-only models/train/racer/weights/best.pt
```

> 학습 증강은 스크립트가 정한다: 좌우·상하 반전 끔, 색조 변경 끔, 밝기·채도 변화 켬.

**예상 결과:** (GPU 에서 수십 분~수 시간, **실기 확인 필요**) 마지막에
```
val mAP50 0.9xx  mAP50-95 0.7xx
  person         AP50 0.9xx
  ...
→ models/racer_imx
PC 에서 양자화 모델 검증(선택, 느림):
  python3 tools/train_imx500.py --data datasets/racer --verify models/train/racer/weights/best_imx_model
Pi 에서:
  sudo apt install -y imx500-tools
  imx500-package -i models/racer_imx/packerOut.zip -o models/racer_imx
config.yaml 변경:
  camera.imx500_model: models/racer_imx/network.rpk
  perception.model_preset: yolo_imx
  perception.labels_file: models/racer_imx/labels.txt
```

✅ **확인 방법:**
```bash
ls -l models/racer_imx/
```
→ `packerOut.zip`, `labels.txt`. `labels.txt` 는 config 순서 8줄 (`person` 부터).

❌ **문제 해결:**
* `IMX export 는 Python 3.10~3.12 필요` → 1단계 환경에서 실행 (스크립트가 학습 전에 미리 검사한다).
* export 중 Java 오류 → `java -version` 17 이상인지.
* mAP 가 낮은 클래스 → 그 클래스 데이터 추가, 라벨 품질 확인.

---

## 6단계. 양자화 모델 CPU 검증 (`model_imx.onnx`)

**목적:** INT8 로 바꾼 뒤에도 정확도가 크게 떨어지지 않았는지 Pi 에 올리기 전에 PC 에서 확인한다.

**실행 명령어:** [PC] 또는 [Colab]
```bash
python3 tools/train_imx500.py --data datasets/racer --verify models/train/racer/weights/best_imx_model
```

**예상 결과:** (CPU 라 이미지당 수 초, val 300장이면 10~20분)
```
[IMX 양자화 모델] val mAP50 0.9xx  mAP50-95 0.6xx  (학습 직후 값보다 0.05 이상 낮으면 캘리브레이션 이미지를 늘릴 것)
```

✅ **확인 방법:** 5단계의 학습 직후 mAP50 과 비교해 **0.05 이내**.

❌ **문제 해결:** 크게 떨어진다 → val 이미지를 늘리고(대회 조명 포함) `--export-only` 로 다시 변환.

---

## 7단계. Pi 로 보내기

**목적:** `packerOut.zip` 과 `labels.txt` 만 Pi 로 보낸다 (Pi 에는 이 두 파일만 필요).

**실행 명령어:** [PC] (Colab 이면 먼저 왼쪽 파일 패널에서 두 파일을 다운로드)
```bash
ssh <user>@racer.local mkdir -p rc_racer/models/racer_imx
```
```bash
scp models/racer_imx/packerOut.zip models/racer_imx/labels.txt <user>@racer.local:~/rc_racer/models/racer_imx/
```

**예상 결과:** 두 파일 전송 (약 2~3 MB).

✅ **확인 방법:** [Pi] `ls ~/rc_racer/models/racer_imx/` → `labels.txt  packerOut.zip`.

❌ **문제 해결:** Windows 에서 `scp` 가 없다 → PowerShell 최신 버전(OpenSSH 클라이언트 기본 포함) 사용, 또는 WinSCP.

### 여기까지 성공하면 → [03 가이드 10단계](03_RASPBERRYPI_GUIDE.md#10단계-커스텀-모델-패키징-packeroutzip--networkrpk) 에서 `.rpk` 패키징
