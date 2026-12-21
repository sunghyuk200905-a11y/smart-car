#!/usr/bin/env python3
"""IMX500 커스텀 검출 모델 학습 → IMX500 형식 export (PC/GPU 권장, Pi 에서 학습하지 말 것).

클래스 순서는 config.yaml perception.labels 의 id 순서를 그대로 사용 → 라벨 id 가 어긋날 일이 없다.

  # 0) PC(Linux 또는 WSL2/Colab):  Python 3.10~3.12 (IMX export 제약) + Java 17+
  #     (Ubuntu 24.04/Debian 13: sudo apt install openjdk-21-jre-headless,  Debian 12: openjdk-17-jre-headless)
  #     python3 -m pip install -U pip     ← pip 24.0~25.0 은 의존성 해석에 실패할 수 있어 먼저 업그레이드
  #     검증된 조합 (2026-12, x86 CPU 에서 실제 export 성공, 320px 모델 약 3분):
  #       pip install "torch>=2.9,<2.12" torchvision ultralytics pyyaml \
  #           "model-compression-toolkit>=2.4.1" "edge-mdt-cl~=1.1.0" "edge-mdt-tpc>=1.2.0" \
  #           "pydantic<2.12" "imx500-converter[pt]==3.19.2" "pulp<4"
  #     (torch 2.12+ 이면 ultralytics 가 sony 패키지 설치에 실패한다 → 위처럼 미리 고정)
  # 1) 데이터 검사만:
  python3 tools/train_imx500.py --data datasets/racer --check
  # 2) 학습 + export:
  python3 tools/train_imx500.py --data datasets/racer --epochs 120
     → models/racer_imx/  (packerOut.zip, labels.txt)
     (export 의 INT8 캘리브레이션은 val 이미지를 사용 → val 300장 이상 권장)
  # 2'') export 된 모델(model_imx.onnx)을 PC CPU 로 검증 (느림, 이미지당 수 초):
  python3 tools/train_imx500.py --data datasets/racer --verify models/train/racer/weights/best_imx_model
  # 2') 다른 곳에서 학습한 가중치만 export:
  python3 tools/train_imx500.py --data datasets/racer --export-only runs/.../best.pt
  # 3) Pi 로 복사 후 패키징:
  imx500-package -i models/racer_imx/packerOut.zip -o models/racer_imx
     → models/racer_imx/network.rpk     (스크립트가 마지막에 config 변경할 줄을 출력)

데이터 구조 (YOLO 형식):  datasets/racer/images/{train,val}/*.jpg, labels/{train,val}/*.txt
"""
from __future__ import annotations

import argparse
import glob
import os
import shutil
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.config import ROOT, load_config  # noqa: E402

IMG_EXT = (".jpg", ".jpeg", ".png", ".bmp")
MIN_PER_CLASS = 150


def class_names(cfg):
    labels = {int(k): v for k, v in cfg["perception"]["labels"].items()}
    ids = sorted(labels)
    if ids != list(range(len(ids))):
        raise SystemExit(f"perception.labels id 는 0..N-1 연속이어야 함: {ids}")
    return [labels[i] for i in ids]


def check_dataset(root, names):
    """구조·라벨 범위·클래스별 개수 검사. (문제 목록, 통계) 반환."""
    problems, stats = [], {}
    counts = {s: [0] * len(names) for s in ("train", "val")}
    for split in ("train", "val"):
        imgs = [p for p in glob.glob(os.path.join(root, "images", split, "*")) if p.lower().endswith(IMG_EXT)]
        stats[f"{split}_images"] = len(imgs)
        if not imgs:
            problems.append(f"images/{split} 에 이미지 없음")
        empty = 0
        for p in imgs:
            lab = os.path.join(root, "labels", split, os.path.splitext(os.path.basename(p))[0] + ".txt")
            if not os.path.exists(lab):
                empty += 1
                continue
            with open(lab) as f:
                lines = [ln.split() for ln in f if ln.strip()]
            if not lines:
                empty += 1
            for ln in lines:
                if len(ln) != 5:
                    problems.append(f"{lab}: 형식 오류 '{' '.join(ln)}'")
                    continue
                c = int(ln[0])
                if not 0 <= c < len(names):
                    problems.append(f"{lab}: 클래스 id {c} 범위 밖 (0..{len(names) - 1})")
                    continue
                if not all(0.0 <= float(v) <= 1.0 for v in ln[1:]):
                    problems.append(f"{lab}: 좌표가 0~1 정규화가 아님")
                counts[split][c] += 1
        stats[f"{split}_background"] = empty
    stats["counts"] = counts
    for i, n in enumerate(names):
        if counts["train"][i] < MIN_PER_CLASS:
            problems.append(f"경고: '{n}' 학습 라벨 {counts['train'][i]}개 (< {MIN_PER_CLASS}) → 검출률 낮을 수 있음")
        if counts["val"][i] == 0:
            problems.append(f"경고: '{n}' 검증 라벨 0개 → mAP 로 판단 불가")
    return problems, stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="YOLO 데이터셋 루트")
    ap.add_argument("--check", action="store_true", help="데이터 검사만")
    ap.add_argument("--model", default="yolo11n.pt", help="IMX500 export 지원: yolo11n.pt / yolov8n.pt (n 크기만)")
    ap.add_argument("--epochs", type=int, default=120)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default=None)
    ap.add_argument("--out", default=os.path.join(ROOT, "models", "racer_imx"))
    ap.add_argument("--no-export", action="store_true")
    ap.add_argument("--export-only", default=None, metavar="WEIGHTS", help="학습 생략, 이 가중치만 IMX export")
    ap.add_argument("--verify", default=None, metavar="IMX_DIR",
                    help="export 결과 폴더(*_imx_model)를 PC CPU 로 val 평가만 (학습/export 생략)")
    a = ap.parse_args()
    if a.verify:
        a.no_export = True
    if not a.no_export and not (3, 10) <= sys.version_info[:2] <= (3, 12):
        # 몇 시간 학습한 뒤 export 에서 실패하지 않도록 먼저 확인
        raise SystemExit(f"IMX export 는 Python 3.10~3.12 필요 (현재 {sys.version.split()[0]}). "
                         "python3.12 -m venv 로 환경을 만들거나 --no-export 로 학습만 하세요.")
    if not a.no_export:
        try:
            import torch
            tv = tuple(int(x) for x in torch.__version__.split("+")[0].split(".")[:2])
            if tv >= (2, 12):
                raise SystemExit(f"torch {torch.__version__}: IMX export 는 torch<2.12 필요 "
                                 "(sony 변환 패키지 의존성 충돌). 파일 상단의 pip 명령으로 환경을 고정하세요.")
        except ImportError:
            pass

    cfg = load_config()
    names = class_names(cfg)
    data_root = os.path.abspath(a.data)
    problems, st = check_dataset(data_root, names)
    print(f"classes: {names}")
    print(f"images train {st['train_images']} (배경 {st['train_background']}), val {st['val_images']}")
    for i, n in enumerate(names):
        print(f"  {i} {n:<14} train {st['counts']['train'][i]:>5}  val {st['counts']['val'][i]:>4}")
    for p in problems[:30]:
        print("  !", p)
    if any(not p.startswith("경고") for p in problems):
        raise SystemExit("데이터셋 오류를 먼저 고치세요")
    data_yaml = os.path.join(data_root, "racer_data.yaml")
    with open(data_yaml, "w") as f:
        yaml.safe_dump({"path": data_root, "train": "images/train", "val": "images/val",
                        "names": {i: n for i, n in enumerate(names)}}, f, allow_unicode=True)
    print(f"→ {data_yaml}")
    if a.check:
        return

    from ultralytics import YOLO
    if a.verify:
        # model_imx.onnx 를 CPU 로 실행 (양자화 후 정확도 확인용, 이미지당 수 초)
        m = YOLO(a.verify).val(data=data_yaml, imgsz=a.imgsz, batch=1, verbose=False)
        print(f"[IMX 양자화 모델] val mAP50 {m.box.map50:.3f}  mAP50-95 {m.box.map:.3f}"
              "  (학습 직후 값보다 0.05 이상 낮으면 캘리브레이션 이미지를 늘릴 것)")
        return
    if st["val_images"] < 300 and not a.no_export:
        print(f"  ! 경고: val 이미지 {st['val_images']}장 — IMX export 캘리브레이션은 300장 이상 권장")
    if a.export_only:
        export(a, YOLO, a.export_only, data_yaml, names)
        return
    model = YOLO(a.model)
    model.train(
        data=data_yaml, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=a.device,
        project=os.path.join(ROOT, "models", "train"), name="racer", exist_ok=True,
        # 증강 주의:
        fliplr=0.0,     # 좌우반전 금지: left ↔ right 표지판 의미가 뒤바뀜
        flipud=0.0,
        hsv_h=0.0,      # 색상 회전 금지: 빨강/노랑/초록 신호등 클래스가 섞임
        hsv_s=0.5, hsv_v=0.4,          # 밝기/채도 변화는 조명 강건성에 도움
        degrees=3.0, translate=0.1, scale=0.5, mosaic=1.0,
        patience=30,
    )
    best = os.path.join(ROOT, "models", "train", "racer", "weights", "best.pt")
    metrics = YOLO(best).val(data=data_yaml, imgsz=a.imgsz, verbose=False)
    print(f"val mAP50 {metrics.box.map50:.3f}  mAP50-95 {metrics.box.map:.3f}")
    for i, n in enumerate(names):
        try:
            print(f"  {n:<14} AP50 {metrics.box.ap50[i]:.3f}")
        except (IndexError, AttributeError):
            pass
    if a.no_export:
        return
    export(a, YOLO, best, data_yaml, names)


def export(a, YOLO, best, data_yaml, names):
    # IMX500 export: INT8 양자화(캘리브레이션 = data), NMS 포함 → 센서 안에서 후처리까지 끝남
    exported = YOLO(best).export(format="imx", data=data_yaml, imgsz=a.imgsz)
    os.makedirs(a.out, exist_ok=True)
    src_dir = exported if os.path.isdir(str(exported)) else os.path.dirname(str(exported))
    for fn in ("packerOut.zip", "labels.txt"):
        cand = glob.glob(os.path.join(src_dir, "**", fn), recursive=True)
        if cand:
            shutil.copy(cand[0], os.path.join(a.out, fn))
    with open(os.path.join(a.out, "labels.txt"), "w") as f:   # config 순서와 동일하게 덮어씀
        f.write("\n".join(names) + "\n")
    out_abs = os.path.abspath(a.out)
    # 프로젝트 안이면 config 에 넣기 좋은 상대경로, 밖이면 절대경로 (config 는 ROOT 기준으로 해석)
    rel = os.path.relpath(out_abs, ROOT) if out_abs.startswith(os.path.abspath(ROOT) + os.sep) else out_abs
    imx_dir = src_dir
    print(f"""
→ {a.out}
PC 에서 양자화 모델 검증(선택, 느림):
  python3 tools/train_imx500.py --data {a.data} --verify {imx_dir}
Pi 에서:
  sudo apt install -y imx500-tools
  imx500-package -i {rel}/packerOut.zip -o {rel}
config.yaml 변경:
  camera.imx500_model: {rel}/network.rpk
  perception.model_preset: yolo_imx
  perception.labels_file: {rel}/labels.txt
그 다음 tools/calibrate_distance.py collect 로 클래스별 거리표를 새 모델로 다시 만들 것 (박스 크기가 모델마다 다름).""")


if __name__ == "__main__":
    main()
