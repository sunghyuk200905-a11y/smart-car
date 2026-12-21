#!/usr/bin/env python3
"""YOLO 형식 데이터셋(Roboflow 등에서 export) 여러 개를 하나로 합치고, 클래스 id 를 config 순서로 바꾼다.

왜 필요한가: Roboflow 는 export 할 때 클래스 이름을 알파벳순으로 정렬해 id 를 매긴다
(예: left=0, light_green=1, …). 우리 코드는 config.yaml perception.labels 순서
(person=0, light_red=1, …)를 쓰므로, 그대로 학습하면 이름이 뒤바뀐다. 이 도구가 이름 기준으로 맞춘다.

  python3 tools/merge_dataset.py ~/Downloads/racer.v1i.yolov8 ~/Downloads/racer.v2i.yolov8 --out datasets/racer
  python3 tools/merge_dataset.py EXPORT --out datasets/racer --val 0.2   # val 폴더가 없을 때 비율로 나눔
  python3 tools/merge_dataset.py EXPORT --out datasets/racer --map traffic_red=light_red --map stop_sign=stop

입력 폴더 구조 (Roboflow "YOLOv8"/"YOLO11" export 그대로):
  EXPORT/data.yaml                 (names: [...] 또는 {0: ...})
  EXPORT/{train,valid,val,test}/images/*.jpg , EXPORT/{...}/labels/*.txt
  (또는 EXPORT/images/{train,val}/, EXPORT/labels/{train,val}/ 구조도 인식)
출력:  OUT/images/{train,val}/  OUT/labels/{train,val}/   → tools/train_imx500.py --data OUT
test 분할은 val 에 합친다. 파일 이름 앞에 입력 번호를 붙여 충돌을 막는다.
"""
from __future__ import annotations

import argparse
import glob
import hashlib
import os
import shutil
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from racer.config import load_config  # noqa: E402
from tools.train_imx500 import IMG_EXT, class_names  # noqa: E402

SPLIT_ALIASES = {"train": "train", "valid": "val", "val": "val", "test": "val"}


def find_splits(root):
    """→ [(split, images_dir, labels_dir)]"""
    out = []
    for name, split in SPLIT_ALIASES.items():
        for img, lab in ((os.path.join(root, name, "images"), os.path.join(root, name, "labels")),
                         (os.path.join(root, "images", name), os.path.join(root, "labels", name))):
            if os.path.isdir(img):
                out.append((split, img, lab))
    if not out and os.path.isdir(os.path.join(root, "images")):
        out.append((None, os.path.join(root, "images"), os.path.join(root, "labels")))
    return out


def read_names(root):
    p = os.path.join(root, "data.yaml")
    if not os.path.exists(p):
        raise SystemExit(f"{p} 없음 — export 폴더(data.yaml 이 있는 곳)를 지정하세요")
    with open(p) as f:
        names = yaml.safe_load(f).get("names")
    if isinstance(names, dict):
        names = [names[k] for k in sorted(names, key=int)]
    return list(names)


def is_val(path, frac):
    """파일 이름 해시로 결정 → 다시 실행해도 같은 분할."""
    h = int(hashlib.md5(os.path.basename(path).encode()).hexdigest()[:8], 16)
    return (h % 10000) / 10000.0 < frac


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("exports", nargs="+", help="YOLO export 폴더 (data.yaml 포함)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--val", type=float, default=0.2, help="val 분할이 없는 입력에서 val 로 보낼 비율")
    ap.add_argument("--map", action="append", default=[], metavar="SRC=DST", help="이름 바꾸기 (예: red=light_red)")
    ap.add_argument("--clean", action="store_true", help="OUT 을 비우고 시작")
    a = ap.parse_args()

    target = class_names(load_config())
    tid = {n: i for i, n in enumerate(target)}
    rename = dict(m.split("=", 1) for m in a.map)
    if a.clean and os.path.isdir(a.out):
        shutil.rmtree(a.out)
    for s in ("train", "val"):
        os.makedirs(os.path.join(a.out, "images", s), exist_ok=True)
        os.makedirs(os.path.join(a.out, "labels", s), exist_ok=True)

    stats = {"train": 0, "val": 0}
    dropped = {}
    for k, root in enumerate(a.exports):
        src_names = read_names(root)
        remap = {}
        for i, n in enumerate(src_names):
            n2 = rename.get(n, n)
            if n2 in tid:
                remap[i] = tid[n2]
        missing = [n for n in src_names if rename.get(n, n) not in tid]
        print(f"[{k}] {root}\n    입력 클래스: {src_names}")
        print("    → " + ", ".join(f"{src_names[i]}:{i}→{j}" for i, j in remap.items()))
        if missing:
            print(f"    ! config 에 없는 클래스 (라벨 버림, --map 으로 이름을 맞출 수 있음): {missing}")
        splits = find_splits(root)
        if not splits:
            raise SystemExit(f"{root}: images 폴더를 찾지 못함")
        for split, img_dir, lab_dir in splits:
            for img in sorted(glob.glob(os.path.join(img_dir, "*"))):
                if not img.lower().endswith(IMG_EXT):
                    continue
                sp = split or ("val" if is_val(img, a.val) else "train")
                base = f"d{k}_{os.path.basename(img)}"
                stem = os.path.splitext(base)[0]
                lines = []
                lab = os.path.join(lab_dir, os.path.splitext(os.path.basename(img))[0] + ".txt")
                if os.path.exists(lab):
                    with open(lab) as f:
                        for ln in f:
                            p = ln.split()
                            if len(p) != 5:
                                continue        # 세그멘테이션 폴리곤 등은 건너뜀
                            c = int(p[0])
                            if c in remap:
                                lines.append(" ".join([str(remap[c])] + p[1:]))
                            else:
                                nm = src_names[c] if c < len(src_names) else str(c)
                                dropped[nm] = dropped.get(nm, 0) + 1
                shutil.copy2(img, os.path.join(a.out, "images", sp, base))
                with open(os.path.join(a.out, "labels", sp, stem + ".txt"), "w") as f:
                    f.write("\n".join(lines) + ("\n" if lines else ""))
                stats[sp] += 1
    print(f"\n→ {a.out}: train {stats['train']}장, val {stats['val']}장")
    if dropped:
        print(f"  버린 라벨: {dropped}")
    print(f"다음: python3 tools/train_imx500.py --data {a.out} --check")
    return 0


if __name__ == "__main__":
    sys.exit(main())
