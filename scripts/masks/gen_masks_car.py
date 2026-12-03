"""给实车录制生成实例掩码（在 Colab 运行）。参数和公开序列完全一致。

用法：python gen_masks_car.py --input <放录制 zip 的目录> --output <掩码输出目录> --weights yolo26m-seg.pt
输入：<名字>.zip，内部是 <名字>/rgb/*.png 和 <名字>/rgb.txt
输出：<模型>__<名字>.zip，内部 masks/<模型>/<名字>/<时间戳>.png + instances.csv + meta.json
"""
import argparse
import csv
import json
import shutil
import tempfile
import zipfile
from pathlib import Path

import cv2
import numpy as np

CONF, IMGSZ, MAX_DET = 0.25, 640, 100
MOVABLE = {0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck", 56: "chair"}


def compose_mask(masks, confs, classes, shape):
    """N 个二值实例掩码合成编号图。置信度低的先画，重叠处由高的覆盖。"""
    out = np.zeros(shape, np.uint8)
    rows = []
    for k, i in enumerate(np.argsort(confs, kind="stable"), start=1):
        out[masks[i] > 0.5] = k
        rows.append((k, MOVABLE[int(classes[i])], float(confs[i])))
    return out, rows


def frame_list(rec):
    """按 rgb.txt 的顺序返回图像路径，缺图直接报错。"""
    lines = (rec / "rgb.txt").read_text().splitlines()[3:]
    frames = [rec / line.split()[1] for line in lines if line.strip()]
    missing = [p for p in frames if not p.is_file()]
    if missing or not frames:
        raise SystemExit(f"{rec.name}: 图像缺失 {len(missing)} 张，共 {len(frames)} 张")
    return frames


def process(model, model_name, version, zip_in, out_dir, previews=4):
    name = zip_in.stem
    zip_out = out_dir / f"{model_name}__{name}.zip"
    if zip_out.exists():
        print(f"[跳过] {zip_out.name} 已存在")
        return
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        with zipfile.ZipFile(zip_in) as z:
            z.extractall(tmp / "in")
        rec = tmp / "in" / name
        if not (rec / "rgb.txt").exists():
            raise SystemExit(f"{zip_in.name} 里没有 {name}/rgb.txt")
        frames = frame_list(rec)
        masks_dir = tmp / "out"
        masks_dir.mkdir()
        pick = set(np.linspace(0, len(frames) - 1, previews).astype(int).tolist())
        total = 0
        with open(masks_dir / "instances.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["frame", "instance_id", "class", "conf"])
            for n, path in enumerate(frames):
                img = cv2.imread(str(path))
                if img is None:
                    raise SystemExit(f"读不了图像 {path.name}")
                r = model.predict(img, classes=list(MOVABLE), conf=CONF, imgsz=IMGSZ,
                                  max_det=MAX_DET, retina_masks=True, verbose=False)[0]
                shape = img.shape[:2]
                if r.masks is None:
                    mask, rows = np.zeros(shape, np.uint8), []
                else:
                    data = r.masks.data.cpu().numpy()
                    if data.shape[1:] != shape:
                        raise SystemExit(f"掩码尺寸 {data.shape[1:]} 与原图 {shape} 不一致")
                    mask, rows = compose_mask(data, r.boxes.conf.cpu().numpy(),
                                              r.boxes.cls.cpu().numpy(), shape)
                if not cv2.imwrite(str(masks_dir / path.name), mask):
                    raise SystemExit(f"写不了掩码 {path.name}")
                for k, cls, conf in rows:
                    writer.writerow([path.stem, k, cls, f"{conf:.3f}"])
                total += len(rows)
                if n in pick:       # 叠加预览：红色为掩码
                    over = img.copy()
                    over[mask > 0] = (0.5 * over[mask > 0] + [0, 0, 127]).astype(np.uint8)
                    prev = out_dir / "preview" / f"{model_name}__{name}"
                    prev.mkdir(parents=True, exist_ok=True)
                    cv2.imwrite(str(prev / f"{n:05d}.jpg"), over)
        meta = {"model": model_name, "sequence": name, "frames": len(frames), "instances": total,
                "conf": CONF, "imgsz": IMGSZ, "max_det": MAX_DET, "ultralytics": version}
        (masks_dir / "meta.json").write_text(json.dumps(meta, indent=2))
        part = zip_out.with_suffix(".part")
        with zipfile.ZipFile(part, "w", zipfile.ZIP_DEFLATED) as z:
            for p in sorted(masks_dir.iterdir()):
                z.write(p, f"masks/{model_name}/{name}/{p.name}")
        part.replace(zip_out)
    print(f"[完成] {zip_out.name}: {len(frames)} 帧，{total} 个实例")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--weights", nargs="+", default=["yolo26m-seg.pt"])
    args = ap.parse_args()
    zips = sorted(args.input.glob("*.zip"))
    if not zips:
        raise SystemExit(f"{args.input} 里没有录制 zip")
    args.output.mkdir(parents=True, exist_ok=True)
    import ultralytics
    from ultralytics import YOLO
    for weights in args.weights:
        model = YOLO(weights)
        for cid, cname in MOVABLE.items():
            if model.names[cid] != cname:
                raise SystemExit(f"{weights} 的类别表和 COCO 不一致")
        for z in zips:
            process(model, Path(weights).stem, ultralytics.__version__, z, args.output)


if __name__ == "__main__":
    main()
