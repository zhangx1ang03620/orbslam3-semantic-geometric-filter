#!/usr/bin/env python3
"""核对并解压一批掩码 zip。通过的才放进 masks/<模型>/<序列>/。

检查：meta.json 的模型、序列、推理参数；PNG 数量等于 meta 的帧数；不同模型下同一序列帧数一致；
解压后再用 check_masks（OpenCV）逐张检查。
用法：validate_masks.py <zip目录> <掩码根目录> <check_masks 可执行文件> [rgb 数据根目录]
"""
import collections
import json
import re
import subprocess
import sys
import zipfile
from pathlib import Path

EXPECT = {"conf": 0.25, "imgsz": 640, "max_det": 100, "ultralytics": "8.4.224"}
NAME = re.compile(r"^(?P<model>[A-Za-z0-9.\-]+)__(?P<seq>[A-Za-z0-9_]+)\.zip$")


def inspect(zpath):
    m = NAME.match(zpath.name)
    if not m:
        return None, ["文件名格式不对"]
    model, seq = m["model"], m["seq"]
    problems = []
    with zipfile.ZipFile(zpath) as z:
        if z.testzip():
            return None, ["zip 损坏"]
        names = z.namelist()
        prefix = f"masks/{model}/{seq}/"
        stray = [n for n in names if not n.startswith(prefix) or ".." in Path(n).parts]
        if stray:
            problems.append(f"路径不在 {prefix} 下：{stray[:2]}")
        metas = [n for n in names if n == prefix + "meta.json"]
        if not metas:
            return None, problems + ["缺 meta.json"]
        meta = json.loads(z.read(metas[0]))
        n_png = sum(n.endswith(".png") for n in names)
    if meta.get("model") != model or meta.get("sequence") != seq:
        problems.append(f"meta 与文件名不符：{meta.get('model')} / {meta.get('sequence')}")
    for k, v in EXPECT.items():
        if meta.get(k) != v:
            problems.append(f"{k}={meta.get(k)}，约定为 {v}")
    if n_png != meta.get("frames"):
        problems.append(f"PNG {n_png} 张，meta 写 {meta.get('frames')} 帧")
    return {"model": model, "seq": seq, "frames": meta.get("frames"), "instances": meta.get("instances")}, problems


def main(zdir, root, checker, rgb_root=None):
    zdir, root = Path(zdir), Path(root)
    infos, bad = [], collections.defaultdict(list)
    for z in sorted(zdir.glob("*.zip")):
        info, problems = inspect(z)
        if problems:
            bad[z.name] += problems
        if info:
            infos.append(info)

    frames = collections.defaultdict(set)
    for i in infos:
        frames[i["seq"]].add(i["frames"])
    for seq, s in frames.items():
        if len(s) > 1:
            for i in infos:
                if i["seq"] == seq:
                    bad[f"{i['model']}__{seq}.zip"].append(f"同一序列各模型帧数不一致：{sorted(s)}")

    ok = 0
    for i in infos:
        name = f"{i['model']}__{i['seq']}.zip"
        if name in bad:
            continue
        dest = root / i["model"] / i["seq"]
        if not dest.exists():
            with zipfile.ZipFile(zdir / name) as z:
                z.extractall(root.parent / "_extract_tmp")
            (root / i["model"]).mkdir(parents=True, exist_ok=True)
            (root.parent / "_extract_tmp" / "masks" / i["model"] / i["seq"]).rename(dest)
        cmd = [checker, str(dest)]
        rgb = Path(rgb_root or "") / i["seq"] / "rgb"
        if rgb_root and rgb.is_dir():
            cmd.append(str(rgb))
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            bad[name].append("逐张检查未通过：" + (r.stderr or r.stdout).strip()[:200])
        else:
            ok += 1

    by_model = collections.Counter(i["model"] for i in infos)
    print("模型 zip 数：", dict(by_model))
    print("序列数：", len(frames), "| 各序列帧数：", {s: sorted(v)[0] for s, v in sorted(frames.items())})
    print(f"通过 {ok} / {len(infos)}，有问题 {len(bad)}")
    for n, p in sorted(bad.items()):
        print(" ", n, "->", "; ".join(p))
    return 1 if bad else 0


if __name__ == "__main__":
    if len(sys.argv) not in (4, 5):
        raise SystemExit(__doc__)
    sys.exit(main(*sys.argv[1:]))
