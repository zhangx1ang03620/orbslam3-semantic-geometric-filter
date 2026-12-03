#!/usr/bin/env python3
"""汇总一段实车录制的结果。只依赖 numpy。

用法：car_report.py <results_car/录制名> [--p1 起 止] [--p2 起 止] [--split 秒]
时间都是相对第一帧的秒数。
  --p1 / --p2  小车两次停在起点标记处的时间段；给了 --p1 才计算回访误差，--p2 默认最后 2 秒
  --split      S4 用：分别统计该时刻前后的静止特征保留率

回访误差 = 两次停靠处估计位置之差 / 两次之间的估计路程。单目尺度被约掉。
注意 SLAM 回到旧地点会重新使用旧地图点，所以它衡量的是地图前后一致性，不是纯里程计漂移。
"""
import argparse
import csv
from pathlib import Path

import numpy as np

CONFIGS = ["base", "sem", "geo", "semgeo"]
MIN_IN_WINDOW = 5


def read_trajectory(path, t0):
    """FrameTrajectory.txt：纳秒时间戳 + 位姿。返回相对秒数和位置。"""
    if not path.exists() or path.stat().st_size == 0:
        return np.empty(0), np.empty((0, 3))
    d = np.loadtxt(path, ndmin=2)
    order = np.argsort(d[:, 0])
    return d[order, 0] / 1e9 - t0, d[order, 1:4]


def revisit_error(t, p, w1, w2, step=0.5):
    """返回 (相对误差, 说明)。无法计算时误差为 nan。"""
    a, b = (t >= w1[0]) & (t <= w1[1]), (t >= w2[0]) & (t <= w2[1])
    if a.sum() < MIN_IN_WINDOW or b.sum() < MIN_IN_WINDOW:
        return float("nan"), "停靠时段没有跟踪到或不在同一张地图"
    p1, p2 = np.median(p[a], axis=0), np.median(p[b], axis=0)
    mid = (t > w1[1]) & (t < w2[0])
    if mid.sum() < 2:
        return float("nan"), "两次停靠之间没有轨迹"
    if np.diff(np.r_[w1[1], t[mid], w2[0]]).max() > 2.0:
        return float("nan"), "两次停靠之间轨迹中断超过 2 秒"
    # 按固定时间间隔取点算路程，避免逐帧抖动把路程累加大
    times = np.r_[t[mid][0], t[mid][-1], np.arange(t[mid][0], t[mid][-1], step)]
    times = np.unique(times)
    pts = np.column_stack([np.interp(times, t[mid], p[mid, k]) for k in range(3)])
    length = np.linalg.norm(np.diff(np.vstack([p1, pts, p2]), axis=0), axis=1).sum()
    if length <= 0:
        return float("nan"), "路程为零"
    return float(np.linalg.norm(p2 - p1) / length), ""


def retention(rows):
    """语义+几何模式下，掩码内特征被保留的比例。"""
    kept = sum(int(r["restored"]) for r in rows)
    total = kept + sum(int(r["removed"]) for r in rows)
    return kept / total if total else float("nan")


def one_run(run, cfg, t0, args):
    rows = list(csv.DictReader(open(run / "frames.csv"))) if (run / "frames.csv").exists() else []
    if not rows:
        return {"exit": "?", "frames": 0}
    rel = [float(r["timestamp"]) - t0 for r in rows]
    ok = [r["state"] == "2" for r in rows]
    feats = sum(int(r["features"]) for r in rows)
    out = {"exit": (run / "exit.txt").read_text().strip().split("=")[1],
           "frames": len(rows), "ok_pct": 100 * sum(ok) / len(rows),
           "init_s": next((s for s, good in zip(rel, ok) if good), float("nan")),
           "maps": (run / "log.txt").read_text(errors="ignore").count("New Map created"),
           "removed_pct": 100 * sum(int(r["removed"]) for r in rows) / feats if feats else 0.0,
           "ms": float(np.mean([float(r["track_ms"]) for r in rows]))}
    if cfg == "semgeo":
        out["static_kept_pct"] = 100 * retention(rows)
        if args.split is not None:
            out["kept_before_pct"] = 100 * retention([r for r, s in zip(rows, rel) if s < args.split])
            out["kept_after_pct"] = 100 * retention([r for r, s in zip(rows, rel) if s >= args.split])
    if args.p1:
        t, p = read_trajectory(run / "FrameTrajectory.txt", t0)
        w2 = args.p2 or (rel[-1] - 2.0, rel[-1])
        err, note = revisit_error(t, p, args.p1, w2)
        out["revisit_pct"], out["revisit_note"] = 100 * err, note
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results", type=Path)
    ap.add_argument("--p1", type=float, nargs=2)
    ap.add_argument("--p2", type=float, nargs=2)
    ap.add_argument("--split", type=float)
    args = ap.parse_args()
    t0 = float((args.results / "rgb.txt").read_text().splitlines()[3].split()[0])

    table = []
    for cfg in CONFIGS:
        for run in sorted((args.results / cfg).glob("run*"), key=lambda p: int(p.name[3:])):
            table.append({"config": cfg, "run": run.name[3:], **one_run(run, cfg, t0, args)})
    if not table:
        raise SystemExit("没有找到运行结果")
    keys = []
    for r in table:
        keys += [k for k in r if k not in keys]
    with open(args.results / "report.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows({k: (f"{v:.2f}" if isinstance(v, float) else v) for k, v in r.items()} for r in table)

    print(f"{args.results.name}：中位数（最小到最大）")
    for cfg in CONFIGS:
        g = [r for r in table if r["config"] == cfg]
        if not g:
            continue
        parts = [f"{cfg:7s} n={len(g)} 异常退出={sum(r['exit'] != '0' for r in g)}"]
        for k in ["ok_pct", "init_s", "maps", "removed_pct", "static_kept_pct", "kept_before_pct",
                  "kept_after_pct", "revisit_pct", "ms"]:
            v = [r[k] for r in g if k in r and not np.isnan(r[k])]
            if v:
                extra = f" 可算{len(v)}次" if k == "revisit_pct" else ""
                parts.append(f"{k}={np.median(v):.2f}({min(v):.2f}~{max(v):.2f}){extra}")
            elif k == "revisit_pct" and args.p1:
                parts.append("revisit_pct=无法计算")
        print("  ".join(parts))
    print("明细：", args.results / "report.csv")


if __name__ == "__main__":
    main()
