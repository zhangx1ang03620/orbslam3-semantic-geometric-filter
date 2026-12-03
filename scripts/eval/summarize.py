#!/usr/bin/env python3
"""汇总一次运行：建图数、跟踪正常帧、删除比例、ATE。输出一行 CSV。

列：config,sequence,run,exit,maps,frames,tracked_ok,kf_matched,ate_rmse_m,scale,removed_pct,mean_track_ms
"""
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import ate  # noqa: E402


def summarize(cfg, seq, run, run_dir, gt):
    run_dir = Path(run_dir)
    exit_code = (run_dir / "exit.txt").read_text().strip().split("=")[1]
    log = (run_dir / "log.txt").read_text(errors="ignore")
    maps = log.count("New Map created")

    frames = ok = 0
    feats = removed = 0
    ms = []
    fcsv = run_dir / "frames.csv"
    if fcsv.exists():
        for r in csv.DictReader(open(fcsv)):
            frames += 1
            ok += r["state"] == "2"
            feats += int(r["features"])
            removed += int(r["removed"])
            ms.append(float(r["track_ms"]))

    matched, rmse, scale = 0, float("nan"), float("nan")
    traj = run_dir / "KeyFrameTrajectory.txt"
    if traj.exists() and traj.stat().st_size > 0:
        g, e = ate.associate(ate.load(gt), ate.load(traj))
        matched = len(e)
        if matched >= 3:
            rmse, scale = ate.ate_rmse(g, e)

    pct = 100.0 * removed / feats if feats else 0.0
    mean_ms = sum(ms) / len(ms) if ms else float("nan")
    return [cfg, seq, run, exit_code, maps, frames, ok, matched,
            f"{rmse:.4f}", f"{scale:.3f}", f"{pct:.1f}", f"{mean_ms:.1f}"]


if __name__ == "__main__":
    if len(sys.argv) != 6:
        raise SystemExit(__doc__)
    print(",".join(str(x) for x in summarize(*sys.argv[1:])))
