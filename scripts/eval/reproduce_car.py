#!/usr/bin/env python3
"""Recompute every car-robot metric from the raw per-run logs and check it against
results/car/<recording>.csv. Needs numpy only. Usage: python3 reproduce_car.py"""
import csv
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAR = HERE.parents[1] / "results" / "car"


def main():
    bad = 0
    with tempfile.TemporaryDirectory() as tmp:
        with tarfile.open(CAR / "raw_runs.tar.xz") as tar:
            tar.extractall(tmp, **({"filter": "data"} if sys.version_info >= (3, 12) else {}))
        for w in csv.DictReader(open(CAR / "stop_windows.csv")):
            rec = w["recording"]
            cmd = [sys.executable, str(HERE / "car_report.py"), str(Path(tmp) / rec),
                   "--p1", w["p1_start"], w["p1_end"], "--p2", w["p2_start"], w["p2_end"]]
            if w["split"]:
                cmd += ["--split", w["split"]]
            subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
            new = (Path(tmp) / rec / "report.csv").read_text().splitlines()
            old = (CAR / f"{rec}.csv").read_text().splitlines()
            same = new == old
            bad += not same
            print(f"{rec}: {'identical' if same else 'DIFFERENT'} ({len(new) - 1} runs)")
    print("all tables reproduced" if not bad else f"{bad} recordings differ")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
