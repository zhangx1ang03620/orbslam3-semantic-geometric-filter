#!/usr/bin/env python3
"""把录制按时间抽帧拼成缩略图，用来读出两次停靠和椅子开始移动的时间。

用法：car_contact.py <录制目录> [--every 1.0] [--out contact.jpg]
"""
import argparse
from pathlib import Path

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recording", type=Path)
    ap.add_argument("--every", type=float, default=1.0)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    rows = [l.split() for l in (args.recording / "rgb.txt").read_text().splitlines()[3:] if l.strip()]
    t0, tiles, nxt, prev = float(rows[0][0]), [], 0.0, None
    for stamp, name in rows:
        s = float(stamp) - t0
        if s < nxt:
            continue
        img = cv2.imread(str(args.recording / name))
        small = cv2.resize(img, (240, 180))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(float)
        change = np.abs(gray - prev).mean() if prev is not None else 0.0
        prev, nxt = gray, nxt + args.every
        cv2.putText(small, f"{s:5.1f}s d={change:4.1f}", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 255), 1, cv2.LINE_AA)
        tiles.append(small)
    cols = 6
    tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % cols)
    sheet = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
    out = args.out or args.recording / "contact.jpg"
    cv2.imwrite(str(out), sheet)
    print("已写出", out)


if __name__ == "__main__":
    main()
