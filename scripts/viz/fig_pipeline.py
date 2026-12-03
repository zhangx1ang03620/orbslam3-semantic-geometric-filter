#!/usr/bin/env python3
"""Method overview drawn from real data of one frame (S3_run1, static chair).

  python3 fig_pipeline.py --recording <dir S3_run1> --masks <mask dir S3_run1> --dump <C4 feature dump S3_run1>
"""
import argparse
import csv
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

import render as R
from anim import KEPT, REMOVED, RESTORED, MapAnimator, camera_frame, overlay
from mapio import ASSETS, recording_index

PANE = (560, 420)
INK, MUTED, EDGE, BG = (24, 28, 36), (92, 99, 112), (214, 218, 226), (255, 255, 255)
MASK = (0, 200, 255)


def features(path, rows):
    img = camera_frame(path, (PANE[0] * 2, PANE[1] * 2))
    d = ImageDraw.Draw(img)
    s = img.width / 640
    for r in rows:
        x, y = float(r["x"]) * s, float(r["y"]) * s
        d.ellipse([x - 2.6, y - 2.6, x + 2.6, y + 2.6], outline=(120, 255, 140), width=2)
    return img.resize(PANE, Image.LANCZOS)


def masks(path, mask_path):
    img = camera_frame(path, PANE)
    m = np.asarray(Image.open(mask_path).resize(PANE, Image.NEAREST))
    alpha = Image.fromarray(((m > 0) * 140).astype(np.uint8))
    return Image.composite(Image.new("RGB", PANE, MASK), img, alpha)


def epipolar(path, rows, threshold=1.0, stretch=4.0):
    img = camera_frame(path, (PANE[0] * 2, PANE[1] * 2))
    img = Image.blend(img, Image.new("RGB", img.size, (0, 0, 0)), 0.35)
    d = ImageDraw.Draw(img)
    s = img.width / 640
    for r in rows:
        if int(r["label"]) == 0 or int(r["tracked"]) != 1 or float(r["epi_dist"]) < 0:
            continue
        x, y = float(r["x"]) * s, float(r["y"]) * s
        dx, dy = (float(r["ref_x"]) * s - x) * stretch, (float(r["ref_y"]) * s - y) * stretch
        colour = RESTORED if float(r["epi_dist"]) <= threshold else REMOVED
        d.line([x, y, x + dx, y + dy], fill=colour, width=3)
        d.ellipse([x - 4, y - 4, x + 4, y + 4], fill=colour)
    return img.resize(PANE, Image.LANCZOS)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--recording", type=Path, required=True)
    ap.add_argument("--masks", type=Path, required=True)
    ap.add_argument("--dump", type=Path, required=True)
    ap.add_argument("--time", type=float, default=50.0)
    args = ap.parse_args()
    times, paths = recording_index(args.recording)
    path = paths[int(np.searchsorted(times - times[0], args.time))]
    rows = list(csv.DictReader(open(args.dump / (path.stem + ".csv"))))
    filtered, counts = overlay(path, args.dump, PANE, "semgeo")
    anim = MapAnimator("S4_run1_semgeo", PANE[0], PANE[1], elevation=38, sweep=(-20, -20), classes=True)
    sparse, _ = anim.draw(anim.m["t"][-1], 10 ** 9, 0.0, radius=1.4)
    panels = [
        ("1  Monocular frame", "640x480 from the robot's USB camera", camera_frame(path, PANE)),
        ("2  ORB features", f"{len(rows)} keypoints after extraction", features(path, rows)),
        ("3  Instance masks (YOLO26-seg)", "classes that can move: person, chair, vehicles", masks(path, args.masks / path.name)),
        ("4  Epipolar re-check of masked points", "motion over 3 frames (drawn x4); blue: within 1 px",
         epipolar(path, rows)),
        ("5  Filtered features", f"kept {counts[0]}   removed {counts[1]}   restored {counts[2]}", filtered),
        ("6  ORB-SLAM3 sparse map", "orange: chair, green: person  (S4_run1, same filter)", sparse),
    ]
    gap, head, m = 64, 66, 30
    sheet = Image.new("RGB", (3 * PANE[0] + 2 * gap + 2 * m, 2 * (PANE[1] + head) + gap + 2 * m), BG)
    d = ImageDraw.Draw(sheet)
    pos = [(m + i * (PANE[0] + gap), m + j * (PANE[1] + head + gap)) for j in range(2) for i in range(3)]
    order = [pos[0], pos[1], pos[2], pos[5], pos[4], pos[3]]          # snake: right, down, left
    for (title, sub, img), (x, y) in zip(panels, order):
        R.label(sheet, (x, y), title, 28, INK)
        R.label(sheet, (x, y + 35), sub, 20, MUTED)
        sheet.paste(img, (x, y + head))
        d.rectangle([x - 1, y + head - 1, x + PANE[0], y + head + PANE[1]], outline=EDGE)

    def arrow(a, b):
        d.line([a, b], fill=MUTED, width=5)
        v = np.subtract(b, a) / np.linalg.norm(np.subtract(b, a))
        n = np.array([-v[1], v[0]])
        d.polygon([tuple(b + v * 10), tuple(b - v * 8 + n * 11), tuple(b - v * 8 - n * 11)], fill=MUTED)

    mid = head + PANE[1] // 2
    for a, b in [(0, 1), (1, 2)]:
        arrow((order[a][0] + PANE[0] + 14, order[a][1] + mid), (order[b][0] - 24, order[b][1] + mid))
    arrow((order[2][0] + PANE[0] // 2, order[2][1] + head + PANE[1] + 12), (order[3][0] + PANE[0] // 2, order[3][1] - 22))
    for a, b in [(3, 4), (4, 5)]:
        arrow((order[a][0] - 14, order[a][1] + mid), (order[b][0] + PANE[0] + 24, order[b][1] + mid))
    sheet.save(ASSETS / "pipeline.png", optimize=True)
    print("wrote", ASSETS / "pipeline.png", sheet.size)


if __name__ == "__main__":
    main()
