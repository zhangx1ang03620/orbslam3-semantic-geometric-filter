#!/usr/bin/env python3
"""Animations for the README and the demo video.

  python3 anim.py mapping  --recording <dir S1_run3>
  python3 anim.py filter   --recording <dir S4_run1> --masks-dump <feature dump dir>
  python3 anim.py demo     --recording <dir S4_run1> --masks-dump <feature dump dir> --out demo.mp4

The recordings are not part of the repository (see data/README.md). Feature dumps
are written by the filter itself when DYN_DUMP_DIR is set. Needs ffmpeg.
"""
import argparse
import csv
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance

import render as R
from mapio import ASSETS, MAPS, load, recording_index

KEPT, REMOVED, RESTORED = (225, 228, 235), (244, 114, 48), (51, 140, 237)
CHAIR, PERSON = (0.91, 0.45, 0.16), (0.16, 0.86, 0.66)


def camera_frame(path, size):
    img = Image.open(path).convert("RGB")
    return ImageEnhance.Brightness(img).enhance(1.15).resize(size, Image.LANCZOS)


def overlay(path, dump, size, mode):
    """Draw the filter decision on a frame. mode: 'sem' removes every masked feature,
    'semgeo' uses the recorded decision."""
    img = camera_frame(path, (size[0] * 2, size[1] * 2))
    d = ImageDraw.Draw(img)
    sx, sy = img.width / 640, img.height / 480
    counts = [0, 0, 0]
    f = dump / (path.stem + ".csv")
    if f.exists():
        rows = list(csv.DictReader(open(f)))
        for state in (0, 2, 1):                      # kept first, removed on top
            for r in rows:
                masked, removed = int(r["label"]) > 0, int(r["removed"]) == 1
                if mode == "sem":
                    s = 1 if masked else 0
                else:
                    s = 1 if removed else (2 if masked else 0)
                if s != state:
                    continue
                counts[s] += 1
                x, y = float(r["x"]) * sx, float(r["y"]) * sy
                if s == 0:
                    d.ellipse([x - 1.6, y - 1.6, x + 1.6, y + 1.6], fill=KEPT)
                elif s == 1:
                    d.line([x - 4, y - 4, x + 4, y + 4], fill=REMOVED, width=3)
                    d.line([x - 4, y + 4, x + 4, y - 4], fill=REMOVED, width=3)
                else:
                    d.ellipse([x - 5.5, y - 5.5, x + 5.5, y + 5.5], fill=RESTORED)
    return img.resize(size, Image.LANCZOS), counts


def legend(img, x, y, items, size=16):
    d = ImageDraw.Draw(img)
    for colour, text in items:
        d.ellipse([x, y + 3, x + 11, y + 14], fill=colour)
        R.label(img, (x + 17, y), text, size)
        x += 17 + int(d.textlength(text, font=R.font(size))) + 22


class MapAnimator:
    def __init__(self, name, width, height, elevation=31, sweep=(-34, -10), margin=0.84, classes=False):
        self.m = load(name)
        pts = np.vstack([self.m["xyz"], self.m["cam"]])
        self.lo, self.hi = np.percentile(pts, 1, axis=0) - 0.08, np.percentile(pts, 99, axis=0) + 0.08
        self.w, self.h, self.el, self.sweep = width, height, elevation, sweep
        self.target, self.dist, self.focal = R.fit_view(pts, sweep[0], elevation, width, height, margin,
                                                        azimuths=np.linspace(*sweep, 5))
        self.colours = self.m["rgb"].copy()
        self.size = np.ones(len(self.colours))
        if classes:
            cls = np.loadtxt(MAPS / name / "point_class.csv", skiprows=1).astype(int)[self.m["keep"]]
            for c, colour in ((1, CHAIR), (2, PERSON)):
                self.colours[cls == c] = colour
                self.size[cls == c] = 1.5

    def draw(self, stamp, frame_index, progress, radius=1.7):
        m = self.m
        az = self.sweep[0] + (self.sweep[1] - self.sweep[0]) * progress
        view = R.View(self.target, az, self.el, self.dist, self.w, self.h, self.focal, shift=(0, 14))
        img = R.canvas(view)
        R.grid(img, view, self.lo, self.hi, 0.1)
        sel = m["first"] <= frame_index
        img = R.cloud(img, view, m["xyz"][sel], self.colours[sel], radius, emphasis=self.size[sel])
        done = m["t"] <= stamp + 1e-3
        if done.sum() > 1:
            R.path(img, view, m["cam"][done])
            c, r = m["cam"][done][-1], m["rot"][done][-1]
            R.frustum(img, view, c, r, 0.035, R.CURRENT, 1.4, 255)
        return R.finish(img), int(sel.sum())


def encode(frames_dir, out, fps, width=None, stats="diff"):
    out = Path(out)
    src = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", str(frames_dir / "%05d.png")]
    if out.suffix == ".gif":
        scale = f"scale={width}:-1:flags=lanczos," if width else ""
        vf = f"{scale}split[a][b];[a]palettegen=max_colors=128:stats_mode={stats}[p];[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle"
        subprocess.run(src + ["-vf", vf, "-loop", "0", str(out)], check=True)
    else:
        subprocess.run(src + ["-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", "-movflags", "+faststart",
                              str(out)], check=True)
    print("wrote", out, f"{out.stat().st_size / 1e6:.1f} MB")


def mapping(args):
    times, paths = recording_index(args.recording)
    anim = MapAnimator("S1_run3", 620, 420)
    first = int(np.searchsorted(times, anim.m["t"][0]))
    picks = np.linspace(first, len(times) - 1, 72).astype(int)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        for k, i in enumerate(picks):
            right, n = anim.draw(times[i], i, k / (len(picks) - 1))
            img = Image.new("RGB", (1180, 420), (9, 10, 14))
            img.paste(camera_frame(paths[i], (560, 420)), (0, 0))
            img.paste(right, (560, 0))
            R.label(img, (12, 10), "robot camera", 18)
            R.label(img, (576, 10), f"ORB-SLAM3 sparse map   t = {times[i] - times[0]:5.1f} s   {n} points", 18)
            img.save(tmp / f"{k:05d}.png")
        encode(tmp, args.out or ASSETS / "mapping.gif", 9, 880)


def filtering(args):
    """C2 against C4 on the same frames: chair static, then pushed."""
    times, paths = recording_index(args.recording)
    rel = times - times[0]
    picks = np.concatenate([np.arange(np.searchsorted(rel, 18), np.searchsorted(rel, 24), 4),
                            np.arange(np.searchsorted(rel, 56), np.searchsorted(rel, 68), 4)])
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        for k, i in enumerate(picks):
            img = Image.new("RGB", (1126, 500), (9, 10, 14))
            for x, mode, title in ((0, "sem", "C2  semantic only"), (566, "semgeo", "C4  semantic + geometry")):
                pane, counts = overlay(paths[i], args.masks_dump, (560, 420), mode)
                img.paste(pane, (x, 38))
                R.label(img, (x + 10, 9), title, 19)
                R.label(img, (x + 340, 11), f"removed {counts[1]}   restored {counts[2]}", 15, R.MUTED)
            legend(img, 12, 470, [(KEPT, "kept"), (REMOVED, "removed"), (RESTORED, "restored by the geometric check")])
            state = "chair static" if rel[i] < 40 else "chair being pushed"
            R.label(img, (800, 470), f"S4_run1   t = {rel[i]:5.1f} s   {state}", 16, R.MUTED)
            img.save(tmp / f"{k:05d}.png")
        encode(tmp, args.out or ASSETS / "filtering.gif", 5, 820, "full")


def demo(args):
    times, paths = recording_index(args.recording)
    anim = MapAnimator("S4_run1_semgeo", 800, 676, elevation=38, sweep=(-32, -4), classes=True)
    picks = np.arange(0, len(times), 2)
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        for k, i in enumerate(picks):
            img = Image.new("RGB", (1280, 720), (9, 10, 14))
            for y, mode, title in ((0, "sem", "C2  semantic only"), (360, "semgeo", "C4  semantic + geometry")):
                pane, counts = overlay(paths[i], args.masks_dump, (480, 360), mode)
                img.paste(pane, (0, y))
                ImageDraw.Draw(img).rectangle([0, y, 480, y + 28], fill=(9, 10, 14))
                R.label(img, (10, y + 5), title, 17)
                R.label(img, (270, y + 7), f"removed {counts[1]}  restored {counts[2]}", 13, R.MUTED)
            right, n = anim.draw(times[i], i, k / (len(picks) - 1))
            img.paste(right, (480, 44))
            R.label(img, (498, 12), f"Sparse map built with C4    t = {times[i] - times[0]:5.1f} s    {n} points", 19)
            legend(img, 498, 690, [(KEPT, "kept"), (REMOVED, "removed"), (RESTORED, "restored")], 14)
            legend(img, 940, 690, [((232, 115, 41), "chair"), ((41, 219, 168), "person")], 14)
            img.save(tmp / f"{k:05d}.png")
            if k % 100 == 0:
                print(k, "/", len(picks), flush=True)
        encode(tmp, args.out or "demo.mp4", 11)           # every 2nd frame at 11 fps: about 2x real time


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["mapping", "filter", "demo"])
    ap.add_argument("--recording", type=Path, required=True)
    ap.add_argument("--masks-dump", type=Path)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    if not shutil.which("ffmpeg"):
        raise SystemExit("ffmpeg is required")
    if args.what != "mapping" and not (args.masks_dump and args.masks_dump.is_dir()):
        raise SystemExit("--masks-dump <directory> is required")
    {"mapping": mapping, "filter": filtering, "demo": demo}[args.what](args)


if __name__ == "__main__":
    main()
