#!/usr/bin/env python3
"""Point cloud figures from results/maps. Usage: python3 fig_maps.py [hero|views|compare]"""
import sys

import numpy as np
from PIL import Image, ImageDraw

import render as R
from mapio import ASSETS, MAPS, brighten, fit_ground, load, raw

CHAIR, PERSON, OTHER = (0.91, 0.45, 0.16), (0.16, 0.86, 0.66), (0.42, 0.45, 0.52)


def scene(m, view, lo, hi, upto=None, radius=1.9, keyframe_every=2, colours=None, emphasis=None):
    img = R.canvas(view)
    R.grid(img, view, lo, hi, 0.1)
    sel = np.ones(len(m["xyz"]), bool) if upto is None else m["first"] <= upto
    img = R.cloud(img, view, m["xyz"][sel], (m["rgb"] if colours is None else colours)[sel], radius,
                  emphasis=None if emphasis is None else emphasis[sel])
    R.path(img, view, m["cam"])
    for c, r in zip(m["kf"][::keyframe_every], m["kfrot"][::keyframe_every]):
        R.frustum(img, view, c, r)
    return img


def title_band(img, height):
    """Fade the top of a panel to the background so that points never run into the title."""
    top = img.getpixel((0, 0))
    ramp = np.clip((height - np.arange(height)) / (0.35 * height), 0, 1) * 245
    alpha = Image.fromarray(np.repeat(ramp[:, None], img.width, axis=1).astype(np.uint8))
    img.paste(Image.new("RGB", (img.width, height), top[:3]), (0, 0), alpha)


def bounds(m):
    pts = np.vstack([m["xyz"], m["cam"]])
    return np.percentile(pts, 1, axis=0) - 0.08, np.percentile(pts, 99, axis=0) + 0.08, pts


def hero(name="S1_run3"):
    m = load(name)
    lo, hi, pts = bounds(m)
    w, h = 1600, 900
    target, dist, focal = R.fit_view(pts, -24, 31, w, h, 0.84)
    view = R.View(target, -24, 31, dist, w, h, focal, shift=(0, 28))
    img = R.finish(scene(m, view, lo, hi, radius=2.1))
    title_band(img, 124)
    R.label(img, (34, 26), "Sparse map built by ORB-SLAM3 from the robot's monocular camera", 30)
    R.label(img, (34, 66), f"{name}  ·  {len(m['xyz'])} map points  ·  {len(m['kf'])} keyframes  ·  arbitrary scale", 20, R.MUTED)
    R.label(img, (34, h - 38), "point colours sampled from the video (brightened)    yellow: camera path    blue: keyframes", 17, R.MUTED)
    img.save(ASSETS / "map_hero.png", optimize=True)


def views(name="S1_run3"):
    m = load(name)
    lo, hi, pts = bounds(m)
    w, h = 760, 520
    tiles = []
    for title, az, el in [("front-left", -42, 20), ("front-right", 38, 20), ("bird's eye", 0, 89), ("side", -90, 14)]:
        target, dist, focal = R.fit_view(pts, az, el, w, h, 0.9)
        img = R.finish(scene(m, R.View(target, az, el, dist, w, h, focal), lo, hi, radius=1.7, keyframe_every=3))
        R.label(img, (16, 12), title, 20)
        tiles.append(img)
    sheet = Image.new("RGB", (w * 2 + 6, h * 2 + 6), (255, 255, 255))
    for i, t in enumerate(tiles):
        sheet.paste(t, ((w + 6) * (i % 2), (h + 6) * (i // 2)))
    sheet.save(ASSETS / "map_views.png", optimize=True)


def compare():
    """Four filtering configurations on S4_run1; classes come from point_class.csv
    (0 other, 1 on a chair mask, 2 on a person mask)."""
    names = [("base", "C1  no filtering"), ("sem", "C2  semantic"), ("geo", "C3  geometry"),
             ("semgeo", "C4  semantic + geometry")]
    base = raw("S4_run1_base")
    P = base["P"]
    seen = P[:, 7] >= 3
    centre = np.median(P[seen, :3], axis=0)
    dist = np.linalg.norm(P[:, :3] - centre, axis=1)
    radius = np.percentile(dist[seen], 98.5)
    origin, basis = fit_ground(P[(P[:, 7] >= 3) & (dist < radius), :3], base["cam"], base["rot"])
    maps = {}
    for key, _ in names:
        m = raw(f"S4_run1_{key}")
        stamps, i, j = np.intersect1d(np.round(m["t"], 3), np.round(base["t"], 3), return_indices=True)
        src, dst = m["cam"][i], base["cam"][j]           # Sim3 alignment to the unfiltered run
        ms, md = src.mean(0), dst.mean(0)
        u, s, vt = np.linalg.svd((dst - md).T @ (src - ms) / len(src))
        d = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
        rot = u @ d @ vt
        scale = np.trace(np.diag(s) @ d) / ((src - ms) ** 2).sum(1).mean()
        align = lambda q: scale * (q - ms) @ rot.T + md
        xyz = align(m["P"][:, :3])
        cls = np.loadtxt(MAPS / f"S4_run1_{key}" / "point_class.csv", skiprows=1).astype(int)
        keep = (m["P"][:, 7] >= 3) & (np.linalg.norm(xyz - centre, axis=1) < radius)
        maps[key] = {"xyz": (xyz[keep] - origin) @ basis.T, "cls": cls[keep],
                     "rgb": brighten(m["P"][keep, 3:6] / 255),
                     "cam": (align(m["cam"]) - origin) @ basis.T}
    pts = np.vstack([maps["base"]["xyz"], maps["base"]["cam"]])
    lo, hi = np.percentile(pts, 1, axis=0) - 0.08, np.percentile(pts, 99, axis=0) + 0.08
    w, h = 800, 520
    target, d_, focal = R.fit_view(pts, -18, 38, w, h, 0.84)
    sheet = Image.new("RGB", (w * 2 + 6, h * 2 + 6 + 54), (9, 10, 14))
    for k, (key, title) in enumerate(names):
        m = maps[key]
        view = R.View(target, -18, 38, d_, w, h, focal, shift=(0, 4))
        img = R.canvas(view)
        R.grid(img, view, lo, hi, 0.1)
        other = ~np.isin(m["cls"], [1, 2])
        img = R.cloud(img, view, m["xyz"][other], 0.55 * m["rgb"][other] + 0.45 * np.array(OTHER), 1.4, glow=False)
        for c, colour in ((1, CHAIR), (2, PERSON)):
            sel = m["cls"] == c
            img = R.cloud(img, view, m["xyz"][sel], np.tile(colour, (sel.sum(), 1)), 2.4)
        R.path(img, view, m["cam"], width=1.4)
        img = R.finish(img)
        title_band(img, 96)
        R.label(img, (18, 14), title, 24)
        R.label(img, (18, 46), f"{len(m['xyz'])} points    chair {int((m['cls'] == 1).sum())}    person {int((m['cls'] == 2).sum())}", 18, R.MUTED)
        sheet.paste(img, ((w + 6) * (k % 2), (h + 6) * (k // 2)))
    d = ImageDraw.Draw(sheet)
    y = h * 2 + 6 + 20
    for x, colour, text in [(24, CHAIR, "points on the chair"), (270, PERSON, "points on a person"), (520, OTHER, "other points")]:
        d.ellipse([x, y, x + 14, y + 14], fill=tuple(int(255 * c) for c in colour))
        R.label(sheet, (x + 22, y - 2), text, 17)
    R.label(sheet, (760, y - 2), "S4_run1: chair static, then pushed from about 58 s  ·  one run per configuration", 17, R.MUTED)
    sheet.save(ASSETS / "map_compare.png", optimize=True)


if __name__ == "__main__":
    ASSETS.mkdir(parents=True, exist_ok=True)
    for what in (sys.argv[1:] or ["hero", "views", "compare"]):
        {"hero": hero, "views": views, "compare": compare}[what]()
        print("done", what)
