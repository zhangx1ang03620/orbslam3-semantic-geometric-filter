"""Load an exported sparse map and express it in a ground-aligned frame.

A map directory (results/maps/<name>) holds points.csv, keyframes.csv,
FrameTrajectory.txt and frames.csv as written by mono_map.
Output frame: x right, y forward, z up, floor at z = 0. Monocular scale is arbitrary.
"""
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
MAPS = REPO / "results" / "maps"
ASSETS = REPO / "docs" / "assets"


def quat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def raw(name):
    d = MAPS / name
    P = np.loadtxt(d / "points.csv", delimiter=",", skiprows=1)
    K = np.loadtxt(d / "keyframes.csv", delimiter=",", skiprows=1)
    K = K[np.argsort(K[:, 0])]
    T = np.loadtxt(d / "FrameTrajectory.txt")
    T = T[np.argsort(T[:, 0])]
    R0, t0 = quat(K[0, 5:9]), K[0, 2:5]          # the frame trajectory starts at the first keyframe
    cam = T[:, 1:4] @ R0.T + t0
    rot = np.array([R0 @ quat(q) for q in T[:, 4:8]])
    first_stamp = float((d / "frames.csv").read_text().splitlines()[1].split(",")[1])
    return {"P": P, "K": K, "cam": cam, "rot": rot, "t": T[:, 0] / 1e9, "t0": first_stamp}


def fit_ground(xyz, cam, rot, tol=0.008, iterations=4000):
    """RANSAC floor plane: normal near the camera's up direction and below the camera."""
    up0 = -np.mean(rot[:, :, 1], axis=0)
    up0 /= np.linalg.norm(up0)
    rng, best = np.random.default_rng(0), None
    for _ in range(iterations):
        a, b, c = xyz[rng.choice(len(xyz), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        n = n if n @ up0 > 0 else -n
        if n @ up0 < np.cos(np.radians(30)) or np.median((cam - a) @ n) < 0.02:
            continue
        inliers = np.abs((xyz - a) @ n) < tol
        if best is None or inliers.sum() > best.sum():
            best = inliers
    origin = xyz[best].mean(0)
    n = np.linalg.svd(xyz[best] - origin, full_matrices=False)[2][2]
    n = n if n @ up0 > 0 else -n
    fwd = rot[0][:, 2] - (rot[0][:, 2] @ n) * n
    fwd /= np.linalg.norm(fwd)
    return origin, np.stack([np.cross(fwd, n), fwd, n])


def brighten(rgb01, gamma=0.55, gain=1.08):
    """The indoor recordings are dark; point colours are brightened for display."""
    return np.clip(rgb01 ** gamma * gain, 0, 1)


def load(name, min_obs=3, quantile=98.5):
    m = raw(name)
    P = m["P"]
    xyz = P[:, :3]
    dist = np.linalg.norm(xyz - np.median(xyz, axis=0), axis=1)
    keep = (P[:, 7] >= min_obs) & (dist < np.percentile(dist, quantile))
    origin, basis = fit_ground(xyz[keep], m["cam"], m["rot"])
    to = lambda q: (q - origin) @ basis.T
    return {"xyz": to(xyz[keep]), "rgb": brighten(P[keep, 3:6] / 255), "first": P[keep, 6].astype(int),
            "keep": keep, "cam": to(m["cam"]), "rot": np.array([basis @ r for r in m["rot"]]),
            "t": m["t"], "t0": m["t0"],
            "kf": to(m["K"][:, 2:5]), "kfrot": np.array([basis @ quat(q) for q in m["K"][:, 5:9]])}


def recording_index(rec):
    """Return (timestamps, image paths) of a recording directory in TUM layout."""
    rows = [l.split() for l in (rec / "rgb.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
    return np.array([float(r[0]) for r in rows]), [rec / r[1] for r in rows]
