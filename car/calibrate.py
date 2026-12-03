#!/usr/bin/env python3
"""用棋盘格录制结果标定相机，并写出 ORB-SLAM3 单目配置。

用法：python3 calibrate.py <录制目录> --square-mm 25 --out car.yaml
"""
import argparse
from pathlib import Path

import cv2
import numpy as np


FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK


def load_gray(path):
    gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise SystemExit(f"读不了图片：{path}")
    return gray


def pick_rows(images, cols, candidates):
    """屏幕显示时常有一行方格被工具栏挡住，抽样决定实际可见的内角点行数。"""
    sample = [load_gray(p) for p in images[::max(1, len(images) // 20)]]
    hits = {r: sum(cv2.findChessboardCorners(g, (cols, r), flags=FLAGS)[0] for g in sample)
            for r in candidates}
    return max(candidates, key=lambda r: hits[r])


def find_corners(gray, pattern):
    ok, corners = cv2.findChessboardCorners(gray, pattern, flags=FLAGS)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-3))


def calibrate(recordings, cols, rows, square, step, max_motion=0.0, fix_k3=False,
              max_views=60, min_views=12):
    found, total, size = [], 0, None
    for recording in recordings:
        every = sorted((recording / "rgb").glob("*.png"))
        images = every[::step]
        if not images:
            raise SystemExit(f"{recording} 里没有图片")
        r = rows or pick_rows(images, cols, (6, 5))
        grid = np.zeros((cols * r, 3), np.float32)
        grid[:, :2] = np.mgrid[0:cols, 0:r].T.reshape(-1, 2) * square
        before = len(found)
        for index, path in zip(range(0, len(every), step), images):
            gray = load_gray(path)
            if size and gray.shape[::-1] != size:
                raise SystemExit("图片尺寸不一致")
            size = gray.shape[::-1]
            corners = find_corners(gray, (cols, r))
            if corners is None:
                continue
            if max_motion:
                # 曝光时间长且是滚动快门，只用与下一帧相比几乎没动的帧
                if index + 1 >= len(every):
                    continue
                after = find_corners(load_gray(every[index + 1]), (cols, r))
                if after is None or np.linalg.norm(
                        (after - corners).reshape(-1, 2), axis=1).mean() >= max_motion:
                    continue
            found.append((grid, corners))
        total += len(images)
        print(f"{recording.name}：按 {cols}x{r} 内角点找到 {len(found) - before}/{len(images)} 张")
    if len(found) < min_views:
        raise SystemExit(f"只在 {len(found)} 张图里找到棋盘格，至少需要 {min_views} 张")
    pick = np.linspace(0, len(found) - 1, min(max_views, len(found))).round().astype(int)
    views = [found[i] for i in pick]
    out = cv2.calibrateCameraExtended([g for g, _ in views], [c for _, c in views], size, None, None,
                                      flags=cv2.CALIB_FIX_K3 if fix_k3 else 0)
    rms, K, dist, rvecs, std = out[0], out[1], out[2], out[3], out[5].ravel()
    tilt = np.array([np.degrees(np.arccos(min(1.0, abs(cv2.Rodrigues(v)[0][2, 2])))) for v in rvecs])
    points = np.concatenate([c for _, c in found]).reshape(-1, 2)
    cells = np.histogram2d(points[:, 1], points[:, 0], bins=3,
                           range=((0, size[1]), (0, size[0])))[0] / len(points) * 100
    report = dict(total=total, found=len(found), used=len(views), cells=cells, tilt=tilt,
                  fx_err=2 * std[0], fy_err=2 * std[1])
    return rms, K, dist.ravel()[:5], size, report


def problems(rms, K, report):
    """误差小不代表参数可靠：还要看角点覆盖、棋盘倾斜和焦距不确定度。"""
    bad = []
    if rms > 1.0:
        bad.append(f"重投影误差 {rms:.2f} 像素偏大")
    names = (("左上", "上中", "右上"), ("左中", "中心", "右中"), ("左下", "下中", "右下"))
    empty = [names[i][j] for i in range(3) for j in range(3) if report["cells"][i, j] < 1]
    if empty:
        bad.append("这些画面区域几乎没有角点：" + "、".join(empty))
    steep = int((report["tilt"] > 20).sum())
    if steep < report["used"] // 4:
        bad.append(f"倾斜超过 20° 的视角只有 {steep}/{report['used']} 个")
    rel = max(report["fx_err"] / K[0, 0], report["fy_err"] / K[1, 1])
    if rel > 0.01:
        bad.append(f"焦距不确定度 ±{rel * 100:.1f}%，应小于 1%")
    return bad


def orb_yaml(K, dist, size, fps, loop_closing):
    k1, k2, p1, p2, k3 = dist
    return f"""%YAML:1.0

File.version: "1.0"

Camera.type: "PinHole"

Camera1.fx: {K[0, 0]:.6f}
Camera1.fy: {K[1, 1]:.6f}
Camera1.cx: {K[0, 2]:.6f}
Camera1.cy: {K[1, 2]:.6f}

Camera1.k1: {k1:.8f}
Camera1.k2: {k2:.8f}
Camera1.p1: {p1:.8f}
Camera1.p2: {p2:.8f}
Camera1.k3: {k3:.8f}

Camera.width: {size[0]}
Camera.height: {size[1]}
Camera.fps: {fps}
Camera.RGB: 1

ORBextractor.nFeatures: 2000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 12
ORBextractor.minThFAST: 5

Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0

loopClosing: {int(loop_closing)}
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recording", type=Path, nargs="+", help="一个或多个录制目录")
    ap.add_argument("--cols", type=int, default=9, help="内角点列数")
    ap.add_argument("--rows", type=int, default=0, help="内角点行数，0 表示在 6 和 5 之间自动选")
    ap.add_argument("--square-mm", type=float, required=True, help="方格边长（只影响尺度，不影响内参）")
    ap.add_argument("--fps", type=int, default=11)
    ap.add_argument("--step", type=int, default=3, help="每隔几帧取一张")
    ap.add_argument("--max-motion", type=float, default=0.0,
                    help="只用与下一帧相比角点平均移动小于该像素数的帧，0 表示不筛")
    ap.add_argument("--fix-k3", action="store_true", help="畸变模型不用 k3（边缘覆盖不足时更稳）")
    ap.add_argument("--views", type=int, default=60, help="最多使用的视角数")
    ap.add_argument("--out", type=Path, default=Path("car.yaml"))
    args = ap.parse_args()

    rms, K, dist, size, report = calibrate(
        args.recording, args.cols, args.rows, args.square_mm / 1000, args.step,
        args.max_motion, args.fix_k3, args.views)
    print(f"找到棋盘格 {report['found']}/{report['total']} 张，使用 {report['used']} 张，"
          f"重投影误差 {rms:.3f} 像素")
    print("K =\n", np.round(K, 3), "\ndist =", np.round(dist, 5))
    print(f"焦距 95% 区间：fx ±{report['fx_err']:.1f}，fy ±{report['fy_err']:.1f}")
    print("角点分布（3x3 区域，%）：\n", np.round(report["cells"], 1))
    print(f"棋盘倾斜角：中位数 {np.median(report['tilt']):.0f}°，最大 {report['tilt'].max():.0f}°")
    bad = problems(rms, K, report)
    if bad:
        print("不合格，建议补录：\n  - " + "\n  - ".join(bad))
    else:
        print("覆盖、倾斜和不确定度检查通过")
    # 闭合误差实验关闭回环；另写一份开启回环的
    args.out.write_text(orb_yaml(K, dist, size, args.fps, False))
    with_lc = args.out.with_name(args.out.stem + "_loop.yaml")
    with_lc.write_text(orb_yaml(K, dist, size, args.fps, True))
    print("已写出", args.out, "和", with_lc)


if __name__ == "__main__":
    main()
