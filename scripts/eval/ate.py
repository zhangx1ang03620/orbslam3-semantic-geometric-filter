#!/usr/bin/env python3
"""绝对轨迹误差（ATE RMSE），带相似变换 Sim(3) 对齐，用于单目 SLAM。只依赖 numpy。

用法：ate.py <groundtruth.txt> <KeyFrameTrajectory.txt>
两个文件都是 TUM 格式：时间戳 tx ty tz qx qy qz qw
"""
import sys

import numpy as np

MAX_DT = 0.02  # 时间戳匹配的最大间隔（秒）


def load(path):
    rows = [line.split()[:4] for line in open(path) if line.strip() and not line.startswith("#")]
    data = np.array(rows, dtype=float)
    return data[np.argsort(data[:, 0])]


def associate(gt, est, max_dt=MAX_DT):
    i = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    i -= (est[:, 0] - gt[i - 1, 0]) < (gt[i, 0] - est[:, 0])
    ok = np.abs(gt[i, 0] - est[:, 0]) <= max_dt
    return gt[i[ok], 1:4], est[ok, 1:4]


def umeyama(src, dst):
    """求 s, R, t 使 s*R*src + t 与 dst 最接近（最小二乘）。"""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    u, d, vt = np.linalg.svd(xd.T @ xs / len(src))
    sign = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        sign[2, 2] = -1
    r = u @ sign @ vt
    s = np.trace(np.diag(d) @ sign) / (xs ** 2).sum(1).mean()
    return s, r, mu_d - s * r @ mu_s


def ate_rmse(gt_xyz, est_xyz):
    s, r, t = umeyama(est_xyz, gt_xyz)
    err = np.linalg.norm(gt_xyz - (s * est_xyz @ r.T + t), axis=1)
    return float(np.sqrt((err ** 2).mean())), float(s)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    gt_xyz, est_xyz = associate(load(sys.argv[1]), load(sys.argv[2]))
    if len(est_xyz) < 3:
        raise SystemExit("匹配到的位姿少于 3 个，无法评测")
    rmse, scale = ate_rmse(gt_xyz, est_xyz)
    print(f"matched={len(est_xyz)} ate_rmse_m={rmse:.4f} scale={scale:.3f}")
