#!/usr/bin/env python3
"""Result charts from results/. Usage: python3 fig_results.py"""
import csv
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from mapio import ASSETS, REPO

CONFIGS = [("base", "C1 none", "#8a8f98"), ("sem", "C2 semantic", "#257de0"),
           ("geo", "C3 geometry", "#f47230"), ("semgeo", "C4 sem.+geo.", "#00b894")]
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
RECS = "S1_run2 S1_run3 S1_run4 S2_run1 S2_run2 S2_run3 S3_run1 S3_run2 S3_run3 S4_run1 S4_run2 S4_run3".split()
plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"],
                     "font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": INK,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False})


def car(rec):
    return list(csv.DictReader(open(REPO / "results" / "car" / f"{rec}.csv")))


def values(rows, cfg, key):
    out = [float(r[key]) for r in rows if r["config"] == cfg and r.get(key) not in (None, "")]
    return [v for v in out if not math.isnan(v)]


def dots(ax, x, v, colour):
    if not v:
        return
    jitter = np.linspace(-0.055, 0.055, len(v))
    ax.scatter(x + jitter, v, s=18, color=colour, alpha=0.75, linewidths=0, zorder=3)
    ax.plot([x - 0.085, x + 0.085], [np.median(v)] * 2, color=INK, lw=1.4, zorder=4)


def public():
    rows = list(csv.DictReader(open(REPO / "results" / "tum" / "summary.csv")))
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 3.9), gridspec_kw={"width_ratios": [1, 1.15]})
    full = []
    for cfg, _, _ in CONFIGS:
        r = [x for x in rows if x["config"] == cfg and x["sequence"].endswith("walking_xyz")]
        ok = sum(int(x["maps"]) == 1 and int(x["tracked_ok"]) >= 0.97 * int(x["frames"]) for x in r)
        full.append((ok, len(r)))
    for i, ((cfg, name, colour), (ok, n)) in enumerate(zip(CONFIGS, full)):
        a.bar(i, 100 * ok / n, color=colour, width=0.62, zorder=3)
        a.text(i, 100 * ok / n + 2.5, f"{ok}/{n}", ha="center", color=INK)
    a.set_xticks(range(4), [c[1] for c in CONFIGS], fontsize=9)
    a.set_ylim(0, 112); a.set_ylabel("runs tracked end to end in one map (%)")
    a.set_title("TUM fr3/walking_xyz: robustness", loc="left", fontsize=11)
    for i, (cfg, name, colour) in enumerate(CONFIGS):
        r = [x for x in rows if x["config"] == cfg and x["sequence"].endswith("walking_halfsphere")]
        good = [100 * float(x["ate_rmse_m"]) for x in r
                if int(x["maps"]) == 1 and int(x["tracked_ok"]) >= 0.95 * int(x["frames"])]
        dots(b, i, good, colour)
        b.text(i, 6.25, f"{len(good)}/{len(r)} full", ha="center", color=MUTED, fontsize=9)
    b.set_xticks(range(4), [c[1] for c in CONFIGS], fontsize=9)
    b.set_xlim(-0.5, 3.5); b.set_ylim(0, 6.7); b.set_ylabel("ATE RMSE (cm)")
    b.set_title("TUM fr3/walking_halfsphere: accuracy of full runs", loc="left", fontsize=11)
    for ax in (a, b):
        ax.grid(axis="y", color=GRID, zorder=0)
    fig.tight_layout(w_pad=3)
    fig.savefig(ASSETS / "results_tum.png", dpi=200)
    print("walking_xyz full runs:", full)


def revisit():
    fig, ax = plt.subplots(figsize=(11, 4.2))
    for j, rec in enumerate(RECS):
        rows = car(rec)
        for i, (cfg, name, colour) in enumerate(CONFIGS):
            x = j + (i - 1.5) * 0.2
            v = values(rows, cfg, "revisit_pct")
            dots(ax, x, v, colour)
            if len(v) < 5:
                ax.text(x, 0.045, f"{len(v)}", ha="center", fontsize=7.5, color=MUTED)
    ax.set_yscale("log"); ax.set_ylim(0.04, 40)
    ax.set_yticks([0.1, 0.3, 1, 3, 10, 30], ["0.1", "0.3", "1", "3", "10", "30"])
    ax.set_xticks(range(len(RECS)), RECS, fontsize=9); ax.set_xlim(-0.55, len(RECS) - 0.45)
    ax.set_ylabel("return-to-start error (% of path, log)")
    ax.grid(axis="y", color=GRID, zorder=0)
    for x in (2.5, 5.5, 8.5):
        ax.axvline(x, color="#cccccc", lw=0.8, ls=(0, (3, 3)))
    for x, text in [(1, "S1 static"), (4, "S2 walking person"), (7, "S3 static chair"), (10, "S4 chair, then pushed")]:
        ax.text(x, 29, text, ha="center", color=INK, fontsize=9.5)
    handles = [plt.Line2D([], [], marker="o", ls="", color=c, label=n) for _, n, c in CONFIGS]
    ax.legend(handles=handles, ncol=4, frameon=False, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    ax.set_title("Robot recordings: five runs each; bar = median; small digit = computable runs if fewer than 5",
                 loc="left", fontsize=10, color=MUTED, y=-0.17)
    fig.tight_layout()
    fig.savefig(ASSETS / "results_car.png", dpi=200)


def retention():
    fig, ax = plt.subplots(figsize=(10, 3.4))
    groups = {"S2": "walking person", "S3": "static chair", "S4": "chair, then pushed"}
    recs = [r for r in RECS if r[:2] in groups]
    colour = {"S2": "#f47230", "S3": "#00b894", "S4": "#257de0"}
    for i, rec in enumerate(recs):
        v = np.median(values(car(rec), "semgeo", "static_kept_pct"))
        ax.bar(i, v, color=colour[rec[:2]], width=0.65, zorder=3)
        ax.text(i, v + 2, f"{v:.0f}%", ha="center", color=INK, fontsize=9.5)
    ax.set_xticks(range(len(recs)), recs, fontsize=9)
    ax.set_ylim(0, 105); ax.set_ylabel("masked features kept by C4 (%)")
    ax.grid(axis="y", color=GRID, zorder=0)
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=colour[k], label=v) for k, v in groups.items()],
              frameon=False, ncol=3, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout()
    fig.savefig(ASSETS / "results_retention.png", dpi=200)


if __name__ == "__main__":
    public()
    revisit()
    retention()
