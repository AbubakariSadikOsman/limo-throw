#!/usr/bin/env python3
"""Analyse throwing experiments.

CSV columns (see data/throw_log_template.csv):
  trial,color,target_distance_cm,landed_x_cm,landed_y_cm,hit,predicted_distance_cm
landed_x_cm / landed_y_cm: where the object first touched down relative to the
BOX CENTRE (x along the throw direction, y sideways). hit = 1 if it ended inside.

    python3 scripts/analyze_results.py data/my_runs.csv
Writes docs/figures/fig_results.png next to printing a summary table.
"""
import csv
import pathlib
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main(path):
    rows = list(csv.DictReader(open(path)))
    if not rows:
        print("no rows")
        return 1
    by_d = defaultdict(list)
    for r in rows:
        by_d[float(r["target_distance_cm"])].append(r)

    print(f"{'dist(cm)':>8} {'n':>3} {'hit%':>6} {'mean dx':>8} {'mean dy':>8} {'radial RMS':>11} {'pred err':>9}")
    xs, rms_list, hit_list = [], [], []
    for d in sorted(by_d):
        g = by_d[d]
        dx = np.array([float(r["landed_x_cm"]) for r in g])
        dy = np.array([float(r["landed_y_cm"]) for r in g])
        hit = np.mean([int(r["hit"]) for r in g]) * 100
        rms = float(np.sqrt(np.mean(dx**2 + dy**2)))
        pred = [float(r["predicted_distance_cm"]) for r in g if r.get("predicted_distance_cm")]
        # model error = actual landing distance - predicted distance
        pe = float(np.mean([d + float(r["landed_x_cm"]) - float(r["predicted_distance_cm"]) for r in g if r.get("predicted_distance_cm")])) if pred else float("nan")
        print(f"{d:8.0f} {len(g):3d} {hit:6.0f} {dx.mean():8.1f} {dy.mean():8.1f} {rms:11.1f} {pe:9.1f}")
        xs.append(d)
        rms_list.append(rms)
        hit_list.append(hit)

    fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
    ax[0].bar([str(int(x)) for x in xs], hit_list)
    ax[0].set_xlabel("target distance (cm)")
    ax[0].set_ylabel("hit rate (%)")
    ax[0].set_ylim(0, 100)
    ax[1].plot(xs, rms_list, "o-")
    ax[1].set_xlabel("target distance (cm)")
    ax[1].set_ylabel("radial landing error RMS (cm)")
    for a_ in ax:
        a_.grid(alpha=0.3)
    fig.tight_layout()
    out = pathlib.Path(__file__).resolve().parents[1] / "docs" / "figures" / "fig_results.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    print(f"\nFigure: {out}")
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
