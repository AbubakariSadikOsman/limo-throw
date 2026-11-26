#!/usr/bin/env python3
"""Offline throw simulation (no ROS, no robot). Writes figures to docs/figures/.

    python3 scripts/simulate_throw.py --qd-max-deg 150

Figures
  fig_projectile.png        flight paths for several box distances
  fig_joint_trajectory.png  joint angle / velocity / torque for one planned throw
  fig_feasibility.png       required release speed vs. what the arm can reach
"""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "cobot_throw"))
from cobot_throw import dynamics, kinematics as kin, projectile, throw_planner  # noqa: E402

Q_START = np.deg2rad([0, -20, 30, -10, 0, 0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--qd-max-deg", type=float, default=150.0, help="joint speed limit (deg/s)")
    ap.add_argument("--release", type=float, nargs=3, default=[0.12, 0.0, 0.20], metavar=("X", "Y", "Z"))
    ap.add_argument("--box-top-z", type=float, default=0.0)
    ap.add_argument("--distances", type=float, nargs="+", default=[0.10, 0.15, 0.20, 0.30, 0.40])
    ap.add_argument("--out", default=str(ROOT / "docs" / "figures"))
    a = ap.parse_args()
    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rel = np.array(a.release)
    h = rel[2] - a.box_top_z
    qd_lim = np.deg2rad(a.qd_max_deg)

    # 1. projectile paths ---------------------------------------------------
    fig, ax = plt.subplots(figsize=(7, 4))
    for d in a.distances:
        th, v = projectile.best_angle(d, h)
        if v is None:
            continue
        x, y = projectile.trajectory_points(v, th, h)
        ax.plot(x * 100, y * 100, label=f"d={d * 100:.0f} cm  v={v:.2f} m/s  θ={np.rad2deg(th):.0f}°")
        ax.plot([d * 100], [0], "kv")
    ax.axhline(0, color="gray", lw=0.8)
    ax.set_xlabel("horizontal distance from release (cm)")
    ax.set_ylabel("height above box opening (cm)")
    ax.set_title("Ideal projectile paths (minimum-speed release angle)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "fig_projectile.png", dpi=150)
    plt.close(fig)

    # 2. joint trajectory for one throw -----------------------------------
    plan, d_demo, relaxed = None, None, False
    for d_try in sorted(a.distances):  # first distance that respects the real speed limit
        cand = throw_planner.plan_throw([rel[0] + d_try, 0.0], rel, a.box_top_z, Q_START, qd_max_rad_s=qd_lim)
        if cand.feasible:
            plan, d_demo = cand, d_try
            break
    if plan is None:  # nothing feasible: show the relaxed plan so the problem is visible
        d_demo, relaxed = sorted(a.distances)[0], True
        plan = throw_planner.plan_throw([rel[0] + d_demo, 0.0], rel, a.box_top_z, Q_START, qd_max_rad_s=np.deg2rad(5000))
    if plan.feasible:
        t = plan.t
        fig, axs = plt.subplots(4, 1, figsize=(7, 8), sharex=True)
        axs[0].plot(t, np.rad2deg(plan.q))
        axs[0].set_ylabel("angle (deg)")
        axs[1].plot(t, np.rad2deg(plan.qd))
        axs[1].axhline(a.qd_max_deg, color="r", ls="--", lw=0.8)
        axs[1].axhline(-a.qd_max_deg, color="r", ls="--", lw=0.8)
        axs[1].set_ylabel("velocity (deg/s)")
        tip = np.array([np.linalg.norm(kin.jacobian(q)[:3] @ qd) for q, qd in zip(plan.q, plan.qd)])
        axs[2].plot(t, tip, color="k")
        axs[2].axhline(plan.speed, color="g", ls=":", lw=1)
        axs[2].set_ylabel("tip speed (m/s)")
        tau = np.array([dynamics.inverse_dynamics(q, qd, qdd, 0.05) for q, qd, qdd in zip(plan.q, plan.qd, plan.qdd)])
        axs[3].plot(t, tau)
        axs[3].set_ylabel("torque (N·m, model)")
        axs[3].set_xlabel("time (s)")
        for ax in axs:
            ax.grid(alpha=0.3)
        axs[0].set_title(
            f"Wind-up to release: d={d_demo * 100:.0f} cm, v={plan.speed:.2f} m/s, T={plan.duration:.2f} s\n"
            + ("NOT feasible at this limit (relaxed plan shown)" if relaxed else f"within the ±{a.qd_max_deg:.0f} deg/s joint limit (red dashes)")
        )
        fig.tight_layout()
        fig.savefig(out / "fig_joint_trajectory.png", dpi=150)
        plt.close(fig)

    # 3. feasibility: needed speed vs what the arm can reach -------------------
    ds = np.linspace(0.10, 0.50, 11)
    need, reach = [], []
    for d in ds:
        p = throw_planner.plan_throw([rel[0] + d, 0.0], rel, a.box_top_z, Q_START, qd_max_rad_s=np.deg2rad(5000))
        if p.speed > 0:
            need.append(p.speed)
            peak = np.max(np.abs(p.qd_release))
            reach.append(p.speed * qd_lim / peak)
        else:
            need.append(np.nan)
            reach.append(np.nan)
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(ds * 100, need, label="required release speed")
    ax.plot(ds * 100, reach, "--", label=f"max tip speed at {a.qd_max_deg:.0f} deg/s joint limit")
    ax.set_xlabel("distance from release point to box (cm)")
    ax.set_ylabel("speed (m/s)")
    ax.set_title("Can the arm reach the required release speed?")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "fig_feasibility.png", dpi=150)
    plt.close(fig)

    ok = [d for d, n, r in zip(ds, need, reach) if n <= r]
    print(f"Figures written to {out}")
    print(f"Release point {rel}, box top z={a.box_top_z}, joint limit {a.qd_max_deg} deg/s")
    print(f"Feasible distances (model): up to {max(ok) * 100:.0f} cm" if ok else "No feasible distance at this limit")


if __name__ == "__main__":
    main()
