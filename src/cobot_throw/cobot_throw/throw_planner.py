"""Plan a throw: projectile maths -> release velocity -> joint velocities -> trajectory."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import dynamics, kinematics as kin, projectile, trajectory


@dataclass
class ThrowPlan:
    feasible: bool
    reason: str = ""
    speed: float = 0.0            # m/s at release
    theta: float = 0.0            # rad above horizontal
    azimuth: float = 0.0          # rad, base frame
    flight_time: float = 0.0      # s
    release_xyz: np.ndarray = field(default_factory=lambda: np.zeros(3))
    q_release: np.ndarray = field(default_factory=lambda: np.zeros(6))
    qd_release: np.ndarray = field(default_factory=lambda: np.zeros(6))
    duration: float = 0.0         # s, windup -> release
    t: np.ndarray = field(default_factory=lambda: np.zeros(0))
    q: np.ndarray = field(default_factory=lambda: np.zeros((0, 6)))
    qd: np.ndarray = field(default_factory=lambda: np.zeros((0, 6)))
    qdd: np.ndarray = field(default_factory=lambda: np.zeros((0, 6)))
    tau_peak: np.ndarray = field(default_factory=lambda: np.zeros(6))
    max_speed_possible: float = 0.0


def damped_pinv(J: np.ndarray, damping: float = 0.02) -> np.ndarray:
    return J.T @ np.linalg.inv(J @ J.T + damping**2 * np.eye(J.shape[0]))


def minimax_qd(Jv: np.ndarray, v_vec: np.ndarray, iters: int = 60) -> np.ndarray:
    """Joint velocities giving tip velocity v_vec while minimising the PEAK |qd_j|.

    Iteratively re-weighted minimum-norm solution: joints that are running fast
    get a larger weight (so less motion) on the next pass. Converges close to
    the minimax solution without needing an LP solver.
    """
    w = np.ones(Jv.shape[1])
    qd = np.zeros(Jv.shape[1])
    for _ in range(iters):
        Winv = np.diag(1.0 / w)
        A = Jv @ Winv @ Jv.T + 1e-9 * np.eye(Jv.shape[0])
        qd = Winv @ Jv.T @ (np.linalg.pinv(A) @ v_vec)
        m = np.max(np.abs(qd))
        if m < 1e-12:
            break
        w = np.clip(w * (0.5 + np.abs(qd) / m), 1e-3, 1e3)
        w /= np.mean(w)
    # remove any numerical residual so that Jv @ qd == v_vec exactly
    qd = qd + np.linalg.pinv(Jv) @ (v_vec - Jv @ qd)
    return qd


_IK_CACHE: dict = {}


def release_configs(release_xyz, q_seed, n_seeds: int = 40, rng_seed: int = 0):
    """All distinct IK solutions found for the release point from random seeds
    (cached: they do not depend on the throw direction)."""
    key = (tuple(np.round(release_xyz, 6)), tuple(np.round(q_seed, 6)), n_seeds, rng_seed)
    if key in _IK_CACHE:
        return _IK_CACHE[key]
    rng = np.random.default_rng(rng_seed)
    T_goal = np.eye(4)
    T_goal[:3, 3] = release_xyz
    lo, hi = kin.JOINT_LIMITS[:, 0], kin.JOINT_LIMITS[:, 1]
    seeds = [np.asarray(q_seed, float)] + [rng.uniform(lo, hi) for _ in range(n_seeds)]
    sols = []
    for s in seeds:
        q, ok, _ = kin.ik(T_goal, s, pos_only=True)
        if not ok:
            continue
        if np.any(q < lo + 0.087) or np.any(q > hi - 0.087):
            continue  # keep ~5 deg clear of the joint limits
        if not any(np.allclose(q, p, atol=1e-2) for p in sols):
            sols.append(q)
    _IK_CACHE[key] = sols
    return sols


def best_release_config(release_xyz, v_vec, q_seed, n_seeds: int = 40, rng_seed: int = 0):
    """Search IK solutions for the release point; keep the one whose tip can be
    thrown fastest per unit of joint speed. Returns (q, qd, peak) or (None, None, inf)."""
    best = (None, None, np.inf)
    for q in release_configs(release_xyz, q_seed, n_seeds, rng_seed):
        Jv = kin.jacobian(q)[:3, :]
        qd = minimax_qd(Jv, v_vec)
        if np.linalg.norm(Jv @ qd - v_vec) > 1e-3 * np.linalg.norm(v_vec):
            continue  # singular: cannot move the tip in the required direction
        peak = float(np.max(np.abs(qd)))
        if peak < best[2]:
            best = (q, qd, peak)
    return best


def plan_throw(
    target_xy,
    release_xyz,
    box_top_z: float,
    q_start,
    qd_max_rad_s: float = np.deg2rad(150.0),
    payload: float = 0.05,
    theta_range_deg=(15.0, 75.0),
    fixed_theta_deg: float | None = None,
    dt: float = 0.01,
) -> ThrowPlan:
    """All lengths in metres, base frame. `target_xy` is the box centre."""
    release_xyz = np.asarray(release_xyz, float)
    target_xy = np.asarray(target_xy, float)
    q_start = np.asarray(q_start, float)

    # 1. projectile geometry
    delta = target_xy - release_xyz[:2]
    d = float(np.linalg.norm(delta))
    azimuth = float(np.arctan2(delta[1], delta[0]))
    h = float(release_xyz[2] - box_top_z)
    if fixed_theta_deg is None:
        theta, v = projectile.best_angle(d, h, theta_range_deg)
    else:
        theta = float(np.deg2rad(fixed_theta_deg))
        v = projectile.required_speed(d, h, theta)
    if v is None:
        return ThrowPlan(False, "no ballistic solution (target too close or release too low)")

    # 2. release velocity -> pose + joint velocities (minimise the peak joint speed)
    v_vec = projectile.velocity_vector(v, theta, azimuth)
    q_rel, qd_rel, peak_rel = best_release_config(release_xyz, v_vec, q_start)
    if q_rel is None:
        return ThrowPlan(False, "release point unreachable (IK failed from all seeds)")
    max_possible = v * qd_max_rad_s / peak_rel if peak_rel > 0 else 0.0
    if peak_rel > qd_max_rad_s:
        return ThrowPlan(
            False,
            f"needs {np.rad2deg(peak_rel):.0f} deg/s at a joint (limit {np.rad2deg(qd_max_rad_s):.0f}); "
            f"max achievable release speed here is about {max_possible:.2f} m/s",
            speed=v, theta=theta, azimuth=azimuth, release_xyz=release_xyz,
            q_release=q_rel, qd_release=qd_rel, max_speed_possible=max_possible,
        )

    # 3. shortest wind-up that respects the joint speed limit over the whole path
    for T in np.arange(0.30, 5.0, 0.05):
        t, q, qd, qdd = trajectory.sample(q_start, q_rel, qd_rel, float(T), dt)
        if np.max(np.abs(qd)) <= qd_max_rad_s:
            break
    else:
        return ThrowPlan(False, "no wind-up trajectory within speed limit up to 5 s")

    # 4. peak joint torque along the trajectory (model-based, placeholders!)
    tau_peak = np.zeros(6)
    for k in range(0, len(t), max(1, len(t) // 25)):
        tau = dynamics.inverse_dynamics(q[k], qd[k], qdd[k], payload)
        tau_peak = np.maximum(tau_peak, np.abs(tau))

    return ThrowPlan(
        True, "ok", v, theta, azimuth, projectile.flight_time(v, theta, h), release_xyz,
        q_rel, qd_rel, float(T), t, q, qd, qdd, tau_peak, max_possible,
    )
