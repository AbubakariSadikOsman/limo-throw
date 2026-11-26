"""Forward / inverse kinematics and Jacobian for the myCobot 280 (6-DOF).

Units: metres and radians internally. Helper functions convert from the
millimetres / degrees used by pymycobot.

!! VERIFY THE DH PARAMETERS !!
The values below are starting values for the myCobot 280 taken from commonly
published DH tables. Your unit, firmware and gripper mounting may differ.
Run  scripts/verify_dh.py  with the arm connected: it compares this model's
FK against the controller's own get_coords() and prints the error. Adjust
DH_* (or the TOOL_OFFSET) until the error is small.

Convention: standard (distal) Denavit-Hartenberg,
    T_i = Rz(theta_i + offset_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)
"""
from __future__ import annotations

import numpy as np

MM = 1e-3

# ---- DH table (starting values, VERIFY) -----------------------------------
DH_ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])
DH_A = np.array([0.0, -110.4, -96.0, 0.0, 0.0, 0.0]) * MM
DH_D = np.array([131.22, 0.0, 0.0, 63.4, 75.05, 45.6]) * MM
DH_OFFSET = np.array([0.0, -np.pi / 2, 0.0, -np.pi / 2, np.pi / 2, 0.0])

# Extra translation from flange (frame 6) to the gripper tip, expressed in
# frame 6, metres. Set after you mount the gripper.
TOOL_OFFSET = np.array([0.0, 0.0, 0.0])

# ---- Approximate joint limits (deg). VERIFY with arm.get_joint_min_angle() -
JOINT_LIMITS_DEG = np.array(
    [
        [-168, 168],
        [-135, 135],
        [-150, 150],
        [-145, 145],
        [-165, 165],
        [-180, 180],
    ],
    dtype=float,
)
JOINT_LIMITS = np.deg2rad(JOINT_LIMITS_DEG)


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def fk_chain(q: np.ndarray) -> list[np.ndarray]:
    """Return [T_0^0 ... T_0^6]: base-to-frame-i transforms (7 matrices)."""
    q = np.asarray(q, dtype=float)
    T = np.eye(4)
    chain = [T.copy()]
    for i in range(6):
        T = T @ dh_transform(DH_A[i], DH_ALPHA[i], DH_D[i], q[i] + DH_OFFSET[i])
        chain.append(T.copy())
    return chain


def fk(q: np.ndarray) -> np.ndarray:
    """4x4 pose of the tool tip in the base frame."""
    T = fk_chain(q)[-1].copy()
    T[:3, 3] = T[:3, 3] + T[:3, :3] @ TOOL_OFFSET
    return T


def point_jacobian(chain: list[np.ndarray], k: int, p: np.ndarray) -> np.ndarray:
    """Linear Jacobian (3x6) of point p fixed to frame k (k = 0..6).

    Only joints 1..k move that point; the remaining columns are zero.
    """
    J = np.zeros((3, 6))
    for j in range(k):
        z = chain[j][:3, 2]
        o = chain[j][:3, 3]
        J[:, j] = np.cross(z, p - o)
    return J


def jacobian(q: np.ndarray) -> np.ndarray:
    """6x6 geometric Jacobian [Jv; Jw] of the tool tip, base frame."""
    chain = fk_chain(q)
    Te = fk(q)
    pe = Te[:3, 3]
    J = np.zeros((6, 6))
    for j in range(6):
        z = chain[j][:3, 2]
        o = chain[j][:3, 3]
        J[:3, j] = np.cross(z, pe - o)
        J[3:, j] = z
    return J


def rot_error(R_target: np.ndarray, R_current: np.ndarray) -> np.ndarray:
    """Axis-angle vector rotating R_current onto R_target (base frame)."""
    R = R_target @ R_current.T
    cos_a = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    n = np.linalg.norm(axis)
    if n < 1e-9:  # angle ~ pi
        return np.zeros(3)
    return axis / n * angle


def ik(
    T_target: np.ndarray,
    q0: np.ndarray,
    pos_only: bool = False,
    max_iter: int = 200,
    tol: float = 1e-5,
    damping: float = 0.05,
    step_limit: float = 0.3,
) -> tuple[np.ndarray, bool, float]:
    """Damped-least-squares inverse kinematics.

    Returns (q, converged, final_error_norm). Joint limits are enforced by
    clipping each iteration. pos_only=True ignores orientation (3 constraints,
    3 redundant DOF: good for choosing a release point).
    """
    q = np.clip(np.asarray(q0, dtype=float), JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
    err_norm = np.inf
    for _ in range(max_iter):
        Tc = fk(q)
        e_pos = T_target[:3, 3] - Tc[:3, 3]
        if pos_only:
            e = e_pos
            J = jacobian(q)[:3, :]
        else:
            e = np.concatenate([e_pos, rot_error(T_target[:3, :3], Tc[:3, :3])])
            J = jacobian(q)
        err_norm = float(np.linalg.norm(e))
        if err_norm < tol:
            return q, True, err_norm
        JJt = J @ J.T + (damping**2) * np.eye(J.shape[0])
        dq = J.T @ np.linalg.solve(JJt, e)
        m = np.max(np.abs(dq))
        if m > step_limit:
            dq *= step_limit / m
        q = np.clip(q + dq, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
    return q, False, err_norm


def coords_to_T(coords_mm_deg) -> np.ndarray:
    """pymycobot get_coords() [x,y,z,rx,ry,rz] (mm, deg) -> 4x4 (position only
    is reliable; the Euler convention is firmware-specific, so we use RPY
    = Rz(rz) Ry(ry) Rx(rx) as a best guess)."""
    x, y, z, rx, ry, rz = coords_mm_deg
    rx, ry, rz = np.deg2rad([rx, ry, rz])
    Rx = np.array([[1, 0, 0], [0, np.cos(rx), -np.sin(rx)], [0, np.sin(rx), np.cos(rx)]])
    Ry = np.array([[np.cos(ry), 0, np.sin(ry)], [0, 1, 0], [-np.sin(ry), 0, np.cos(ry)]])
    Rz = np.array([[np.cos(rz), -np.sin(rz), 0], [np.sin(rz), np.cos(rz), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = np.array([x, y, z]) * MM
    return T
