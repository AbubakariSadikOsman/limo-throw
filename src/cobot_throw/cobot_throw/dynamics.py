"""Lagrangian dynamics of the myCobot 280 (simplified model).

    tau = M(q) qdd + C(q, qd) qd + g(q)

Modelling assumptions (state them in your report):
  * Each link is a uniform rod between consecutive joint-frame origins, so its
    centre of mass is the midpoint of the two origins.
  * Rotational inertia of each link is isotropic, I = m * LINK_RADIUS^2 (a
    crude placeholder that keeps the mass matrix positive definite).
  * The payload (gripper + object) is a point mass at the tool tip.
  * No friction, no servo dynamics, no gear backlash.

!! LINK_MASSES ARE PLACEHOLDERS !! Replace them with values from the official
URDF (mycobot_ros2 package) or weigh the parts. The structure of the model is
what matters; the numbers need calibration against measured torque/current.
"""
from __future__ import annotations

import numpy as np

from . import kinematics as kin

G = 9.81
# kg, link 1..6 (PLACEHOLDERS - replace with URDF values)
LINK_MASSES = np.array([0.15, 0.15, 0.12, 0.10, 0.08, 0.05])
# m, isotropic inertia radius per link (PLACEHOLDER)
LINK_RADIUS = 0.03


def _com_jacobians(q: np.ndarray):
    """Per link: (Jv, Jw) of the link centre of mass (3x6 each)."""
    chain = kin.fk_chain(q)
    jacs = []
    for i in range(1, 7):  # link i lies between origin i-1 and origin i
        p_prev, p_cur = chain[i - 1][:3, 3], chain[i][:3, 3]
        Jv = 0.5 * (
            kin.point_jacobian(chain, i - 1, p_prev) + kin.point_jacobian(chain, i, p_cur)
        )
        Jw = np.zeros((3, 6))
        for j in range(i):  # joints 1..i rotate link i
            Jw[:, j] = chain[j][:3, 2]
        jacs.append((Jv, Jw))
    return chain, jacs


def mass_matrix(q: np.ndarray, payload: float = 0.0) -> np.ndarray:
    chain, jacs = _com_jacobians(q)
    M = np.zeros((6, 6))
    for m, (Jv, Jw) in zip(LINK_MASSES, jacs):
        M += m * Jv.T @ Jv
        M += m * LINK_RADIUS**2 * Jw.T @ Jw  # isotropic rotational inertia
    if payload > 0:
        pe = kin.fk(q)[:3, 3]
        Jp = kin.point_jacobian(chain, 6, pe)
        M += payload * Jp.T @ Jp
    return M


def gravity_vector(q: np.ndarray, payload: float = 0.0) -> np.ndarray:
    chain, jacs = _com_jacobians(q)
    g = np.zeros(6)
    for m, (Jv, _) in zip(LINK_MASSES, jacs):
        g += m * G * Jv[2, :]  # dU/dq with U = m g z
    if payload > 0:
        pe = kin.fk(q)[:3, 3]
        g += payload * G * kin.point_jacobian(chain, 6, pe)[2, :]
    return g


def coriolis_vector(q: np.ndarray, qd: np.ndarray, payload: float = 0.0, eps: float = 1e-6) -> np.ndarray:
    """C(q, qd) qd via Christoffel symbols (numerical dM/dq)."""
    q = np.asarray(q, float)
    qd = np.asarray(qd, float)
    dM = np.zeros((6, 6, 6))  # dM[k] = dM/dq_k
    for k in range(6):
        dq = np.zeros(6)
        dq[k] = eps
        dM[k] = (mass_matrix(q + dq, payload) - mass_matrix(q - dq, payload)) / (2 * eps)
    c = np.zeros(6)
    for k in range(6):
        for i in range(6):
            for j in range(6):
                c[k] += 0.5 * (dM[i][k, j] + dM[j][k, i] - dM[k][i, j]) * qd[i] * qd[j]
    return c


def inverse_dynamics(q, qd, qdd, payload: float = 0.0) -> np.ndarray:
    q, qd, qdd = (np.asarray(x, float) for x in (q, qd, qdd))
    return mass_matrix(q, payload) @ qdd + coriolis_vector(q, qd, payload) + gravity_vector(q, payload)


def forward_dynamics(q, qd, tau, payload: float = 0.0) -> np.ndarray:
    q, qd, tau = (np.asarray(x, float) for x in (q, qd, tau))
    rhs = tau - coriolis_vector(q, qd, payload) - gravity_vector(q, payload)
    return np.linalg.solve(mass_matrix(q, payload), rhs)
