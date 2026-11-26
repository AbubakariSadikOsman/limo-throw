"""Quintic joint-space trajectories with boundary velocity (for the throw)."""
from __future__ import annotations

import numpy as np


def quintic(q0, v0, a0, qf, vf, af, T: float):
    """Coefficients (6 x n) of q(t) = sum c_k t^k meeting the 6 boundary conditions."""
    q0, v0, a0, qf, vf, af = (np.atleast_1d(np.asarray(x, float)) for x in (q0, v0, a0, qf, vf, af))
    A = np.array(
        [
            [1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0],
            [0, 0, 2, 0, 0, 0],
            [1, T, T**2, T**3, T**4, T**5],
            [0, 1, 2 * T, 3 * T**2, 4 * T**3, 5 * T**4],
            [0, 0, 2, 6 * T, 12 * T**2, 20 * T**3],
        ]
    )
    B = np.vstack([q0, v0, a0, qf, vf, af])
    return np.linalg.solve(A, B)


def evaluate(coeffs: np.ndarray, t):
    """Return (q, qd, qdd), each shape (len(t), n)."""
    t = np.atleast_1d(np.asarray(t, float))[:, None]
    c = coeffs
    q = sum(c[k] * t**k for k in range(6))
    qd = sum(k * c[k] * t ** (k - 1) for k in range(1, 6))
    qdd = sum(k * (k - 1) * c[k] * t ** (k - 2) for k in range(2, 6))
    return q, qd, qdd


def sample(q0, qf, vf, T: float, dt: float = 0.01, v0=None, a0=None, af=None):
    """Sample a rest-to-(qf, vf) trajectory. Returns t, q, qd, qdd."""
    n = len(np.atleast_1d(q0))
    v0 = np.zeros(n) if v0 is None else v0
    a0 = np.zeros(n) if a0 is None else a0
    af = np.zeros(n) if af is None else af
    c = quintic(q0, v0, a0, qf, vf, af, T)
    t = np.arange(0.0, T + 1e-12, dt)
    q, qd, qdd = evaluate(c, t)
    return t, q, qd, qdd
