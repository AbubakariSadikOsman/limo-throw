"""Ideal projectile (no drag) helpers for the throw.

Geometry: the object is released at height h ABOVE the plane of the target
box opening (h may be 0 or negative only if the box rim is above the release
point). d is the horizontal distance from the release point to the box centre.

    y(t) = h + v sin(th) t - g t^2 / 2     x(t) = v cos(th) t
    landing (y = 0)  =>  v^2 = g d^2 / (2 cos^2(th) (h + d tan(th)))
"""
from __future__ import annotations

import numpy as np

G = 9.81


def required_speed(d: float, h: float, theta: float, g: float = G):
    """Release speed (m/s) to land at horizontal distance d, or None if impossible."""
    denom = 2.0 * np.cos(theta) ** 2 * (h + d * np.tan(theta))
    if denom <= 1e-9:
        return None
    return float(np.sqrt(g * d * d / denom))


def flight_time(v: float, theta: float, h: float, g: float = G) -> float:
    vy = v * np.sin(theta)
    return float((vy + np.sqrt(vy * vy + 2.0 * g * h)) / g)


def landing_distance(v: float, theta: float, h: float, g: float = G) -> float:
    return float(v * np.cos(theta) * flight_time(v, theta, h, g))


def best_angle(d: float, h: float, theta_range_deg=(10.0, 80.0), g: float = G):
    """Angle (rad) in range that minimises release speed. Returns (theta, v) or (None, None)."""
    best = (None, None)
    for deg in np.linspace(theta_range_deg[0], theta_range_deg[1], 701):
        th = np.deg2rad(deg)
        v = required_speed(d, h, th, g)
        if v is not None and (best[1] is None or v < best[1]):
            best = (float(th), v)
    return best


def trajectory_points(v: float, theta: float, h: float, n: int = 100, g: float = G):
    """(x, y) arrays of the flight path from release to landing, y relative to box plane."""
    T = flight_time(v, theta, h, g)
    t = np.linspace(0.0, T, n)
    return v * np.cos(theta) * t, h + v * np.sin(theta) * t - 0.5 * g * t * t


def velocity_vector(v: float, theta: float, azimuth: float) -> np.ndarray:
    """Release velocity in the base frame (azimuth measured from +x toward +y)."""
    return np.array(
        [v * np.cos(theta) * np.cos(azimuth), v * np.cos(theta) * np.sin(azimuth), v * np.sin(theta)]
    )
