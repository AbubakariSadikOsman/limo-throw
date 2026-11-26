# 07. Dynamics and trajectory planning

Code: `dynamics.py`, `trajectory.py`.

## Lagrangian model

```
τ = M(q) q̈ + C(q, q̇) q̇ + g(q)
```

- `M(q) = Σ_i [ m_i Jv_iᵀ Jv_i + I_i Jw_iᵀ Jw_i ] + m_payload Jp ᵀ Jp`
- `g(q) = ∂U/∂q`, with `U = Σ m_i g z_i`
- `C q̇` from Christoffel symbols of `M` (finite-difference derivatives)

Functions: `mass_matrix`, `gravity_vector`, `coriolis_vector`,
`inverse_dynamics(q, q̇, q̈)` (torque needed for a motion) and
`forward_dynamics(q, q̇, τ)` (acceleration from torque).

### Modelling assumptions (state these in your report)

- Each link is a uniform rod between consecutive DH frame origins; its centre of mass is the midpoint.
- Rotational inertia is isotropic: `I = m · LINK_RADIUS²` (crude placeholder).
- The gripper + object is a point mass at the tool tip (`payload`).
- No friction, no servo/gear dynamics, no backlash.

### Placeholders you must replace

`LINK_MASSES` and `LINK_RADIUS` in `dynamics.py` are PLACEHOLDERS. Better
sources, in order: the official URDF (inertial tags), CAD data, weighing parts.
You can sanity-check the gravity torque by holding the arm still in a few poses
and comparing it with servo current/load readings if your firmware provides
them.

### Newton-Euler alternative

The proposal allows Newton-Euler instead. The recursive form is O(n) and is
what you would use for real-time control; the Lagrangian form here is easier
to inspect (explicit `M`, `C`, `g`) and to verify. The unit tests confirm the
model is self-consistent: `M` symmetric and positive definite, `g` equal to the
numerical gradient of the potential energy, and
`inverse_dynamics(forward_dynamics(τ)) = τ`.

## How the dynamics enter the throw

1. Required release speed → required tip velocity → joint velocities `q̇_r` (docs/08).
2. A quintic joint trajectory takes the arm from rest to `(q_r, q̇_r)` in time `T`.
3. `inverse_dynamics` along that trajectory gives joint torques. Compare the peaks with the servo torque limits; if too high, increase `T`, reduce the release speed (closer box) or reduce payload.

## Quintic trajectory

`trajectory.quintic` solves for `q(t) = Σ c_k t^k` (k = 0..5) with position,
velocity and acceleration specified at both ends:

```
q(0) = q0, q̇(0) = 0, q̈(0) = 0      q(T) = q_r, q̇(T) = q̇_r, q̈(T) = 0
```

Zero end acceleration avoids a torque spike at release. See the example
figure:

![joint trajectory](figures/fig_joint_trajectory.png)

Notes from the figure: (a) joint speeds stay below the red limit lines because
`T` is chosen as the shortest time that satisfies the limit; (b) tip speed
peaks above the release speed and dips before release, because a single quintic
between two poses is not a "whip". A better throw path accelerates monotonically
up to release (try adding a via-point before release, or a 7th-order polynomial
with an extra constraint). This is a good extension to discuss.

## Important: model vs. what the servos do

`pymycobot.send_angles(angles, speed)` runs the controller's own speed profile;
you cannot impose the quintic profile exactly. So the model is used to choose
the release pose, release speed and timing, and the calibration in docs/11
connects model speed to the real `speed %` setting.

Next: [08_projectile_throw_planning.md](08_projectile_throw_planning.md)
