import numpy as np

from cobot_throw import dynamics, kinematics as kin, projectile, throw_planner, trajectory

Q = np.deg2rad([20, -30, 40, -20, 30, 10])


def test_fk_zero_is_finite():
    T = kin.fk(np.zeros(6))
    assert np.isfinite(T).all()
    assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-9)


def test_jacobian_matches_finite_difference():
    J = kin.jacobian(Q)
    eps = 1e-6
    for j in range(6):
        dq = np.zeros(6)
        dq[j] = eps
        num = (kin.fk(Q + dq)[:3, 3] - kin.fk(Q - dq)[:3, 3]) / (2 * eps)
        assert np.allclose(J[:3, j], num, atol=1e-6)


def test_ik_roundtrip_position_and_pose():
    T = kin.fk(Q)
    q0 = Q + np.deg2rad([8, -6, 7, 5, -9, 4])
    q, ok, err = kin.ik(T, q0)
    assert ok and err < 1e-4
    assert np.allclose(kin.fk(q)[:3, 3], T[:3, 3], atol=1e-4)
    q, ok, err = kin.ik(T, q0, pos_only=True)
    assert ok and np.allclose(kin.fk(q)[:3, 3], T[:3, 3], atol=1e-4)


def test_mass_matrix_symmetric_positive_definite():
    M = dynamics.mass_matrix(Q, payload=0.05)
    assert np.allclose(M, M.T, atol=1e-12)
    assert np.all(np.linalg.eigvalsh(M) > 0)


def test_gravity_is_gradient_of_potential_energy():
    def U(q):
        chain, jacs = dynamics._com_jacobians(q)
        u = 0.0
        for i, m in enumerate(dynamics.LINK_MASSES, start=1):
            z = 0.5 * (chain[i - 1][2, 3] + chain[i][2, 3])
            u += m * dynamics.G * z
        return u

    g = dynamics.gravity_vector(Q)
    eps = 1e-6
    for j in range(6):
        dq = np.zeros(6)
        dq[j] = eps
        assert abs(g[j] - (U(Q + dq) - U(Q - dq)) / (2 * eps)) < 1e-6
    assert abs(g[0]) < 1e-9  # joint 1 axis is vertical: no gravity torque


def test_dynamics_roundtrip():
    qd = np.deg2rad([30, -20, 10, 5, -15, 25])
    tau = np.array([0.1, 0.3, 0.2, 0.05, 0.02, 0.01])
    qdd = dynamics.forward_dynamics(Q, qd, tau)
    assert np.allclose(dynamics.inverse_dynamics(Q, qd, qdd), tau, atol=1e-9)


def test_projectile_roundtrip():
    for d, h, deg in [(0.3, 0.15, 45), (0.5, 0.2, 35), (0.8, 0.1, 55)]:
        th = np.deg2rad(deg)
        v = projectile.required_speed(d, h, th)
        assert abs(projectile.landing_distance(v, th, h) - d) < 1e-9


def test_best_angle_is_not_worse_than_45():
    th, v = projectile.best_angle(0.5, 0.2)
    assert v <= projectile.required_speed(0.5, 0.2, np.deg2rad(45)) + 1e-9


def test_quintic_boundary_conditions():
    q0, qf, vf = np.zeros(2), np.array([1.0, -0.5]), np.array([2.0, 1.0])
    t, q, qd, qdd = trajectory.sample(q0, qf, vf, 1.0, 0.01)
    assert np.allclose(q[0], q0) and np.allclose(q[-1], qf, atol=1e-9)
    assert np.allclose(qd[0], 0) and np.allclose(qd[-1], vf, atol=1e-9)
    assert np.allclose(qdd[0], 0) and np.allclose(qdd[-1], 0, atol=1e-9)


def test_plan_throw_end_to_end():
    q_start = np.deg2rad([0, -20, 30, -10, 0, 0])
    plan = throw_planner.plan_throw(
        target_xy=[0.30, 0.0], release_xyz=[0.12, 0.0, 0.20], box_top_z=0.0,
        q_start=q_start, qd_max_rad_s=np.deg2rad(3000),  # generous: tests the maths only
    )
    assert plan.feasible, plan.reason
    v_tip = kin.jacobian(plan.q_release)[:3, :] @ plan.qd_release
    assert np.allclose(np.linalg.norm(v_tip), plan.speed, rtol=1e-3)
    assert np.allclose(plan.q[-1], plan.q_release, atol=1e-9)
    assert np.all(plan.tau_peak >= 0)


def test_plan_throw_reports_speed_limit():
    q_start = np.deg2rad([0, -20, 30, -10, 0, 0])
    plan = throw_planner.plan_throw(
        target_xy=[0.45, 0.0], release_xyz=[0.12, 0.0, 0.20], box_top_z=0.0,
        q_start=q_start, qd_max_rad_s=np.deg2rad(100),
    )
    assert not plan.feasible and "deg/s" in plan.reason and plan.max_speed_possible > 0
