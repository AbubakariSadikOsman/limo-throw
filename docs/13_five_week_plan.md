# 13. Suggested five-week plan and report outline

Adapt to your deadlines. Each week ends with something you can show.

| Week | Focus | Deliverable | Docs |
|------|-------|-------------|------|
| 1 | Setup, safety, connection | Laptop environment working; arm connected (Bluetooth or USB); read-only test passes; first slow motion | 01-05 |
| 2 | Kinematics + Jacobian + simulation | Verified DH model (RMS error vs. controller); IK/Jacobian tests; RViz/MoveIt comparison; workspace plot | 06, 09 |
| 3 | Dynamics + throw planning | Dynamics model with real masses; projectile planner; feasibility study (distances, release geometry); simulated throws | 07, 08, 09 |
| 4 | Real robot throws | Calibrated speed mapping and release latency; throws at 3 distances; vision colour detection and hand-eye calibration | 10, 11 |
| 5 | Evaluation + report | Trials (≥10 per distance), analysis figures, error discussion, improvements (bias correction, USB vs Bluetooth) | 11 |

If you fall behind, cut in this order: (1) full colour sorting with vision
(use fixed pick positions), (2) Gazebo (keep offline simulation), (3) extra
distances (keep two).

## Report outline

1. **Introduction:** problem, platform (LIMO Cobot + myCobot 280), objectives, scope.
2. **Related work:** TossingBot (Zeng et al., 2019); manipulator kinematics and dynamics (Siciliano et al., 2009).
3. **Modelling**
   - Kinematics: DH table, FK, IK method, verification result.
   - Jacobian: velocity mapping, singularities, minimax joint-velocity choice.
   - Dynamics: Lagrangian model, assumptions, parameter sources.
   - Trajectory: quintic with boundary velocity.
   - Projectile: equations and release planning.
4. **Implementation:** Python 3 + ROS 2 architecture (node diagram), Bluetooth link, vision pipeline.
5. **Simulation results:** feasibility, joint velocity and torque, sensitivity to release timing.
6. **Hardware experiments:** calibration, protocol, results (hit rate, error, prediction error), Bluetooth vs. USB.
7. **Discussion:** error sources (timing jitter, model assumptions, grasp variation), limits of the arm (joint speed), what a learned residual could add.
8. **Conclusion and future work.**
9. **Appendix:** parameters, code listing pointers, raw data CSV.

## Honest-limitations checklist for the discussion

- Ideal projectile without drag or spin.
- Link masses and inertias: source and uncertainty.
- Controller executes its own profile; the quintic is a design model.
- Bluetooth timing jitter and measured spread.
- Joint-speed limit of the servos bounds the achievable throwing distance.
