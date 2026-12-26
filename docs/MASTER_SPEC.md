# KINETRA — Contact-rich robotic manipulation and control engine
Research-oriented C++20 simulation prototype for a redundant seven-DOF manipulator, using Eigen and MuJoCo. CPU baseline; GPU acceleration only when justified by measurements. No physical robot deployment or certified safety claims.

## Architecture and requirements
Preserve modular robot model, SE(3)/SO(3), kinematics, dynamics, estimation, trajectory, planning, controllers, contact, safety, simulation, runtime and telemetry. Explicit SI units, frames, wrench conventions, ownership and RAII. Document native algorithms versus library delegation. Plausible MJCF mass/inertia, actuators, force/torque sensing, obstacles and precision fixtures.

Validate FK/Jacobian/Jdot using finite differences and MuJoCo; DLS IK with adaptive damping, null-space objectives, joint limits, singularity and unreachable classifications. Validate mass matrix SPD, bias/gravity conventions, forward/inverse dynamics roundtrip and energy behavior. Preserve existing mathematical code unless a demonstrated defect requires change.

Implement smooth constrained trajectories and deterministic collision-aware redundant planning. Report clearance, path length, smoothness, manipulability and joint limits; disclose discrete collision-check limitations.

Compare PD+gravity, computed torque, Cartesian impedance and hybrid force/position control. Define task subspaces, reference frames, wrench-to-torque mapping, saturation, anti-windup and null-space behavior; avoid double gravity compensation. Contact estimation separates sensor measurements from simulation truth; characterize noise, bias, filtering, hysteresis, free/approach/acquisition/stable/loss/recovery/fault transitions.

Experiments: A free-space tracking; B surface normal force; C peg-in-hole with pose and contact variation; D redundant obstacle avoidance; E robustness across friction, noise, stiffness, disturbances and seeds. Report RMS pose/force errors, peaks, settling, success/failure, violations and recovery; retain raw data.

Fixed-step deterministic simulation, monotonic scheduling, bounded telemetry, lifecycle and allocation/concurrency correctness. Interactive 1 kHz target is aspirational, not hard real-time. Independent simulation safety checks for limits, nonfinite values, collision, watchdog, latched stop and explicit reset; fault injection required.

Interactive local 3D dashboard: actual and target poses, trajectories, frames, obstacles, fixture, wrench vectors, joint/torque plots, contact state, latency and safety; experiment selection, start/pause/reset/replay. Headless execution and offline data replay. No fabricated visualization data.

Validation: numerical/unit/integration/fault/replay tests; Release and Debug ASan/UBSan; TSan where applicable. Benchmark FK, Jacobian, IK, dynamics, controller, physics, planning, telemetry and scheduling with warmup, samples, mean/median/p95/p99/max and raw CSV. Report failures, limitations and threats to validity. English and Simplified Chinese README, architecture diagrams, reproducible quickstart, competency evidence matrix and AI assistance disclosure. No unsupported novelty or authorship claims.
