![KINETRA — conceptual vector banner](assets/brand/kinetra-hero-vector.svg)

<p align="center">
  <img src="assets/badges/release.svg" alt="Release: v1.0.0" height="20">
  <img src="assets/badges/license.svg" alt="License: Apache 2.0" height="20">
  <img src="assets/badges/cpp.svg" alt="C++: 20" height="20">
  <img src="assets/badges/cmake.svg" alt="CMake: 3.22.1" height="20">
</p>

<p align="center">
  <img src="assets/badges/mujoco.svg" alt="MuJoCo: 4.2.0" height="20">
  <img src="assets/badges/eigen.svg" alt="Eigen: 3.4.0" height="20">
  <img src="assets/badges/threejs.svg" alt="Three.js: r160" height="20">
  <img src="assets/badges/doctest.svg" alt="doctest: 2.5.3" height="20">
</p>

<p align="center">
  <img src="assets/badges/ubuntu.svg" alt="Ubuntu: 22.04" height="20">
  <img src="assets/badges/environment.svg" alt="Environment: WSL2" height="20">
  <img src="assets/badges/gcc.svg" alt="GCC: 11.4" height="20">
  <img src="assets/badges/architecture.svg" alt="Architecture: x86-64" height="20">
</p>

CMake and the third badge row describe the observed R4 reproduction environment (Ubuntu 22.04.5, GCC 11.4.0); they are not minimum requirements or a compatibility matrix. Historical Phase 5.2-C benchmarks have separate provenance; see [REPRODUCING.md](REPRODUCING.md) and the runtime section below.

# KINETRA 金特拉

English · [简体中文](README.zh-CN.md)

**Robotics & Control Research Platform** — Precision through control

A C++20 robotics research and simulation platform for contact-rich manipulation, integrating seven-DOF modeling, control, planning, simulation and performance measurement. All experimental results are historical simulation or software measurements, not physical robot validation or industrial certification.

## KINETRA Showcase V3

A 92-second presentation of the KINETRA robotics research platform, featuring manipulator simulation, control and visualization.

<p align="center">
  <a href="https://github.com/JohnScheuer/kinetra/releases/download/v1.0.0/KINETRA_Showcase_V3.mp4">
    <img src="assets/brand/kinetra-showcase-v3.jpg" alt="KINETRA Showcase V3: simulated robotic manipulator; play video" width="960">
  </a>
</p>

<p align="center">
  <a href="https://github.com/JohnScheuer/kinetra/releases/download/v1.0.0/KINETRA_Showcase_V3.mp4">Watch KINETRA Showcase V3 — 92-second MP4</a>
</p>

## Project overview

KINETRA provides a modular software environment for studying manipulator motion, contact interaction and simulation-based evaluation. The project combines reusable native components with experiment and visualization tools; the evidence in this package is historical and remains qualified.

## Engineering highlights

The selected capabilities include redundant 7-DoF modeling, native kinematics and dynamics, force/position hybrid control, adaptive contact control, motion planning, safety supervision, fixed-step runtime and telemetry, replay visualization and experimental evaluation. The detailed claims and boundaries are documented below.

## System architecture

![System architecture](assets/brand/01-system-architecture.svg)

KINETRA separates task references, controller decisions, safety mediation and simulation. The episode owns contact estimation and telemetry. `SafetySupervisor` is the sole creator of `SafeTorque`, mediating requested torque before the simulator step.

Native modules under `include/kinetra` and `src` cover robot modeling, SE(3), kinematics, dynamics, trajectories, planning, control, contact estimation, safety, tasks, scenes and telemetry. MuJoCo supplies the simulation plant; native dynamics are distinct from MuJoCo's contact solver.

```mermaid
flowchart LR
  Apps[Demo / experiments / benchmark / replay export] --> Episode[Episode orchestration]
  Episode --> Task[Task reference and state machine]
  Task --> Controller[Controller variants]
  Controller --> Safety[SafetySupervisor]
  Safety --> Sim[MuJoCo Simulator]
  Sim --> Obs[Observation and contact estimate]
  Obs --> Task
  Episode --> Telemetry[TelemetryFrame / bounded SPSC ring / CSV]
  Telemetry --> Evidence[Experiment and benchmark records]
  Evidence --> Web[Local Control Center: data.js / app.js / scene.js]
  Model[RobotSpec and SceneSpec] --> Episode
  Kinematics[Kinematics] --> Controller
  Dynamics[Dynamics] --> Controller
  Planner[CollisionChecker / RRT-Connect] --> Task
```


Four verified Mermaid diagrams are available in [`diagrams/`](diagrams/): high-level architecture, control loop, runtime instrumentation and simulation/visualization.



### Control loop

```mermaid
flowchart TD
  Tick[Fixed-step episode tick] --> Observe[Simulator observation]
  Observe --> Estimate[ContactEstimator and task-facing estimate]
  Estimate --> Ref[Task reference / phase / desired wrench]
  Ref --> Compute[Selected controller: PD+g / computed torque / impedance / hybrid / adaptive]
  Compute --> Request[Requested torque and controller diagnostics]
  Request --> Guard[SafetySupervisor validates and mints SafeTorque]
  Guard --> Step[MuJoCo Simulator step]
  Step --> Frame[TelemetryFrame and episode status]
  Frame --> Tick
```

### Runtime instrumentation

```mermaid
flowchart LR
  Episode[Episode tick] --> Stage[Controller and other-stage timing]
  Stage --> Bench[kinetra_bench workloads and repetitions]
  Episode --> Frame[Fixed-size TelemetryFrame]
  Frame --> Ring[Bounded SPSC ring]
  Frame --> CSV[CSV writer / experiment artifacts]
  Bench --> JSON[Benchmark JSON, metadata, resource inventory, raw CSV]
  Ring --> Consumer[Instrumentation consumer]
  CSV --> Consumer
  JSON --> PerformanceLab[Selected Performance Lab evidence]
```

### Simulation and visualization

```mermaid
flowchart LR
  Scene[SceneSpec / robot and task parameters] --> Sim[MuJoCo-backed Simulator]
  App[kinetra_experiments / demo] --> Episode[Episode and Task] --> Sim
  Episode --> Export[Replay exporter / recorded JSON]
  Export --> Data[web/js/data.js loader and catalog]
  Data --> AppJS[web/js/app.js Control Center]
  AppJS --> SceneJS[web/js/scene.js rendering and controls]
  SceneJS --> Three[Three.js r160 + OrbitControls]
  R1AR[9 recovered JSON recordings; contemporary provenance] --> Data
```

## Robotics engine

![Robotics engine](assets/brand/02-robotics-engine.svg)

The KR7 architecture targets a redundant seven-DOF manipulator. Native kinematics expose forward kinematics and Jacobian operations; rigid-body dynamics include mass matrix, bias/gravity and inverse dynamics. The design specifies damped least-squares inverse kinematics with adaptive damping and classifications for joint limits, singularities and unreachable targets. Historical numerical checks are software/simulation evidence, not physical metrology.

## Adaptive contact control

![Adaptive contact control](assets/brand/03-adaptive-control.svg)

Controller variants include PD with gravity compensation, computed torque, Cartesian impedance, hybrid force/position control and adaptive contact control. The adaptive controller is contact-gated and bounded. Task-facing contact estimates are separate from simulator ground truth.

For high-friction surface contact (μ = 0.7, seeds 25–28), the mean force RMS error across four seeds was 3.96465 N for hybrid, 2.64592 N for low-bandwidth hybrid and 0.095878 N for adaptive control: approximately 97.58% lower than hybrid. Under a separate 4 N disturbance, adaptive RMS was 0.335559 N versus 0.276811 N for hybrid. Improvement is scenario-specific.

![adaptive-force-error](assets/charts/adaptive-force-error.svg)

## Motion planning

![Motion planning](assets/brand/04-motion-planning.svg)

RRT-Connect planning with shortcutting uses a discrete collision checker. Path reports include clearance, length, smoothness/manipulability and joint margins. Discrete checks do not prove continuous collision freedom. Safety paths include torque, force and task limits, fault handling and finite-result checks around LDLT solves.

## High-performance runtime

![High-performance runtime](assets/brand/05-runtime.svg)

Fixed-step episode execution, bounded telemetry interfaces, CSV output and benchmark tooling support performance analysis. The values below are attributed to three historical Release repetitions by the Phase 5.2-C report. The three archived benchmark records identify GCC 11.4.0, Release and single-threaded wall-clock microbenchmarks on WSL2, but their medians of run medians do not reproduce the table. Exact linkage of the reported values to those runs, CPU identity and complete build flags remain unestablished. This is a permanent provenance limitation of the supplied evidence. The observed R4 reproduction environment is separate and is not evidence of the original benchmark environment.

| Operation | Reported median (µs) |
|---|---:|
| Mass matrix | 2.783 |
| Hybrid controller | 5.289 |
| Adaptive controller | 5.197 |
| Physics tick | 6.403 |
| Whole episode tick | 12.780 |

A separate scheduler benchmark observed zero misses in three repetitions of 1,000 samples at a 1 ms period. These are host/build/workload-specific observations, not WCET or integrated deadline guarantees. The 1 kHz target is aspirational.

![runtime-latency](assets/charts/runtime-latency.svg)

## Simulation & Control Center

![Simulation & Control Center](assets/brand/06-control-center.svg)

MuJoCo-backed tasks cover free-space tracking, surface contact, peg insertion, obstacle avoidance and robustness. The local web Control Center uses HTML/CSS/JavaScript, Three.js r160 and OrbitControls for replay and trajectory, pose, contact, force, latency and safety views.

Nine recovered JSON resources contain 7,384 frames. Their structural compatibility was checked; historical byte identity and numerical validity were not established. The six following owner-supplied manual screenshots are included as editorial visuals. They are not automated capture receipts and are not cryptographically linked to exact replay frames.

Both interfaces rendered, but their aggregate datasets were unavailable in the temporary manual capture workspace: Controller Comparison did not load `experiment_summary.json`, and Performance Lab did not load the expected `results/runs/` evidence. These observations are limited to that workspace and do not establish defects in the original repository or loss of historical evidence.


| Manipulator and trajectory view | Manipulator above a surface |
|---|---|
| ![Manipulator and trajectory view](assets/replay/01-trajectory-tracking.PNG) | ![Manipulator above a surface](assets/replay/02-surface-contact.PNG) |
| Manipulator above a fixture | Manipulator beside a rectangular obstacle |
| ![Manipulator above a fixture](assets/replay/03-adaptive-high-friction.PNG) | ![Manipulator beside a rectangular obstacle](assets/replay/04-peg-in-hole.PNG) |
| High-friction adaptive contact (visible label) | Control Center |
| ![High-friction adaptive contact (visible label)](assets/replay/05-obstacle-avoidance.PNG) | ![Control Center](assets/replay/06-control-center.webp) |

The screenshot stored as `05-obstacle-avoidance.PNG` visibly labels the scenario `surface high friction mu0p7 · adaptive`, time 7.04 s, phase `Track`, normal force 10.82 N and contact `YES`; its former obstacle-avoidance caption was unsupported. These are instantaneous interface values, not aggregate metrics. The other cropped screenshots use neutral descriptions of visible geometry because exact scenario associations are unestablished. Original image bytes and filenames are preserved; no exact historical replay-frame correspondence is asserted.

## Experimental validation

![Experimental validation](assets/brand/07-validation.svg)

Historical Phase 5.2-C results:

| Validation | Result |
|---|---:|
| Release cases | 46/46 |
| Debug ASan/UBSan cases | 46/46 |
| Assertions per configuration | 89,184/89,184 |
| Multiseed outcomes | 64 PASS / 8 DEGRADED / 0 FAIL |
| Adaptive subset | 24/24 PASS |

The multiseed campaign covers six conditions, three variants and four seeds. Hybrid and low-bandwidth hybrid each recorded 20 PASS and 4 DEGRADED. Separate open-loop FAIL and expected-abort results are outside those 72 outcomes.

Each scoped historical comparison covered 34 CSV files, 482,472 rows and 35,702,928 non-timing fields with zero differences; 1,938 JSON leaves had zero unexpected differences, with 154 JSON paths excluded. Timing and provenance exclusions apply. This is not universal numerical equivalence. External MuJoCo sanitizer instrumentation is not established.

![engineering-validation](assets/charts/engineering-validation.svg)

![multiseed-outcomes](assets/charts/multiseed-outcomes.svg)

## Technology stack

![Technology stack](assets/brand/08-technology-stack.svg)

| Layer | Technology |
|---|---|
| Native engine | C++20 |
| Linear algebra | Eigen 3.4.0 |
| Simulation | MuJoCo 4.2.0 |
| Build | CMake |
| Tests | doctest 2.5.3 |
| Visualization | Three.js r160, OrbitControls |

Release and Debug ASan/UBSan reproduction commands, observed R4 and R4-R1 results, dependencies and limitations are documented in [REPRODUCING.md](REPRODUCING.md). R5 did not execute those commands.

## Technical limitations and evidence

All experiments are simulation-derived. No physical robot deployment, sim-to-real validation, certified safety, industrial certification, hard-real-time guarantee or WCET result is established. Eight of 72 multi-seed outcomes were DEGRADED. Adaptive control is not universally superior: its force RMS was worse than hybrid in the reported 4 N disturbance condition. Discrete collision checking does not prove continuous collision freedom. The estimated-force 3 N task-abort threshold was exceeded, with a recorded peak of 3.66979 N; it is not a physical force ceiling. Historical MuJoCo contact initialization warnings and timing/provenance exclusions remain qualifications.

Evidence sources: `docs/MASTER_SPEC.md`, `docs/PHASE_5_2_REPORT.md`, `docs/CONTINUITY_CHECKPOINT.md` and historical `results/runs/phase52c-final-20261224-0351/`. Experimental data are included as a separate asset of the adopted v1.0.0 distribution. Release payload checksums are provided in `KINETRA-Profile-B-RC-SHA256SUMS.txt`.

## Reproducibility and evidence

Numerical claims map to the authenticated R3-A metrics inventory and claim-to-evidence map, reviewed against the authenticated Phase 5.2-C report, experiment summary and three archived benchmark records. The runtime report-to-record discrepancy is disclosed above. Timing and provenance exclusions remain part of the documented comparison scope. No new qualification campaign was run for R3-D.

## Author

**João Felipe de Souza** · KINETRA robotics and control engineering research project.

## License

The owner-adopted Apache-2.0 decision applies to first-party material the copyright holder has authority to license. Copyright 2026 João Felipe de Souza. Third-party components retain their respective licenses and notices. CosmosPro and other third-party rights qualifications remain unresolved; this is not legal certification. Showcase V3 is documentarily accepted with qualifications as a separate asset of the adopted distribution; see [Showcase V3 rights and provenance](SHOWCASE-V3-RIGHTS.md). The first-party license does not automatically apply to the video.
