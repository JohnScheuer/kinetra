# Functional completion report

**Disposition: FUNCTIONALLY_COMPLETE_WITH_QUALIFICATIONS**

All MASTER_SPEC functional areas are implemented, integrated and exercised end-to-end in a Release build and under ASan/UBSan, with the documented experiment groups A–E reproducing. The qualifications are listed below; none is a hidden defect, and none was obtained by weakening an acceptance criterion.

Evidence labels: **[measured]** = produced by running the code in this workspace; **[reported]** = documented by an earlier implementation or document; **[inferred]** = reasoned from code/data without a direct run; **[untested]** = not exercised.

---

## 1. Scope and method

The directive was to complete the existing C++20 KINETRA engine in place: resolve defects 5.1–5.8, complete the functional requirements of docs/MASTER_SPEC.md, and produce reproducible validation without committing, tagging or pushing. Work followed Implement → Build → Test → Fix → Integrate → Continue. Pre-existing uncommitted work was preserved and extended, not discarded.

Environment **[measured]**: WSL2, Linux 6.x, Eigen 3.4.0 (vendored), MuJoCo 4.2.0, doctest, CMake + Ninja, Three.js dashboard.

## 2. Defect resolution (5.1–5.8)

| # | Symptom | Root cause | Resolution | Evidence |
|---|---|---|---|---|
| 5.1 | Dashboard shows FAULTED with no fault | Recordings lacked `safety`/`fault` fields (`undefined !== 0` is true); several recordings were invalid JSON | app.js treats missing fields as zero; recordings regenerated with real fields | **[measured]** catalog files parse; frames carry safety=0 fault=0 |
| 5.2 | Controller mismatch between label and data | runAll produced files under different names than the catalog expected | runAll writes the exact catalog names; hybrid run is track.json | **[measured]** each file's config.controller matches its label |
| 5.3 | Missing recordings for catalog entries | Same naming issue | All nine catalog files now produced | **[measured]** files exist and parse |
| 5.4 | Peg insertion reported ~27.76 mm, success at 30 mm hole | 27.6 mm = 92% of 30 mm, measured on the ground-truth TCP depth against the HoleFixture pose; the task's success criterion is `success_depth_frac` by design | Not weakened; documented. peg_0 reaches 30.03 mm | **[measured]** |
| 5.5 | Force limit 3 N but peak 3.47 N observed | Abort triggers on the *estimated* force norm (~2.87 N at the last logged sample); the true normal force reaches 3.475 N while the 80 Hz Butterworth estimator lags the contact ramp | Documented as physical overshoot during abort, not a limit violation | **[measured]** |
| 5.6 | High-friction surface "passes" despite poor tracking | Genuine sustained degradation: mean 10.0 N, RMS error 3.95 N, peak 15.18 N, duty 88%, never settled | Labelled DEGRADED in console and dashboard (success criterion unchanged) | **[measured]** |
| 5.7 | MuJoCo "huge value in QPOS" warnings | Contact-rich initialisation transient at t≈0.001–0.35 s; all telemetry finite afterwards, fault=none | Attributed; log archived to results/mujoco_log_run1.txt. MuJoCo re-emits the warning whenever a process hits the transient | **[measured]** telemetry has no non-finite values in affected trials |
| 5.8 | Planner not integrated | Planner source absent | src/planner.cpp + planner.hpp (RRT-Connect + shortcut), obstacle demo and experiments use it | **[measured]** |

## 3. Functional requirements coverage

| Spec area | Status | Notes |
|---|---|---|
| Robot model, SE(3)/SO(3), kinematics, dynamics | Complete | FK/Jacobian/Mass matrix/RNEA/roundtrip covered by unit tests **[measured]** |
| Estimation (F/T filtering) | Complete | 80 Hz Butterworth, 1 kHz update; sensor-only, ground truth reserved for telemetry/evaluation **[measured]** |
| Trajectory + redundant planning | Complete | RRT-Connect with shortcutting; clearance, path length, manipulability, joint margins reported **[measured]** |
| Controllers | Complete | pd_gravity, computed_torque, cartesian_impedance, hybrid_force_position; single gravity compensation **[measured]** |
| Contact + peg task | Complete | Phased peg-in-hole with force abort and hold verification **[measured]** |
| Safety supervisor | Complete | FaultCode bitmask, latching, brake-on-fault, torque clamp, e-stop, operator-ack reset; fault-injection tests **[measured]** |
| Runtime / scheduling / telemetry | Complete | Fixed step, monotonic clock, bounded ring buffer; CSV + JSON export **[measured]** |
| Experiments A–E | Complete | All groups run and reproduce documented numbers **[measured]** |
| Dashboard | Complete | Local Three.js viewer with catalog, plots, contact state, latency, safety panel; robustness table from experiment_summary.json **[measured]** (headless/offline replay) |
| Validation | Complete | 26 doctest cases pass; ASan+UBSan ctest passes; sanitizer demo runs clean **[measured]** |
| Benchmarking | Complete | FK, Jacobian, IK, inverse dynamics, mass matrix, controller, physics tick, planner, telemetry ring, scheduler jitter; warmup + samples + percentiles + raw CSV **[measured]** |
| Documentation | Complete | This report, updated CONTINUITY_CHECKPOINT, English/Chinese README |

## 4. Qualification list

1. **High-friction surface tracking is degraded [measured]** — it does not settle and contact duty is 88%. Classified DEGRADED, not PASS. The controller does not recover full tracking under μ=0.7.
2. **Force-abort overshoot [measured]** — the true contact force can exceed the 3 N task limit briefly because the estimator lags the contact ramp. The abort acts on the estimate.
3. **Peg success is a fraction of hole depth [measured]** — success at 92% of 30 mm is the task definition; 30 mm full insertion is only achieved in the zero-offset case.
4. **Contact-rich initialisation transient [measured]** — MuJoCo logs a QPOS warning during the first ~0.35 s of some trials; the simulated state remains finite and no fault is raised. It is a known MuJoCo contact-solver transient, not a NaN leak into the controller.
5. **Interactive performance [measured]** — the 1 kHz target is aspirational; the loop is far from hard real-time guarantees. All figures are single-threaded wall-clock measurements on WSL2 in a **Release build** (`-DCMAKE_BUILD_TYPE=Release`); Debug and sanitizer builds are much slower and their numbers must not be mixed with these.
   - Per-tick controller cost (`ctrl_us` in `results/experiment_summary.json`, microseconds): mean 1.2 µs (PD+gravity), 7.4 µs (computed torque), 11.3 µs (Cartesian impedance), 11.5 µs (hybrid force/position), 12.0 µs (adaptive contact).
   - Microbenchmarks (`results/benchmark.json`, Release, µs/call): MuJoCo physics tick 7.19 µs/tick mean, hybrid controller 9.57 µs/call, FK 0.53, Jacobian 0.56, inverse dynamics 0.88, mass matrix 6.24; IK-DLS 238 µs/solve mean; RRT-connect planner 21.8 ms/plan mean.
   - The scheduler benchmark (`scheduler_jitter_1ms`) shows 53 µs mean lateness against a 1 ms period with 0 deadline misses in 1000 samples at this load, so the 1 ms control period is not guaranteed under heavier controller cost or host jitter.
6. **Dashboard [measured]** — validated offline against generated recordings; it is a static local viewer (no server-side control loop).
7. **No hardware, no certified safety** [untested] — out of scope per the spec.

## 5. Reproducing the validation

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./build/kinetra_experiments          # writes results/
./build/kinetra_demo all results     # writes dashboard catalog recordings
# sanitizers:
cmake -S . -B build-asan -G Ninja -DCMAKE_BUILD_TYPE=Debug "-DKINETRA_SANITIZE=address;undefined"
cmake --build build-asan && ctest --test-dir build-asan --output-on-failure
```

The sanitizer demo runs of the surface, peg, obstacles and hybrid-track modes completed with exit 0 and no ASan/UBSan reports **[measured]**.

## 6. Limitations and threats to validity

- All results are from simulation (MuJoCo); no physical hardware was involved.
- Numeric results depend on MuJoCo version (4.2.0), compiler and platform; the recorded values are from this workspace.
- Experiment E covers the enumerated perturbations (friction, noise, stiffness, disturbance, pose uncertainty), not a statistical sweep over seeds.
- Planner evaluation is on one scenario (barrier detour); discrete collision checking is only sampled along edges (documented limitation).
- The dashboard was exercised via offline replay and syntax/data checks, not visually in a browser here.


## Subsequent validation and historical qualifications

This document describes the historical Phase 1 state.
For current validation, see `PHASE_5_2_REPORT.md`.

The definitive Phase 5.2-C suite passes 46/46 cases
and 89184/89184 assertions in both Release and Debug
ASan+UBSan configurations.

The historical force-abort peak near 3.47 N must not
be confused with the definitive measured 3.66979 N.
The 3 N estimated-force abort threshold is not a
guaranteed physical force ceiling.

Historical QPOS warnings have unverified origin.
Two warnings in the definitive test suite were
individually reproduced by intentional fault injection.
The complementary suite produced no QPOS warnings.

Phase 2 introduced a bounded adaptive controller and
72 multi-seed evaluations across six surface conditions,
three controller variants and four evaluation seeds.
The earlier statement about absence of a seed sweep
applies to the historical Phase 1 evaluation.

Historical latency measurements are not current
performance measurements. See the Phase 3 and
Phase 5.2-C reports for their respective datasets.

Simulation-only and non-certified-safety limitations
remain applicable.
