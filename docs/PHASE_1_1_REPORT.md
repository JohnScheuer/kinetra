# KINETRA Phase 1.1 Report — Functional Hardening and Evidence Integrity

Date: 2026-12-23 · Workspace: this worktree (branch `master`) · Disposition: **PASS_WITH_QUALIFICATIONS**
(see §2 and §4; the qualifications are the sanitizer run predating the exporter-only patch, and the
unchanged Phase 1 limitations)

All results are from simulation (MuJoCo). This phase hardens evidence integrity; it does not change
validated controller/kinematics mathematics and does not begin the visual redesign.

## 1. Corrections implemented

### 1.1 Safety telemetry (UNKNOWN, never inferred safe)
- `TelemetryFrame` gains `safety_valid` / `fault_valid` (CSV `,safety_valid,fault_valid`). The episode
  sets them to 0 only when the supervisor produced no output for that tick, so a missing observation is
  distinguishable from a confirmed NORMAL.
- Dashboard (`web/js/app.js`): missing validity flags, non-finite values, or a non-integer / negative /
  out-of-range enum render **UNKNOWN**. A confirmed fault (`fault != none`) outranks UNKNOWN and renders
  **FAULTED**; only a valid, fault-free state renders **NORMAL**.
- Terminal fault frames are preserved in CSV and JSON recordings: the demo loops now run
  `for (;;) { alive = ep.tick(); record(frame); if (!alive) break; }` so the final Faulted frame is
  recorded instead of dropped.
- Regression tests: `test_phase11.cpp` "telemetry validity fields round-trip" and
  "terminal fault frame is preserved in recordings" (last recorded frame equals the terminal frame and
  carries the latched fault).

### 1.2 Simulation integrity
- `SimIntegrity` (warning counters, `nan_resets`, `time_discontinuities`, `last_time_gap`) is sampled
  from `mjData::warning` and the simulation clock every step and exposed on `GroundTruth`.
- A non-clean run is never classified as clean execution: the experiment classifier marks it DEGRADED,
  and a simulation-time discontinuity is INVALID.
- QPOS instability investigation: `MUJOCO_LOG.TXT` contains six "Nan, Inf or huge value in QPOS …
  simulation is unstable" entries, in two classes:
  - **Deliberately injected (attributable).** The entries at 13:38:16 and 13:38:39 fall inside the
    ASan/UBSan test run started ~13:37, and the only code that writes non-finite state is the
    intentional NaN injection in `test_phase11.cpp` (auto-recovered non-finite state test) and
    `test_safety.cpp` (non-finite state and reset-rejection cases). MuJoCo auto-resets these; the new
    `SimIntegrity` counters record them as non-clean.
  - **Historical, origin unverified.** The entries at 12:16:21, 13:13:41, 13:15:06 and 13:17:04 predate
    the current fixes and were not written by any currently-instrumented run; their origin has not
    been verified and they are not claimed to be test injections. They are left in the log rather than
    deleted, so the record stays honest.
  The regenerated experiment suite shows no integrity warnings, so this is not a numerical defect of
  normal runs; instability is now recorded rather than silently treated as clean.

### 1.3 Experiment integrity (verdicts)
- Task completion, acceptance criteria, fault state and the experiment verdict are separate fields.
- Verdicts: PASS / DEGRADED / FAIL / EXPECTED_ABORT / INVALID with documented precedence
  (documented in each `experiment_summary.json` under `verdict_semantics`).
- `EXPECTED_ABORT` requires an *observed* task abort for the scenario's expected cause; scenario
  configuration alone is insufficient. The cause is a typed `TaskFailure` (`Task::failureCause()`),
  not a message substring, because the previous substring default ("force limit") never occurred in
  the actual reason ("estimated contact force exceeded task limit"). The C-group JSON records
  `abort_expected_cause`, `abort_observed` and `failure_cause` as evidence, and a scenario that
  expected an abort but saw none is FAIL.
- No result is classified PASS because `status == 1` alone: the dashboard never upgrades a legacy
  entry without a verdict to PASS (it shows INVALID; `status == 2` still shows FAIL). `task_completed`
  in the E-group JSON stays an independent task outcome (the task reported success), never a synonym
  for a PASS verdict.
- Metrics with no valid measurement are `null`, never 0.
- Seed metadata corrected and explicit (`seeds` block).
- Normal force (`*_normal_force_N`, from the contact normal) is reported separately from total contact
  magnitude.

### 1.4 Safety supervisor
- `requestReset()` validates against complete current observations (collision from ground truth,
  heartbeat, requested torque) rather than partial ones.
- A fault latched in the current tick commands simulated braking in the same tick (clamped gravity
  compensation − brake damping), verified by `test_phase11.cpp` "newly latched fault brakes in the same
  tick". The simulation-only safety disclaimer is preserved.
- Same-tick braking for persistent torque saturation: reviewing the regression test proved the
  original claim wrong. `freshly_latched` was computed before the saturation latch, so on the tick a
  `TorqueSaturationPersistent` fault crossed its threshold the braking block did not run. `src/safety.cpp`
  now computes the flag after the latch. The threshold semantics are explicit: the fault latches on
  the first tick whose accumulated saturation time strictly exceeds `saturation_fault_time` (by more
  than 1e-9 s of floating-point accumulation noise), and the test uses an exactly representable
  timestep with an exact expected tick count. Covered by `test_phase11.cpp` "persistent torque
  saturation latched mid-tick still brakes in that same tick" (asserts the exact latch tick,
  `braking`, and that the commanded torque equals the clamped gravity compensation rather than the
  saturated request) — validated in the final re-run (§2).

### 1.5 Performance evidence units
- Reconciled across source, benchmark, dashboard, READMEs and this report: telemetry `ctrl_us`/`tick_us`
  are microseconds, `plan_ms` is milliseconds; the control period is 1 ms, the physics timestep 0.5 ms.
- Corrected the completion report's latency line, which had conflated µs with ms (it read ~7.3 ms tick /
  ~6.7 ms controller; the benchmark's physics tick is 7.19 **µs**). Measured control-loop means from
  the recorded A-group runs: PD+gravity tick 0.35 ms (controller 0.17 ms); computed torque 1.49 ms
  (1.31 ms); Cartesian impedance 1.97 ms (1.79 ms); hybrid 1.99 ms (1.81 ms).
- No hard real-time guarantee is claimed anywhere.

## 2. Validation evidence

| Check | Command | Result |
|---|---|---|
| Release build | `cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build` | PASS |
| Release tests | `ctest --test-dir build --output-on-failure` | PASS — final re-run: 32 test cases passed, 4081/4081 assertions passed, 0 failed, 0 skipped |
| New Phase 1.1 tests | `./build/kinetra_tests -tc="*" -sc=phase11*` | 5 cases, 23 assertions passed |
| ASan/UBSan build | `cmake -S . -B build-asan -G Ninja -DCMAKE_BUILD_TYPE=Release -DKINETRA_SANITIZE='address;undefined'` | PASS |
| ASan/UBSan tests | `./build-asan/kinetra_tests` | PASS (no sanitizer diagnostics) — ran before the final exporter-only patch; that patch touches results export only, so this is a qualification, not a clean re-run of the final tree |
| Experiments regenerated | `./build/kinetra_experiments results` | PASS on re-run with the typed `EXPECTED_ABORT` rule: valid JSON, schema `kinetra_experiment_summary_v1`, verdicts PASS 17 / EXPECTED_ABORT 1 / DEGRADED 1 / FAIL 1; simulation integrity clean in 20/20 trials |
| Dashboard recordings | recording generation over the regenerated results | All nine recordings regenerated and validated; terminal frame preserved in every recording; terminal timestamp delta 1 ms; terminal safety and fault validity confirmed |
| Dashboard UNKNOWN precedence | node harness over the `renderCurrent` predicate (11 cases) | PASS — valid normal→NORMAL, valid faulted→FAULTED, missing `safety_valid`/`fault_valid`, invalid enums, NaN and non-integer fault→UNKNOWN, a confirmed fault (state or bits) outranks UNKNOWN, empty→UNKNOWN |
| Robustness panel vs. schema | `node --check` (after substituting Node-12-unsupported `?.`/`??`) | SYNTAX-OK; consumes `verdict`, null metrics and the renamed force/depth fields; fed by the nine validated recordings above |
| JSON valid / verdicts explicit | parse `results/experiment_summary.json` | PASS — regenerated summary parses; C-group carries `abort_expected` / `abort_observed` / `failure_cause` |
| New saturation-latch test | `./build/kinetra_tests -tc="persistent torque saturation*"` | PASS in the final re-run. History: an earlier Release run failed at `CHECK(ticks >= n - 1)` (500 >= 501) because `sat_t_` accumulated `0.001` in floating point, landing a few ULPs above 0.5. Threshold semantics are now explicit (latch only when the accumulated time strictly exceeds the limit by more than 1e-9) and the test uses an exactly representable timestep (2^-10 s) with an exact expected tick count (513). |
| Final Release + ASan/UBSan re-run | `ctest --test-dir build`, `./build-asan/kinetra_tests` | Release re-run PASS (32 cases, 4081 assertions). Sanitizers passed before the final exporter-only patch; not re-run on the final tree (qualification). |

The FAIL verdict in the final experiments run is the pre-existing `flat_open_loop_offset` baseline
(open-loop force offset does not settle) and the DEGRADED verdict is the high-friction surface
(µ0.7, ~3.946 N RMS force error, contact duty 0.88, no settle) — both are preserved as negative
results, not removed.

Measurement conditions for the benchmark numbers: Release build (`-O2 -DNDEBUG`), single process on this
WSL2 workspace, wall-clock means over the recorded A-group runs; not a real-time measurement.

## 3. Changed files

- `include/kinetra/sim.hpp`, `src/sim.cpp` — `SimIntegrity`, warning/clock sampling.
- `include/kinetra/safety.hpp`, `src/safety.cpp` (see below) — same-tick braking, reset validation.
- `include/kinetra/episode.hpp`, `src/episode.cpp` — validity flags, complete reset observations,
  `simIntegrity()`.
- `include/kinetra/telemetry.hpp`, `src/telemetry.cpp` — validity fields.
- `apps/kinetra_demo.cpp` — terminal-frame recording, JSON validity fields.
- `apps/kinetra_experiments.cpp` — verdict classifier, null-safe metrics, seeds, integrity, semantics.
- `web/js/app.js`, `web/styles.css` — UNKNOWN / FAULTED rendering; the robustness panel now consumes
  the explicit `verdict` (a legacy entry without one is INVALID, never PASS from status alone), null
  metrics, and the renamed force/depth fields (`mean_normal_force_N`, `peak_normal_force_N`,
  `force_err_rms_N`, `insertion_depth_mm`).
- `tests/test_phase11.cpp` (new) — regression tests (same-tick braking, including mid-tick torque
  saturation latch; complete-observation reset; terminal-frame preservation; telemetry validity
  round-trip; auto-recovered non-finite state).
- `README.md`, `README.zh-CN.md`, `docs/CONTINUITY_CHECKPOINT.md`,
  `docs/FUNCTIONAL_COMPLETION_REPORT.md`, this report.

## 4. Remaining limitations

- The 1 kHz control target is aspirational; the measured mean tick exceeds 1 ms for three of four
  controllers on this workspace. No hard real-time guarantee.
- High-friction surface tracking remains DEGRADED (does not settle); force-abort can briefly overshoot
  the task limit; peg success is a fraction of hole depth. These are unchanged from Phase 1.
- Simulation only; no hardware, no certified safety.
- MuJoCo may auto-recover a non-finite state with a warning; that is now recorded as non-clean, but the
  underlying solver transient is MuJoCo's, not corrected here.
- Four historical QPOS warnings in `MUJOCO_LOG.TXT` (12:16, 13:13–13:17) have unverified origin; they
  were not reproduced or attributed. The log was not deleted.
- The sanitizer run predates the final exporter-only patch (results export code only; not re-run on
  the final tree). This is the main qualification of the PASS_WITH_QUALIFICATIONS disposition.
- The high-friction surface remains DEGRADED and the open-loop baseline FAILs; neither was fixed in
  Phase 1.1 (see §2). The high-friction case is the target of Phase 2 work.
