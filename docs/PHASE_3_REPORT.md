# KINETRA Phase 3 Report — High-Performance Robotics Runtime (hot-path optimization)

Status: implementation and local validation complete; **awaiting owner review**. Nothing committed.
Owner decisions are in `AGENTS.md`/`CLAUDE.md`; this report records what was done, what was measured,
and what was not.

## 1. Scope and starting point

Phase 3 target (MASTER_SPEC): fixed-step deterministic simulation, monotonic scheduling, bounded
telemetry, lifecycle/allocation/concurrency correctness, 1 kHz interactive target (aspirational, not
hard real-time), benchmarks with warmup/samples/percentiles/raw CSV, and honest reporting of
failures/limitations/threats to validity.

At resume there was no partial Phase 3 code. Phase 2 was closed (`PHASE_2_REPORT.md`) and the
working tree built cleanly. Governing principle applied: **establish the reproducible baseline
before optimizing the control-loop hot path.**

## 2. Baseline (before any change)

Environment (all runs): Ubuntu 22.04.5 on WSL2, AMD Ryzen 5 5600X (12 logical CPUs), g++ 11.4.0,
cmake 3.22.1, Ninja, `-O2 -DNDEBUG -Wall -Wextra -Wno-unused-parameter -std=c++20`, git head
`d585d21` with a dirty working tree (pre-existing uncommitted work).

Commands:
```
cmake -S . -B build-p3 -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-p3 -j12
./build-p3/kinetra_tests                       # 40 cases | 89109 assertions | 0 failed
./build-p3/kinetra_bench results/runs/phase3-baseline-20261223-172157/runN   # N = 1..3
```
Evidence: `results/runs/phase3-baseline-20261223-172157/{run1,run2,run3}` (+ `meta.txt`).

## 3. Hot path and identified costs

Per control tick: `Episode::tick` → sensors → estimator → task → controller → supervisor →
telemetry → `sim_.step`. All Eigen types are fixed-size, so the matrix temporaries do not heap
allocate; the costs found were redundant linear algebra and redundant forward kinematics:

| # | Where | Redundancy |
|---|-------|-----------|
| 1 | `operationalInertia()` + `dynamicNullProjector()` (`src/controllers.cpp`) | each did its own full `M.ldlt().solve(Identity())` — two 7x7 inversions per controller tick on the same `M` |
| 2 | `Kinematics::jacobianDot(q, qd)` | recomputed `forward(q)` although the controller already had `FkResult fk` |
| 3 | `Dynamics::massMatrix(q)` | called `inverseDynamics` 7 times, each recomputing `forward(q)` → 7 FK passes per mass matrix |
| 4 | controller `bias(q, qd)` | recomputed FK although `fk` was already available |

## 4. Changes (all behaviour-preserving)

- `src/controllers.cpp`: `Minv = M.ldlt().solve(I)` computed once per tick and shared by the
  operational inertia and the null-space projector. The public `operationalInertia(M, J, mu)` and
  `dynamicNullProjector(M, J, L)` keep their signatures and results (they now forward to
  internal `...FromInverse` helpers).
- `include/kinetra/kinematics.hpp`, `src/kinematics.cpp`: added `jacobianDot(const FkResult&, qd)`;
  the existing `jacobianDot(q, qd)` forwards to it after one `forward(q)`. Same formula, same loop.
- `include/kinetra/dynamics.hpp`, `src/dynamics.cpp`: private `inverseDynamicsFk(fk, ...)` holding
  the RNEA; `inverseDynamics` computes FK once then calls it; `massMatrix` computes FK once and
  reuses it for all 7 columns. `ext` torque now uses `kin_.jacobian(fk)` instead of
  `wrenchToTorque(q, ·)` (same Jacobian from the same FK). Added public `bias(const FkResult&, qd)`.
- `apps/kinetra_bench.cpp`: added `controller_adaptive`; added a whole-tick `Episode` breakdown
  (`episode_tick_total`, `episode_tick_controller_stage`, `episode_tick_other_stages`); added
  `benchmark_resources.json` (peak RSS via `getrusage`).

No gain, gain schedule, selection matrix, clamp, saturation epsilon, debounce or safety logic was
touched.

## 5. Numerical-equivalence evidence

Method: the **pre-change binary** (`build/kinetra_experiments`, built before any Phase 3 edit) and
the post-change binary were run on the identical deterministic workload
(`./kinetra_experiments <dir>`), and their outputs compared:

- CSV: every column of every `raw_*.csv`, row by row, excluding only the wall-clock columns
  `ctrl_us`/`tick_us` → **no differences** (all states, torques, forces, contact/safety flags and
  fault bits identical). Done after round 1 and again after round 2 (`results/runs/phase3-equivalence-20261223`,
  `results/runs/phase3-equivalence2-20261223`, each with a `README.txt`).
- JSON `experiment_summary.json`: only timing statistics differ (`mean/median/p95/p99/max` of
  `ctrl_us`/`tick_us`, `ctrl_us_mean`, `plan_ms`) plus `raw_csv` path strings.

Caveat recorded honestly: the first JSON walker had a bug (a `path` shadowed by a loop variable) that
made it miss nested diffs; the corrected walker gives the same conclusion, and the CSV check does not
depend on it. The evidence directory README notes this.

Sanitizers: a separate build (`build-p3-asan`, Debug, `-fsanitize=address,undefined`) runs the full
suite clean: 40 cases, 89109 assertions, no ASan/UBSan report.

## 6. Results (medians, µs; min–max across recorded runs)

| benchmark | baseline (3 runs) | after (opt1, opt1-instrumented, opt2) |
|---|---|---|
| mass_matrix | 6.10–6.40 | **3.00–3.70** |
| controller_hybrid | 10.00–12.60 | **5.50–8.30** |
| controller_adaptive | (new) | 5.40–6.20 |
| episode_tick_total | (new) | 14.10–14.50 |
| episode_tick_controller_stage | (new) | 5.70–6.20 |
| episode_tick_other_stages | (new) | 8.40 |
| physics_tick_1ms | 6.90–7.15 | 7.00–7.20 |
| planner_rrt_connect | 22818–25063 | 23206–24188 |
| ik_dls | 153.45–187.80 | 154.15 |
| scheduler_jitter_1ms (µs late) | median 78.8–81.9 | median 76.7 |

The `episode_tick_*` and `controller_adaptive` rows exist only in the two instrumented runs (n=2 there);
all other "after" numbers span the three runs. Raw per-run JSON is in the run directories.

Interpretation, labeled by evidence class:
- **Measured**: `mass_matrix` and the hybrid controller medians roughly halved (the redundant FK and
  the second matrix inversion are gone).
- **Measured**: `ik_dls` has a stable median (~153–188 µs) but a heavy tail in *every* run, before
  and after: p95 ≈ 938–1345 µs, p99 ≈ 2430–3040 µs. The DLS solver was not changed. That the tail
  is WSL2 host noise is an inference, not a measurement.
- **Inferred**: the whole Episode tick median (14.1–14.5 µs) is dominated after the controller
  (~5.7–6.2 µs) by the estimator, supervisor, telemetry and the MuJoCo substeps; further controller
  work has limited leverage on the tick. Not yet attributed stage by stage.
- Scheduling: 1 kHz fixed-rate loop. `misses=0` was recorded in the three baseline runs' logs; the
  post-optimization runs saved no stdout log, so only their jitter percentiles are on record
  (median ~77 µs late). The scheduler code was not modified. Aspirational target, not a hard
  real-time claim; the ~77 µs median lateness is itself evidence this is not real-time.

## 7. Limitations and threats to validity

- WSL2 is not an isolated, frequency-pinned machine: p99/max are noisy (max values of hundreds of µs
  appear sporadically). Medians are the reliable comparison statistic; single max values are not.
- `-O2` (per-target flags) is the measured configuration, not `-O3`.
- Equivalence is shown on the deterministic experiment suite, not a formal proof. Operations that
  were mathematically identical could still round differently in pathological inputs; none was
  observed.
- The `Episode` breakdown separates only the controller (measured internally) from everything else.
- No thread/concurrency stress test beyond the existing SPSC ring benchmark and the tests.
- Sanitizer run covers the test suite, not the long experiment runs.

## 8. Owner validation and closure (2026-12-23)

Owner validation on `results/runs/phase3-final-20261223-181648/` (bench-1..3 + experiments):
Release 40/40 tests / 89109 assertions, ASan and UBSan passed, three benchmark repetitions, Phase 2
physical metrics and verdicts reproduced at displayed precision. Adaptive closed-loop mean latency
~11.346 → 6.745 µs; hybrid ~11.378 → 6.674 µs; whole-tick median 14.2–14.3 µs.

Cross-phase artifact comparison (measured here, Phase 2 run `phase2-final-20261223-160941/` vs the
Phase 3 final `experiments/`):
- 34 CSV recordings, 482 472 rows, every column except the wall-clock `ctrl_us`/`tick_us` → **0 differences**.
- `experiment_summary.json`: 449 differing leaves, **all** inside `ctrl_us`/`tick_us`/`plan_ms`
  statistics or `raw_csv` path strings → **0 non-timing/non-path differences**. Verdicts identical:
  33 entries, 29 PASS, 2 DEGRADED, 1 FAIL, 1 EXPECTED_ABORT. `E_multiseed` aggregates identical except
  `ctrl_us_mean` (about 11.1–11.5 → 6.6–6.9 µs, consistent with the owner's numbers).
- Note on types: some timing leaves changed JSON type (number → string) between runs; they are timing
  fields and excluded by name.

**Disposition: PASS_WITH_QUALIFICATIONS.** Retained qualifications: WSL2 timing noise (percentiles
beyond p95 are unstable; medians are the comparison), no hard-real-time claim (1 kHz loop ~77 µs late
at median), per-stage attribution inside the tick only separates the controller from the rest,
`-O2` configuration only, and the high-friction surface / open-loop baseline experiment results remain
DEGRADED / FAIL as in Phase 2.

## 9. Reproduce

```
cmake -S . -B build-p3 -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build-p3 -j12
./build-p3/kinetra_tests
./build-p3/kinetra_bench <outdir>
./build-p3/kinetra_experiments <outdir>
```
