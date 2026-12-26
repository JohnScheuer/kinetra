# Phase 5.2-B Bounded Release Remediation Report

## Scope
AUD-001, AUD-002, AUD-003, AUD-005 addressed within bounded scope. AUD-004 deferred as required.

## Changes
- `src/episode.cpp`: reset no longer refreshes controller heartbeat and clears `last_tau_req_`.
- `src/episode.cpp`: explicit construction-time timing/config validation for control/physics ratio and estimator update rate.
- `src/dynamics.cpp`, `src/controllers.cpp`: LDLT numerical validation returning non-finite results instead of unchecked solves.

## Validation
- Release build succeeded.
- `kinetra_tests`: 40/40 test cases, 89109/89109 assertions, 0 failed.

## Disposition
BLOCKED_PENDING_EVIDENCE
Residual validation remains incomplete.

## Phase 5.2-C definitive validation

Date: 2026-12-24.

Disposition: VALIDATED_WITH_QUALIFICATIONS.
Final evidence sealing remains pending.

### Remediation status

- AUD-001: explicit reset-recovery braking, no synthetic
  heartbeat refresh, and no stale torque reapplication.
- AUD-002: bounded timing-ratio validation before unsafe
  conversion and simulator-dependent initialization.
- AUD-003: validated LDLT decomposition and finite-result
  checks, with invalid numerical results propagated to
  the supervisor.
- AUD-004: deferred; no unrelated configuration cleanup.
- AUD-005: documentary reconciliation recorded below.

### Definitive validation

- Fresh Release: 46/46 test cases, 89184/89184 assertions.
- Fresh Debug ASan+UBSan: identical test and assertion
  counts, no sanitizer diagnostics reported.
- Both sanitizer flags present in all 28 compilation
  database entries.
- External MuJoCo instrumentation is not established.
- Two QPOS warnings reproduced individually by deliberate
  non-finite-state injection tests in both configurations.
- Complementary suite: 44/44 cases, 89175 assertions,
  without QPOS warnings in the observed output.
- Historical QPOS warnings remain of unverified origin.

### Experimental equivalence

The definitive Release experiment binary regenerated
34 raw CSV files containing 482472 data rows.

Compared separately against the canonical Phase 3 results
and the recovered Phase 5.2-C results:

- 35702928 non-timing CSV fields per comparison.
- Zero differences in compared CSV fields.
- 1938 JSON leaves per comparison.
- Zero unexpected JSON differences.
- 154 excluded JSON paths per comparison, covering timing
  fields and raw CSV path provenance.
- Unit metadata subsequently compared separately and found
  identical across all three experiment sets.

The comparator excludes timing fields by key name.
This is scoped experimental equivalence, not a universal
proof of mathematical equivalence.

### Scientific results

High-friction surface, single seed:

- Hybrid RMS force error: 3.94559 N.
- Adaptive RMS force error: 0.0952447 N.
- Relative reduction: approximately 97.59%.

High-friction surface, evaluation seeds 25-28:

- Hybrid mean RMS: 3.96465 N.
- Low-bandwidth mean RMS: 2.64592 N.
- Adaptive mean RMS: 0.095878 N.
- Adaptive reduction versus hybrid: approximately 97.58%.

Across 72 multi-seed evaluations:

- Hybrid: 20 PASS, 4 DEGRADED.
- Low bandwidth: 20 PASS, 4 DEGRADED.
- Adaptive: 24 PASS.

Negative results are preserved. Under the 4 N disturbance,
adaptive mean RMS is 0.335559 N versus hybrid 0.276811 N.
Adaptive control is not uniformly superior.

The open-loop offset baseline remains FAIL.
The force-limit experiment remains EXPECTED_ABORT.
Its definitive observed peak is 3.66979 N, above the
3 N estimated-force abort threshold. This threshold is
not a guaranteed physical force ceiling.

### Performance

Three fresh Release benchmark repetitions were recorded.

Median of run medians, microseconds:

- Mass matrix: 2.783.
- Hybrid controller: 5.289.
- Adaptive controller: 5.197.
- Physics tick: 6.403.
- Whole episode tick: 12.780.

Historical Phase 3 baseline medians were approximately
6.2 us for mass matrix and 10.0 us for hybrid control.

Historical corrected runs showed increased tail latency.
Fresh repetitions did not consistently reproduce that
increase. No causal attribution to LDLT validation or
host scheduling has been established.

The separate scheduler benchmark recorded zero misses
in 1000 samples per repetition. This does not establish
an integrated hard real-time deadline guarantee.

Performance disposition:
PERFORMANCE_ACCEPTABLE_WITH_QUALIFICATIONS.

### Frontend

- Normal headless harness: 95/95.
- Missing recording harness: 104/104.
- JavaScript module syntax checks: 5/5.
- Harness syntax and tracked diff checks passed.
- Renderer and frontend source hashes remained unchanged.

Owner accepted the final static visual appearance.
Complete browser-motion, multi-angle and angular-mark
readability validation has not been established.
Headless scene-graph checks do not prove WebGL rendering.

### Provenance and recovery

The original temporary Phase 5.2-C archive was unavailable
after an unexpected shutdown. It was not reconstructed
or represented as the original archive.

A new owner-executed validation was performed using fresh
out-of-tree Release and Debug builds.

Local provenance includes:

- 870 dependency files.
- 12 compiled artifacts.
- 11 resolved runtime libraries.
- 3 downloaded dependency archive-related files.
- Source, frontend, experiment and validation manifests.

Local hashes establish observed file identity, not
upstream authenticity or hermetic build reproducibility.

### Release boundary

Simulation research prototype only.
No physical robot deployment, certified safety,
hard real-time guarantee or production-readiness claim.

No staging, commit, tag, push or publication authorized
by this validation.
