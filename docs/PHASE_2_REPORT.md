# Phase 2 report — Adaptive contact control and robust manipulation

Date: 2026-12-23. Workspace `the project workspace`. Simulation only: KINETRA drives a MuJoCo plant on this
workstation; nothing here is a claim about real hardware, and no real-time guarantee is implied.

## What was delivered

1. **Baselines preserved.** PdGravity, ComputedTorque, CartesianImpedance and HybridForcePosition are
   unchanged in behaviour; the adaptive controller is a separate `ControllerKind::AdaptiveContact`
   (`adaptive_contact`), constructible through the same factory.
2. **Bounded adaptive contact controller** (`AdaptiveContactController`, `include/kinetra/controllers.hpp`,
   `src/controllers.cpp`). It runs the hybrid force/position law with gains scheduled from a bounded
   oscillation detector on the measured normal force:
   - Band-pass detector: a fast low-pass tracks the force, a slower one its baseline; their difference
     squared, low-passed and scaled by `sqrt(2·lp(d²))`, gives an equivalent-sinusoid amplitude. It is
     non-negative by construction, so noise can only raise it.
   - Contact gate: it adapts only while the measured normal force is above 0.8 N (the estimator's release
     threshold), and re-primes its state on contact onset so the engagement step is not counted as
     oscillation. In free motion `adapt_s` stays exactly 0.
   - Gain schedule: position-loop bandwidth is geometrically blended from `wn_lin` down to `wn_lin_min`
     as the de-rating factor `s ∈ [0,1]` rises, and the force proportional gain is boosted up to `kfp_max`.
     Every scheduled value is clamped (`s ∈ [0,1]`, `wn ∈ [wn_lin_min, wn_lin]`, `kfp ≤ kfp_max`).
   - Hysteresis in time: `s` rises fast (rate 20/s) but recovers at `recover_rate` (default 0.05/s), so the
     controller does not dither between modes tick to tick.
   - Safety is unchanged: the controller only returns a torque request; the SafetySupervisor remains the
     sole producer of `SafeTorque`, and anti-windup still keys on `obs.torque_saturated`.
3. **Diagnostics.** `ControllerDiag` exposes `adapt_osc`, `adapt_s`, `adapt_wn`, `adapt_kfp` (zero for the
   other controllers) so a run can be audited after the fact.
4. **Experiments.** `apps/kinetra_experiments.cpp` now carries a controller per case
   (`SurfaceParams::controller`, default HybridForcePosition, so every pre-existing case is byte-for-byte
   the same scenario). The E group runs each robustness scenario on the same seed with three variants —
   hybrid baseline, fixed-gain low-bandwidth ablation (`wn_lin` 12 for that trial only; the library
   default 45 is untouched) and adaptive — so each triplet differs only in the controller. Surface rows
   gained the in-window controller compute time (`ctrl_us`: mean/median/p95/max) to measure overhead. A
   further block, `E_multiseed`, repeats six surface scenarios on the four **evaluation** seeds
   (25–28) with all three variants and aggregates them.
5. **Tests.** `tests/test_adaptive.cpp`: boundedness of every scheduled quantity under ±60 N chatter,
   no adaptation in free motion, contact-frame normal-force selection (a world-z oscillation on a
   tilted contact frame must not adapt while a C-axis one does), gain continuity across contact loss
   and re-engagement, determinism (bitwise-identical torque sequences over two runs), reset restoring
   the initial state, and a decomposition test on the force-loop command (integral bound, peak bound,
   and the torque residual explained exactly by the force correction).

## Measured evidence

All numbers below are from `./build/kinetra_experiments results` on the final tree (Release build,
`results/experiment_summary.json`, key `E_multiseed`): six surface scenarios × evaluation seeds
25–28 × three matched variants, identical scenario parameters within a seed. Force-error RMS is in N
over the settled window, averaged over the four seeds; duty is the mean contact duty.

| scenario | variant | verdicts (P/D/F) | rms N | peak N | duty | ctrl µs |
|---|---|---|---|---|---|---|
| nominal | hybrid | 4/0/0 | 0.145 | 10.41 | 1.000 | 11.06 |
| nominal | lowbw | 4/0/0 | 0.147 | 10.46 | 1.000 | 11.47 |
| nominal | adaptive | 4/0/0 | 0.099 | 10.36 | 1.000 | 11.31 |
| high friction µ0.7 | hybrid | 0/4/0 | 3.965 | 15.29 | 0.881 | 10.89 |
| high friction µ0.7 | lowbw | 0/4/0 | 2.646 | 13.58 | 0.939 | 10.94 |
| high friction µ0.7 | adaptive | 4/0/0 | 0.096 | 10.23 | 1.000 | 11.31 |
| low friction µ0.2 | hybrid | 4/0/0 | 0.072 | 10.19 | 1.000 | 11.39 |
| low friction µ0.2 | lowbw | 4/0/0 | 0.082 | 10.38 | 1.000 | 11.30 |
| low friction µ0.2 | adaptive | 4/0/0 | 0.072 | 10.40 | 1.000 | 11.65 |
| sensor noise 5× | hybrid | 4/0/0 | 0.147 | 10.44 | 1.000 | 11.48 |
| sensor noise 5× | lowbw | 4/0/0 | 0.151 | 10.49 | 1.000 | 11.49 |
| sensor noise 5× | adaptive | 4/0/0 | 0.109 | 10.43 | 1.000 | 11.42 |
| soft contact k180 | hybrid | 4/0/0 | 0.154 | 10.43 | 1.000 | 11.37 |
| soft contact k180 | lowbw | 4/0/0 | 0.157 | 10.59 | 1.000 | 11.34 |
| soft contact k180 | adaptive | 4/0/0 | 0.121 | 10.72 | 1.000 | 11.54 |
| 4 N disturbance | hybrid | 4/0/0 | 0.277 | 13.40 | 1.000 | 11.27 |
| 4 N disturbance | lowbw | 4/0/0 | 0.812 | 13.23 | 0.995 | 11.35 |
| 4 N disturbance | adaptive | 4/0/0 | 0.336 | 12.96 | 0.999 | 11.40 |

Aggregated over all 24 runs per variant: adaptive is the only variant with no DEGRADED run (24 PASS,
mean RMS 0.139 N); hybrid and lowbw each have 20 PASS and 4 DEGRADED (high friction, every seed),
mean RMS 0.793 N and 0.666 N. Controller overhead is small: mean `ctrl_us` is 11.44 µs for adaptive vs
11.24 µs for hybrid (+1.7%) and 11.32 µs for lowbw.

**Negative results, kept as such:** the fixed low-bandwidth ablation does *not* explain the adaptive
result. It improves high friction (3.96 → 2.65 N) but stays DEGRADED, and it is clearly worse than
both other variants under the 4 N disturbance (0.81 N vs 0.28/0.34 N). The adaptive controller is
likewise worse than hybrid under the disturbance (0.34 vs 0.28 N) and no better under low friction,
where hybrid is already in band. The adaptive advantage is concentrated in the high-friction /
contact-bandwidth-limited regime, consistent with "the position-loop bandwidth under contact is the
dominant cause", but not with "lower bandwidth is sufficient".

The earlier single-seed E rows (`E` key, tuning seeds 21–26) agree with this picture and remain in the
JSON for comparison; the `[21,22,23,24]` tuning seeds were used during gain selection and are not part
of the reported evaluation above.

## Honest limitations

- The scheduler is a heuristic with a latch-like recovery; it was tuned on this plant and these
  scenarios, not proven optimal. Under very fast changes of the environment it may de-rate late.
- The detector thresholds (`osc_lp_hz`, `osc_full`, `recover_rate`) are physical-regime dependent.
- Peg-in-hole scenarios with the adaptive controller are included in the single-seed E group (seed
  27 pose-uncertainty 2 mm, seed 28 high friction: both PASS, peak normal force 7.13/7.11 N vs
  6.98/7.45 N hybrid), but they are not part of the four-seed `E_multiseed` table.
- The contact gate's release was a discontinuity in an earlier revision: when contact was lost the
  de-rating dropped from 1 to 0 in one tick, multiplying the linear stiffness by 81 (45²/5²) and
  producing a 265 N·m joint-torque request, a 311 N re-impact and a latched contact-force fault. The
  effective de-rating is now slew-limited (`settle_rate` 2/s on release); gain continuity across
  loss and re-engagement is covered by tests. This is why nominal gains are restored in ~2 s rather
  than instantly.
- The detector thresholds (`osc_lp_hz`, `osc_full`, `recover_rate`, `settle_rate`) are tuned on this
  plant and these scenarios.
- Final validation on this tree: `./build/kinetra_tests` → 40/40 test cases, 89109/89109 assertions;
  `./build/kinetra_experiments results` → exit 0, all A/C/D PASS, B `flat_open_loop_offset` FAIL
  (documented: open-loop offset has no force feedback), high-friction surface DEGRADED for
  hybrid/lowbw and PASS for adaptive.
- Simulation only; no real-time, hardware or deployment claim.

## Closure disposition (2026-12-23): PASS_WITH_QUALIFICATIONS

Phase 2 is closed as **PASS_WITH_QUALIFICATIONS**, on the owner's independent reproduction of this
tree plus the evidence recorded above.

- Owner reproduction evidence: `results/runs/phase2-final-20261223-160941/` (Release build;
  40/40 test cases and 89109/89109 assertions; ASan/UBSan clean; 72 multi-seed runs = 6 surface
  scenarios × 4 evaluation seeds × 3 variants). Per-variant outcome of the 24 runs each: adaptive
  24 PASS; hybrid 20 PASS + 4 DEGRADED; low-bandwidth ablation 20 PASS + 4 DEGRADED. This matches
  the `E_multiseed` aggregates in `results/experiment_summary.json`.
- Preserved negative results: the low-bandwidth ablation does not explain the adaptive result
  (still DEGRADED at high friction, clearly worse under the 4 N disturbance); adaptive is worse than
  hybrid under the 4 N disturbance and no better at low friction.
- Preserved limitations of the ablation: it is a single fixed alternative (`wn_lin` 12), not an
  exhaustive gain sweep, so it bounds only one hypothesis about the cause.
- Preserved seed exposure: the tuning seeds `[21,22,23,24]` were used during gain selection; the
  reported evaluation uses `[25,26,27,28]`. The earlier single-seed E rows (seeds 21–26) remain in
  the JSON and are not part of the multi-seed comparison.
- Preserved evidence limitation: the 72 comparative runs do not have individual raw per-run traces
  retained. What exists is the per-run aggregate metrics embedded in `E_multiseed` (verdict, fault,
  force error, mean/peak normal force, contact duty, `ctrl_us` distribution) and the raw telemetry
  CSVs of the single-seed experiment groups. The multi-seed claims therefore rest on aggregates,
  not on re-inspectable trace data.
- Still simulation only; no real-time or hardware claim.
