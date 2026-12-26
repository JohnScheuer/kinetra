# Phase 4.1 — Industrial Visual Refinement and Showcase Readiness

**Status: final bounded showcase corrections implemented; headless checks pass. Real-browser visual confirmation of the final framing, mesh and capture changes remains owner-side.** This is a static, offline-capable, simulation-only dashboard. No numerical control source or validated controller behavior was changed in Phase 4.1, and no experimental results were regenerated or altered.

## Owner browser review received

The owner reported that the four dashboard views render successfully and that the fullscreen showcase plays recorded scenarios. The owner also reported that the high-friction adaptive showcase displayed `DEGRADED`. That observation is recorded here as the owner's browser review; it is not an independent browser observation made in this environment. Exact-summary inspection showed the recording's true verdict is `PASS`, while `DEGRADED` belongs to the separate hybrid baseline with the same nominal high-friction scenario family. The lookup was corrected without changing either verdict or any result file.

## Delivered

- Refined the decorative KR7 visualization with neutral industrial fill/rim light, bounded higher-resolution shadows, a shadow-catching ground plane, floor grid/ticks, transverse decorative actuator drums, and missing-frame hiding. Robot links still follow recorded FK joint-origin points; the tool follows recorded TCP rotation. Decorative geometry does not alter physical/collision geometry.
- Corrected telemetry semantics: `f.ne` is rendered as estimated contact normal force, never as a torque. Joint torques remain sourced from recorded `tau[7]`; a synchronized joint-angle plot reads `q[7]`.
- Added searchable mission recording navigation, wrapped full labels, larger readable mission/plot typography, and joint-angle inspection. Existing controller-period, physics-step, stored-sample interval and playback-rate fields continue to use their distinct metadata sources; missing physics metadata remains `—`.
- Controller comparison emphasizes the measured single-seed Phase E high-friction result only when both source measurements exist, while the multi-seed table remains distinctly labeled (seeds 25–28). The 3.946 N hybrid and 0.095 N adaptive RMS values are not mixed with the multi-seed evaluation. Recorded degraded/failure verdicts remain visible.
- Performance highlights are computed from corresponding available baseline/final benchmark rows and their recorded units; unavailable pairs are omitted. Existing per-run tables, percentile selection, provenance and WSL2/non-real-time caveats remain.
- Showcase includes full-screen, pause/resume, restart, stop/exit, keyboard pause, auto-hiding controls, a clean cinematic capture mode, camera framing from the full robot and relevant fixture bounds, measured time/phase/contact/force overlays, sequence progress and exact recorded outcome lookup. Robot state is always selected from the recording; no robot trajectory is fabricated.
- **Camera framing:** the showcase camera is now fitted to an AABB built from the full recorded robot hulls on every frame (link shells, joint housings and caps/bosses, tool/TCP envelope and target frame/axes), the base pedestal, non-floor recorded scene boxes, recorded scene spheres, and the exact active fixture wall/floor boxes transformed by the fixture pose. The floor box is excluded because it spans 3 m and previously over-zoomed the view; disabled fixtures are excluded to match rendering. Framing is centred on these bounds with a wider 1.3 fit margin so the robot is not clipped.
- **Decorative mesh intersections:** joint-drums and link-shell radii/cap/boss placement in `scene.js` were tightened so joint housings clear adjacent shells and their decorative caps/bosses do not interpenetrate. Recorded kinematics, link positions, TCP pose and physical/prismatic geometry are unchanged.
- **Verdict lookup:** `verdictForRecording()` requires a derived replay's provenance scenario name, `data.experiment`, `config.controller` and equal scenario/config seeds to match exactly one row in the single-seed `E` summary table (never `E_multiseed`). Missing, non-derived, mismatched or ambiguous identities remain `null` and render as `UNKNOWN`. Verified against the actual files: `surface_high_friction_mu0p7_adaptive` (adaptive_contact, seed 22, surface) is `PASS · criteria met`; `surface_high_friction_mu0p7` (hybrid_force_position, seed 22, surface) is `DEGRADED · acceptance criteria not met`. The baseline showcase item `A_hybrid` has no exact `E` row and therefore remains `UNKNOWN`. No verdict was replaced by `PASS`.
- **Cinematic capture mode:** the showcase has a Capture mode button (and `C` shortcut; `Escape` exits capture while active) that hides the playback controls and queue while retaining the KINETRA branding, scenario title/telemetry panel and progress/outcome text. Labels are localized in English and Simplified Chinese.
- **Overlay readability and placement:** the scenario/telemetry panel uses a higher-contrast translucent dark gradient, teal accent edge, compact padding, backdrop blur and constrained width; grid rows keep branding at top-left, telemetry above the bottom control bar, controls/queue along the bottom, and hide the bottom rows in capture mode. A narrow-viewport breakpoint switches to a single column and two-column telemetry.
- English and Simplified Chinese dictionaries have matching keys; plot titles/series/empty states and newly added controls are localized.
- Preserved a reproducible Node DOM/canvas-stub test harness in `tests/web_harness.mjs`, with instructions in `tests/README_web.md`.

## Validation performed

- `node --check` on `app.js`, `data.js`, `i18n.js`, and `tests/web_harness.mjs` via `.mjs` copies: passed.
- `git diff --check`: passed.
- `node --unhandled-rejections=strict tests/web_harness.mjs`: **68/68 checks passed**. This now includes direct exact-verdict tests against the real adaptive/hybrid replay JSON and summary (PASS/DEGRADED plus missing-row, wrong-seed, wrong-controller, wrong-experiment, missing-provenance and non-derived-provenance rejection), showcase queue arrival at the adaptive recording with UI outcome `PASS · criteria met`, first-item `UNKNOWN`, finite framed camera distance, capture toggle/`C` keyboard exit, pause/resume and restart.
- `HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs`: **77/77 checks passed**, including missing-recording UNKNOWN/empty-state behavior.
- Locale key parity: 211 entries in each locale, matching key sets. The Chinese object’s `zh-CN` label is an expected key seen by the current simple parity scanner.
- Harness scope: real app/data/i18n/plot modules and actual local results run under a small DOM/canvas stub; Three.js scene is replaced by a logging stub with mock camera/controls. These checks do not validate WebGL output, CSS geometry, real fixture framing, browser fullscreen behavior, pointer interaction, or 1080p/1440p appearance.

## Known limitations / owner browser check

- The JSON recordings do not serialize `FkResult::axis_w`; joint-axis drums therefore use a geometric transverse approximation, not the exact C++ joint axes. The C++ FK already exposes `axis_w`, but adding it to recordings would be an exporter/data-format change and was not silently inferred here.
- The local environment has no browser automation/WebGL runtime, so the final camera framing, decorative mesh intersections, capture-mode layout and overlay placement after these bounded corrections have not been independently visually verified here. The owner-reported browser pass predates these corrections; a final real-browser check of the six showcase scenarios at 1920×1080 and 2560×1440 remains necessary.

## Launch instructions

From the repository root, run outside the sandbox so the owner’s browser can reach the server:

```bash
python3 -m http.server 8000
```

Then open `http://localhost:8000/web/`. To run the headless checks from the repository root:

```bash
node --unhandled-rejections=strict tests/web_harness.mjs
HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs
```

No commit, push, or publish was performed.
