# KINETRA Phase 4 Report — KINETRA Control Center (dashboard)

Status: implementation complete and locally exercised; **awaiting owner review**. Nothing committed
or pushed. No C++ controller, dynamics, safety, telemetry, task or scene source was modified in
Phase 4; the dashboard consumes existing exported JSON only.

## 1. Scope and constraints

Deliverable: a working, locally runnable, offline static dashboard in `web/` presenting real
KINETRA evidence from `results/`. Standing owner constraints applied throughout:

- Do not modify validated controller behavior for presentation — no C++ file was touched; no new
  experiment run or recording was fabricated.
- Deliver the working dashboard, not a design proposal.
- Missing or invalid data renders as `—` / `UNKNOWN`, never as "normal"; units are explicit;
  simulation-only status is always shown.
- English is primary; Simplified Chinese (`zh-CN`) strings are provided in parallel, switchable at
  runtime.
- Nothing was committed, staged or pushed. The sandbox placeholder directory under the private agent-configuration placeholder
  and `MUJOCO_LOG.TXT` are left untouched and unstaged.

Design identity: Graphite `#111820` background, kinetic red `#E34848`, titanium `#E8EEF4`, telemetry
teal `#2DD4BF`; tagline "Precision Through Control"; engineering-instrumentation layout (status
tags, monospace numerics, evidence tags such as MEASURED RECORDING / DERIVED REPLAY / UNKNOWN SOURCE).

## 2. What was built

| File | Lines | Role |
|---|---|---|
| `web/index.html` | 340 | Four-view layout (Mission Replay, Controller Comparison, Performance Lab, Showcase), loading overlay, import map to vendored Three.js. |
| `web/styles.css` | 518 | Palette tokens, panels, status cards, tags, tables, showcase chips, loading overlay. |
| `web/js/app.js` | 1068 | Application controller: recording loading/validation/failure handling, playback/timeline, HUD and tri-state safety display, plots, comparison tables, performance lab, showcase queue, language refresh. |
| `web/js/data.js` | 224 | Recording catalog, derived-replay catalog, benchmark evidence paths, verdict/safety/format helpers, JSON fetch helpers, validation. |
| `web/js/scene.js` | 455 | Three.js scene: robot links from recorded forward kinematics, tool frame/triad, actual vs reference TCP paths, trail, obstacles/fixture, contact ring, force/torque arrows; skips rendering when inactive; hides moving elements when a recording has no frames. |
| `web/js/plots.js` | 301 | Canvas 2D line plots (position/rotation error, contact force, joint torques) and horizontal grouped bar chart; NaN produces gaps, non-finite bars render as `—`, empty data renders "no data". |
| `web/js/i18n.js` | 460 | `en` and `zh-CN` dictionaries; `data-i18n`, `data-i18n-title`, `data-i18n-placeholder` application; `localStorage` persistence; listener notifications for dynamic content. |
| `web/vendor/` | — | Vendored `three.module.js` and `OrbitControls.js` (already present; no network access required). |

The dashboard is a static site with no build step and no external requests. It is served from the
repository root so that `../results/*.json` resolves:

```
! python3 -m http.server 8000        # from the project workspace, outside the sandbox
# open http://localhost:8000/web/
```

(The sandbox's private network means a server started inside a sandboxed command is not reachable
from the browser.)

## 3. Functional requirements

1. **Robot visualization** — `scene.js` builds the KR7 links from each frame's recorded `links`
   (7×3 positions) and `q`, the tool orientation from `R`, the reference target from `ref`/`refR`,
   the planned/actual TCP paths from `planner`/`tcp`, scene boxes/spheres/fixture, a contact ring
   driven by `cs`/`contacts`, and force/torque arrows from `fe/ne`. Nothing is recomputed in the
   browser except drawing; link positions come from the exported frames.
2. **Replay system** — timestamp-synchronized timeline slider, play/pause, restart, frame step,
   speed 0.25–4×, nine real recordings (A_hybrid, A_pd, A_ct, A_imp, B_flat, B_tilt, C_offset,
   C_nom, D_obstacle) and 22 derived replays (E group). Playback advances simulation time from real
   frame timestamps. Orbit/zoom/pan via OrbitControls, camera reset button, display toggles
   (trajectory, target, force/torque arrows, contact frame, trail), terminal-frame chip on the last
   frame, and a local JSON file loader.
3. **Telemetry** — position/rotation error plot, normal force plot (measured `ftn`/`ft`, estimated
   `fen`, desired `fdes`), joint torque plot, latency panel (controller median/p95/max, tick p95,
   frame count, dt). HUD shows experiment, time, contact state, task phase, contact count, fault
   bits. Safety is tri-state: **NORMAL** only when `safety_valid===1`, `safety∈{0,1}`, `fault` finite
   with `fault_valid===1`, and `safety===0 && fault===0`; positive fault evidence wins over missing
   data; otherwise **UNKNOWN**. Free-motion recordings without commanded contact force render the
   force plot as a single series with an explicit "no contact force commanded" note.
4. **Controller comparison** — reads `E_multiseed` from `results/experiment_summary.json`
   (seeds 25–28, variants hybrid / low-bandwidth ablation / adaptive). For each of the six surface
   scenarios: aggregate verdict counts, force-error RMS, peak normal force and contact duty, a
   cross-scenario grouped bar chart of force-error RMS, and the 12 individual runs (variant, seed,
   verdict, RMS, peak, duty). Variant identity is derived from the scenario name suffix
   (`_adaptive`/`_lowbw`), not the `controller` field, because the low-bandwidth ablation reports
   controller `hybrid_force_position`. Negative results are shown as recorded, e.g. the
   high-friction µ0.7 scenario: hybrid and low-bandwidth are 4/4 DEGRADED, adaptive 4/4 PASS.
   A verdict table lists the 20 single-seed A–E entries (4 A, 3 B, 4 C, 1 D, 8 base E; the
   suffixed E variants are in the comparison view) with the explicit verdict only (never promoted
   from `status==1`; `status==2` alone maps to FAIL; missing verdict is INVALID).
5. **Performance lab** — reads the validated Phase 3 benchmark repetitions directly:
   `results/runs/phase3-baseline-20261223-172157/run{1,2,3}/benchmark.json` and
   `results/runs/phase3-final-20261223-181648/bench-{1,2,3}/benchmark.json`. Shows each run's value
   side by side (no averaging), stat selector (p50/median, p95, p99, max, mean), and Δ median
   (final − baseline) computed only from the medians with "not measured" where the baseline did not
   run that benchmark (e.g. `controller_adaptive`, `episode_tick_*`). The top-level old single-run
   `results/benchmark.json` is not used. Provenance panel shows compiler, flags, CPU/cores, kernel,
   OS, git head, command, test result from the baseline run's `meta.txt`, scheduler period/misses
   from each `benchmark_meta.json`, and peak RSS from `benchmark_resources.json`; the owner's
   validated latencies are in a static card; the Phase 3 caveats (WSL2 noise, no hard real-time,
   -O2 only) are listed.
6. **Showcase mode** — plays a fixed queue of six real recordings (A_hybrid, B_flat, C_offset,
   D_obstacle, E_surface_nominal_adaptive, E_surface_high_friction_mu0p7_adaptive) in the second
   scene with progress bar, per-item chips, 0.5/1/2× speed, start/stop/exit, and missing-item
   marking (a failed item is skipped, not invented).
7. **Data integrity** — all data is read from `results/`; missing files, HTTP errors, malformed
   JSON and empty `frames` route to an explicit failure state (`UNKNOWN SOURCE`, all HUD/telemetry
   `—`/UNKNOWN, empty metrics, "no data" charts, disabled slider). Derived replays are labelled
   `DERIVED REPLAY` and carry a provenance block: source CSV, simulation-only, seed, tool,
   target contact parameters, frame count, 10 ms downsampling, terminal frame kept, FK recomputed
   from recorded joint positions with recorded **max FK TCP deviation 4.02e-09 m**, and the
   generator (`kinetra_replay_export`). They were generated from existing Phase 2/3 raw CSVs with:
   `./build/kinetra_replay_export results results/replays` → 22 files. No metric is estimated,
   interpolated, or invented in the browser.
8. **Engineering quality** — static, offline, vendored; defensive parsing throughout (`tryFetchJson`
   never rejects; `validateRecording`; non-finite formatting → `—`); failures degrade rather than
   blank or crash; source tag distinguishes MEASURED RECORDING / DERIVED REPLAY / OFFLINE FILE /
   UNKNOWN SOURCE; language toggle persists and re-renders dynamic content.

## 4. Verification performed in this environment

No browser, headless browser, jsdom or puppeteer was available (only Node v12.22.9). Verification was
therefore limited to the following; **visual rendering (WebGL output, CSS layout, pixel-level
canvas text metrics, real pointer/OrbitControls interaction, OS file picker) has not been observed
in a real browser** and is the main untested area.

- **Syntax**: all five ES modules copied to `$TMPDIR/*.mjs` and passed `node --check` (Node 12
  rejects ES module syntax in `.js`); no `?.`/`??` operators (not supported by Node 12, which also
  keeps the modules conservative for older browsers).
- **Static cross-checks**: every `$('id')` used by `app.js` exists in `index.html`; every `t()`
  key used by `app.js` exists in `i18n.js`; every CSS class used by `app.js` exists in
  `styles.css`.
- **HTTP smoke test**: `python3 -m http.server` in the sandbox + `curl` from the same command
  returned HTTP 200 for `web/index.html`, `styles.css`, all five JS modules, both vendored Three.js
  files, `experiment_summary.json`, the nine recordings, a derived replay, the baseline `meta.txt`,
  and `benchmark.json` / `benchmark_meta.json` / `benchmark_resources.json` from both run
  directories.
- **Node mini-DOM harness** (temporary, in `$TMPDIR`, not committed): parses the real
  `web/index.html`, stubs only Three.js (`scene.js` replaced by a recording stub that logs calls)
  and runs the real `app.js`, `data.js`, `i18n.js` and `plots.js` against the real `results/` JSON
  and a real canvas-2D call recorder. Results:
  - normal run: **45/45 checks passed** — initial load of `track.json` (controller, 442 frames,
    slider max, NORMAL safety, measured source tag, latency, real plot draw calls and title),
    frame step, slider scrub, rAF-driven playback advancing frames, terminal chip at last frame,
    22 derived-replay buttons, derived replay load (controller `adaptive_contact`, DERIVED REPLAY
    tag, provenance text with source CSV, NORMAL safety), compare view (verdict table ≥12 rows,
    3 aggregate rows, 12 run rows, 6 scenario buttons, nominal all PASS, high-friction aggregate
    showing 2 DEGRADED rows and no FAIL, chart labels), perf view (rows, "not measured" for
    final-only benchmarks, stat selector change changes cells, provenance contains the compiler,
    source tag), showcase view (second scene constructed, first item loaded, now-text updated),
    `zh-CN` language switch (html lang, re-rendered tables) and switch back.
  - simulated missing file (`surface.json` → HTTP 404) followed by clicking the B_flat button:
    **54/54 checks passed** — UNKNOWN SOURCE tag, safety UNKNOWN (not NORMAL), HUD `—`, latency
    `—`, metrics cleared, scene receives empty frame list (previous robot hidden), charts draw
    "no data", slider disabled.

  The harness validates application logic and `plots.js` control flow; it cannot validate WebGL
  rendering, CSS layout, or browser APIs it stubs.
- **C++ regression check**: `./build/kinetra_tests` → **40 cases | 89109 assertions | 0 failed |
  0 skipped** (Release build, unchanged from Phase 3 closure). `git diff --stat` shows only the
  pre-existing uncommitted Phase 1–3 C++ and docs changes; `web/` is untracked and no C++ file was
  edited during Phase 4.

## 5. Limitations and qualifications (retained)

- No real-browser visual verification was possible here (see §4). The owner should open the page
  in a browser and review layout, WebGL rendering and interactions before closing Phase 4.
- Plot titles, axis unit captions, legend series names (`position err (mm)`,
  `orientation err (mrad)`, `true normal (N)`, `estimated (N)`, `desired (N)`, `normal force (N)`,
  `τ1`–`τ7`) and chart notes ("no data", "free-space motion · no contact force commanded") are
  hard-coded English in `plots.js`; the UI chrome and all tables/status text are localized. The `zh-CN` dictionary exists for structure
  and completeness but was not reviewed by a native speaker.
- `E_multiseed` covers the six surface scenarios only; peg multi-seed runs do not exist in the
  evidence and are not shown as if they did (comparison view shows hybrid/low-bw/adaptive per the
  recorded multiseed block).
- Benchmark percentiles beyond p95 and the max are subject to WSL2 timing noise (Phase 3
  qualification); the UI shows per-run values without aggregation and offers all stored
  statistics, but the medians are the defensible comparison.
- The final benchmark directory has no `meta.txt`; provenance shown in the Performance Lab is
  taken from the baseline run directory's `meta.txt` (same machine, compiler and build flags per
  `benchmark.json` headers) and from each run's JSON files.
- Derived replays are reconstructed from raw CSVs (FK recomputed, 10 ms downsample, terminal
  frame kept, max FK TCP deviation ~4e-9 m); they are simulation data, not new measurements, and
  are labelled as such everywhere they appear.
- Simulation only; no hardware or safety-certification claims. All recordings come from the
  MuJoCo plant via the existing Phase 1–3 exporters.
- No commits were made; the working tree remains uncommitted per owner instruction.
