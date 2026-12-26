# Phase 4.2 — End-Effector and Structural Joint Visualization Correction

**Status: Phase 4.2-R3 critical rendering regression repaired and frontend checks passed; owner visual acceptance remains mandatory.** R3 investigation found that R2's constructor hid each link mesh (`mesh.visible = false`) while `setFrame()` only re-enabled the parent `linkGroups`; in Three.js an invisible child stays invisible under a visible parent, explaining the missing arm geometry while joint spheres and the base remained visible. The redundant per-mesh hide was removed so group visibility is the single gate; the existing flat world-space link groups, R2 spherical joint pods, recorded FK/TCP transforms, tool geometry and palette were preserved. Harness checks now import the real scene module with vendored Three.js scene-graph/math (stubbing only the renderer and controls). Changes remain limited to `web/js/scene.js`, frontend harness/docs, and this report/checkpoint. No C++ runtime/controller, kinematics/dynamics, MuJoCo physical model, collision geometry, safety threshold, experiment configuration, recording, benchmark result, controller verdict or numerical evidence was changed. Nothing was committed, staged or pushed.

## Phase 4.2-R3 critical rendering regression recovery

Owner visual acceptance after R2 failed: joint spheres and robot base were visible, but the entire arm link geometry was missing. Inspection of `web/js/scene.js` confirmed that every link group was already constructed and attached exactly once as a direct child of `robotGroup` (`group` flat under `robotGroup`, with its local cylinder mesh under the group, no nested kinematic hierarchy). The geometry initialization and per-frame group/mesh transforms were also present. The regression was purely visibility: `_buildRobot()` ended with `this.linkMeshes.forEach((mesh) => { mesh.visible = false; });`, while `setFrame()` only set `linkGroup.visible = true`. Three.js requires both the object and all ancestors to be visible, so every link mesh stayed hidden for every valid frame.

Repair: removed the per-mesh visibility hide and left `this.linkGroups` as the sole visibility gate for link geometry. Restored the previously working titanium link cylinder shells and retained R2's spherical joint housings, recorded FK origins/transform updates, TCP position/orientation, corrected stylus/peg geometry, industrial palette, camera framing and capture mode. Invalid/empty/missing-frame paths continue to hide all moving elements.

The frontend harness was extended with checks that import the real `web/js/scene.js` using the vendored Three.js scene graph/math (only `WebGLRenderer` and `OrbitControls` are stubbed), and walk the rendered scene root to assert: each of the seven link groups/meshes and seven joint pods is reachable exactly once with direct parentage and no nesting; link geometry has positive cylinder/sphere dimensions and expected shell/tool materials; valid replay frames (all 22 replays, 35,369 frames) activate the correct groups and make meshes effectively visible with finite transforms, correct FK placement/orientation and positive scale; tool/TCP and stylus/peg selection match provenance; and degenerate, invalid-TCP, malformed-link, missing-`R`, empty-frame and missing-recording cases hide or recover correctly.

### R3 validation performed

- `node --check` on `.mjs` copies of `web/js/scene.js` and `tests/web_harness.mjs`: passed.
- `node --unhandled-rejections=strict tests/web_harness.mjs`: **83/83 checks passed** (22 replays, 35,369 frames scanned through the real scene-graph checks).
- `HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs`: **92/92 checks passed**.
- Negative control: temporarily reinstating the old `linkMeshes.forEach(mesh => mesh.visible = false)` made the harness fail **81/83** (link activation and recovery checks failed); the repair was restored and confirmed byte-identical before final validation.
- `git diff --check`: passed. No C++/recording/result files were modified by the R3 repair; no commit or push was made.
- Limitation: this environment has no browser/WebGL runtime. Harness uses real Three.js scene-graph, visibility and transform math with a stubbed renderer, but it cannot establish actual WebGL rendering, occlusion, material appearance or pixel-level visual correctness. Owner visual acceptance remains mandatory.

## Phase 4.2-R2 structural investigation and correction

The earlier procedural assembly represented each joint with a cylindrical drum, two end caps and a red output flange. Those parts were positioned using a heuristic visual frame, while replay frames contain joint-origin positions but omit per-joint world rotations and `axis_w`. The exporter confirms only `links`, `tcp`, and TCP `R` are available for this scene update. Consequently the housing and flange could not be assigned faithful stationary/downstream reference frames, and their relative transforms could not be verified through actual recorded motion. All joints shared the same helper, so the issue was not isolated to the wrist.

The attempted nested per-link hierarchy was removed: nesting groups positioned with absolute FK origins would accumulate transforms, and segment directions are not the simulator joint axes. The final representation uses rotationally symmetric spherical metallic/graphite joint pods anchored directly to each available FK origin in `robotGroup` world coordinates. It has no depicted rotating output flange or axis and therefore removes the unsupported moving-component-through-housing construction. Link shells remain independently placed between recorded FK origins; the stylus/peg remains placed from recorded TCP and `R`. This is deliberately illustrative, not a mechanically faithful actuator model. It does not establish clearance against every other visual mesh or prove pixel-level appearance; WebGL owner inspection remains required.

## Current rendering correction

- Preserves the local -Z tool geometry and TCP position/orientation correction described below.
- Replaces all seven drum/cap/flange assemblies with one axis-free sphere per recorded joint origin, retaining industrial graphite/titanium/kinetic-red styling.
- Keeps each link shell in a flat world-space group positioned/oriented from adjacent recorded FK origins; no nested world-space FK transforms.
- Hides joint pods and link groups on invalid/empty frame paths.
- No rendering hacks, new dependencies, data regeneration, or changes outside the declared visualization/report/checkpoint scope.

## Validation performed for R2

- `node --check` on a `.mjs` copy of `web/js/scene.js`: passed.
- `node --unhandled-rejections=strict tests/web_harness.mjs`: **68/68 checks passed**.
- `HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs`: **77/77 checks passed**.
- `git diff --check`: passed.
- Evidence/scope check: `results/` and C++/runtime paths show no changes attributable to this correction; the repository already contains unrelated working-tree edits, which were not touched by the bounded R2 correction.
- No real browser/WebGL runtime is available. These headless checks cannot establish visual correctness or prove full geometric clearance. Owner visual acceptance remains mandatory.

---

## Earlier Phase 4.2 TCP correction and R1 investigation (historical)

The following records the retained TCP correction and prior R1 cap investigation. R1's cap-seat adjustment was superseded by the R2 simplified pod representation and must not be treated as the final wrist fix.


#### Historical TCP root cause

The recorded replay frame `R` stores the TCP orientation with its local **+Z** axis pointing from the flange toward the TCP along the physical tool axis. This was verified directly against all 22 derived replays (35,369 frames with `R`, `tcp` and `links`): the angle between `R * (0, 0, -1)` and the recorded TCP-to-link direction has minimum dot product `0.99999995` (maximum perpendicular deviation `3.2e-4`). In other words, `-Z` is the direction from TCP back toward the flange and wrist.

The decorative end effector was previously laid out along local **-Y**, so applying recorded `R` put it perpendicular to the tool axis. The tool now remains at the recorded TCP with local tool geometry extending toward the flange along -Z.

#### Historical R1 cap finding

R1 identified the pair as the joint drum and circular end cap. Seating the cap with a 0.15 mm outward bias was tried, but owner visual acceptance failed again during joint motion. That offset-only fix is superseded; the R2 representation removes the separate rotating flange/cap relationship instead of claiming the offset resolved the artifact.

---

## Retained TCP geometry details

- The tool-group position remains recorded `tcp`, and its quaternion remains derived from recorded `R`.
- Cylinders/cone are oriented along local Z; the stylus tip apex is at local z=0, with its body extending toward -Z.
- Peg variant selection remains from existing provenance (`provenance.scenario.tool === "peg"`); no recording is changed.
- Existing colors/material identity, TCP marker, contact ring, force/normal arrows, actual/ref frames, trajectories, shadows, camera, fullscreen/Capture Mode, telemetry, localization and offline operation are preserved.

## Browser limitation and owner review

No real browser or WebGL runtime is available here. Frontend regression and static geometry checks do not prove that the visual artifact is gone, that there is no mesh intersection from every camera angle, or that small-scale rendering is acceptable. Owner should inspect representative surface and peg replays over motion, including wrist-range frames and multiple camera angles. Do not mark visual acceptance complete until owner confirms.

## Launch instructions

From the repository root, outside the sandbox, run `python3 -m http.server 8000`, then open `http://localhost:8000/web/`. Existing harness commands are in `tests/README_web.md`.

No commit, push, or publish was performed.

<!-- Historical R1 report text retained below for evidence provenance; superseded where it describes cap seating as final. -->

## Earlier validation record (R1; not R2 validation)

- `node --check` on `web/js/scene.js` via `.mjs` copy passed before R2 changes.
- `node --unhandled-rejections=strict tests/web_harness.mjs`: 68/68 before R2.
- `HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs`: 77/77 before R2.
- These headless checks did not constitute browser/WebGL visual acceptance.

## Historical detailed report body

<!-- Begin retained historical content -->

# Phase 4.2 — Final End-Effector and Wrist Housing Visual Correction

**Status: prior R1 report, superseded by R2 above.**

## Root cause (historical)

The prior report's remaining detailed investigation is preserved in git history and the earlier paragraphs above. R1's cap adjustment failed owner visual acceptance; R2's structural simplification is the current implementation.

<!-- End retained historical content -->

## Validation performed

- After the Phase 4.2-R1 wrist-cap adjustment, the existing frontend regression checks were rerun:
- `node --check` on `web/js/scene.js` (via a `.mjs` copy): passed. Earlier checks on `app.js`, `data.js`, `i18n.js` and `tests/web_harness.mjs` also passed.
- `node --unhandled-rejections=strict tests/web_harness.mjs`: **68/68 checks passed**.
- `HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs`: **77/77 checks passed**.
- Locale parity: English and Simplified Chinese dictionaries each contain 211 keys with matching key sets.
- `git diff --check`: passed.
- Static replay geometry check across all 22 replays and 35,369 frames: body axis `R * (0, 0, -1)` aligns with the recorded TCP-to-flange direction (minimum dot `0.99999995`, maximum perpendicular deviation `3.2e-4`); decorative local extents have overlap `0`, gap `0`, and maximum `+Z` extent `0`.
- Confirmed no experiment/recording/benchmark/result files, C++ runtime/controller/kinematics/dynamics/safety/scene sources, or dependencies were modified in this phase; no commit or push was made.

## Known limitations / owner browser check

- This environment has no real browser or WebGL runtime. The headless Node harness uses a scene stub, so it cannot visually confirm the final end-effector appearance, elimination of flicker/z-fighting, or small-scale rendering at camera distance. The owner should open the dashboard in a browser and inspect both a surface scenario (for example `surface_nominal_adaptive` or `surface_nominal`) and a peg scenario (for example `peg_pose_uncertainty_2mm_adaptive`) in normal playback, free camera and Capture Mode at 1920×1080 and 2560×1440.
- The decorative geometry is still illustrative only; it does not affect collision or physical behavior, and the peg/stylus variants are selected from existing provenance metadata without changing any recording.

## Launch instructions

From the repository root, outside the sandbox so the owner's browser can reach the server:

```bash
python3 -m http.server 8000
```

Then open `http://localhost:8000/web/`. To re-run the headless checks from the repository root:

```bash
node --unhandled-rejections=strict tests/web_harness.mjs
HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs
```

No commit, push, or publish was performed.


## Root cause

The recorded replay frame `R` stores the TCP orientation with its local **+Z** axis pointing from the flange toward the TCP along the physical tool axis. This was verified directly against all 22 derived replays (35,369 frames with `R`, `tcp` and `links`): the angle between `R * (0, 0, -1)` and the recorded TCP-to-link direction has minimum dot product `0.99999995` (maximum perpendicular deviation `3.2e-4`). In other words, `-Z` is the direction from TCP back toward the flange and wrist.

The decorative end effector in `web/js/scene.js` was previously laid out along local **-Y** (cylinders used their default Y axis and positions used `.position.y`) while `toolGroup.quaternion` was set directly from the recorded TCP rotation `qAct`. Applying `R` therefore rotated the body onto an axis perpendicular to the physical tool axis:

- On surface scenarios (work-surface top at `z = 0.12`, with the TCP hovering at or near the contact surface), the long tool body lay horizontally and passed through the work surface, producing the reported end-effector surface overlap/flicker.
- On peg scenarios, the sideways body could similarly intersect fixture walls or nearby scene geometry.

The same block also contained local mesh defects independent of the frame mismatch:

- The flange (`y = -0.062`, half-height `0.006`) and flange ring (`y = -0.054`, half-height `0.0025`) overlapped by about `0.5 mm`.
- The tool collar (`y = -0.048`) overlapped the flange ring and the stylus.
- The tip `ConeGeometry` was rotated so its base sat at the TCP and its apex pointed 12 mm back into the stylus, causing the cone and stylus to interpenetrate.
- The cone/stylus did not place a tip at the recorded TCP origin.

These were purely decorative mesh issues. Recorded FK link positions, TCP pose, MuJoCo physical/collision geometry and contact behavior were already correct and remain authoritative.

## Phase 4.2-R1 wrist-cap investigation

The owner screenshot shows a circular cap only partly visible against a dark cylindrical actuator housing. The procedural wrist assembly is created in `_buildRobot()` and repositioned/oriented in `setFrame()` (`web/js/scene.js`). Each joint housing is a cylinder of radius `r` and length `2 * halfLength`, with its axis along the joint group's local Y. Both side caps are cylinders of radius `0.72 * r` and thickness `0.20 * r`, also on local Y.

The exact responsible mesh pair is the **joint drum housing and its circular end cap** (`jointMeshes[i]` drum and `jointCaps` / sibling `cap2` cap). Before this correction each cap center was offset outward by `capHeight/2 + 0.001`, putting its inner face 1 mm beyond the housing end face. This left a real annular strip of the housing end exposed around the smaller cap; the screenshot's crescent is consistent with that housing surface being visible alongside/behind the cap. The boss was then positioned from the cap's outer face. This is not the tool/TCP mesh pair and not evidence of a recorded orientation error.

A pure overlap could instead hide part of a cap, but the observed construction had a measurable gap rather than cap penetration. Therefore the correction seats both caps against the drum end faces with a 0.15 mm outward bias (`capSeat`) and places the positive-side fastener boss from the corrected cap outer face. The offset is much smaller than the cap thickness and avoids coplanar face z-fighting while leaving no 1 mm band of exposed drum end. Both sides use the same local coordinates, so their seating follows the joint group's per-frame orientation throughout motion. This is a geometry-based placement correction; render order, depth-test changes and arbitrary material changes were not used.

## Correction in `web/js/scene.js`

- Rebuilt the decorative tool so its local axis is the genuine tool axis: the tip is at the tool-group origin (the recorded TCP), and the body extends along local **-Z** toward the flange. Because `toolGroup.position` is still the recorded `tcp` and `toolGroup.quaternion` is still `qAct` from recorded `R`, the body now lies along the physical tool axis and points back toward the wrist rather than sideways into the scene.
- Rotated each cylinder and the tip cone onto the Z axis (`rotation.x = Math.PI / 2`; the cone apex now lands exactly at `z = 0`, the TCP).
- Made the decorative pieces contiguous with zero overlap and zero gap in the tool frame:
  - tip cone: `z ∈ [-0.012, 0]` (apex at TCP `0`)
  - stylus: `z ∈ [-0.056, -0.012]`
  - tool collar: `z ∈ [-0.066, -0.056]`
  - flange ring: `z ∈ [-0.071, -0.066]`
  - flange: `z ∈ [-0.083, -0.071]`
  No piece extends past `z = 0` toward the surface; maximum local `+Z` extent is `0`.
- Added a minimal peg variant selected from existing recording provenance (`provenance.scenario.tool === "peg"`), matching the MuJoCo peg proportions: flange at `z = -0.114`, shaft of radius `0.012` and length `0.07` spanning `[-0.12, -0.05]`, and peg block `0.02 × 0.02 × 0.05` spanning `[-0.05, 0]` with its end face at the TCP. Stylus remains the default when provenance does not specify a tool.
- Preserved all existing materials/colors, TCP marker, contact ring, force/normal arrows, actual/ref frames, trajectories, shadows, camera, fullscreen/Capture Mode, telemetry, localization and offline operation.

## Validation performed

- After the Phase 4.2-R1 wrist-cap adjustment, the existing frontend regression checks were rerun:
- `node --check` on `web/js/scene.js` (via a `.mjs` copy): passed. Earlier checks on `app.js`, `data.js`, `i18n.js` and `tests/web_harness.mjs` also passed.
- `node --unhandled-rejections=strict tests/web_harness.mjs`: **68/68 checks passed**.
- `HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs`: **77/77 checks passed**.
- Locale parity: English and Simplified Chinese dictionaries each contain 211 keys with matching key sets.
- `git diff --check`: passed.
- Static replay geometry check across all 22 replays and 35,369 frames: body axis `R * (0, 0, -1)` aligns with the recorded TCP-to-flange direction (minimum dot `0.99999995`, maximum perpendicular deviation `3.2e-4`); decorative local extents have overlap `0`, gap `0`, and maximum `+Z` extent `0`.
- Confirmed no experiment/recording/benchmark/result files, C++ runtime/controller/kinematics/dynamics/safety/scene sources, or dependencies were modified in this phase; no commit or push was made.

## Known limitations / owner browser check

- This environment has no real browser or WebGL runtime. The headless Node harness uses a scene stub, so it cannot visually confirm the final end-effector appearance, elimination of flicker/z-fighting, or small-scale rendering at camera distance. The owner should open the dashboard in a browser and inspect both a surface scenario (for example `surface_nominal_adaptive` or `surface_nominal`) and a peg scenario (for example `peg_pose_uncertainty_2mm_adaptive`) in normal playback, free camera and Capture Mode at 1920×1080 and 2560×1440.
- The decorative geometry is still illustrative only; it does not affect collision or physical behavior, and the peg/stylus variants are selected from existing provenance metadata without changing any recording.

## Launch instructions

From the repository root, outside the sandbox so the owner's browser can reach the server:

```bash
python3 -m http.server 8000
```

Then open `http://localhost:8000/web/`. To re-run the headless checks from the repository root:

```bash
node --unhandled-rejections=strict tests/web_harness.mjs
HARNESS_404=surface.json node --unhandled-rejections=strict tests/web_harness.mjs
```

No commit, push, or publish was performed.

---

## Phase 4.2-R4 — Distal Wrist Roll and Industrial Visual Identity

### Scope and baseline preservation
- Rendering-only bounded correction. Changed `web/js/scene.js`; extended `tests/web_harness.mjs`, `tests/README_web.md`, this report and `docs/CONTINUITY_CHECKPOINT.md`. No C++ runtime, controller, kinematics/dynamics, MuJoCo model, collision geometry, safety, experiments, recordings/replays, summaries, benchmarks or verdicts were modified.
- R3 titanium link shells, spherical joint pods, robot base, link visibility gate (`linkGroups`), flat world-space scene graph, camera framing, Capture Mode, telemetry and dashboard layout were not changed. The existing stylus/tip/collar and peg shaft/block geometry were retained.

### 1. Kinematic verification (before geometry edits)
- KR7 specification (`include/kinetra/robot_model.hpp`, `src/robot_model.cpp`): 7-DoF SRS arm. Joint 7 (index 6) rotates about local **+z** at the wrist origin; flange offset is `0.08 m`, TCP offset is `0.20 m`, and the final two wrist origins coincide. Forward kinematics before the final joint gives upstream orientation `R_up`; the recorded TCP orientation is `R_tcp = R_up * Rz(q7)`.
- Replay evidence: all 22 replay files and 35,369 frames carry finite `q[7]` and `R` (9 values). `q[6]` is recorded joint 7, ranges approximately `-0.1204935..+0.1190168 rad`, varies in every replay, and is non-identity (|q7| > 1e-6) on 23,717 frames. Checked `R` columns are unit and mutually orthogonal with determinant +1, the wrist→TCP distance is 0.200000 m (within 1e-7), and `R`'s local +Z column is aligned with that vector (minimum dot 0.99999995). Thus the final joint axis is available from the model and its measured angle is present in the recording.
- Therefore `R_up = R_tcp * Rz(-q7)` and the downstream-to-upstream relative rotation is exactly `Rz(q7)`. This is reconstructed from recorded `R` and `q[6]`, not inferred from TCP orientation alone, and no joint angle, axis or animation was invented.
- The pre-R4 red ring (radius 0.0272 m, local `z ∈ [-0.071, -0.066]`) was a decorative flange collar immediately above the tip, not a representation of joint 7 at the wrist origin or of a rolling joint. It was replaced by the concentric wrist-roll stack below.

### 2. Backup
- Recoverable pre-edit renderer copy: a private temporary-workspace backup of `scene.js`
- Size: 24,731 bytes. SHA-256: `de407d7bbcdb86564f59ae62f19a817ca5b46c888069dcb08d065c80752a3e4c`
- Post-edit `web/js/scene.js` SHA-256: `aecf0f8ff6d24b795d0d35a8caff4038f6d4be8977825d497729aaefedf5f7a8`

### 3. Localized geometric changes
- Added an `annularSleeve(...)` helper that builds a closed, chamfered, hollow `LatheGeometry` profile revolved around local +Y; mesh `rotation.x = +π/2` maps that axis to the tool-local **+Z** (wrist→TCP) axis. All sleeves are concentric on local `x = y = 0` and use 48 segments.
- Added `wristHousingGroup` directly under `robotGroup` (flat architecture preserved) with the upstream titanium housing mesh `wristHousing`. On each valid frame it is positioned at the recorded TCP and oriented with `qAct * Rz(-q7)`, i.e. the link-6/upstream frame. It is hidden before any recording, on empty/missing recordings, and on invalid-TCP frames. Missing/non-finite `q7` falls back to 0; missing `R` retains the existing identity fallback.
- Added the rotating downstream components as direct children of `toolGroup`, which retains the recorded TCP position and orientation `R_tcp`: kinetic-red annular `wristActuatorRing`, graphite annular `wristOutputFlange`, and one asymmetric graphite `wristRingIndexKey` seated in the red ring to make the recorded axial roll readable. Relative to the upstream housing, these rotate by exactly `Rz(q7)` as the replay advances.
- Replaced the old stylus flange/flange ring and old peg flange with the shared graphite output flange; preserved `stylus`, `tip`, `toolCollar`, `pegShaft`, `pegBlock` below/through the flange.

| Component | Parent | Material | Inner radius | Outer radius | Local z span |
|---|---|---|---:|---:|---|
| `wristHousing` | `wristHousingGroup` → `robotGroup` | titanium `shell` | 0.0245 m | 0.0340 m | -0.1230 … -0.0950 m |
| `wristActuatorRing` | `toolGroup` | kinetic-red `accent` | 0.0235 m | 0.0315 m | -0.0935 … -0.0795 m |
| `wristOutputFlange` | `toolGroup` | graphite `housing` | 0.0225 m | 0.0300 m | -0.0780 … -0.0620 m |
| `wristRingIndexKey` | `toolGroup` | graphite `housing` | 0.0012 × 0.0036 × 0.008 m box at `x=0.0312`, `y=0`, `z=-0.0865` | | |

- Clearances justified geometrically: radial clearance to the untouched distal link shell (tapered `r = 0.018 - 0.030·z`) is **2.81 mm** for the housing, **2.70 mm** for the red ring and **2.16 mm** for the graphite flange. Axial running gaps are **1.50 mm** housing→ring and **1.50 mm** ring→flange. The upstream housing face is **37 mm** clear of the largest distal wrist pod, and the smallest bore is **2.50 mm** clear of the preserved contact-tool radius. The timing key is intentionally seated 0.90 mm into the red ring and protrudes 0.35 mm (below the housing outer radius), contained within the ring's axial span.

### 4. Validation performed
- Frontend harness, real `scene.js` with vendored Three.js scene graph/math (renderer/OrbitControls stubbed):
  - Normal mode: **91/91 checks passed** — all original **83** regression checks preserved and passing, plus **8** new R4 checks.
  - `HARNESS_404=surface.json`: **100/100 checks passed** — all original **92** regression checks preserved and passing, plus the same **8** R4 checks.
- New R4 checks cover flat attachment/exactly-once reachability, initial and invalid/empty/missing-frame hiding, material identity, closed/hollow/concentric profile dimensions, index-key seating, radial/axial/joint/tool-bore clearances, preserved contact tools and removal of the old flange rings.
- Across all **22 replays / 35,369 frames**, the real scene was driven frame-by-frame: every frame had finite visible housing at the recorded TCP, `toolGroup` orientation matching recorded `R` columns to <1e-5, relative `housing⁻¹ · toolGroup` matching `Rz(q[6])` to <1e-5 (and recorded q7 exercised non-identity motion), distal length/axis consistent with the clearance model, all active link groups and both tool variants valid, and no scene failures recorded. Invalid TCP, missing links, malformed links, missing `R`, empty/missing frames, recovery and peg recovery all passed.
- Syntax: `node --check` passed on `web/js/scene.js` (via `$TMPDIR` `.mjs` copy) and `tests/web_harness.mjs`; `git diff --check` passed; no trailing whitespace in edited files.
- Experimental evidence unchanged: `sha256sum results/replays/*.json | sha256sum` = `0fdcc87cf35e49ef254a34f30bb5096bb4a6a5c316e693e2ffa7e38dfe210eda` before and after. No results/replays or C++ files touched. No commit or push made.

### 5. Limitations / owner visual acceptance
- **No real browser/WebGL runtime is available in this environment.** The harness validates scene-graph structure, geometry math, visibility and transforms; it cannot verify shading, chamfer readability, apparent clearances at camera distance, framing or pixel-level appearance. Headless checks are not visual acceptance.
- The preserved R3 distal link shell remains a solid tapered cylinder along the same axis; the contact tool remains geometrically unchanged below/through the new flange, largely nested within that existing shell radial envelope as it was in R3. R4 does not alter the shell or contact tool per scope. The owner should inspect whether the new red ring, graphite flange and timing-key motion read clearly in representative surface and peg replays from multiple angles and in Capture Mode.
- **Owner visual acceptance remains mandatory.** No commit, push or publish was performed.


---

## Phase 4.2-R5 — Final Industrial Visual Identity & Wrist Angular Indicators

### Scope and baseline preservation
- Rendering-only bounded refinement. Changed `web/js/scene.js`, `tests/web_harness.mjs`, `tests/README_web.md`, this report, and `docs/CONTINUITY_CHECKPOINT.md`. No C++ runtime/controller, kinematics/dynamics, MuJoCo model, collision geometry, safety, experiments, recordings/replays, summaries, benchmarks or verdicts were modified.
- R4 geometry, dimensions, scene graph hierarchy, recorded kinematics, TCP pose, visibility logic, tools/contact behavior, camera, controls, Capture Mode, dashboard, telemetry, localization, and all prior R4 tests were preserved.
- No new meshes were added. Angular reference markings are procedural `CanvasTexture` maps on existing `wristHousing` and `wristActuatorRing` lathe meshes. No independent timers, artificial rotation, motion amplification or fabricated joint values were used; relative roll remains `Rz(q[6])` from recorded data.

### 1. Final material system
- Titanium arm segments: `shell` color `#d5dde4`, metalness `0.68`, roughness `0.39`, anisotropy `0.28`; `shellDark` color `#87939f`, metalness `0.62`, roughness `0.45`, anisotropy `0.18`.
- Satin graphite spherical joints/housings/tool: `housing`/`tool` color `#303b46`, metalness `0.48`, roughness `0.48`.
- Kinetic-red wrist ring: `accent` color `#E34848`, metalness `0.38`, roughness `0.43`.
- Wrist housing marker material: cloned from `shell`, then `map` set to the fixed reference texture and color set to white so the texture base color is preserved.
- Wrist ring marker material: cloned from `accent`, then `map` set to the moving index/graduation texture and color set to white so the red base remains `#E34848`. `mats.accent` remains `#E34848` for the ring and other accent parts.

### 2. Angular reference markings
- Fixed upstream housing witness: one graphite mark at `u=0.5` on the housing sleeve.
- Moving downstream marks: 13 white graduation ticks from `-15°` to `+15°` in `2.5°` increments plus a triangular center index on the red ring. These are visual witnesses only, not a calibrated numeric scale.
- Both lathe sleeves share the same `annularSleeve` profile point ordering and use `LatheGeometry` UVs spanning `u=0..1`, so marks at the same `u` align when `q7=0` and separate according to the recorded relative `Rz(q7)`.
- Canvas textures are 512×64 with fully opaque base fills (`#d5dde4` and `#e34848`) to avoid multiplying opaque material color with transparent texture pixels. `colorSpace` is `srgb`, `wrapS` is clamp-to-edge, mipmaps disabled, linear filters.

### 3. Backup and hashes
- Recoverable R4 backup: a private temporary-workspace backup of `scene.js` (24,731 bytes, SHA-256 `de407d7bbcdb86564f59ae62f19a817ca5b46c888069dcb08d065c80752a3e4c`).
- Prior R4 `web/js/scene.js` SHA-256: `aecf0f8ff6d24b795d0d35a8caff4038f6d4be8977825d497729aaefedf5f7a8`.
- Final R5 `web/js/scene.js` SHA-256: `d2f19119d55fe1744d14595db0074bc04c25e77802d5cbc8b2777bcea3c0ac41`.

### 4. Fresh validation
- Normal harness: `95/95 checks passed`.
- Missing-file mode (`HARNESS_404=surface.json`): `104/104 checks passed`.
- JavaScript syntax: `node --check` passed for `web/js/scene.js` via `$TMPDIR` `.mjs` copy and for `tests/web_harness.mjs`.
- `git diff --check` passed; no trailing whitespace in edited files.
- Replay evidence integrity: 22 files, 35,369 frames, aggregate digest `0fdcc87cf35e49ef254a34f30bb5096bb4a6a5c316e693e2ffa7e38dfe210eda` unchanged.
- Harness coverage includes all prior R4 checks plus R5 material/finish, procedural texture initialization, indicator attachment/UV checks, and no-new-mesh geometry counts (`robotGroup` children 19, direct meshes 9; `toolGroup` meshes 3; `wristHousingGroup` mesh 1; 7 link meshes and 7 joint pods).

### 5. Limitations / owner visual acceptance
- The harness stubs WebGL rendering and OrbitControls; it does not establish visual correctness, material appearance, shading, chamfer readability, framing, or marking readability.
- Owner-side WebGL visual acceptance remains pending in a real browser.
- No commit, staging, push, publication, recording regeneration, dependency addition or new phase was performed.
