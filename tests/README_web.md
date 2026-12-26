# Frontend headless harness

Run from the repository root:

```sh
node tests/web_harness.mjs
HARNESS_404=surface.json node tests/web_harness.mjs
```

This Node 12-compatible harness imports the real app/data/i18n/plot modules against a small DOM and canvas stub, while the scene module is replaced by a state-recording stub with mock camera/controls for the app-flow checks. It validates application state transitions, exact verdict lookup against the real replay/summary files, showcase queue/capture controls, and evidence handling.

It also imports the real `web/js/scene.js` with the vendored Three.js scene graph and math, stubbing only `WebGLRenderer` and `OrbitControls`, and checks link/joint reachability from the scene root, single parentage, effective visibility, finite world-space transforms, positive geometry dimensions, tool variant placement, and invalid/missing-frame handling across all 22 replays (35,369 frames) plus synthetic bad frames. R4 checks validate the distal wrist-roll assembly's flat attachment, closed hollow annular profiles and dimensions, concentric placement, radial/axial clearances against the untouched link shell and joint pods, preserved contact tools, and recorded `q7` relative rotation (`R_tcp * Rz(-q7)` upstream housing versus downstream `toolGroup`) on every replay frame. R5 checks additionally validate the titanium/graphite/red material parameters, procedural CanvasTexture initialization, fixed housing and moving ring indicator map/UV attachment, and unchanged geometry counts: `toolGroup` has three direct meshes (ring, existing index key, output flange), not two. Fresh results: `95/95` normal and `104/104` with `HARNESS_404=surface.json`. This verifies scene graph and transform math, not WebGL rendering, browser layout, real fixture framing, real OrbitControls, material appearance, or pixel/mark readability; owner-side visual acceptance in a real browser remains mandatory.


## Phase 5.2-C definitive frontend validation

Date: 2026-12-24.

Fresh owner-executed validation using Node v12.22.9:

- Normal harness: 95/95.
- HARNESS_404=surface.json: 104/104.
- JavaScript module syntax: 5/5.
- Harness syntax: PASS.
- Frontend source manifest readback: PASS.

The owner accepted the final static visual appearance.
Complete motion, multi-angle and angular-mark readability
validation has not been established.

Headless validation does not establish WebGL rendering
correctness or full browser interaction coverage.
