# Browser policy execution

`live-demo.js` renders the G1 using Three.js and forwards keyboard/touch commands.
`sim-worker.js` runs MuJoCo physics and the full ONNX-exported PBF policy in a
dedicated browser worker. The ONNX model includes the estimator, spatial warp,
recursive height fusion, confidence update and actor; this is closed-loop
inference, not a stored animation or trajectory player.

The active export is `assets/policies/pbf-temporal.onnx`, from
`20261112_temporal_confidence/candidate.pt`. It carries all 103 additional
recurrent-state channels across steps, including the correction, learned
context, transported shape reference and actor confidence accumulator. The
original checkpoint and earlier browser export remain available unchanged.
The model URL includes its content hash to avoid loading a stale policy.
Before initialization, SHA-256 checks bind the ONNX graph, controller settings
and robot XML to one export manifest. That manifest records the full checkpoint
path and its complete PBF configuration.

- Each W/S press increases/decreases longitudinal speed by 0.1 m/s, bounded
  to -0.5 through +0.9 m/s. Releasing W/S retains the selected speed. Holding
  one key does not trigger OS auto-repeat increments. Touch buttons do the same.
- Terrain and speed can be selected before loading. Start applies the selected
  speed on the first policy step (0.6 m/s initially). Pause/resume and Reset
  retain that selection; Reset still clears every recurrent state and history.
- Hold A/D for lateral motion and Q/R for yaw. Releasing those keys clears that
  axis. Space, Stop and window blur set the requested speed to zero.
- Changes during walking ramp at 1 m/s². The yaw command is ±0.5 rad/s;
  releasing it holds the attained heading using the benchmark's gain 0.5.
- Policy rate: 50 Hz; four 5-ms physics steps with torque-limited PD control.
- Robot parameters, feature ordering, gait phase, gains, joint ordering and
  action scaling are read from the native runner's `control.json` export.
- History, all four belief maps and the entire recurrent memory reset together. The first observation
  fills the five-frame history, and initial variance is 0.0625 m².
- Simulator pose places rendering overlays only. Terrain ground truth never
  enters the estimator, actor or browser confidence calculation.

The browser uses MuJoCo 3.7.0 WASM; the frozen paper evaluation and downloadable
native runner use MuJoCo 3.3.2. Browser interactions have arbitrary user commands
and an unperturbed reset pose, and are not substituted for the paper's fixed
benchmark. The browser and recording script read `course.json`: sixteen
0.30-m treads, 10-cm default risers and a 3-m landing. The first riser remains
at 1.7 m, and tread depth is fixed for all demo terrains. Existing recordings
retain their original geometry in the accompanying metadata.
Mesh compilation uses
`usethread=false` to work with the single-threaded WASM build.

The runtime works on static GitHub Pages without a backend, shared memory,
cross-origin isolation, Python, or a local GPU. Performance depends on the
browser and device. If inference is slow, the simulation advances more slowly
than wall time while retaining the 5-ms physics step.

The renderer uses a 37,782-triangle visual mesh in the exact local coordinates
of the browser-compiled robot (393,270 triangles before decimation). This asset
changes only the Three.js geometry: MuJoCo still loads the original collision
meshes, masses and inertias. `scripts/prepare_visual_meshes.py` builds the asset
from a geometry message captured with `{type: 'init', fullGeometry: true}`.
Robot parts share one batched draw and the static terrain another; stair edges
share one line buffer. Static terrain transforms upload only when the course
changes. On the tested Chrome/WebGL multi-draw implementation this reduces
draw calls from 73 to 6. Pixel ratio is capped at one and dynamic shadow passes
are omitted. When display callbacks fall below 45 Hz and mean worker-message
delay exceeds 18 ms, the 3D pixel ratio decreases in 0.1 steps, down to 0.65.
It recovers in 0.05 steps after sustained headroom. Text and 2D belief/confidence
canvases retain their resolution. Poses/maps transfer at the 50-Hz policy rate.
Rendering follows the display refresh and
draws only the latest pending frame, avoiding a second independent frame-rate
gate. DOM/canvas diagnostics refresh at 10 Hz. Paused or offscreen scenes do not
redraw continuously. Policy and physics retain 50/200 Hz.
`performance-validation.json` records the before/after browser measurement;
`frame-pacing-validation.json` records the subsequent frame-rate gate removal;
`stair-entry-performance.json` records the subsequent batched-rendering
measurement by course position;
`adaptive-render-validation.json` verifies automatic resolution reduction and
recovery under synthetic main-thread load;
`revision-validation.json` covers persistent speed controls, pause, inference
parity and the sixteen-step browser ascent with 20-cm treads after batching.
Results depend on the visitor's browser and device.

The current reference fixture compares all eight ONNX outputs against native
PyTorch on identical nonzero observation and recurrent-state inputs. A separate
96-step fixture checks accumulated inference parity for forward, lateral and
turning commands. `temporal-validation.json` records current browser checks;
older validation files describe their respective previous exports.

Both terrain maps are raw outputs from the same inference call. The displayed
height is the persistent center-cell scan value minus each scan value, with
the same origin for both maps. The fixed color range is -0.6 to +0.6 m. The
profile shows all 17 samples along the center row, using one shared vertical
scale. Neither display modifies, smooths or snaps the predicted terrain.
The scalar confidence is the actual actor input, not the mean of cell scores.

To reproduce the ONNX export from the supplied TorchScript model:

```bash
python scripts/export_temporal_policy.py
```

This developer command requires the original training checkout, the native
runner dependencies and `onnx`. `export_browser_policy.py` retains the earlier
checkpoint's export path.
End users start the policy with the webpage's Start simulation button.

For browser QA, serve the site and run `node scripts/validate_temporal_browser.cjs`
with Playwright available. `PLAYWRIGHT_MODULE`, `CHROME_PATH`, `PBF_PREVIEW_URL`
and `PBF_TEST_ARTIFACTS` can select an existing local runner, browser, preview
and screenshot directory. The script verifies native/ONNX parity, recurrent
inference, reset, speed controls, the default stair ascent and mobile layout.
