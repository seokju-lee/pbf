# Browser dependencies

Vendored from the official npm packages, with license notices in each folder:

| Package | Version | License | Source |
| --- | --- | --- | --- |
| `@mujoco/mujoco` | 3.7.0, single-threaded build | Apache-2.0 | https://github.com/google-deepmind/mujoco/tree/3.7.0/wasm |
| `onnxruntime-web` | 1.23.2, WASM backend | MIT | https://github.com/microsoft/onnxruntime/tree/v1.23.2/js/web |
| `three` | 0.180.0 | MIT | https://github.com/mrdoob/three.js/tree/r180 |

Only runtime files used by the page are included. MuJoCo and ONNX Runtime run
inside `demo/sim-worker.js`; Three.js renders their state on the main thread.
All engine assets and policy weights are served from the same static site.
