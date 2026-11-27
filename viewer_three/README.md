# SR HMI viewer (three.js)

Offline, sensor-driven 3D surrounding view for the Webots autopilot runs.
This is the **F0** skeleton: ego + trajectory, radar points, tracked targets,
track centreline, camera PIP and HUD. Road mesh, city assets (Kit Cidade) and
coverage sectors come in F1/F2.

Data comes from `server/tools/sr_scene_export.py`:

```bash
make sr-export SR_RUN=server/artifacts/run_20261127-144402
make sr-view   SR_RUN=server/artifacts/run_20261127-144402
# open the printed URL, e.g.
# http://localhost:8000/?scene=data/run_20261127-144402/scene.json
```

Or `make sr-demo` for the latest run.

## Controls

| Key / button | Action |
| --- | --- |
| `1` / 追尾 | fixed chase camera |
| `2` / 俯视 | fixed top-down camera |
| `space` / 暂停 | play / pause |
| `←` / `→` | step one sample (20 Hz) |
| `1×` / `2×` | playback speed |

## Data contract (scene.json v1)

```
meta      run, coordinate, pose note, lane width, truth_fed_back=false
static    centerline[], path[]            (world X/Y, Z up)
frames[]  t, seq, ego{x,y,z,yaw,v}, camera, radar[], objects[], tracks[]
radar[]   x, y, z, rate (+ opening), range
tracks[]  id, kind, source, x, y, yaw, w, len, h, rate, sigma
hud       mode, v, target, gap, ttc
```

World frame is the Webots world: X/Y ground plane, Z up, yaw from +X toward
+Y. `gps`/`yaw` are the simulation's localization: they are a render scaffold
only and are **never** fed back into perception, planning or control.

## Rendering boundaries

- Only the sensor-covered sector (camera ±34°, radar ±45.8°) is shown; the
  view does not claim 360° awareness.
- Rerun remains the debug/data view (trace ids/sources/sigma/truth overlays);
  this viewer is the SR presentation path.

## Budget

One run ≈ 1889 trace samples + 400 JPEGs ≈ 12 MB; `viewer_three/data/` is
gitignored. three.js is vendored at `vendor/three.module.js` +
`vendor/three.core.js` (three@0.187.0, MIT, see `vendor/LICENSE`); no CDN or
Node build is required. Serve over HTTP (ES modules do not load from
`file://`).
