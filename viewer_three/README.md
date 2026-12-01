# SR HMI viewer (three.js)

Offline, sensor-driven 3D surrounding view for the Webots autopilot runs.
**F1** adds map road shoulders, camera/radar coverage sectors and the
perception lane band on top of the F0 skeleton (ego, radar points,
tracked targets, camera PIP, HUD). City assets (Kit Cidade) come in
F2.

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
| `3` / 自由 | free camera: drag to orbit, right-drag or Shift-drag to pan, wheel to zoom |
| `space` / 暂停 | play / pause |
| `←` / `→` | step one sample (20 Hz) |
| `L` / 车道带 | toggle the perception lane band |
| `R` / 全路径 | disable local clipping, fog and the follow camera to show the whole reconstructed route; press again to return to the cockpit view |
| `1×` / `2×` | playback speed |

The bottom-right PIP stacks the four-camera ground BEV (`frame.surround`,
falling back to the lane overlay `frame.bev` for older runs) above the front
camera. `SR_OVERLAY_EVERY` controls the cadence (default 2 ≈ 10 Hz); the
surround image is a ground-plane remap of front/left/right/rear, with the lane
model drawn on top. It is a debug view, not 3D object perception.

## Data contract (scene.json v1)

```
meta      run, coordinate, pose note, lane width/reference, sensors{hfov,radar range}, truth_fed_back=false
static    centerline[], road_left/right[], shoulder_left/right[], path[]   (world X/Y, Z up)
frames[]  t, seq, ego{x,y,z,yaw,v}, camera, bev, surround, lane{valid,e,psi,kappa,confidence}, radar[], objects[], tracks[]
radar[]   x, y, z, rate (+ opening), range
tracks[]  id, kind, source, x, y, yaw, w, len, h, rate, sigma
hud       mode, v, target, gap, ttc
```

World frame is the Webots world: X/Y ground plane, Z up, yaw from +X toward
+Y. `gps`/`yaw` are the simulation's localization: they are a render scaffold
only and are **never** fed back into perception, planning or control.

## Rendering boundaries

- The 3D scene only shows the front-camera sector (camera ±34°, radar ±45.8°);
  it does not claim 360° object awareness. The `surround` PIP is a four-camera
  ground-plane BEV for road coverage, not a 360° detector.
- Rerun remains the debug/data view (trace ids/sources/sigma/truth overlays);
  this viewer is the SR presentation path.

## Budget

One run ≈ 1889 trace samples + 400 JPEGs ≈ 12 MB; `viewer_three/data/` is
gitignored. three.js is vendored at `vendor/three.module.js` +
`vendor/three.core.js` (three@0.187.0, MIT, see `vendor/LICENSE`); no CDN or
Node build is required. Serve over HTTP (ES modules do not load from
`file://`).
