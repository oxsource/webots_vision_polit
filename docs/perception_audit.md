# Perception audit: monocular range in the E3.3.0 follower

Status: measured on 2026-11-27. Companion to
[perception.md](perception.md), which turns these findings into the capability
matrix and the sensor decision. Truth is the scripted scenario actor plus the
logged Webots GPS and is used **only** here, for evaluation.

## Data

| Run | Artifact | Frames | Sim window | Truth range (line of sight) |
| --- | --- | --- | --- | --- |
| A | `server/artifacts/run_20261125-174448` (5 m/s golden follow replay) | 400 | 0–20 s | 10.98–23.96 m |
| B | `server/artifacts/run_20261127-102331` (fresh 3 m/s recording) | 600 | 0–30 s | 11.85–28.30 m |

Both use `track/scenarios/e33_dynamic_lead.json`: one blue lead car, scripted
to cruise at 4 m/s, stop at 13 s and resume at 22 s. Run B keeps the ego slower
than the lead, so the true gap opens to 28 m and covers a wider range. Run B
also reaches the FOV blind spot described below.

Truth reconstruction: the lead arc is the exact integral of the scenario speed
profile; the lead pose comes from `Track.lane_pose`; the ego pose is the logged
GPS fix. "Truth range" is the Euclidean distance between the two vehicle
origins; "truth face" subtracts the 0.35 m rear overhang of the `VisionCar`
body box, because the detector measures the lead's rear face.

## Method

`server/tools/perception_audit.py` reads the recorded `control.jsonl`
(intersected with the frames available for replay), matches the nearest
blue-car detection to the truth face, and reports:

- range error by 2 m truth-range bin (bias, MAE, RMSE, p95, max);
- the raw derivative of the matched detection range (sensor observable) and
  the selected track's range rate (what the follower consumed);
- TTC from both, when a closing estimate exists;
- track count, ghost tracks (>3 m from truth) and lead-track id churn;
- the lead's projected bearing in the camera image, to separate "the detector
  dropped it" from "the lead is outside the field of view";
- analytic range sensitivity of one bbox pixel, 0.1 deg of pitch and 1 cm of
  camera mount height, from the same `CameraModel` the detector uses.

Per-frame rows, the summary JSON and the figure are in
`reports/perception/<run>/`. Reproduce with:

```bash
python3 server/tools/perception_audit.py --run server/artifacts/run_20261125-174448
python3 server/tools/perception_audit.py --run server/artifacts/run_20261127-102331
```

## Range error

Error against the lead rear face, positive = reported farther than truth.

| Truth range | A n | A bias | A MAE | A p95 | B n | B bias | B MAE | B p95 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 10–12 m | 118 | +0.35 | **0.35** | 0.71 | 39 | +0.70 | **1.15** | 2.70 |
| 12–14 m | 29 | +1.40 | 1.40 | 3.40 | 62 | +0.53 | 1.23 | 2.76 |
| 14–16 m | 21 | +0.66 | 1.01 | 3.01 | 47 | +0.70 | 1.24 | 3.17 |
| 16–18 m | 34 | +1.70 | 2.27 | 5.37 | 56 | −0.20 | 1.75 | 3.42 |
| 18–20 m | 43 | +1.80 | 2.67 | 6.51 | 39 | +1.54 | 2.29 | 6.91 |
| 20–22 m | 69 | +2.17 | 2.48 | 6.38 | 45 | +2.18 | 2.38 | 5.99 |
| 22–24 m | 86 | +1.61 | 2.85 | 5.57 | 53 | +2.31 | 2.31 | 3.07 |
| 24–26 m | – | – | – | – | 56 | +2.91 | 2.90 | 3.44 |
| 26–28 m | – | – | – | – | 81 | +3.38 | 3.38 | 3.93 |
| all | 400 | +1.30 | 1.78 | 5.57 | 478 | +1.67 | 2.16 | 3.83 |

Maximum absolute error is 7.87 m in both runs. With both cars stationary at
~11.8–12.3 m (A, 71 frames), the error is bias +0.30 m and standard deviation
0.15 m: the *repeatability* at short range is good.

The positive bias grows with range and, at 24–28 m in B, is almost constant
(std 0.33–0.35 m). That is consistent with the visible bottom of the blue
component sitting above the true ground-contact point, plus a residual pitch
or mount-height calibration term. This audit cannot separate those causes, and
the distinction does not change the conclusion: at long range the observable
is a biased proxy, not a range.

The same nominal range is not equally good in every phase: at 10–12 m, MAE is
0.35 m in A but 1.15 m in B; at 22–24 m it is 2.85 m in A but 2.31 m in B. The
error depends on the lead's aspect, occlusion and curve phase, not only on
distance.

## One pixel, one degree, one centimetre

From the deployed `CameraModel` (640×480, 68.8° H-FOV, mount 3.2 m / 1.3 m,
pitch 0.2 rad):

| Range | 1 px of bbox row | 0.1° pitch | 1 cm mount height |
| --- | --- | --- | --- |
| 12 m | 0.13 m | 0.11 m | 0.07 m |
| 20 m | 0.46 m | 0.38 m | 0.13 m |
| 30 m | 1.16 m | 0.95 m | 0.21 m |
| 40 m | 2.17 m | 1.77 m | 0.28 m |
| 50 m | 3.50 m | 2.86 m | 0.36 m |

Measured bbox-bottom-row standard deviation within a ±0.5 m truth band was 3.8
px (A) and 9.1 px (B) at ~12 m, and 1.2–3.0 px at ~22 m: the same range can be
stable or jittery depending on the view. At 22 m even 1.2 px is 0.6 m, and the
observed p95 error of 5–7 m beyond 18 m corresponds to roughly 11–15 px of
bottom-row movement. Braking pitch of 0.5–1° alone is worth 2–9 m at 20–30 m.

## Range rate and TTC

Positive = opening. "Raw derivative" is the 0.2 s central difference of the
matched detection, without the tracker; it isolates the sensor observable.

| Metric (closing frames) | A | B |
| --- | --- | --- |
| frames with a true closing rate | 161 | 310 |
| raw derivative error MAE | 13.8 m/s | 7.9 m/s |
| raw derivative error RMSE | 19.3 m/s | 12.0 m/s |
| raw derivative error p95 | 40.2 m/s | 27.7 m/s |
| selected-track rate RMSE | 2.98 m/s | 2.72 m/s |
| selected-track rate p95 | 6.50 m/s | 5.50 m/s |
| classified as closing | 44.1% | 24.5% |
| classified as static (±0.3 m/s) | 28.6% | 19.4% |
| classified as opening while truth closes | 27.3% | 56.1% |
| TTC pairs available | 5 / 161 | 12 / 310 |
| TTC truth median vs estimate | 5.15 s vs 14.34 s | 8.12 s vs 7.31 s |
| TTC |error| p95 | 18.4 s | 15.4 s |

On frames where the true gap was *opening*, the selected rate said closing on
45.9% (A) and 87.3% (B) of frames.

Two different failures add up. The raw observable moves by metres between
frames, so its derivative is tens of m/s; the tracker then fragments the lead
(see below), and the rate that control consumes often belongs to a ghost
track. Only 3–4% of closing frames produce a usable TTC estimate at all.

## Track association

| Metric | A | B |
| --- | --- | --- |
| tracks per frame (mean / max) | 1.71 / 3 | 0.97 / 2 |
| frames with more than one track | 220 / 400 | 90 / 600 |
| frames with a ghost >3 m from truth | 208 / 400 | 146 / 600 |
| distinct nearest-track ids | 4 | 3 |
| follower states | follow 206, lost 123, hold 71 | follow 433, lost 162, hold 5 |

The 4 m forward association gate is smaller than the observed frame-to-frame
range jumps (several metres beyond 18 m), so one physical lead becomes several
tracks. The follower then picks the nearest candidate — often a stale ghost —
goes `lost`, and a fresh track needs four samples before it can report a rate.
The demo survives because "lost" falls back to hold or 3 m/s cruise, and
because the gap law is filtered, not because the measurement is trustworthy.

## Field of view, not segmentation

Run B had 122 of 600 frames with no blue-car detection. All 122 are outside
the image: projecting the truth lead with the same camera model gives
`u > 640`. At t = 24 s the lead is 11.2 m forward and 14.4 m lateral in the ego
frame (u ≈ 1153); by t = 27 s it is 18.6 m to the side. On the 15 m-radius
curve a same-lane lead about 18 m ahead *by arc* already exceeds the ±34.6°
horizontal half-FOV.

There were **zero** in-field segmentation dropouts across 1,000 frames: within
the image, the blue mask found the car whenever it was in the field of view.
The failure modes are range error, association, and geometry — not a missing
colour blob.

The consequence for control: in `lost` the follower cruises at 3 m/s toward a
lead it cannot see. That is benign in an empty track with a slow lead; for
cut-in or AEB it is a blind-zone failure, not a degraded mode.

## Range is not gap

The follower consumes a line-of-sight plane range. The planner-relevant
quantity is the along-path gap in the ego lane. On the 15 m-radius curve they
differ:

| Difference (line of sight − along path) | A | B |
| --- | --- | --- |
| bias | −0.37 m | −1.53 m |
| p95 | 0.87 m | 4.98 m |
| max | 1.08 m | 5.02 m |

So a chord range can be up to ~5 m shorter than the along-lane gap. Any
perception contract must state which one each consumer uses; the current logs
carry both without naming them.

## Findings

1. Monocular range is usable to roughly 16 m (MAE ≲ 1.3 m), best within 12 m
   (MAE 0.35 m, p95 0.7 m in A); beyond 18 m the MAE is 2–3 m and p95 3–7 m.
2. The bias is systematic and grows with range (+3.4 m at 26–28 m) and is
   view-dependent; it cannot be removed by filtering alone.
3. Range *rate* is not usable at any measured range: the raw derivative has an
   RMSE of 12–19 m/s, and the tracked rate is wrong in sign on a large share of
   frames (27–56% while closing, up to 87% while opening).
4. TTC cannot be evaluated on this stack: only 3–4% of closing frames yield an
   estimate, and the available estimates are off by 8–18 s at p95.
5. Track association breaks at range: 15–55% of frames carry extra tracks
   (24–52% with a ghost more than 3 m from truth), and the follower is `lost`
   for 27–31% of the recorded window.
6. The camera's 68.8° H-FOV loses the same-lane lead on the 15 m-radius curve
   beyond ~18 m of arc; the follower then cruises blind. Segmentation inside
   the FOV was not the failure source in 1,000 frames.
7. Line-of-sight range and along-lane gap differ by up to 5 m on the curve.

## Consequence

E3.3.0 works because the follower keeps a 10–12 m gap, where mono is at its
best, latches hold when the lead stops, and falls back to 3 m/s when lost. That
is a *same-lane, short-gap* subset, not evidence that mono can support E3.3.1
cut-in or lead hard braking, which need range and range rate at 20–50 m.

The measured shortfall justifies the sensor decision in
[perception.md](perception.md): radar (range/range rate) first, camera for
lateral position and class. Do not build `--cutin` on the current monocular
observable.

## Threats to validity

- One scene, one scenario, one lead actor, two runs. The 5 m/s run is a golden
  replay of a recorded Webots run; the 3 m/s run is a fresh recording.
- Frame timestamps are the logged simulation times; a residual 20–50 ms
  alignment error is 0.1–0.4 m at the relative speeds involved.
- Matching uses the detection nearest to truth, which biases the *detector*
  error toward the best frame; it does not excuse the tracker/association
  results, which are measured on what control actually consumed.
- Only the blue "car" class is measured; cones and pedestrians are untested.
  Daytime, no rain, no glare, no night.
- The rear-face constant (0.35 m) and the truth integration are scenario
  conventions, not a calibrated real-vehicle reference.
