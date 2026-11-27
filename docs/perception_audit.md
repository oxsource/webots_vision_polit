# Perception audit: monocular range and radar fusion

Status: measured on 2026-11-27. Companion to [perception.md](perception.md)
(the contract and sensor decision) and [radar_fusion.md](radar_fusion.md) (the
fusion prototype). Truth is the scripted scenario actor plus the logged Webots
GPS and is used **only** here, for evaluation.

## Data

| Run | Artifact | Frames | Truth gap (x) | Sensors |
| --- | --- | --- | --- | --- |
| A | `run_20261125-174448` (5 m/s golden follow replay) | 400 | 10.6–23.6 m | mono |
| B | `run_20261127-102331` (3 m/s follow) | 600 | 11.5–27.9 m | mono |
| R5 | `run_20261127-114132` (5 m/s follow) | 599 | 8.0–22.4 m | mono + radar |
| R3 | `run_20261127-114221` (3 m/s follow) | 599 | 8.0–27.0 m | mono + radar |

All use `track/scenarios/e33_dynamic_lead.json`: one blue lead car, scripted to
cruise at 4 m/s, stop at 13 s and resume at 22 s. Run B keeps the ego slower
than the lead, so the gap opens to 28 m and covers a wider range; R3/R5 add
the radar. Run B/R3/R5 also reach the FOV blind spot described below. The
radar runs use a 30 s simulation cap (`--max-sim-seconds 30`) so a stopped ego
cannot be lapped by the lead; without it the min-gap metric is polluted by the
lead passing the stationary car.

Truth: the lead arc is the exact integral of the scenario speed profile; the
lead pose comes from `Track.lane_pose`; the ego pose is the logged GPS fix and
the heading is the separate `yaw` field (the GPS payload is `[x, y, z]`).
Truth gap is the lead rear-face **x** in the ego frame, not the Euclidean line
of sight: that is the quantity the detector and the follower consume. On the
15 m-radius curves the two differ by metres (section "Range is not gap").

## Method

`server/tools/perception_audit.py` reads the recorded `control.jsonl`
(intersected with the frames available for replay), matches the nearest
blue-car detection to the truth face, and reports:

- range error by 2 m truth-gap bin (bias, MAE, RMSE, p95, max);
- the raw derivative of the matched detection range (sensor observable) and
  the selected track's range rate (what the follower consumed);
- TTC from both, when a closing estimate exists;
- track count, ghost tracks (>3 m from truth) and lead-track id churn;
- raw radar targets, converted with the production constants, and the best
  fused/radar track;
- the lead's projected bearing in the camera image, to separate "the detector
  dropped it" from "the lead is outside the field of view";
- analytic range sensitivity of one bbox pixel, 0.1° of pitch and 1 cm of
  camera mount height.

Per-frame rows, the summary JSON and the figure are in
`reports/perception/<run>/`. Reproduce with:

```bash
python3 server/tools/perception_audit.py --run server/artifacts/run_20261125-174448
python3 server/tools/perception_audit.py --run server/artifacts/run_20261127-114132
```

## Monocular range error

Error against the lead rear face, positive = reported farther than truth.

| Truth gap | A n | A bias | A MAE | A p95 | B n | B bias | B MAE | B p95 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 10–12 m | 119 | +0.37 | **0.37** | 0.73 | 42 | +0.63 | **1.13** | 2.64 |
| 12–14 m | 28 | +1.45 | 1.45 | 3.41 | 66 | +0.71 | 1.26 | 3.16 |
| 14–16 m | 21 | +0.66 | 1.01 | 3.02 | 63 | +0.68 | 1.30 | 3.06 |
| 16–18 m | 34 | +1.70 | 2.27 | 5.37 | 33 | +0.97 | 1.58 | 5.33 |
| 18–20 m | 43 | +1.80 | 2.67 | 6.51 | 39 | +1.54 | 2.29 | 6.91 |
| 20–22 m | 69 | +2.17 | 2.48 | 6.38 | 45 | +2.18 | 2.38 | 5.99 |
| 22–24 m | 86 | +1.61 | 2.85 | 5.57 | 53 | +2.31 | 2.31 | 3.07 |
| 24–26 m | – | – | – | – | 56 | +2.90 | 2.90 | 3.44 |
| 26–28 m | – | – | – | – | 81 | +3.37 | 3.37 | 3.92 |
| all | 400 | +1.30 | 1.79 | 5.57 | 478 | +1.81 | 2.13 | 3.83 |

Maximum absolute error is 7.87 m in both runs. With both cars stationary at
~11.8–12.3 m (A, 71 frames), the error is bias +0.32 m and standard deviation
0.15 m: the *repeatability* at short range is good.

The positive bias grows with range and, at 24–28 m in B, is almost constant
(std 0.2–0.35 m). That is consistent with the visible bottom of the blue
component sitting above the true ground-contact point, plus a residual pitch
or mount-height calibration term. This audit cannot separate those causes, and
the distinction does not change the conclusion: at long range the observable
is a biased proxy, not a range.

The same nominal range is not equally good in every phase: at 10–12 m, MAE is
0.37 m in A but 1.13 m in B; at 22–24 m it is 2.85 m in A but 2.31 m in B. The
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
observed p95 error of 4–7 m beyond 18 m corresponds to roughly 6–14 px of
bottom-row movement. Braking pitch of 0.5–1° alone is worth 2–9 m at 20–30 m.
The ego body pitch was measured with the IMU on 2026-11-27 and roughly halved
by stiffening/damping the suspension and lowering the CoM in `VisionCar.proto`
(follow HF pitch std 0.40→0.20°, >1 Hz 0.18→0.086°); this removes part of the
pitch term but not the view-dependent bias itself.

## Monocular range rate and TTC

Positive = opening. "Raw derivative" is the 0.2 s central difference of the
matched detection, without the tracker; it isolates the sensor observable.

| Metric (closing frames) | A | B |
| --- | --- | --- |
| frames with a true closing rate | 196 | 180 |
| raw derivative error MAE | 8.4 m/s | 7.2 m/s |
| raw derivative error RMSE | 12.4 m/s | 9.1 m/s |
| raw derivative error p95 | 29.1 m/s | 17.7 m/s |
| selected-track rate MAE | 1.73 m/s | 1.03 m/s |
| selected-track rate RMSE | 2.49 m/s | 1.49 m/s |
| selected-track rate p95 | 5.51 m/s | 3.56 m/s |
| classified as closing | 45.9% | 76.7% |
| classified as static (±0.3 m/s) | 39.3% | 11.7% |
| classified as opening while truth closes | 14.8% | 11.7% |
| TTC pairs available | 8 / 196 | 101 / 180 |
| TTC truth median vs estimate | 7.92 s vs 6.34 s | 6.96 s vs 6.73 s |
| TTC \|error\| p95 | 24.5 s | 6.9 s |

On frames where the true gap was *opening*, the selected rate said closing on
44.1% (A) and 24.8% (B) of frames.

Two failures add up. The raw observable moves by metres between frames, so its
derivative is several m/s; the tracker then fragments the lead (see below), and
the rate that control consumes often belongs to a ghost track. Only 4–56% of
closing frames produce a usable TTC estimate, and its p95 error is 7–25 s.

## Track association

| Metric | A | B |
| --- | --- | --- |
| tracks per frame (mean / max) | 1.71 / 3 | 0.97 / 2 |
| frames with more than one track | 220 / 400 | 90 / 600 |
| frames with a ghost >3 m from truth | 208 / 400 | 139 / 600 |
| distinct nearest-track ids | 4 | 3 |
| follower states | follow 206, lost 123, hold 71 | follow 433, lost 162, hold 5 |

The 4 m forward association gate is smaller than the observed frame-to-frame
range jumps (several metres beyond 18 m), so one physical lead becomes several
tracks. The follower then picks the nearest candidate — often a stale ghost —
goes `lost`, and a fresh track needs four samples before it can report a rate.
The demo survives because "lost" falls back to hold or 3 m/s cruise, and
because the gap law is filtered, not because the measurement is trustworthy.

## Field of view, not segmentation

Runs B/R5/R3 had 121–123 of 599–600 frames with no camera detection. All are
outside the image; the measured bearing of the dropped frames is −32° to −73°
(the lead keeps going around the curve until the 30 s cap), and the 68.8°
camera sees at most ±34.4°. At t = 24 s in B the lead is 15.4 m forward and
9.7 m lateral in the ego frame (bearing −32.1°, u ≈ 690 in a 640 px image).

There were **zero** in-field segmentation dropouts across 2,200 analysed frames: within
the image, the blue mask found the car whenever it was in the field of view.
The failure modes are range error, association, and geometry — not a missing
colour blob.

The radar extends coverage to its own FOV (±45.8°): 505 of 599 frames have a
radar target, and 28 of the camera-dropped frames are still seen by radar (up
to −42°). Beyond that the same blind zone remains.

The consequence for control: in `lost` the follower holds or cruises at 3 m/s
toward a lead it cannot see. At 3 m/s the lead leaves the radar FOV at ~24 s
and the follower stops for the last ~6 s of the capped window; at 5 m/s the
gap stays near 12 m and the run holds and resumes cleanly. This is a
coverage and lost-policy issue, not a fusion error.

## Radar fusion

The radar reports the distance to the target's **bounding-box centre** and the
radial speed with the same sign convention as the tracker. Measured raw radar
error against the converted rear-face gap (production constants,
`mount_x=3.2`, centre offset 1.35, overhang 0.35, bias 0.08, azimuth positive
to the right):

| Metric | R5 (5 m/s) | R3 (3 m/s) |
| --- | --- | --- |
| radar frames with a target | 505 / 599 | 505 / 599 |
| raw radar range bias / MAE | −0.15 / 0.17 m | −0.16 / 0.18 m |
| raw radar range p95 / max | 0.66 / 0.92 m | 0.64 / 0.84 m |
| fused range MAE / p95 | 0.15 / 0.59 m | 0.15 / 0.55 m |
| fused range MAE, 16–28 m | 0.07–0.09 m | 0.08–0.10 m |
| fused rate MAE / RMSE | 0.15 / 0.31 m/s | 0.21 / 0.34 m/s |
| fused rate p95 / sign flip | 0.36 m/s / 2.3% | 0.53 m/s / 1.9% |
| fused TTC 4–10 s, MAE / p95 (n) | 0.43 s / 1.21 s (50) | 0.38 s / 1.35 s (78) |
| fused TTC 1–4 s | not exercised | not exercised |
| leader source (frames) | fusion 412, radar 69, mono 1 | fusion 333, radar 148, mono 1 |
| mono range MAE on the same run | 1.39 m | 1.87 m |
| consumed gap MAE | 0.48 m | 0.49 m |

The radar is roughly 9× better than mono on range and about 7× better on rate;
the fused range is flat over 12–28 m instead of growing with distance. The
14–16 m bin is worse for both radar runs (0.34–0.35 m) and is a real
view-dependent outlier, not a range trend.

Two rules make the closed loop work and are part of the prototype, not
optional tuning: (1) when the radar reports targets, a monocular "car" track
that the radar does not confirm is dropped (cones have no radar cross-section
and are kept; zero radar targets falls back to mono). This removed the ghost
leader that previously held the follower on a 25 m track while the fused lead
was at 22 m; the leader is now `mono` on 1 frame per run. (2) The geometric
radar gap is ~1.3 m larger than the old monocular apparent gap, so
the follower's hold band is widened to 2.5 m (`radar.follow_hold_gap_margin_m`)
instead of biasing the radar range back to the old reference.

The 1–4 s TTC band (the AEB-relevant one) is **not exercised** by this gentle
scenario: the lead decelerates over 3 s and the closing rates stay low. The
4–10 s band is 0.43 s MAE / 1.2 s p95. Do not claim the 0.2 s target until the
E3.3.1 hard-braking scenario measures it.

The 5 m/s run passes the follow smoke (hold 1 / resume 1, min gap 12.26 m,
0 off-lane); the 3 m/s run holds 3 / resumes 3 within the 30 s cap (min gap
12.42 m), after which the lead leaves the radar FOV at ~24 s and the follower
stops for the last ~6 s. The radar replay of the recorded frames reproduces all
compared fields at 0.000000.

## Range is not gap

The follower consumes a rear-face **x** in the ego frame. The planner-relevant
quantity is the along-path gap in the ego lane. On a 15 m-radius curve, with
both objects on the arc:

| Arc gap | Bearing at ego | x gap | x − arc | Chord − arc |
| --- | --- | --- | --- | --- |
| 10 m | 19.1° | 9.28 m | −0.72 m | −0.18 m |
| 15 m | 28.6° | 12.62 m | −2.38 m | −0.62 m |
| 18 m | 34.4° | 13.98 m | −4.02 m | −1.06 m |
| 20 m | 38.2° | 14.58 m | −5.42 m | −1.45 m |
| 24 m | 45.9° | 14.99 m | −9.01 m | −2.48 m |
| 30 m | 57.3° | 13.64 m | −16.4 m | −4.76 m |

So the x gap can be metres shorter than the along-lane gap; the line-of-sight
(chord) is only slightly shorter. In the clean 5 m/s run the measured x-minus-
arc difference is 1.24 m p95; at large bearings it grows to the values above.
This is geometry, not sensor error. The contract must name which quantity each
consumer uses.

## Findings

1. Monocular range is usable to roughly 16 m (MAE ≲ 1.6 m), best within 12 m
   (MAE 0.37 m, p95 0.7 m in A); beyond 18 m the MAE is 2–3 m and p95 3–7 m.
2. The bias is systematic and grows with range (+3.4 m at 26–28 m) and is
   view-dependent; it cannot be removed by filtering alone.
3. Monocular range rate is not usable for TTC: raw derivative RMSE 9–12 m/s,
   the selected rate is RMSE 1.5–2.5 m/s and wrong in sign on 12–15% of
   closing frames; only 4–56% of closing frames give a TTC estimate, with
   p95 error 7–25 s.
4. Track association breaks at range: 11–55% of frames carry extra tracks
   (23–52% with a ghost more than 3 m from truth), and the follower is `lost`
   for 27–31% of the clean mono windows (more in the radar runs that lose
   the lead on the curve).
5. The camera's 68.8° H-FOV loses the same-lane lead on the 15 m-radius curve
   at ~18 m of arc (bearing ~34°); the radar's ±45.8° extends that to ~24 m
   (bearing ~46°). Inside the FOV, segmentation never dropped the car in
   2,200 frames.
6. Radar fusion is an order of magnitude better on range: fused MAE 0.15 m
   over 12–28 m, flat with distance; rate RMSE 0.31–0.34 m/s and sign flips
   2%; consumed gap MAE 0.48 m. The 1–4 s TTC band is not exercised by this
   scenario, so the 0.2 s target remains unvalidated.
7. The remaining failure is coverage: at 3 m/s the lead leaves the radar FOV
   at ~24 m of arc. The lost policy revised on 2026-11-27 stops searching only
   when the last measured rate is still closing, so the follower no longer
   parks for the last ~6 s (stop frames 148 → 25) while the lead pulls away.
   The 30 s sim cap keeps a stopped ego from being lapped, which used to
   pollute the min-gap metric.

## Consequence

E3.3.0 works because the follower keeps a 10–12 m gap, where mono is at its
best, latches hold when the lead stops, and falls back to 3 m/s when lost. That
is a *same-lane, short-gap* subset, not evidence that mono can support E3.3.1
cut-in or lead hard braking, which need range and range rate at 20–50 m.

The radar prototype closes the longitudinal gap within its field of view
(range MAE 0.15 m, rate RMSE 0.31 m/s, consumed gap MAE 0.48 m). It does not
close the coverage gap: a single forward radar loses a lead that goes around
the 15 m-radius curve. The lost fallback that used to stop the car there was
revised on 2026-11-27 to hold on the last measured closing speed instead of the
ego-x gap (see [radar_fusion.md](radar_fusion.md)); at 3 m/s the stop frames
dropped from 148 to 25 in the same 30 s window. Coverage (side/corner sensor or
a wider forward radar) and a hard-braking scenario that exercises the 1–4 s TTC
band remain the explicit prerequisites for E3.3.1.

## Threats to validity

- One scene, one scenario, one lead actor. A/B are 20 s monocular windows;
  R5/R3 are 30 s radar windows (simulation cap).
- Frame timestamps are the logged simulation times; a residual 20–50 ms
  alignment error is 0.1–0.4 m at the relative speeds involved.
- Matching uses the detection nearest to truth, which biases the *detector*
  error toward the best frame; it does not excuse the tracker/association
  results, which are measured on what control actually consumed.
- The radar noise is the Webots model (range 0.08 m, speed 0.05 m/s, angle
  0.004 rad here). The raw simulated speed is much noisier than the configured
  value (sd ≈ 0.66 m/s on the scripted lead), so the fusion filters it; a real
  Doppler radar would not need the same filter.
- Only the blue "car" class is measured; cones and pedestrians are untested.
  Daytime, no rain, no glare, no night.
- The rear-face/centre constants are the `VisionCar`/`Car` geometry of this
  scenario, not a calibrated real-vehicle reference.
