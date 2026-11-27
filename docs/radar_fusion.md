# Radar + camera fusion prototype

Status: working prototype, measured 2026-11-27. It is the enabling change for
E3.3.1 cut-in and lead hard braking; it is **not** an E3.3.1 implementation and
it does not add a new driving behaviour by itself. The evidence is in
[perception_audit.md](perception_audit.md); the contract it feeds is
[perception.md](perception.md).

## Why

The monocular audit showed range usable to ~16 m and range rate unusable at any
measured distance. Cut-in and hard braking need range *and* range rate at
20–50 m. A 77 GHz radar supplies both directly; the camera remains the better
lateral and classification sensor. The split is deliberate: **radar owns the
longitudinal state, the camera owns class and lateral position.**

## Sensor model

`client/protos/VisionCar.proto` adds a `Radar` device at `(3.2, 0, 0.5)` in the
ego frame, looking along +X:

| Field | Value | Why |
| --- | --- | --- |
| range | 1–80 m | covers the following and cut-in bands |
| horizontal FOV | 1.6 rad (±45.8°) | front-radar class; wider than the camera's ±34.4° |
| vertical FOV | 0.2 rad | road-level targets only |
| frequency | 77 GHz | automotive FMCW |
| range / speed / angle noise | 0.08 m / 0.05 m/s / 0.004 rad (1σ) | not a noiseless sensor |
| occlusion | TRUE | a blocked target is not reported |

Measured Webots R2025a conventions (verify these before changing the model):

- The reported distance is to the target's **bounding-box centre**, not its
  origin. For the `Car` used here the centre is 1.35 m ahead of the rear axle
  and the body has a 0.35 m rear overhang.
- The reported azimuth is **positive to the right**, opposite the +Y-left ego
  frame convention.
- The reported speed is the **radial opening rate** in m/s, positive away —
  the same convention as `TrackedObstacle.range_rate`.
- On the scripted lead the raw speed is much noisier than the configured
  `speedNoise` (measured sd ≈ 0.66 m/s, because the actor is teleported each
  step). The fusion filters it with an EMA (`alpha = 0.3`), which brings the
  measured rate error to 0.2–0.5 m/s. A real Doppler radar would not need that
  much filtering.

## Data path

1. The client samples the radar at the control period and sends it in the
   frame header: `radar.targets = [[distance, speed, azimuth, power], ...]`
   (up to 12 targets). The device metadata (`min/max range`, FOV) goes in the
   hello message.
2. The server records the raw payload in `control.jsonl` as `radar_raw`, and
   the replay tool feeds it back into the pipeline, so a radar run is
   bit-reproducible.
3. `--radar` enables the fusion; with neither `--follow` nor `--avoid` it also
   enables following, because the prototype only attaches to the follow
   behaviour. The device is always sampled, even when the fusion is off, so
   recordings contain radar data for offline analysis.

## Fusion

`server/src/perception/radar.py`, configured by the `radar` block in
`server/config.json`:

- Convert: `forward = mount_x + (d + bias)·cos(az) − centre_offset − overhang`,
  `lateral = −d·sin(az)`; defaults give `forward ≈ d·cos(az) + 1.58`.
- Associate one-to-one with the monocular tracks (3 m forward, 2 m lateral
  gates, greedy by score). A match replaces `forward` and `range_rate` with
  the radar values and resets the camera track's `missed_s`; the camera keeps
  `lateral` and `kind`. The fused track's `source` becomes `fusion`, and
  `sigma_range` / `sigma_rate` are set.
- Confirmation rule: when the radar reports any target, a monocular "car"
  track that the radar does not confirm is dropped. The camera is inside the
  radar FOV, so an unconfirmed camera car is a segmentation ghost. Cones have
  no radar cross-section and are kept; with zero radar targets the radar is
  treated as unavailable and mono is kept. This removed a ghost leader that
  otherwise held the follower on a 25 m track while the fused lead was at 22 m
  (leader is now `mono` on 1 frame per run).
- The radar reports the geometric gap, ~1.3 m larger than the old monocular
  apparent gap at the operating distance. The follower's hold band is widened
  to 2.5 m (`radar.follow_hold_gap_margin_m`) instead of biasing the radar
  back to the old reference. `apply_follow_tuning` applies it only with
  `--radar`; the mono baselines are untouched.
- Unmatched radar targets inside the ego lane become radar-only tracks
  (`kind: unknown`, ids from 10000, `source: radar`) with a 0.3 s coast. This
  is the cut-in case: the object is in the path before the classifier sees it.
  A radar-only track is suppressed if it duplicates a fused camera track.
- TTC is `forward / (−range_rate)` when the object is closing faster than
  0.5 m/s; it is logged but not yet used as a control gate.
- The monocular E3.1 static-obstacle path is unchanged; the fusion only feeds
  the follow behaviour.
- Follower use (2026-11-27): the follower consumes the radar range rate as a
  feed-forward term for sensor-backed leaders —
  `v = v_lead + 0.6·(gap − (10 + 1.5·v_lead))`, `v_lead = v_ego + range_rate`
  — and EMA + accel-limits the published speed cap (0.4 s, 1.2 m/s²). This
  removes the ego-speed feedback that produced a ~1 Hz follow surge; mono keeps
  the gap law. Gates/hold still use the gap law, so stop semantics are
  unchanged. Details in [design.md](design.md) §8.3.3.
- Camera stability (2026-11-27): the ego camera is body-mounted, so body pitch
  shows up as camera bob. Stiffening and damping the suspension and lowering
  the centre of mass in `VisionCar.proto` roughly halved IMU-measured body pitch
  during follow without changing the stopping distance. Same reference.

Contract fields now present: `source`, `sigma_range`, `sigma_rate` on
`TrackedObstacle`, a `radar` block in `metrics.json`, and `debug.radar` per
frame. Health/degraded reasons and the `horizon_m` lane field are still open.

## Measured result

Same leader, same 600-frame window, 5 m/s run:

| | mono | radar fusion |
| --- | --- | --- |
| range MAE (12–28 m) | 1.39 m, growing with distance | **0.15 m**, flat |
| range p95 | 3.1 m | **0.59 m** |
| rate RMSE (closing) | 1.5–2.5 m/s (mono runs) | **0.31 m/s** |
| rate sign flips | 12–15% | **2.3%** |
| consumed gap MAE | 2.62 m (mono run A) | **0.48 m** |
| coverage | 478/599 frames | 505/599 frames |
| leader source | mono | fusion 412, radar 69, mono 1 |

The 3 m/s run is similar on range (0.15 m MAE) and rate (RMSE 0.34 m/s, 1.9%
sign flips). TTC 4–10 s: 0.43 s MAE / 1.21 s p95 at 5 m/s and 0.38 / 1.35 s at
3 m/s. The 1–4 s AEB band is **not exercised** by this gentle scenario; the
E3.3.1 hard-braking scenario must measure it before the 0.2 s target can be
claimed.

Closed-loop: `make smoke-radar` at 5 m/s passes (hold 1 / resume 1, min gap
≈11.7 m, 0 off-lane); `make regression-radar` records and replays 400 frames
with every compared field at 0.000000. The smoke caps the run at 26 s
simulation time (`--max-sim-seconds`) so a stopped ego is not lapped by the
lead.

## Lost policy and source priority (2026-11-27 review)

The E3.3.0 lost policy held whenever the last ego-frame x gap was ≤ 15 m. On a
curve that x gap understates the along-path distance, so a lead that merely
went around the bend looked dangerously close and the follower parked and
waited. The radar makes the real question measurable, so the policy now uses
the last measured closing speed:

- A sensor-backed rate carries `sigma_rate` (set by the fusion). If it shows
  the lead still closing (`range_rate < -0.3 m/s`) or the gap is inside the 9 m
  stop band, hold. If the lead was opening, keep searching at the last cap
  (then 3 m/s).
- A monocular rate has no `sigma_rate` and is too noisy to trust, so the old
  conservative x-gap rule is kept unchanged for mono.
- Leader selection prefers a sensor-backed track over a mono one that describes
  the same object (co-located within 2 m forward / 1 m lateral); a genuinely
  closer, distinct obstacle is never skipped.

Effect on the 3 m/s, 30 s window where the lead leaves the radar FOV at ~24 m
of arc (same run parameters, re-recorded):

| Metric | Before | After |
| --- | --- | --- |
| stop frames | 148 | 25 |
| holds / resumes | 3 / 3 | 1 / 1 |
| laps | 0.228 | 0.305 |
| min gap | 12.42 m | 12.38 m |
| off-lane | 0 | 0 |

So the follower no longer parks for the last ~6 s; it keeps searching while
the lead pulls away, then holds/resumes normally. Replaying the older stored
radar runs against this code intentionally differs only in longitudinal fields
(mode/speed), never steer/e/psi/kappa — those runs predate the policy change.

Multi-lap robustness (2026-11-27). The scripted lead is open-loop on a closed
track, so it circles forever; a slow or stopped ego gets lapped and the lead is
teleported through it. A 240 s (3-lap) run exposed this: the follower drifted
back because the lost search was a fixed 3 m/s (slower than the 3.5–4 m/s lead),
so the gap grew 16→24→52 m over laps, then a "still closing" reading at a large
gap held the ego stopped indefinitely and the lead lapped it (min gap 2.81 m,
off-lane 0→58→1004). Fixes (trusted/radar path only, mono unchanged):
search at the last measured lead speed when opening (`lost_search_at_lead_speed`),
honour the closing-hold only inside `lost_hold_max_gap_m=28 m`, and release a
stale hold when the hold condition clears. 240 s re-test: 3.45 laps, leader on
every frame, 0 off-lane, hold 2 / resume 2, min gap 11.6–12.6 m — no stall, no
lapping. Caveat: if the ego stops for some other reason, the open-loop lead can
still lap it in a longer run; that is a scenario (open-loop lead) limit, not a
lost-policy one.

## Failure modes

- **Coverage.** A single forward radar loses the same-lane lead at ~24 m of arc
  on the 15 m-radius curve (±45.8°). The radar extends the camera's ~18 m limit
  by about 1.4 s (28–29 extra frames) but does not remove the blind zone. This
  is the remaining prerequisite for E3.3.1.
- **Association residue.** The follower still picks a radar-only track on some
  leader frames (radar-only path, the cut-in case); source priority now keeps a
  sensor-backed track over a co-located mono one but tracks themselves are
  unchanged.
- **Metrics tail.** A stopped ego is lapped by the scripted lead on the 234 m
  stadium. Without a simulation cap the "min gap" metric then records the
  lead passing the stationary car (2.98 m in one uncapped run). The smoke and
  the audit windows are capped at 26–30 s for this reason.
- **Simulator speed noise.** The Webots radar speed on a teleported actor is
  noisy; the EMA is part of the measured result, not an optional extra.

## How to run

```bash
make demo-radar        # server --follow --radar + Webots GUI
make smoke-radar       # RADAR=1 follow smoke, capped at 26 s sim
make regression-radar  # record + replay golden with radar
make perception-audit AUDIT_RUN=server/artifacts/run_20261127-114132
```

## What this is not

- Not E3.3.1: there is no cut-in scenario, no TTC brake gate, no independent
  brake actuator, no redundancy.
- Not a safe lane-change sensor: no side/rear coverage.
- Not a real radar model: no clutter, multipath, detection probability,
  Doppler ambiguity or sensor time sync. Those belong to the real-vehicle
  hooks in [perception.md](perception.md), not this demo.

## Next

1. E3.3.1 cut-in on the radar path: scripted cut-in actor, TTC gate, a
   hard-braking event that exercises the 1–4 s TTC band, 0 collision / 0
   off-road, keep all earlier baselines.
2. Coverage sensor (side/corner radar or a wider forward radar) before claiming
   cut-in safety on curves.
