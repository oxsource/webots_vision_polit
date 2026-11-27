# Perception specification (draft)

Status: draft, 2026-11-27. This document fixes *what perception must deliver*
and *which sensing is sufficient for which capability*. It is the response to
the measured shortfall in [perception_audit.md](perception_audit.md). The
radar+camera fusion prototype in [radar_fusion.md](radar_fusion.md) is the
first implementation of section 6 step 1; the monocular behaviour is unchanged
and still the default. Fields marked *new* remain the target for E3.3.1.

Scope note: the deliverable is a simulation demo with **contract fields
reserved for a real vehicle**, not a claim of real-car readiness.

## 1. Rules that do not change

- Truth isolation: scenario/track truth never enters perception, planning or
  control. It is used only for world generation and offline evaluation.
- Units: metres, metres/second, radians. The Webots km/h boundary stays in the
  client.
- Ego frame: origin at the rear axle on the ground plane, +X forward, +Y left,
  z up. Camera extrinsics are part of the calibration, not a hidden constant.
- One opt-in flag per behaviour; each new behaviour keeps the earlier smoke and
  golden-replay baselines.

## 2. Reference points: range is not gap

The audit found metres of difference between the ego-frame x gap and the
along-lane gap on the 15 m-radius curve: -5.4 m at 20 m of arc and -16 m at
30 m (geometry, not sensor error). Both are legitimate and they are not
interchangeable.

| Quantity | Definition | Consumer |
| --- | --- | --- |
| `range` | line-of-sight distance from the ego camera reference to the object reference point | sensor health, TTC, fusion association |
| `gap` | signed along-path distance to the object in the ego lane | follow gap law, AEB decision, metrics |
| `lateral` | signed lateral offset from the ego-lane centre at the object | cut-in, path gating, lane change |

Object reference point must be declared per class: vehicle rear axle (or rear
face; pick one and calibrate), VRU ground contact. The audit quotes errors
against the rear face because the detector measures the blue body's bottom;
the +0.35 to +0.7 m bias measured at 10–16 m is exactly the size of this
ambiguity.

Rule: perception exposes `range`; the planning layer projects it to `gap`
using the lane model, or perception exposes both. Control must never mix them.
Today the follower consumes `range` and calls it `gap`, which is conservative
on curves but not the quantity the gap law intends.

Timestamps are the frame capture time on the ego clock. Skew budget: 20 ms at
20 Hz (0.1–0.2 m at 5–10 m/s relative speed). A frame older than
`safety.stale_frame_s` is invalid, not "mostly fine".

## 3. Streams and update rates

Split by update rate, not by sensor. Sensor-specific fields stay below this
contract; consumers never branch on "mono or radar".

| Stream | Rate | Fields (minimum) |
| --- | --- | --- |
| EgoMotion | 20 Hz | `t`, `v`, `yaw_rate`, `steer`, validity flags, `calibration_id` |
| LaneObservation | 20 Hz | `t`, `e`, `psi`, `kappa` at `reference_x`, `width`, `confidence`, `valid`, *new* `horizon_m` (last reliable range), `source` |
| ObjectTrack list | 10–20 Hz | `id`, `class`, `ref_point`, `range`, `range_rate`, `lateral`, `lateral_rate`, `width`, `sigma_range`, `sigma_rate`, `confidence`, `sources` (bitmask), `age`, `missed`, `status` (`new`/`tracked`/`coasting`), `t` |
| Health / degraded | 1 Hz + on change | `mode`, reason codes (`glare`, `sensor_timeout`, `calibration_invalid`, `pitch_excess`, `fov_blind_zone`, `rate_unavailable`), per-source `t` and `valid` |

Contract rules:

- `sigma_range` and `sigma_rate` are mandatory. A consumer may reject a track
  on an uncertainty budget; it may not infer uncertainty from a confidence
  score.
- Track ids are monotonic; a reacquired object may get a new id but must not
  silently inherit an old one.
- A dropout is explicit (`status: coasting`, then absence), never a stale
  object list. Coasting is capped (0.3 s) and its rate decays to zero.
- `sources` records which sensor produced range and which produced class, so a
  later fusion change is observable in the logs.
- Health is part of the contract, not a debug string: a blind zone (FOV) and a
  segmentation failure are different reasons for "no object".

Current code status: `LaneObservation` has no `horizon_m`; `ObstacleObservation`
has `forward`/`lateral`/`width` only; `TrackedObstacle` now carries `source`
(`mono`/`radar`/`fusion`) and optional `sigma_range`/`sigma_rate`, filled by the
radar fusion; there is no health/degraded stream yet. These are the remaining
gaps this spec names.

## 4. Capability matrix

"Minimum sensing" is the least suite that meets the acceptance metrics in
section 5, given the assumptions. Status is what the current demo actually
does.

| Capability | Required cues | Minimum sensing | Assumptions | Status |
| --- | --- | --- | --- | --- |
| Lane keeping (E3.0) | lane markings, ego yaw rate | mono, ≥ 640×480, daytime | structured road, flat ground, 0–8 m/s | works; p95 0.44 m, 0.3 m target unmet |
| Static obstacle stop (E3.1) | class + range ≤ 15 m | mono | static, in-path, colour-convention class | works; AEB *static longitudinal subset* |
| Empty-scene lane change (E3.2) | lane model + adjacent lane | mono | no rear/side traffic | works as demo; not a safe lane change |
| Same-lane slow lead (E3.3.0) | class + range 10–15 m | mono | lead in FOV, gap ≥ 10 m, ≤ 4 m/s lead | works; gap-following subset, 27–31% lost |
| Cut-in + lead hard braking (E3.3.1) | range and range rate 20–50 m, TTC 1–4 s | radar + camera | straight/normal curve, daytime | radar fusion prototype landed; cut-in behaviour not started |
| Pedestrian crossing (E3.3.2) | class + range 10–30 m in clutter | learned detector + radar or stereo | crosswalk scene, daylight | not started; current class cues do not apply |
| Unprotected lane change | 360° coverage, relative speed | radar/camera set, side/rear | traffic present | out of scope; E3.2 explicitly assumes empty |

Boundaries to state in every report: E3.1 is not full AEB; E3.3.0 is not
dynamic following in traffic; E3.2 is not a safe lane change; none of them
covers cut-in, pedestrians or unprotected manoeuvres.

## 5. Acceptance metrics

Perception is accepted on offline evidence, not on feature presence. The audit
tool is the referee; truth is evaluation-only.

| Function | Metric | Target |
| --- | --- | --- |
| Range (follow class) | MAE / p95 over 10–20 m | ≤ 0.5 m / ≤ 1.0 m |
| Range (AEB class) | MAE / p95 over 10–50 m | ≤ 0.5 m / ≤ 1.0 m |
| Range rate (AEB class) | RMSE over 10–50 m | ≤ 0.3 m/s |
| TTC (AEB class) | \|error\| p95 for 1–4 s TTC | ≤ 0.2 s |
| Association | wrong-track consumption | 0 frames above 1 m gap error |
| Availability | in-FOV detection rate | ≥ 99% (explicit blind zones excluded) |
| False positive | phantom brake events | 0 per 100 km equivalent |
| Lane keeping | p95 cross-track, off-lane frames | ≤ 0.3 m, 0 |
| Latency | server p95 | ≤ 10 ms realtime |
| Regression | golden replay fields | 0.000000 |

Current measured values are in [perception_audit.md](perception_audit.md).
Mono: 10–12 m at 0.37 m (A) / 1.13 m (B); beyond 18 m the range target is
missed by 4–6×; rate and TTC are not measurable (TTC p95 7–25 s). Radar
fusion: range MAE 0.15 m flat over 12–28 m, rate RMSE 0.31–0.34 m/s, consumed
gap MAE 0.48 m. TTC 4–10 s error is 0.43/1.21 s and 0.38/1.35 s; the 1–4 s
AEB band is not exercised by the current scenario. Coverage is 505/599 frames
on the tight curve, so availability is the open item, not range.

## 6. Sensor roadmap and triggers

The order is driven by the measured error, not by fashion.

1. **Radar + camera (prototype landed 2026-11-27).** 77 GHz radar supplies
   range and range rate in the 10–80 m band where the camera cannot; the
   camera keeps lane geometry, class and lateral position. The fusion
   skeleton, measured conventions and results are in
   [radar_fusion.md](radar_fusion.md). It meets the range target; the 1–4 s
   TTC band is not exercised yet. The lost policy was revised (2026-11-27) to
   hold on the last measured closing speed rather than the ego-x gap, with the
   follower preferring sensor-backed tracks; coverage (single forward radar,
   ±45.8°) remains before E3.3.1 cut-in can be claimed.
2. **Coverage sensors (cut-in / lane change).** Side and rear coverage, or a
   wider forward FOV. The audit's FOV finding (same-lane lead at 18 m of arc
   is outside 68.8°) is the trigger: a 20–50 m function cannot be built on a
   camera that cannot see the lane at that range on a 15 m-radius curve.
3. **Stereo / depth / LiDAR (only if measured).** Add only if dense free-space
   or lateral geometry becomes the measured bottleneck, e.g. cluttered
   pedestrian scenes. Not now: the current bottleneck is longitudinal range and
   rate, which radar addresses at a fraction of the cost.

Revisit this order when any acceptance metric in section 5 is missed by the
new suite, or when a new capability (pedestrian, unprotected lane change)
enters scope.

## 7. Reserved for real-vehicle migration

These are contract fields and behaviours to *reserve*, not to implement in the
demo:

- calibration identity and extrinsic validity, with a `calibration_invalid`
  health state;
- pitch/roll compensation from an IMU, so the ground-plane assumption is
  monitored rather than assumed. Partial step (2026-11-27): the trace now
  logs `roll`, `pitch` and the raw `gyro`, and the ego `VisionCar.proto`
  suspension was stiffened/damped and its CoM lowered to roughly halve
  IMU-measured body pitch during follow (a forward camera on a pitching body
  is a range-error source; see [perception_audit.md](perception_audit.md)).
  Compensation is still *not* applied to the projection.
- time synchronisation (capture timestamps on a common clock) and a skew check;
- silent-failure detection per sensor (timeout, frozen image, plausible-but-
  wrong range), not just an exception;
- redundant range source for AEB, with disagreement as a health state;
- logged sensor data with truth-free replay, so offline evaluation does not
  depend on the simulator.

No statement in this document implies any of the above is implemented or
validated on a real vehicle.

## 8. Open questions

- Fix `gap` as along-path in the contract and make the follower project its
  range, or keep the conservative line-of-sight gap? The audit shows the
  difference matters on tight curves.
- Reference point: rear axle or rear face? Pick one and calibrate; the current
  +0.35–0.7 m offset at 10–16 m is a reference ambiguity, not noise.
- Radar field of view and mounting for cut-in: how much of the 20–50 m cone is
  covered on a 15 m-radius curve?
- Do colour-coded classes stay a scenario convention for the demo (yes today),
  and what replaces them for the pedestrian stage?
