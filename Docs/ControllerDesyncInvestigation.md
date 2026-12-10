# Controller desync and jitter: investigation status

Read this before drawing conclusions. It separates **what was established** (by reading the code and by simulation), **what is only a
hypothesis**, and **what evidence from your headset is needed to decide between them**.

## 0. Summary

* **The root cause of the real-world desync has not been established.** There is no hardware data in this project yet, and the three
  videos could not be examined (section 1). Anything that follows about the physical Dream Air is a hypothesis until a capture exists.
* The audit of the *first version* of the stabilizer found **five real defects that can themselves produce sudden, inhumanly fast virtual
  controller movement**, none of which depend on the hardware. They are fixed and each has a regression test (section 2). So part of what you saw
  may have been caused by the stabilizer rather than by the tracking input; this cannot be separated from the raw-input hypotheses without
  a capture.
* A diagnostics system now records, around every anomaly, the raw PVR poses, status flags and velocities next to what was published to
  SteamVR, **including with stabilization switched off** (section 4). One A/B capture session will say whether the desync is in the raw input.
* Prediction through tracking loss stays **off**. Nothing so far supports turning it on (section 5).

## 1. Sources I could not access

| Source | Result |
|---|---|
| https://youtu.be/LBPNn7g4ZB4 (controller desync) | fetch blocked (rate limit / Google block page) |
| https://youtu.be/4Jx_z0TCEpA (controller jitter) | fetch blocked |
| https://youtu.be/2AyvyeHzHyo (ADS aim jitter, right eye) | fetch blocked |

Even a successful fetch returns page text, not video frames, so I could not have watched them. **I did not infer anything from the videos.**
What would help instead: (a) the diagnostics capture of section 4, which is exact and timestamped; (b) for each video, the approximate time
code of two or three desync events and whether both controllers or one moved, whether the headset visibly jumped at the same time, whether
the physical controller was hidden from the headset cameras (behind the body, out of view, held close to the face) at that moment; (c) for the
ADS case, whether the jitter is a fast shimmer (≈ every frame) or a slower wander, and whether it is in the sight's rotation (angle) or in the
hand's position.

## 2. Defects found in the first version (established)

All numbers are from `Tests/InvestigationBeforeAfter.cpp` (old = commit `7b7ccae` at the settings you reported; new = current defaults);
all are simulations.

| # | Defect | Mechanism | Effect | Fix and test |
|---|---|---|---|---|
| 1 | **Headset/controller thresholds too loose** | `PositionFloor(strength) = 30 cm · 0.1^strength`. Headset 0.4 → 11.9 cm (12.5 cm total at rest); controllers 0.5 → 9.5 cm. | A 3–10 cm jump was never classified as an outlier. A 10 cm / 12 ms jump reached SteamVR at 10.0 cm (headset) and 9.9 cm (controller). 15 cm was rejected. | Headset 0.8 (4.8 cm), controllers 0.8; test H6 |
| 2 | **One Euro is transparent to jumps** | A jump looks like a huge speed; the speed raises the cutoff (one 6 cm sample: derivative 1.09 m/s, cutoff 2.5 → 68 Hz). | Even with smoothing on, a sub-threshold jump is passed almost unattenuated. | Rejection is a separate stage that also works with smoothing off (H7); *residual*: jumps below the threshold (e.g. 3 cm) still pass (table below) |
| 3 | **Shared prediction clock** | Position and rotation shared one `accTime`. The rotation channel (accepted every tick) refreshed the position channel's clock, so a **held** position prediction stopped advancing. | For a moving device the genuine return of the signal after a hold looked like a *new* outlier, was held again and then accepted as a relocation: the virtual controller froze, then jumped. | per-channel clocks; test R1 (fails when the shared clock is restored) |
| 4 | **Threshold grew while a sample was held** | The acceleration/speed allowances scale with the held time. At 2.5 m/s a 15 cm jump exceeded the threshold after ~36 ms and was **accepted as ordinary movement**. When the jump ended, the return was flagged, and the hold extrapolated with the polluted velocity. | The published controller wandered 30 cm off track (y 1.20 → 1.49 m) for ~60 ms. | threshold frozen for the episode; R1 (fails without it) |
| 5 | **Common-mode accepted instantly** | If headset and a controller jumped by the same rigid transform, the first version treated it as a tracking-space change, accepted it immediately and glided everything over 100 ms. | A *transient* shared glitch (10 cm + 10°, 30 ms) reached SteamVR as headset 10.0 cm / controllers 5–6.5 cm; a 20 cm one leaked 4.3 cm. With the fix: 0.1 cm for glitches shorter than the confirmation time. | persistence + coupled hold; test M1 |

Smaller issues fixed on the way: after a rejected spike the filter had to catch up (a snap), now it follows the held trajectory (C2); the
reacquisition glide could sweep a large offset in 100 ms (a 30 cm glide peaks at 4.5 m/s), now such offsets are adopted in one step
(test 10); a velocity glitch is extrapolated by SteamVR (model: 10 cm/s of velocity noise × 30 ms horizon = 3 mm, six times the 0.5 mm
position noise), now checked against the motion of the poses (C3, H8).

Leakage before/after (cm of the jump that reaches SteamVR; headset and controller, still):

| jump / duration | old headset | new headset | old controller | new controller |
|---|---|---|---|---|
| 3 cm / 12 ms | 2.87 | 3.07 | 2.61 | 2.46 |
| 6 cm / 12 ms | 5.97 | 0.14 | 5.82 | 0.01 |
| 10 cm / 12 ms | 10.00 | 0.14 | 9.94 | 0.01 |
| 15 cm / 12 ms | 0.02 | 0.14 | 0.01 | 0.01 |

Why 3 cm still passes: below ~4–5 cm a jump cannot be told from fast movement by innovation alone. Strength 0.9 (3.8 cm) is available as
"High" sensitivity / "Steady"; it is not the default because the false-rejection risk on real, noisier data is unknown. Measured on synthetic
legitimate motion (2.9 m/s hands, 3 m/s reversals, 1.6 m/s + 570°/s head, noisy and 90 Hz stair-stepped sensors, even with *zero*
reported velocity) there were **no** false holds down to a 3 cm floor, but real data may differ; the diagnostics count every held sample.

A property worth knowing: a headset glitch longer than the confirmation time (default 100 ms) *is* accepted, then the return is rejected
again after another 100 ms, so it is still visible. Diagnostics log each rejected spike's duration (`spike_dur`), so the right confirmation
time can be chosen from your data instead of guessed.

## 3. Hypotheses about the physical-vs-virtual divergence (not established)

| # | Hypothesis | What it would look like in a capture | Status |
|---|---|---|---|
| A | PVR delivers brief wrong **position** samples for the controllers | `RawJump` trigger with `TrigPublishedJump` also set in a **stabilization-off** capture; raw position deviates from the previous raw by ≥ 4 cm within a few ms and returns | open |
| B | PVR delivers brief wrong **orientation** samples | same, in `peak_raw_rot_innovation_deg` / `raw_q*` | open |
| C | **Validity flag transitions**: position or orientation untracked while a pose is still delivered | `ValidityChange` triggers; `status` bit1 (PositionTracked) toggling; rows with `status = 1` (orientation only) next to raw position jumps. `positionClearWhileOrientationTracked` in the shutdown log | open: nobody has shown the Dream Air runtime clears these bits |
| D | **Common-mode**: controller world poses are derived from the same SLAM head pose, so a headset glitch moves the controllers | headset and a controller show `RawJump` in the same window with a consistent rigid offset; `CommonModeHold` events | plausible; unverified |
| E | **Velocity glitches** extrapolated by SteamVR | `RawVelocityMismatch` trigger with a *quiet* raw position; `raw_v*` large while raw position is steady; `VelocityOverride` events | open |
| F | **Timestamp irregularities** (duplicates, going backwards) | `Timestamp` trigger, `backwards`/`duplicate` counters, large dt in the log | open |
| G | **Stabilizer-induced** (defects 3–5 above, now fixed) | in a stabilization-**on** capture the published pose deviates from raw where raw is smooth: `max_published_minus_raw_mm` large with `raw` innovation small | established as possible in the first version |
| H | **SteamVR-side** prediction/reprojection after the driver | published pose is clean in the capture but the visuals still move: not visible from inside the driver | cannot be seen by this driver; the capture can only rule the driver in or out |

## 4. Collecting the evidence

Diagnostics are on by default (`poseSmoothing.diagnostics.enable`). Files go to the `diagnostics` folder next to `settings.json`.

1. **Baseline (most important):** switch *Enable tracking stabilization* **off**, play until the desync/zipping happens a few times, note
   the wall-clock times. The capture then shows the raw PVR data with nothing in between.
2. **Stabilization on** (defaults), same activity, same notes.
3. Send: the whole `diagnostics` folder for both sessions (`summary.csv` + `event-*.csv`), the driver log (it contains, at shutdown, one
   `Pose diagnostics ...` line and one `Pose smoothing ...` line per device with the status-flag statistics, timestamp statistics, maximum
   innovations and the raw-vs-published velocity noise at rest), and the approximate wall-clock times of the events you saw.

How to read an `event-*.csv`: row 1 has the triggers; `t_rel_ms` is 0 at the first triggering frame. Compare `raw_*` (what PVR said) with
`pub_*` (what SteamVR was given): if the glitch is in `raw_*` and absent from `pub_*`, the stabilizer did its job; if it is in `raw_*` *and*
`pub_*`, it was passed on (below threshold, or smoothing off); if `pub_*` moves while `raw_*` is smooth, the stabilizer or the publication caused
it (hypothesis G). `status` bit0/bit1 are the PVR orientation/position-tracked bits. `events` names stabilizer decisions. `pos_innov` /
`pos_thr` are the stabilizer's own innovation and threshold at that sample.

## 5. Prediction through tracking loss

It is off by default in every profile and stays off until a capture shows that `PositionTracked` actually clears when a controller
is occluded (`positionClearWhileOrientationTracked > 0`, coinciding with visible occlusions in a recording). Even then it can only hide
gaps of tens of milliseconds, cannot know where the controller really is, and after the grace period the driver reports the pose as not fully
tracked.

## 6. What I need from you

1. The baseline and stabilization-on captures (section 4) from a session in which the desync happened.
2. Rough timestamps and notes for the desync events (which controller, headset also jumping, controller hidden from the cameras?).
3. For the ADS jitter: one capture while holding a steady aim for ~30 s with the controller held in the aiming pose (the log's
   at-rest velocity-noise numbers and `rot` columns answer whether the jitter is in the raw rotation or in what is published).
4. Whether a headset glitch lasts longer than 100 ms in the captured `spike_dur`; if it does, the confirmation time must be raised.
