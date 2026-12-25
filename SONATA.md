# squilliam2 `best`: Sonata Hybrid build on StarPilot `testing`

Install URL: type `squilliam2/best` in Custom Software (the device completes it to
`installer.comma.ai/squilliam2/best` = github.com/squilliam2/openpilot, branch `best`; always built
on top of StarPilot `testing`. Upstream is merged by hand, not automatically: since Dec 1
`.github/workflows/starpilot-upstream-copy.yaml` only copies upstream `testing` to branch `starpilot-testing`;
GitHub's StarPilotHQ/StarPilot is no longer reachable, so the source is the official GitLab mirror
gitlab.com/StarPilotHQ/starpilot).

## `besttest` (Dec 4)

Branch `besttest` = `best` (4e0942e9e) + StarPilot `testing` up to dba2871fe (15 newer upstream commits:
offline maps, Speed Limit Maps errors in Galaxy, Hyundai factory-cruise speed limits, End to End/Extra Boost
testing defaults, UI borders). Install URL: `squilliam2/besttest`. Nothing in the code depends on the branch
name (only `stable`/`testing`/`StarPilot`/`Dom` are special-cased), so it installs like `best`.

* One conflict, Galaxy drive scanner (`galaxy/drive_stats.py`): upstream now scans newest drives first
  **and** rotates through every stored drive (100 per pass), which supersedes best's newest-first-only fix
  (that one could still never reach drives past the newest 100). Upstream's version is kept; best's
  long-drive time budget and retry rule are unchanged.
* Prebuilt receipt recomputed for the merged tree (`valid_receipt` checked on the commit).
* Tests (WSL, Python 3.12): the StarPilot, controls and locationd suites were run on `besttest` and on plain
  upstream `testing` side by side (about 17,500 tests each). Nothing fails on `besttest` that passes upstream.
  Every failure left is the same on both: the comma-only ARM binaries this PC cannot load. Built x86
  `libparams_c.so` and `msgq/_ipc.so` locally for the run (not committed). The five Sonata files that import
  controlsd or the Galaxy page also needed stand-ins for the ARM-only acados solver and renderer (test run
  only). With those: Sonata lane, turn assist, turn override and lane runtime 46 passed; Fast Auto Tune row 4
  passed; center wander, coupled offsets, overall review, pooled agreement, Fast Auto Tune policy and worker,
  manual-value priority, predictor, turn gate, shaping and low-speed maneuvers all pass.

Vehicle: 2022 Hyundai Sonata Hybrid Limited (`HYUNDAI_SONATA_HYBRID`), comma four,
Michelin CrossClimate 2 stock size, AOL + stock cruise.

## Sonata controller (Developer > Steering Controller > "Sonata Controller")

Default for this car. Built on the StarPilot HKG torque policy and keeps every
StarPilot Auto Learn (FLM) hook. Calibrated from drives 16, 22, 25, 27, 28
(Nov 26-29 2026, ~5.3 h with lateral active), decoded from Connect logs:

| Finding (StarPilot controller) | Change in Sonata controller |
| --- | --- |
| Right turns below 12 m/s reach ~85 % of the request (left ~94 %) | Feedforward reduction faded out below ~14 m/s; right turn-in boost 0.02 -> 0.10; low-speed KI 0.35 -> 0.5 |
| Steady curves above 12 m/s within 2 % | Original left/right asymmetry kept at speed |
| On straights the request itself carries the 0.5-2 Hz jitter the wheel follows | Request low-pass available but off after the joint tune (smoothing lag worsened highway ping-pong); use 0 % Highway Smoothing |
| 14 % output taper near center weakens centering | 4 % taper, light derivative damping (KD 0.02-0.04 at speed). Later tunes tapered more; above 38 mph all of it is gone since Dec 22 |
| Model path sits 13-33 cm left of lane center (highway/city) | Not handled in the controller. Lane centering is only what the Galaxy Lane Centering toggle turns on (the always-on centering of Nov 30 was removed on Dec 1, see round 4) |
| Manual tune values switched off learning | Auto tune has priority; manual values are where it starts (see below) |

### How the tune was made (Nov 30)

1. **Plant identified from your logs** (23 rlog segments from drives 16/22/25/27/28, decoded in the
   browser): torque->lateral-accel is a dead time (~0.12-0.15 s) plus a fast path in parallel with a slow
   (~1 s) creep; symmetric left/right (an asymmetric model fit no better); steady gain ~2.1 below
   ~27 mph and ~3.4-4 at speed, versus the ~2.6 learned factor. Validated on your car's measured
   request->response: within ~10 % gain / ~10 deg phase up to 0.5 Hz (the ping-pong band).
2. **Where the wobble comes from**: on straights your car's actual lateral accel follows the requested
   0.4-3 Hz jitter almost 1:1, so most felt wobble is the controller faithfully following the model.
   At speed full feedforward over-delivers (highway logs: feedforward only 35-65 % of the request with
   good tracking), the car overshoots and the model corrects back: ping-pong. Below 25 mph the car
   delivers only ~86 % of the near-center request.
3. **Joint optimisation** (CMA-ES, 13 knobs, then a 3-83 mph refinement), every candidate scored against
   your actual StarPilot setup (sonata_hybrid policy + your 15 saved Auto Learn coordinates + learned
   factor 2.575) over 8 speeds x 7 road shapes (straight, gentle weave, left, right, sharp 1.4x, shallow
   0.4x, S-bend), several plant variants and planner preview times, with a penalty whenever any scenario
   got >15 % worse. Result: trimmed feedforward at speed, firmer speed-scheduled PI, more derivative
   damping, symmetric left/right, request smoothing off. Things that looked good alone but lost jointly
   (rejected): any highway request smoothing (+12 % highway ping-pong), removing the low-speed center
   taper/friction bump (unstable at crawl speeds), lower low-speed KP.

### Result vs your actual current setup (735 held-out runs: 7 speeds 5.6-83 mph x 5 road shapes x 7 plant variants x 3 planner previews)

Joint score 4 % better; 38 % of speed/road/metric cases improve >10 %, 7 % get >10 % worse.

| Speed | Road | Ping-pong | Wobble | Centering | Curve drift |
| --- | --- | --- | --- | --- | --- |
| < 10 mph | straight | -2 % | 0 % | -4 % | -1 % |
| < 10 mph | curves | +1 % | +6 % | +7 % | +9 % |
| 10-27 mph | straight | +2 % | -1 % | +2 % | +1 % |
| 10-27 mph | curves | +2 % | 0 % | +1 % | +1 % |
| 27-45 mph | straight | -2 % | +1 % | -17 % | -10 % |
| 27-45 mph | curves | -18 % | -17 % | -43 % | -41 % |
| 45-72 mph | straight | -4 % | +7 % | -23 % | -13 % |
| 45-72 mph | curves | -10 % | -8 % | -46 % | -41 % |
| 72+ mph | straight | -7 % | +10 % | -18 % | -9 % |
| 72+ mph | curves | -13 % | -3 % | -34 % | -33 % |

Limits: the simulated planner does not reproduce city ping-pong well (its city straights barely wander),
so below 27 mph the remaining lever is the center-wander Auto Learn detection. The tune was optimised
with no lane centering in the loop, so removing centering (round 4) does not invalidate it. The plant is validated to 0.5 Hz; above ~0.75 Hz the
simulation is more damped than the car, so the wobble column is the least reliable. Tight curves below
~20 mph are at the panda/EPS torque and torque-rate limits (about 2.2 m/s^2 at 15-20 mph), which no tune
can exceed.

### Your current StarPilot tune (route 28, read from the drive log)

StarPilot controller, `sonata_hybrid` policy, Auto Learn on; live-learned factor 2.575, friction 0.078;
no manual tune document; Highway Smoothing 8.38; Lane Centering off. Saved Auto Learn coordinates:
ff_gain_right +0.04, turn_in_boost L/R +0.05/+0.04, unwind_taper L/R +0.055/+0.06, center_taper_max
+0.012, highway_center_taper_max +0.005, center deadband low/mid/fast/highway 0.006/0.011/0.017/0.021 deg,
friction threshold low/mid/fast/highway +0.002/+0.004/+0.005/+0.006. Several of these soften the center
(Auto Learn treated wobble as chatter), which feeds slow ping-pong. Switching to the Sonata controller
starts a fresh chain; the validation above is against this full setup, so the Sonata baseline without
them is the comparison you get on switching.

## Auto Learn (FLM)

* Detection thresholds lowered to catch the measured symptoms (curve error
  0.20 -> 0.12, turn-in 0.16 -> 0.11, unwind 0.14 -> 0.10 m/s^2, curve windows
  from 10 m/s and 0.30 m/s^2, highway wobble from 20 m/s / 5 cycles).
* **Fast Auto Tune** (default On; Galaxy/device: Steering & Torque > "Fast Auto Tune"): up to 4 % per drive
  (was 1 %), 4x vote strength, two agreeing windows (was three). Off restores
  the original policy. All envelopes, sign checks, replay checks and rollback
  are unchanged.
* **Slow ping-pong at every speed (new "center wander")**: 10 s windows near center from ~2 mph up where the
  request swings back and forth (one full cycle up to ~0.4 Hz) and the car delivers <85 % of it. Fix is the
  opposite of chatter: less center taper/deadband/friction threshold for that speed band. When the car
  already follows (gain ~1) the wander is the model's and nothing changes. Opposing chatter evidence in
  the same drive cancels instead of fighting. On your logs it fires on 14/17 highway, 2/6 suburban and
  1/6 city segments (city evidence is thin because overrides interrupt the windows).
* **Coupled offsets (Sonata controller)**: when Auto Learn proposes a change whose known side effect
  (from the closed-loop study of every coordinate across speeds and road types) makes something else
  worse, the proposal carries the verified offsetting change, and the whole bundle goes through the same
  held-out and controller replay checks; a coordinate with its own evidence follows that evidence.
* **Overall review**: suggestions pool every compatible reviewed drive (up to 8);
  a direction needs 2/3 of voting drives and uses their median step. Galaxy
  shows "Overall review of your last N drives".
* **Applied automatically when 2+ drives agree (Dec 1)**: if two or more independent drives, the newest
  included, point the same way on a setting and no drive disagrees, Auto Learn tries the agreed median
  step (bounded by the per-drive step and the setting's limits, with the Sonata pairing) as a normal
  next-drive trial: it must pass the controller/encoder checks on the newest drive's windows, and the
  next drive compares the same windows and rolls it back if tracking got worse. One drive, a split
  vote, a refusal, a manual lock or a partial recording only ever produces a suggestion.
* **No evidence from an uncalibrated camera (Dec 1)**: driving recorded while camera calibration is
  not complete (fresh install, recalibrating) is never used, and no window spans such a gap. Your
  first drive on a fresh install therefore produces no suggestions.
* **No drive-length limit**: every drive is reviewed whole (the only ceiling is the drive
  scanner's 16384 one-minute folders, more than the device stores); no 96-segment
  sub-sampling, no 6 GB byte cap, and analysis time scales with the drive (it still stops
  the moment you drive). A long drive with many missing segments no longer overflows its
  review record.
* **Manual values are starting points (Sonata controller)**: a manual FLM coordinate is no
  longer a lock; Auto Learn starts from it and keeps moving it either way. Editing a manual
  value starts a new chain from your values. Manual lat-accel factor/friction seed the live
  learner (torqued) instead of the factory values, its progress is kept across drives while
  your values are unchanged, and once it is valid the learned values outrank the manual ones.
  Other controllers keep StarPilot's lock semantics.

## Bugs found and fixed (Nov 30 review; each has a regression test)

* **Auto Learn could never apply a change with the Sonata controller**: its replay safety check
  rebuilt the controller and required the car's default policy name, so every Sonata replay was
  refused ("selected policy mismatch").
* **2020 (non-hybrid) Sonata crash**: the new controller reused the upstream policy name `sonata`,
  so a non-hybrid Sonata on the StarPilot controller got the Hybrid-only policy and failed at
  startup. The Sonata controller now has its own policy name.
* **Overall review** (four issues in the first version): an older suggestion came back after the
  newest drive refused it; evidence windows were summed across drives; one drive could vote twice
  through a later checkpoint carrying its finding; a drive's own disagreement was lost once its
  checkpoint stored the pooled view. Votes now come from each drive's own findings, once per
  originating drive, a newest-drive refusal blocks the coordinate, and repeated polls are identical.
* **Lowered thresholds also enlarged steps**: severity was normalised by the new (lower) detection
  thresholds, inflating small-symptom steps up to 1.67x on top of Fast Auto Tune. Detection keeps
  the lower thresholds; severity uses the original reference levels.
* **Long drive with many missing segments crashed its own review** (32 KB checkpoint bound); the
  stored omission list is now capped at 64 (exact counts kept).
* Dashboard said "stopped" for time-limited long drives that were still being retried.
* **Fast ping-pong at 45-56 mph was filed as highway**: the sustained-wobble detector now reaches
  down to 20 m/s, but every event was still labelled "highway", so 20-25 m/s wobble was grouped
  and shown with highway evidence. Events now carry the band of their own speed.
* Five upstream tests broken by the first version's limit changes were updated or fixed.
* Upstream tests that loop over every controller mode now loop over the modes any car can run;
  the Sonata mode is only valid for the Sonata Hybrid and has its own tests. The new Fast Auto
  Tune setting is in the Galaxy description inventory.

Test status: every test in the repository was run on this build and on plain StarPilot
`testing` in the same container. Everything that passes upstream passes here, and every failure
left is the same on both with the same error (container limits: compiled modules, UI renderer
and device services that only exist on the comma).

## Galaxy dashboard

Long drives never appeared: the route-stats analysis had a fixed 120 s budget,
so 4.5 h drives timed out on every retry and were dropped after five. The
budget now scales 12 s/segment (60 s - 1 h), time-outs keep retrying, newest
drives are analyzed first, and the local inventory bound is 16384 directories.

## Route 27 CAN fault (segment 4 57.7 s - segment 6 4.0 s)

Panda bus 2 (LKAS camera side) went error-passive with ~3,300 stuff errors/s,
the TX buffer to the camera overflowed and no camera frames were received for
66 s, while buses 0/1 stayed healthy and the panda never reset. With the camera
unreachable the car lost LKAS/LFA/BCA/DWA inputs and openpilot reported
`canBusMissing` ("CAN Bus Disconnected"). This is a physical-layer fault on the
camera connector/harness side, not software: reseat and inspect the harness at
the windshield camera and the harness box, and check the 12 V supply (panda
read 10.4-13.0 V while driving).

## Tuning rounds 2 and 3 (other chat, Nov 30 - Dec 1): StarPilot controller only

These two rounds edited `sonata_hybrid_shaping.py`, which is the **StarPilot controller's** Sonata
Hybrid profile (`sonata_hybrid_policy.py`). The **Sonata Controller** (Developer > Steering Controller,
the default and what you drive) reads `sonata_shaping.py`, which those rounds did not change.

**Reverted on Dec 1.** In the simulator built from your own logs (600 runs: 2-83 mph, five road shapes,
five plant variants, with and without model latency and road crown, your saved Auto Learn values) the
round-3 StarPilot profile was 6 % worse overall than StarPilot's original: curve centering 30-48 % worse
from 27 mph up and 11 % more wobble at 5-10 mph, with small gains only at 10-27 mph. Its simulator had a
generic plant, not one fitted to this car. The StarPilot profile is back to StarPilot's own values, so
switching controllers compares against the setup you drove for months. Each round-3 idea was also tried
on the Sonata Controller (no feedforward reductions, no low-speed center taper, unwind 0.06/0.04, turn-in
0.13/0.02, chatter bump 0.01, transition 5 m/s, all together): none improved it (all together: 2.4 %
worse), so the Sonata tune is unchanged.

## Tuning round 2

Scope: upstream `testing` had no new commits beyond the merge already in
`best` (a5e77e643), so no merge was needed. A fresh closed-loop simulator was
built around the real `sonata_hybrid_shaping` math to re-check the actuator
delay and to move the low-speed tune.

### Actuator delay 0.45-0.5 claim: rejected
Simulated the controller against plant models with true delays of 0.30, 0.45
and 0.55 s, sweeping the controller's own delay compensation (lead) 0.30-0.50.
Compensation of 0.30 s was best at every true delay; over-compensation hurt
every band. If the car's true delay were really 0.45-0.5 s, low-speed tracking
error would be 4-6x what the logs show. The car's own learned delay (0.362 s)
is consistent with the 0.30 s vehicle default (steerActuatorDelay 0.1 + 0.2 s
pipeline). Leave delay on automatic; no change made.

### Low-speed authority / wander
The 2022 Sonata Hybrid shaping was re-balanced toward low-speed centering
authority without changing the highway balance the previous round validated:
right feed-forward reduction 0.26 -> 0.20 (the measured right-turn
undershoot), turn-in boosts L/R 0.12/0.02 -> 0.16/0.08, the low-speed
transition speed 8 -> 10 m/s, low-speed center taper 0.14 -> 0.08 with its
speed band narrowed 7.5 -> 6.0 m/s, highway center taper 0.10 -> 0.06, and
the 11-20 m/s chatter threshold bump halved (straight-line tightness).
Frozen shaping test vectors were regenerated; the whole runnable lateral suite
matches upstream exactly (48 failures are pre-existing environment limits,
proven by re-running with the change stashed).

Honest limits: the simulator's plant model is too coarse to resolve small
shaping deltas; these moves follow the measured deficits in the drive logs and
the paired-change analysis from round 1. Real-world validation needs a few
drives with route IDs sent back for review.

## Tuning round 3 (optimizer campaign)

A balanced-score optimizer (every band and metric normalized against the
StarPilot controller's simulated performance) ran coordinate descent over the
Sonata shaping constants and delay compensation. Result: ~18% composite
improvement, lane-centering error lower in every band (largest, -21%, at
27-45 mph; -3% at 10-27 and laneless; -6% at highway), highway ping-pong and
laneless unchanged-or-better. The low-speed ping-pong count in the simulator
is planner-limited and could not be resolved further (raising center chatter
deadbands only traded it against centering error).

Final constants: feedforward reductions left/right 0 (removed - they cut
authority without measurable benefit), turn-in boost left 0.13, right 0.02,
unwind tapers 0.06/0.04, low-speed center taper 0 (removed), transition speed
5 m/s. (Correction, Dec 1: the code was checked against this list. The chatter
threshold center is still 0.20 and no delay-compensation constant was changed;
the "0.30" and "0.27 s" in the original write-up were never committed.)

Also: added 5 and 10 mph maneuvers (steps + sines) to tools/lateral_maneuvers
so the on-device lateral maneuvers test covers the wander band. The repo's
lateral maneuvers tool runs without the driving model, per upstream guidance.

## Round 4 (Dec 1)

* **Lane centering removed from the Sonata controller.** The Nov 30 build forced the lane-centering
  feature on (with a smooth profile) whenever the Sonata controller was selected, even with the Galaxy
  Lane Centering toggle off: that was the pull toward the blue lane lines. Lane centering, its runtime
  host and controlsd are back to plain StarPilot: the toggle alone decides it. The controller follows
  the driving model's path; how tightly is the tune's job.
* **Tune re-checked without centering.** The Sonata tune was always optimised with no centering in the
  loop. A new low-speed study (360 runs per candidate: 2-27 mph, five road shapes, five plant variants,
  with and without model latency and a road-crown push) tried more low-speed feedforward (x1.0 to x1.24
  of the identified need), more low-speed KI (x1.3) and KP (x1.2), and combinations: none beat the
  current tune (all within a few percent per band, all slightly worse on the joint score), so the tune
  is unchanged.
* **Turns.** Two things kept the car from starting signaled turns: (1) with Automatic Turn Initiation
  off (the StarPilot default), a signaled turn never reaches the driving model as a turn, so the model
  keeps going straight until you turn the wheel; (2) model turn assist (turn hold, turn lead, stop hold)
  was Ioniq 6 only. The Sonata Hybrid now gets model turn assist, and Automatic Turn Initiation is
  switched on once for this car (Galaxy > Lane Change > Automatic Turn Initiation; turning it off
  sticks). StarPilot's turn hold and lead still only start after slowing to 2 mph or less with the
  signal on; rolling turns rely on the model turning once it is told.
  Corrections to the other chat's plan: the setting already had a Galaxy row; the "absent means on"
  change it proposed would never have run (the device writes "0" for that setting at every start);
  `bind_turn_assist` it relied on is unused code; and the torque-side Turn Assist already applied to
  the Sonata controller.
* **Auto Learn:** applies changes 2+ drives agree on; ignores uncalibrated driving (see Auto Learn).
* **Fast Update:** the two commits of rounds 2/3 did not refresh the prebuilt receipt, so Fast Update
  refused them ("use a full validated update"). The receipt is refreshed again.
* **Lateral maneuvers (round-3 addition fixed):** the 5 and 10 mph maneuvers were placed first, but
  Hyundai cruise cannot be set below 20 mph and pressing the accelerator aborted a maneuver, so the
  suite waited at "Set speed to 5 mph" forever and the 20/30 mph tests could never run. They now run
  after the standard suite, are held with the accelerator (touching the wheel still aborts), and use
  smaller steps (0.5 m/s^2 at 5 mph was a ~200 degree steering-wheel swing).

Round 4 test status: the StarPilot steering, Auto Learn, Galaxy and UI test folders plus the
controls and torque-learning tests were run on this build and on plain StarPilot `testing` in the
same container: everything that passes upstream passes here, and the remaining failures are the same
on both with the same errors (compiled modules and device services the container lacks).

## Round 4b (Dec 1): second pass over the other chat's work

* **Low-speed response predictor (new, Sonata controller).** The other chat asked whether a Smith
  predictor (the Lincoln Aviator approach) could work here. In the plant identified from your logs,
  ~85 % of the car's response to torque arrives through a slow (~1 s) path after a ~0.12 s dead time,
  so below ~10 mph the feedback kept pushing for response that was already coming, then overshot. The
  controller's feedback now adds what the identified plant says is still coming from torque already
  sent (the log and Auto Learn still see the real measurement). Tested as implemented, against the same
  controller without it: below 10 mph centering error -11 to -46 %, wobble -34 to -63 %, tracking error
  -18 to -53 %; it fades out between 10 and 16 mph (centering -7 to -14 %) and is off above 16 mph, so
  nothing changes there. Robust across ten plant variants (+-30 % gain, +0.08 s delay, slow path
  0.6-1.8x) with no new instability. Used at all speeds it helped below 10 mph but cost 4-18 % centering
  at 10-27 mph, which is why it is speed-limited. Real-car behaviour still needs your drives.
* **Round-3 StarPilot profile reverted** and every round-3 idea tested on the Sonata controller (see
  "Tuning rounds 2 and 3" above).
* **Round-3 write-up corrected** (two constants it listed were never committed).
* **Low-speed lateral maneuvers fixed** (see round 4).

## Round 5 (Dec 1): optimised against StarPilot, 1-90 mph

Goal from the owner: better than the StarPilot controller everywhere from 1 to 90 mph, on straights,
curves and turns. Method: the simulator built on this car's identified steering (SONATA.md above),
compared case by case against the StarPilot controller **with your own learned Auto Learn values**
(Galaxy, Dec 1), scored on six measures (centering, curve drift, ping-pong, wobble, tracking, torque
smoothness) in every speed band x road type, worst area first. Speeds 1, 2, 6, 10, 16, 20, 27, 40, 56, 72,
83 and 90 mph; straights, left/right curves, S-bends, weaving roads, road crown and 90-degree
intersection turns (14 m radius). CMA-ES then greedy coordinate descent; two structural additions:
six-knot feed-forward schedule and a mid-speed center taper.

Validation (720 cases: five versions of the car x two model latencies; then 390 cases on five extreme
versions: +-30 % steering gain, +0.08 s delay, slow path 0.6x and 1.8x), average change per band vs
StarPilot:

| Speed | Shipped Sonata (round 4b) | Round 5 | Worst single area, round 5 |
|---|---|---|---|
| 1-5 mph | -31.5 % | -32.3 % | -0.6 % (all better) |
| 5-10 mph | -35.2 % | -37.6 % | +1.3 % straight ping-pong |
| 10-27 mph | -1.7 % | -1.9 % | +0.4 % straight tracking |
| 27-45 mph | -22.3 % | -26.0 % | -0.8 % (all better) |
| 45-72 mph | -13.4 % | -24.0 % | -0.3 % (all better) |
| 72-90 mph | -9.1 % | -17.6 % | +2.0 % curve tracking |

Areas worse than StarPilot: shipped 14 of 72 (up to +51 %, highway torque smoothness); round 5: 6 of
72 on the main set, all within +2 %, and 1 of 72 (+0.1 %) on the extreme set. No new lane departures
in any variant, including combined extremes (stronger + later, weaker + slower). 10-27 mph is still
only on par with StarPilot: both controllers are limited there by the model's own request jitter in
the simulator, so that band needs real drives to judge.

Main changes: more feedback and less feed-forward at low speed (with the response predictor, which
now also runs lightly around 27-45 mph), feed-forward following the identified gain curve at six
speeds, firmer center tapers (less reaction to near-center jitter), no derivative action, right curves
keep more feed-forward than left.

## Round 6 (Dec 2): turns, bumps and more road scenarios

What changed in the controller (all Sonata-only):
- Turn torque boost: extra feed-forward only when the request is a real turn (above ~1.1 m/s^2), strongest
  at parking-lot speeds (up to +65 % at 4 mph, fading out by ~20 mph; a small amount at ~50 mph). Lane keeping
  and centering are unaffected because it is zero at lane-keeping levels.
- Setpoint echo smoothing: found in the owner's drive (Nov 30, route 00000000--f808ef8634, segments 5-7 and
  22-24). StarPilot's predictive setpoint is the request from one actuator delay ago plus the filtered jerk times
  the delay, so every sudden 20 Hz jump in the model request comes back 0.3 s later as a sharp setpoint jump.
  After a speed bump the model request jumps more, and the low-speed error boost (~3x at 13 mph) turns the
  echoes into torque swinging every 0.1-0.2 s. The delayed request is now blended through the same filter as
  the jerk (50-61 % by speed). Rebuilt from the logged requests, the setpoint matched the logged one to
  0.0004 m/s^2; on the same real requests this blend cuts setpoint chatter by ~44 % after bumps
  (full smoothing: -75 % after bumps, -64 % in normal driving).
- A steering-pressed blip shorter than 0.3 s (a bump jolting the column) no longer restarts the response
  predictor; a real takeover still does. (No such blips occurred in the Nov 30 drive; kept as a safeguard.)
- Retuned gains, feed-forward, tapers and predictor weights (values in sonata_shaping.py).

How it was tuned: parallel coordinate search on 20 GitHub runners (branch sim-lab; results branch
sim-results; simulator only, never installed on the car), scored against the StarPilot controller with the
owner's Galaxy Auto Learn values on: the 1-90 mph set (720 runs), combined-extreme cars (84), turn and curve
stress (188), and 333 scenario runs (highway lane changes, roundabouts, hairpins, tightening ramps, winding
roads, crosswind gusts, banked/crowned curves, 144 speed bumps modelled on the Nov 30 drive).

Validation (constants exactly as written, vs StarPilot; round 5 in brackets):
| | Round 6 | (Round 5) |
|---|---|---|
| 1-90 mph areas worse than StarPilot | 4 of 72, worst +3.0 % (5-10 mph straight weave) | (6, worst +2.0 %) |
| Extreme-car areas worse | 2 of 72, both under +1 % | (1) |
| Band averages 1-5 / 5-10 / 10-27 / 27-45 / 45-72 / 72-90 mph | -31.9 / -38.1 / -4.7 / -24.2 / -24.3 / -17.9 % | (-32.3 / -37.6 / -1.9 / -26.0 / -24.0 / -17.6) |
| Intersection turns within 0.5 m of the path | 88.7 % (StarPilot 84.5 %) | (87.3 %) |
| Hard curves within 0.5 m | 92.9 % (StarPilot 69.3 %) | (92.1 %) |
| Speed bumps: steering-wheel motion / torque activity after the bump | -28 % / -18 % | (-22 % / -8 %) |
| Crosswind gusts: lane weave | -0.2 % | (+3.6 %) |
| Leaves the lane where StarPilot stays in it | never | (never) |

Still behind StarPilot in the simulator: 5-10 mph straight-road weave (+3.0 %), 10-27 mph straight weave and
tracking (under +1 %), highway lane-change wheel wobble (+1.9 %), 6 of 71 tight-turn cases. Tuning continues.

## Rounds 7 and 8 (Dec 2): on the car

What changed (lateral/sonata_shaping.py and sonata_policy.py; every new piece is 0 = off, and the search chose how much):
- Crawling (under about 5 mph): the final steering torque is smoothed over about 0.12 s, so it changes less abruptly
  for the same accuracy. Off from 10 mph, and it lets go at once when the driver takes the wheel.
- Highway curves (from about 30 mph): the controller looks a little further ahead (6-12 ms) while in a curve,
  so it is not late into and out of bends. Off on straight roads.
- Slow changes in the requested path: a small look-ahead gives back the time lost to the smoothing that keeps
  speed-bump jolts out.
- Around 10 mph on near-straight roads the delay compensation is turned down to about a third (it answered every
  small wiggle); in curves and turns it stays at full strength.
- All the existing settings re-tuned together with these (search series u, GitHub).

Checked as written in the file (not just inside the search), against StarPilot's controller with the owner's
current settings, over all 98 areas: none worse than StarPilot; 77 at least 5 % better; 89 at least 2 % better.
Negative = better than StarPilot.

| speed | road | centering | ping-pong | wobble | path following | torque changes | curve drift |
|---|---|---|---|---|---|---|---|
| 1-5 mph | straight | -25 % | -9 % | -49 % | -43 % | -34 % | - |
| 1-5 mph | curves | -13 % | -8 % | -50 % | -44 % | -33 % | -11 % |
| 5-10 mph | straight | -7 % | -2 % | -41 % | -33 % | -41 % | - |
| 5-10 mph | curves | -47 % | -37 % | -50 % | -44 % | -26 % | -46 % |
| 5-10 mph | turns | -55 % | -50 % | -40 % | -34 % | -27 % | -56 % |
| 10-27 mph | straight | -0.4 % | -0.2 % | -3 % | -0.7 % | -19 % | - |
| 10-27 mph | curves | -1.0 % | -3 % | -3 % | -2 % | -14 % | -2 % |
| 27-45 mph | straight | -12 % | -5 % | -5 % | -2 % | -4 % | - |
| 27-45 mph | curves | -58 % | -48 % | -14 % | -7 % | -7 % | -56 % |
| 45-72 mph | straight | -15 % | -7 % | -9 % | -2 % | -12 % | - |
| 45-72 mph | curves | -57 % | -44 % | -14 % | -2 % | -7 % | -53 % |
| 72-90 mph | straight | -12 % | -7 % | -9 % | -1 % | -12 % | - |
| 72-90 mph | curves | -45 % | -27 % | -10 % | -2 % | -3 % | -41 % |

| scenario | worst position error | ping-pong | unasked wobble |
|---|---|---|---|
| lane change | -18 % | -17 % | -8 % |
| hairpin | -28 % | -23 % | -32 % |
| ramp | -33 % | -28 % | -28 % |
| winding | -15 % | -37 % | -20 % |
| gusts | -5 % | -2 % | -11 % |
| banked | -17 % | -10 % | -20 % |
| speed bump (peak sideways jolt / wheel speed / torque changes) | -18 % | -26 % | -17 % 

Not yet where the owner wants them (5 % better everywhere, never under 2 %): straight roads at 10-27 mph are only
0.2-0.7 % better on centering, ping-pong and path following (both controllers already stay within about 1 cm of the
lane centre there; what is left is mostly the driving model's own small path noise). Under 2 % better also: highway
straight path following (1.3-1.5 %), 10-27 mph turn and curve stress (1.7 %), 5-10 mph straight ping-pong (1.8 %),
10-27 mph curves path following (1.9 %). The search keeps running (series u, now with extra set points at 10 and
16 mph); later results replace these settings only after the same check.

## Dec 2 evening drives (version 0715016) and what changed (Dec 3)

Owner: more stable than before, but still ping-pong at all speeds; turns better but weak and mostly not started by the
car; unwinds weak; route 3 (00000003--c6649929b2) end of minute 1 / start of minute 2: on the lane lines going uphill
round a curve; with one lane line the steering lets go and comes back sharply. Checked from the drives (41 one-minute
logs, read in the browser, nothing downloaded):

1. Weak turns and unwinds: the strongest steering command was 93 % of the allowed torque. The torque limit was set
   before the lateral acceleration factor was scaled by 1.0745, so 1 / 1.0745 = 0.93 was the ceiling. In 21 of the 22
   turns the command sat at that ceiling for 16-92 % of the turn (turning in and unwinding), and the owner pushed the
   wheel for much of it. Fixed: the limit is set again with the factor in use (sonata_policy.py), so full torque
   (the car's allowed maximum) is available. The simulator already set it that way, so its results do not change;
   the car now matches it.
2. Turns not started: the forecast held above 60 % from 1-4 s before most turns, but 4 of the 22 were blocked for the
   whole signal by one short push of the wheel the other way on the approach (from one frame to 0.8 s).
   Fixed: before the turn starts, steering the other way is ignored; once the car is turning, the driver has to hold
   the wheel against it for 0.3 s to cancel (a brief touch does not). The forecast now has to hold 0.3 s instead of
   0.5 s. Replaying the drives: the car would have started 20 of the 22 (was 16), 4 of them before the owner touched
   the wheel (was 1). The owner usually pushed 1-3 s before the car swung round; the car's start comes 0.3-1.3 s
   before, so waiting a moment lets it start. On the Nov 28-30 turns: still 32 of 36, still no start without a turn.
3. Ping-pong: in the 0.1-1 Hz band (a swing every 3-7 s) the car follows the driving model's requested path within
   0.2-0.5 s (StarPilot's controller on the Nov 28-29 drives: 0.5-1.1 s) and the requested path itself swings: the
   sway (6-10 cm) is mostly in what the model asks for. Lane Centering (below) pulls toward the lane centre when the
   lines are clear.
4. Route 3, 1:58-2:10 (uphill, curving left, 11-14 mph): the model was 3-30 % sure of the lane lines (90 % is usual)
   and asked for a tighter left than the road; the owner pushed right. That is the driving model, not the steering.
5. One lane line: see the next section (built into the Sonata Controller, not the Lane Centering switch).

Steering settings: unchanged (0715016). The search's newer result (series v, 11 narrower speed bands: behind
StarPilot in 9 of 162 areas instead of 11) uses 8 steering-strength set points; the car's live-learning check
(flm/runtime_adapter_registry.py, at most 32 numbers, so at most 6 set points) rejects that, and the test suite caught
it before it reached the car. The search continues with 6 set points (16, 34, 45, 56 and 67 mph plus standstill);
lateral/tests/test_sonata_shaping.py now fails on more than 6.

## Owner's follow-up (Dec 3): turns and lane keeping

Owner: turns did not start because the model showed a turn to the other side, or started too late (hence pushing the
wheel early); one turn started on its own while stopped in the middle of the intersection for oncoming cars and had to
be held back; one started a little early. "I want this one lane line feature specifically built into the sonata
controller. I dont want to rely on the lane centering toggle and highway smoothing toggle."

Turns (lateral/sonata_turn_start.py), checked against the drives:
- The other side: at 8 of the 22 Dec 2 turns the model first expected a turn the other way (up to 81 %). The car now
  counts a turn either way (left and right together at least 60 %, the signalled side at least 10 %) and the signal
  picks the side. Dec 2 replay: the car would start 7 turns before the owner touched the wheel (was 4), about 0.6 s
  sooner on average (median 1.2 s before the car swings round, was 0.6 s). Nov 28-30: 33 of 36 (was 32), still no
  start without a turn.
- Stopping in the intersection: before the car has swung round 15 degrees, it does not steer into the turn while the
  driver is stopping (below 3 mph and not pulling away, or below 12 mph braking harder than 1.5 m/s^2); it goes on
  once the car pulls away. The Dec 2 oncoming-cars turn (route 2, 5:46) would have held the wheel straight from the
  start (the car had steered 35-40 degrees in) and gone on 4.3 s later when the owner pulled away. It held 2 of the
  20 Dec 2 starts (that one, and a 10 s wait at a stop line) and 4 of 39 Nov 28-30 starts (one a 14 s wait at the
  line, the others 0.1-1.4 s of hard braking).
- Too early: the earlier start makes this a little more likely (Nov 28-30: 6 of 39 starts came more than 2 s before
  the car swung round, 3-13 m before it; 3 of them at a crawl); the car still follows the model's own turn path from there, and holding the wheel
  against it for 0.3 s cancels it.

Lane keeping: the built-in one-line lane keeping of a6b67f629 was taken out again on Dec 4 (see "Dec 4" below).
The Sonata Controller now follows the Lane Centering switch like every other controller, and keeps Highway
Smoothing at gain 1.0, which means no smoothing at all (0 %), whatever the Highway Smoothing slider says.

## Turns with the signal (Dec 2): the model must detect the turn

The owner's report: with the StarPilot controller, switching on the turn signal below 20 mph made the car start
turning at once, before the end of the road, across double-yellow or solid lines and sometimes toward oncoming
traffic, and it would not stop. Cause (StarPilot `testing`, not the controller): with Automatic Turn Initiation on,
the turn signal below 20 mph is passed straight to the driving model as "turn now", with no check that the car is
at the turn (navigation/intent.py, `signal_desire`). A route instruction does the same 35-90 m before the turn. The
model then turns where it is. It happens with either controller. A second path: the slow-turn assist (hold and
lead, below 10 mph after slowing to 2 mph with the signal on) could latch onto a push of the wheel and keep steering.

Now, on the Sonata only (lateral/sonata_turn_start.py):
- The signal (or a route instruction) alone never starts a turn.
- With the signal on, the car starts the turn by itself and finishes it once the driving model detects the turn:
  its own forecast (not the signal fed back to it) says a turn toward the signalled side is happening now and over
  the next seconds, held for half a second, below 15 mph, and the model is not asking to stop. Once the forecast has
  reached 60 %, a dip to 40 % does not restart the half-second count. StarPilot's own check only looks while braking
  and restarts at every dip below 60 %, so it misses turns taken without braking, turns made after stopping at the
  line, and turns where the forecast wavers.
- If the model has not detected it, the driver can start the turn (pushing the wheel toward the turn, wheel at 90
  degrees or more, car already swung round 40 degrees); the car then finishes it. A swerve into a turn lane never
  counts (even at full lock it turns the car only about 31 degrees).
- It stops: when the turn is done (swung round at least 45 degrees, then the wheel back within 20 degrees of centre
  for half a second, even if the signal stays on); when the driver pushes the wheel against the turn (until the
  signal is switched off and on); and on a false alarm (50 m driven since it started, or since a stop, without the
  car turning 20 degrees; until the signal is switched off and on). After a finished turn the model cannot start
  another on the same signal.
- The slow-turn assist acts only while the model is making a turn started this way and lets go the moment it ends.
- The extra turn torque (round 6) only scales up a turn the model is already asking for (above about 1.1 m/s^2,
  far beyond lane keeping), and is off while the driver touches the wheel and for 1 second after.
- Each start, finish, cancel and false alarm is written to the drive log (`sonata_turn`), so real drives can be
  checked.
- Other cars keep StarPilot's behaviour.

Checked against the owner's drives (Nov 29 - Dec 1, 44 signalled turns taken with the system engaged):
- StarPilot's way started asking the model to turn a median of about 3 s (about 20 m) before the car actually
  began to turn, and up to 50 m early - the early-turn problem the owner reported.
- The model's own detection, where it came, was within about half a second of the car beginning to turn in most
  turns; the one that came 15 m early was at 18 mph, hence the 15 mph limit. These drives had StarPilot's early
  turn request active, which can colour the model's forecast, so the first drives on this build are the clean
  check: every start, finish, cancel and false alarm is logged (`sonata_turn`).

Dec 2 drive ("the model did not want to turn, I started all of them"): the car was last online at 9:01 AM and the
version that lets the model start a turn was published at 9:35 AM, so that drive ran the earlier version, where only
the driver could start a turn. Then, replaying the rule frame by frame over 36 signalled turns from the Nov 28 - Nov 30
drives: the Dec 2 rule (braking or below 10 mph, forecast held above 60 %) would have started 17 of 36 by itself; the
forecast often wavers around 60 % and many turns are taken at 10-15 mph without braking. With any speed up to 15 mph
and the 40 % dip allowance: 32 of 36, every start followed by a real turn (no false starts), and all but two within
2 s of the car beginning to turn (the two: 4 m and 9 m before it, at a crawl). The 4 it misses: two where the model
never got above 57 %, one where it reached 60 % for a single frame, and one taken at 16-18 mph; for those the driver
starts the turn and the car finishes it.

Tests: navigation/tests/test_sonata_turn_gate.py (signal alone at 1-19 mph; model detection starting and finishing
a turn; a short flicker of detection; detection above 20 mph; false alarm after 50 m; a stop at the line restarting
that count; cancelling; swerves over 9-25 m; a bend the car follows on its own; a driver-started turn; switching
sides; route instructions 85 m to 0 m; the forecast check also looking while pulling away and up to 15 mph without
braking; a wavering forecast kept through dips to 40 % but not one that never reaches 60 % or falls below 40 %);
lateral/tests/
test_sonata_turn_override.py (the real control loop: no help from the signal alone or a push of the wheel, help
while the model makes the turn, letting go when it ends, steering against ends it until re-signalled); the press
guard in test_sonata_predictor.py.


## Dec 4: the Codex fixes, the Dec 3 drives, and a simulator checked against the car

Drives: Dec 3 routes 4-9 on Codex's `chat` branch (7ecbddf), about 76,000 engaged frames. Codex's fixes that were
taken into `best`, and the ones that were not:

- Taken: Galaxy Auto Tune (parked review of every kept recording, the 4 % step limit in Galaxy, the "unsupported
  training report" and "connection interrupted" fixes; 7ecbddf flm/ and galaxy/ parts with their tests).
- Taken: the turn-exit fix. The old check only noticed a left-turn exit; it now compares the request with the turn
  being left, so a right exit lets go of the built-up steering the same way (released at most 2 m/s^3).
- Taken: the response predictor runs on the torque the car reports it actually sent (carOutput), restarts at that
  torque after a gap, a takeover or past 85 degrees of wheel angle (where the car briefly stops asking for torque).
- Taken: lane changes. A change needs a recent free lane on the signalled side (0.15 s), one change per signal (let
  the signal go for 0.25 s to ask for another), and the 5 mph minimum set in Galaxy is honoured.
- Taken: the turn gate of 7ecbddf, which the owner found slightly better: the signalled side must clearly lead the
  model's forecast (2/3 of the turn chance; the "either way" rule of a6b67f629 is gone after "some turns wanted to
  drive me into the median"), the brake pauses an automatic start, steering against it pauses it at once, and after
  a pause it needs the model again plus pulling away (gas, or steering toward the turn).
- Taken: the one-line lane keeping is removed. Dec 3 drives: it was correcting on 8-10 % of engaged frames (up to
  0.0012 1/m, about 0.75 m/s^2 at 55 mph), 10-15 % of them with both lines plainly visible, and while it corrected
  the steering torque changed 53 % faster and large torque jumps were 2.2 times as common. That matches "jerky" and
  "activated with two lines". The owner allowed dropping it if it made driving worse.
- Not taken: Codex's "wait for the driver to start every turn" (allow_model_start off). The owner wants the car to
  start a signalled turn when the model detects it. Dec 3: 29 automatic starts before the owner touched the wheel.
- Not taken: Codex's pandad build change (specific to that build).

What the Dec 3 drives show about the controller itself:

- Curves, 20-55 mph: in steady curves the car reached 92-96 % of the requested sideways acceleration and sat
  0.15-0.19 m toward the outside of the curve (right curves: toward the double yellow). Above 55 mph: 99 %.
- Turns started by the car: it reached 83 % of the requested curvature on average (61-92 %), and in the tight ones
  the torque was at the car's maximum for 1-3 s.
- Turn exits: the wheel followed the request back within 0.35 s (median) both ways.

The simulator checked against the car (sim/closed.py, MEASURED_GAIN): the car's own logged torque was replayed
through the simulator's steering model and compared with what the car actually did, per speed. Below 15 mph the
simulator had the car answering 1.3-3.5 times more strongly than it does (at 6 mph: 0.28 of the simulated response,
at 10 mph 0.52, at 13 mph 0.76); at 40-45 mph 0.7-0.8; on the highway 1.2-1.4. That is why turns and curves looked
easier in the simulator than they are, and why tuning that won there felt weak on the road. The simulator now uses
the measured response, only asks for curves and turns the car can make at full torque, and feeds the predictor the
torque actually sent. The StarPilot comparison was recomputed on it and the search restarted from the current
tune (series "c").

## Dec 5: lane changes and turns start as StarPilot starts them

Drives: Dec 4 routes `0000000a` (Sonata controller, Chronos model, rain) and `0000000e` (StarPilot controller,
calibration reset, Chronos). Logs were read in the browser on connect.comma.ai (nothing downloaded to the PC).

Owner: "lane changes and turns were completely broken... Blinker does not indicate lane changes", a chime in
segment 3 with no alert, then: "i want my lane changes and turns to initiate like the starpilot controller, i just
want them to be more confident without breaking it".

What was wrong:

- Lane changes never started with the Sonata controller: the lane-change state was "off" on every frame of 28
  segments, through 12 signals at 27-53 mph with lateral active and the model's own lane-change probability up to
  0.98. The Sonata-only gate of 47c4c67e9 needed `sm.all_checks()` on carState and carControl in modeld. modeld runs
  at 20 Hz and those services are 100 Hz, so the frequency check (at least 40 Hz) can never pass there. It also needed
  the near-field free-lane check, which passed on 0-5 % of frames on the Sonata drive (0 % on the StarPilot drive, whose
  lane changes, without that check, worked: segments 3-6, 13, 14, 16, 17, 22, 23, 38, 40).
- Turns: the Sonata-only start rule (model forecast held 0.3 s below 15 mph, or a driver-started turn at 90 degrees of
  wheel and 40 degrees of swing) applied to the car with either controller. The model's forecast came at or after the
  start of the turn in 8 of 14 turns, so the car took over 2.2-4.9 s after the wheel passed 30 degrees, or not at
  all (4 of 20 turns on the two drives).
- The chime (segment 3, 234.69 s): the power steering reported itself unavailable (MDPS12 CF_Mdps_ToiUnavail) for 0.16 s
  while the owner held the wheel at 245 degrees turning left at 10 mph (no signal, model asking for straight). The
  controller had been asking for full right torque for 1.2 s, but the Hyundai driver-override limit had cut what was
  actually sent (carOutput) to about 0 (-0.03 at the dropout), so the EPS was not being overpowered. It was the only
  dropout on either drive (69 segments). Stock openpilot shows nothing when the driver is steering at the start of
  such a dropout (car_events); StarPilot's Always On Lateral adds steerTempUnavailableSilent for Hyundai even then,
  to keep its steering request latched (selfdrived, unchanged from StarPilot), and that alert chimes (prompt, 1.8 s,
  small banner). StarPilot stayed engaged; steering resumed after 0.16 s.
- The controller pushed against the signal or the driver in every signalled turn on both drives, 0.7-5.8 s each.

What changed:

- modeld, DesireHelper, the free-lane check (auto_lane_change, adjacent_lane_evidence), the model's turn forecast
  (signal_turn) and TurnIntent are StarPilot `testing`'s again, byte for byte. `sonata_turn_start.py` is removed, and
  controlsd no longer holds the slow-turn assist back until the model is turning. With the Sonata, lane changes and
  turns now start exactly as they do with the StarPilot controller and on any other car (the signal starts a turn
  below 20 mph when Automatic Turn Initiation is on; the Sonata still gets that switch on once by default).
  The owner's Dec 2 complaint (turns starting early across solid lines) came from this same StarPilot behaviour; the
  owner has now asked for it.
- The Sonata controller yields to the driver: below 20 mph, torque that pushes against a driver pressing the wheel
  (steeringPressed) fades out within 0.25 s, comes back over 0.5 s after the driver lets go, and is untouched in the
  driver's direction; from 20 to 30 mph the yield shrinks to none (sonata_shaping.driver_yield, sonata_policy).
- The steering-unavailable alert keeps its banner but has no chime on the Sonata Hybrid while the driver is steering
  (events.temporary_steering_advisory); if the driver lets go while steering is still unavailable, it chimes.
- Tests: `starpilot/lateral/tests/test_sonata_dec5_fixes.py` (frequency check, lane change with faint lines, blind
  spot, the segment 3 fight, yield and release, highway unchanged, turns identical to a Corolla TSS2 under StarPilot,
  the chime only when the driver is not steering).
  The Sonata turn-gate, turn-override and near-field lane tests went with the code they tested; the StarPilot tests
  that had Sonata cases added are StarPilot's again.

How firmly the Sonata controller carries out turns (simulator, search series "c" iteration 19, against StarPilot's
controller): ahead in most turn areas; behind in 10-15 mph turn wobble (+5.2 %) and in the 1-5 mph hard-turn peak
error (+6.8 %). The tuning search is still running; nothing from it is in this change.
Lane changes have no simulator area yet, and the Dec 4 Sonata drive has none to measure (none could start).

The back-and-forth on route `0000000a` (lateral active, no press, over 25 mph, no lane change; 116 windows of 10 s):
the short-period wiggle (lateral acceleration minus its 2 s average) was the same size in what the model asked for and
in what the car did (median 0.031 vs 0.029 m/s^2, 90th percentile 0.049 vs 0.047, largest window 0.073 vs 0.077), and
the car's wiggle followed the request's 0.3 s later (correlation 0.64), the usual steering delay. The wiggle came from the
model's requested path (most likely the rain on the lane lines), not from the controller. The StarPilot drive's ping-pong followed a
calibration reset.

Still open: the last segment of each route does not decode in the browser reader (zstd
"sequence stream not consumed").

Auto Tune (Galaxy "Drive review could not finish"), from the owner's FLM log download (Dec 5, build 8f0c6142b):
every review attempt ended in "Manual coordinate settings require review: context_changed". The saved manual values
are bound to the controller they were saved with (manual_coordinates.context; controlsd checks it at startup). The
Sonata drive 0000000a started with them matching (`manualCoordinateStatus: configured`); the StarPilot-controller
drive 0000000e started with `context_changed` and automatic learning off, and the device stayed on that controller,
so every review since fails the same check. Back on the Sonata controller they match again. Three drives (0b, 0c, 0d)
were skipped for "Original completion wall-clock evidence unavailable": the review needs a `clocks` message within
10 s of the drive's last message (offroad_route), and `clocks` is published every 10 s (services.py), so there is no
margin; not changed yet.

Why the straight / center values hardly move: they move only on `center_chatter` (fast flutter, 6+ steering reversals
in 4 s, only on stretches averaging 45 mph or more) or `center_wander` (the car delivering under 85 % of the model's
slow corrections). On 0000000a the car delivered about 93 % of them, so neither fires: slow ping-pong that the car
follows faithfully below 45 mph is not tuned by either detector.

Simulator, shipped tune against the StarPilot controller (ship_out, 159 areas): 105 at least 2 % better, 34 worse,
mostly 1-15 mph curves and turns (5-10 mph curves center 24 %, ping-pong 17 %, drift 17 %; 1-5 mph turn stress peak
error 15 %). The running search's best point (series "c", iteration 20) is worse in 11 areas, but against the shipped
tune it is better in 78 areas and worse in 38 (it gives up smoothness, wobble and torque rate, for tracking), so it
is not shipped.

## Dec 5 (later): stability-control takeover alert, lane changes under 20 mph, turn exits in the simulator

Stability control. Route `00000011` segment 15: braking from 30 to 16 mph with the wheel at 127 degrees during a
lane change, the car set TCS11 ABS_ACT for 0.5 s (carState.espActive). Always On Lateral paused steering, which is
right, and showed TAKE CONTROL IMMEDIATELY, although the driver was already braking and steering. StarPilot's history
has no change to espActive handling (searched for 7.0 and later); the closest StarPilot precedent is d84abc611 (door-open
pauses without a takeover alert), which this follows. On the Sonata Hybrid, while the driver is braking or steering, an
ESC pause still pauses steering but shows no takeover alert, and steering comes back when ESC clears. With nobody
braking or steering, and on every other car, the alert is unchanged (`starpilot/aol/esc_driver.py`; tests
`starpilot/aol/tests/test_esc_driver_alert.py`).

Lane changes under 20 mph. Since 28102a71e, StarPilot's Turn Signal Guidance (always on, no setting) treated every
signal under 20 mph as a turn, so the owner's 5 mph Galaxy minimum did nothing for lane changes. On the Sonata Hybrid, below 20 mph a signal alone
is still a turn (Automatic Turn Initiation unchanged), but a nudge toward the signal with the wheel within 10 degrees
of straight starts the lane change right away, down to the owner's minimum speed. It does not start with a
blind-spot warning, a nudge away from the signal, the wheel turned (an intersection turn), or a second nudge on the same
signal when one-lane-change-per-signal is on. At 20 mph and above, and on other cars, nothing changed
(`DesireHelper(nudge_below_guidance=...)`; tests `selfdrive/controls/tests/test_desire_helper_nudge_below_guidance.py`).
The owner then turned Automatic Turn Initiation off and asked for the usual prompt: with it off, a signal under
20 mph (down to the minimum speed) shows "Steer Left/Right to Start Lane Change Once Safe" exactly as above 20 mph, and
the nudge (wheel within 10 degrees of straight) starts the lane change. With it on, a signal under 20 mph stays a turn
with no prompt. Stock StarPilot `testing` (361fa3cb7, Dec 5) still allows no lane change under 20 mph while its hidden
Turn Signal Guidance is on (default since 5ac0bbab4, Oct 22; no Galaxy switch); settings saved before then with it off
are the only way stock allows lane changes under 20 mph.

Turn exits in the simulator. The owner's "unwind held too long" is now scored in every turn and curve area:
`exit_lag` (how long after the request has come halfway down from its peak the car's turning does too) and
`exit_excess` (turning kept beyond the request through the first 4 s of the exit). Over 112 exits, StarPilot 0.183 s /
0.640, current tune 0.186 / 0.657, and the best exit-only option (turn boost off, both unwind tapers 0.30) 0.156 /
0.592; but that option was worse in 49 other areas, so it is not shipped. `SONATA_TURN_DEMAND_UNWIND_CUT` (default 0,
no change) lets the tuning search cut the turn boost while a turn unwinds; the search is re-running with exits scored.

## Dec 5 (evening): StarPilot sync, Auto Tune stacking, review fixes, new tune

StarPilot sync. Merged StarPilot `testing` at 361fa3cb7 (30 new upstream commits, merge 04ed04921). Every test
that fails on besttest after the merge also fails on plain StarPilot or only in this test environment (display, GPU,
media and process tests).

Auto Tune stacking (undone later on Dec 5 at the owner's request; see "Dec 5 (night)"). The owner could accept a suggestion, see the drive reviewed again, get a further step from the
same drive, and accept again without limit. Cause: a recorded-tracking (diagnostic) finding measures a step from the
error recorded on a drive, but the step was added to whatever values were current when the drive was reviewed again,
so every accept moved the base and the same recorded error suggested another step on top. Now the target is the value
the drive was driven on plus its step; once that is accepted, the same drive suggests nothing more; a partly applied
step offers only the remainder; a new drive on the accepted value can still suggest more; a coordinate whose
drive-time value is unknown gives no suggestion once anything has been saved (`recorded_recommendations` in
`starpilot/flm/offroad_worker.py`; tests `starpilot/flm/tests/test_accepted_findings_do_not_stack.py`).
The overall review showed 16 drives because carried-forward findings kept naming their original drives. Only the
newest 8 reviewed drives vote now, and a newer drive that found nothing still takes its place among the 8 (so it
pushes the oldest drive out). "Drives reviewed" still counts the drives that found or refused something, so it can
read lower than 8 when recent drives found nothing.

Review fixes (bug review of everything besttest changes against StarPilot):
- Lane change under 20 mph after a turn: with Automatic Turn Initiation off, the first push of a driver starting an
  intersection turn (wheel still nearly straight) counts as the nudge. Below 20 mph on the Sonata Hybrid, the lane
  change now ends when the signal switches off (the stalk cancels after the turn), so it is never carried into the
  road after the turn. Above 20 mph and on other cars, unchanged.
- Highway Smoothing did nothing on the Sonata controller (controlsd runs it at full gain; the controller has its own
  near-center smoothing) but the setting still looked editable. It is now unavailable there, with the reason shown;
  the saved value is kept for the other controllers.
- Torque learning: clearing the manual factor/friction now also forgets the old starting point, so entering the same
  values again later restarts the learner from them.

New tune (simulator stage 3 with turn exits scored, iteration 3). Same scoring as Dec 5 (later), 224 areas against
StarPilot on the identified friction plant: ahead of StarPilot in 160, behind in 28 (10 by more than 2 %, 4 by more
than 5 %, worst +9.3 %: 65+ mph curve exit lag), 25 unstable cases (StarPilot 26). The previous shipped tune on the same
scoring: behind in 42 (14 by more than 5 %, worst +30.2 %: 1-5 mph straight center RMS), 31 unstable. The gain table
gains a 3 m/s knot. A saved custom proportional gain made for the old table no longer applies (Steering > custom KP
must be set again if one was used). These are simulator results: the next drives are the real check.

## Dec 5 (night): settings that did not survive a reboot, Auto Tune by route, route 13

Automatic Turn Initiation kept turning itself back on. The owner turned it off in Galaxy and it was on again at the
next drive. Cause: a Sonata Hybrid startup default (added Dec 5) turned it on "once" and wrote a marker file so it
would not do so again. The marker lived in the params folder but is not in the native key table (that table is compiled
into the prebuilt `libparams`, so no key can be added), and the manager's startup cleanup (`clear_all`) deletes every
such file at every boot. So the default ran at every boot and turned the setting back on. The same cleanup caused two
more bugs:
- Torque learning (`SonataTorqueSeed` marker, Dec 4): with a manual factor/friction set, the learner was restarted
  from the manual values at every boot, so it never kept what it learned.
- Fast Auto Tune (`FastAutoTune`): turning it Off was forgotten at the next boot (it went back to On).

Fix: these three are kept in a subfolder of the params folder, `.kept` (`starpilot/kept_settings.py`); the startup
cleanup skips folders. The old startup default is gone (`turn_initiation_preferences.py` is StarPilot's again). In its
place, on the Sonata Hybrid only, the first start after this update turns Automatic Turn Initiation off once (the
owner asked for it off) and records that in the kept folder; after that only the owner's Galaxy choice changes it
(`starpilot/lateral/sonata_turn_initiation.py`). Other cars are untouched. After updating: the torque learner restarts
from the manual values one last time and then keeps its progress; Fast Auto Tune must be set Off again if wanted, and
stays Off. Each case was reproduced on the old code and passes on the new, through a simulated manager start between
drives (`starpilot/tests/manager_start.py`; tests `test_sonata_turn_assist.py`, `test_sonata_auto_priority.py`,
`test_fast_auto_tune_row.py`).

Lane changes under 20 mph (route `00000013`): no prompt and the nudge did nothing because Automatic Turn Initiation
was on again (above), so the signal was a turn and the car had started turning before the nudge (wheel past 10
degrees). With it off, the prompt shows and a nudge with the wheel nearly straight starts the lane change.

Auto Tune stacking change undone at the owner's request: `recorded_recommendations` is back to its code before the
stacking change (test `test_accepted_findings_do_not_stack.py` removed).

How many drives Auto Tune uses (owner, Dec 5: "verify how many routes auto tune analyzes in upstream and use the same
logic"). StarPilot `testing` (checked at 361fa3cb7 and e148fba09) has no 16 anywhere in Auto Tune: it reviews the
newest 8 drives (route numbers), keeps 8 reviews (`MAX_CHECKPOINTS`), keeps 8 drives of steering history
(`offroad_history.MAX_DRIVES`), and pools the 8 kept reviews, each carrying older drives' findings forward with no
age limit until a newer drive disagrees. That carry-forward is how besttest showed "16 drives reviewed". besttest
now pools exactly as StarPilot (the 8-drive cap on carried findings from a8d5292f7 and the one-review-per-drive store
tried earlier on Dec 5 are both gone; `offroad_cache.py` is StarPilot's again apart from the reviewed-drive list of
the every-saved-drive review). Kept besttest additions: Fast Auto Tune, the review of every saved drive (Codex, Dec 4),
and the vote on top of the pooled findings, where each drive votes once per setting (a drive reviewed in sections,
then whole, is one drive). "Drives reviewed" is the current drive plus every drive behind a pooled finding or refusal
(as before the cap, so a repeated poll reports the same drives); Galaxy lists them under the drive review ("Drives
reviewed, newest first: ...", "(findings)" on the ones that found something; the newest 16 are listed, the count is
never cut) (`recent_findings` in `starpilot/flm/offroad_worker.py`; tests `starpilot/flm/tests/test_overall_review_routes.py`
(16 drives all count; a finding outlives 8 drives that found nothing until a drive disagrees), StarPilot's
`test_pending_review.py` unchanged again, `starpilot/galaxy/tests/test_flm_training_results.mjs`).

Route `00000013` (read from the logs, nothing downloaded):
- Segment 1, first orange mark: the power steering (MDPS) reported itself unavailable for 0.16 s while the driver
  was steering through a right turn with the wheel at 227 degrees. No alert is shown for a dropout that short, by design.
  (Dec 6: the same cause as segment 4, a fault-avoidance reset the MDPS did not register; see "Dec 6" below.)
- Segment 4, second orange mark: a left turn with the car steering, wheel at 93 degrees and full torque, just after
  StarPilot's own fault-avoidance cut above 85 degrees. The MDPS faulted for 0.2 s (chime and a small banner).
  Steering came back after 0.2 s but, by the safety rate limit, torque ramps back up over about 1.3 s; meanwhile the
  wheel unwound from 94 to 63 degrees and the driver took over. Always On Lateral stayed on. The Hyundai car
  controller (and its fault avoidance) is StarPilot's, unchanged. (Dec 6: not a limit of the power steering after
  all: the MDPS missed the reset before it; fixed, see "Dec 6" below.)

Where the shipped tune is still behind StarPilot (simulator, the constants in `sonata_shaping.py` re-scored on their
own: same score as the tuning run, 28 of 224 areas behind). Not about turns or curves: 1-5 mph straight back-and-forth
+9.2 % and center error +0.03 %; 45-65 mph lane change unasked wobble +4.5 % and 65+ mph +0.6 %. The other 24 are
turns and curves, mostly turn exits (65+ mph curve exit lag +9.3 %, 20-30 mph curve exit lag +8.4 % and exit excess
+4.6 %, 10-20 mph turn exit lag +1.9 % and exit excess +1.5 %, 65+ mph curve exit excess +1.3 %, 45-65 mph +0.6 %) and
slow curves and turns (1-5 mph curve back-and-forth +5.0 %; 10-15 mph curve drift +4.0 %, back-and-forth +3.0 %,
center error +2.1 %, tracking +1.4 %; 27-35 mph curve tracking +1.6 %; 10-20 mph turns running wide +2.2 %), and ten
more under 1.2 %.

## Dec 6: steering kept through long turns past 90 degrees (route 13 segment 4)

Owner: "for route 13 segment 4, what can we do to prevent it from stopping the steering again like that? it should
continue steering". Everything below was read from the drive logs in the browser; nothing was downloaded.

What happened. Past 90 degrees the car's power steering (MDPS) faults once the steering request has been held for
about a second. StarPilot (as openpilot) avoids that: past 85 degrees it sends two frames without the request bit
every 0.91 s, which resets the MDPS timer, and the MDPS confirms each reset it registers (ToiActive off and FailStat
on for about two frames). On route 13 segment 4 the MDPS did not register the reset at 281.6 s, so its timer kept
running and it faulted 0.93 s later (282.5 s, wheel at 93-94 degrees). Segment 1 (84.3 s, wheel at 227 degrees) was
the same: a reset it did not register, then a 0.17 s fault 0.1 s later.

What decides it. Every saved drive was read (112 routes; 39 had resets, 1,532 resets in all, on every branch driven:
besttest, best, chat, Dom and StarPilot `testing`). What matters is the time between the reset's second frame and
the frame after it, as openpilot published them (`sendcan`):
- 9 ms or more: 1,026 resets, none missed (273 of them at 12 ms or more, all confirmed). The only 2 faults there came
  on route `00000004` (StarPilot `testing`, Nov 19), where openpilot ran slow and the resets came 0.98 s apart, after
  the timer had already run out.
- 7 to 9 ms: 481 resets, 13 missed, and every one of the 13 was followed by a fault (0.16-0.18 s of ToiFlt): within
  0.4 s in 12 of them, and 0.93 s later on route 13 segment 4.
- Under 7 ms: 25 resets, none missed (too few to say anything).
Missed resets by branch: besttest 4, Dom 5, chat 2, best 1, StarPilot `testing` 1 (plus route 04's two). besttest
does not make short gaps more likely: 34.8 % of resets had a gap under 9 ms on besttest and on StarPilot `testing`
alike (median gap 9.8 and 9.9 ms). StarPilot's fault avoidance is the same from Oct 14 to today (`testing` at
b997e7d08), and besttest's copy is identical to it. The misses are not spread evenly over time, though: see
"Dec 6 (later)" (the "same chance on StarPilot" said here first was wrong).

Fix (`opendbc/car/hyundai/reset_pulse_pacing.py`; Sonata Hybrid classic CAN): card waits to publish the restored
steering request until 12.5 ms after it finishes publishing the reset's second frame. A frame already that late does not
wait; the wait is never more than 12.5 ms, only for that one frame, and so only about once every 0.91 s in a turn
past 85 degrees. Nothing else changes: every byte sent, the reset schedule (89 frames with the request, 2 without),
panda's safety rules (at most one reset per 89 frames and 810 ms, unchanged) and every other car. Tests:
`opendbc/car/hyundai/tests/test_reset_pulse_pacing.py` (14: with route 13's timings the frame 8.3 ms after the reset
now waits 4.2 ms; a 400-frame turn at 95 degrees sends byte-for-byte the same frames on the same schedule; other cars
and turns under 85 degrees never wait; 7 of the tests fail on the old controller). The Hyundai and safety suites give
the same results as before (the 110 failures there fail the same way without the change: test environment).

What it cannot fix: a drive like route 04, where openpilot's loop ran slow and the resets came 0.98 s apart. Sending
resets more often than every 89 frames and 810 ms would break panda's safety limits, which stay as they are.

Not yet confirmed on the car. The check is the first drive with a long turn past 90 degrees: in its log every reset
must show the MDPS confirmation, no fault may follow one, and every gap after a reset must be 12.5 ms or more.

## Dec 6 (later): StarPilot 7.0 testing had stopped missing them

Owner: "upstream fixed it before 7.0 was released (i was testing 7.0 release and this was a common issue i encountered
but it was fixed. these issues came back after you made changes). i just want steering to continue and not actually
disengage or give up while turning".

The logs agree: the misses went away on StarPilot 7.0 testing and came back on best, chat and besttest. Resets with a
gap under 9 ms after them (the only ones that ever missed), missed / total:
- Dom, Nov 8-14: 0 of 92.
- Dom, Nov 15-18: 5 of 73.
- StarPilot `testing` Nov 19-21 (0.11.3 / 7.0.1): 1 of 47.
- StarPilot `testing` Nov 22-29 (7.0.2 / 7.0.3): 0 of 123.
- best, chat and besttest, Dec 1-5: 7 of 170.
With a gap of 9 ms or more: 0 missed of 1,024, in every one of these periods.

What changed is not found. Not StarPilot's reset code (identical in all of them), not the timing (the same share of
short gaps throughout), and not a setting: the settings saved in each drive's log were compared, and nothing that
touches steering changed around Nov 15, Nov 22 or Dec 1 apart from the steering controller. Every drive used the
default controller: on StarPilot that is StarPilot's Sonata Hybrid policy, on best, chat and besttest the Sonata
controller. At short-gap resets the Sonata controller more often asked for little or no torque (zero at 18 % of them,
StarPilot 3 %: below 20 mph it lets go of torque against the driver's push), and those missed more often (3 of 22 at
zero torque, 2 of 49 above 300), but these counts are too small to name it the cause, and Dom (StarPilot's policy)
had its own spell of misses on Nov 15-18. best on Dec 3 (Nov 29 Hyundai code and panda firmware, Sonata controller)
missed none of its 32 short-gap resets.

Why the fix covers it anyway. Inside the spells with misses (Dom Nov 15-18; best, chat, besttest Dec 1-5) a gap of
9 ms or more never missed: 0 of 532 (0 of 131 at 12 ms or more), against 12 of 243 under 9 ms. On best, chat and
besttest the long-gap resets included every condition the short-gap misses had: 62 at zero torque, 178 under 100,
215 with the driver pressing the wheel, 131 with torque against the turn; none missed. Whatever made those spells
worse acted only on short gaps, and the fix removes short gaps (12.5 ms).

Why the steering gave up for over a second on route 13. During the 0.15 s fault openpilot itself stops steering
(lateral control off, torque 0; StarPilot and openpilot do the same). When the fault clears, torque may only rise by
3 units per frame (panda's limit), so it takes about 1.3 s to get back to full torque; the wheel unwound from 94 to 72
degrees in the first 0.2 s. That recovery is unchanged (panda's limits stay as they are); keeping the fault from
happening is what keeps the steering on.

Automatic Turn Initiation (owner, Dec 6: "i dont want auto turn initation on at all, it should respect the galaxy
toggle (currently off)"). The drive logs show the old boot bug at work: route 13 started with it off and route 14,
on the same build minutes later, started with it on (also best route 2 on Dec 3, after route 1 had it off). That
build predates the Dec 5 (night) fix. The one-time "turn it off once" step added in that fix is now removed as well,
because it could overrule a Galaxy choice made before the first start of the new build: nothing in besttest writes
the setting now (`sonata_turn_initiation.py` deleted; controlsd's turn-initiation code is StarPilot's again). It is
off unless turned on in Galaxy (Lane Change > Automatic Turn Initiation; StarPilot's default is off), survives
reboots, and every automatic turn request (signal turns and route turns in modeld, the turn admission in controlsd)
goes through that one toggle. Tests (`starpilot/lateral/tests/test_sonata_turn_assist.py`): starting controls leaves
the saved value as it is, on or off, with each controller (failed on the old code: it switched a saved "on" to off);
the choice survives reboots; with it off no automatic turn is requested for either signal.

## Dec 6 (afternoon): Codex's `chat` checked and brought to besttest; lane changes as StarPilot's from 20 mph

Owner: "i had codex audit the besttest branch and had it pushed to the "Chat" branch. it fixed some things and merged
with upstream. analyze/verify/test the fixes and see if anything else warrants a fix", then "the fixes you said you made
can be pushed to besttest", "yes remove them" (Codex's mid-change lane-change cancels) and "if what codex said is true
then push it".

What besttest now holds. Old besttest (47ad6e6b7), StarPilot `testing` up to 951286d49 (29 commits), Codex's two
commits on `chat` (7ff1e1d52, 0480da38e) and this one. Redoing the besttest + StarPilot merge without Codex conflicts
only in `prebuilt.json`, and Codex's result differs from it only in the files Codex set out to change, so nothing of
besttest was lost. pandad, panda and every opendbc safety source (tests aside) are byte-identical to StarPilot's.
Codex's other edits read through: the bookmark alert now copies the stock event's alert (same text and 1.5 s), the
`modeld.py` source hash matches the merged file, and the rest are tests.

Reset pulse hold (Codex, kept). Card waits to publish the frame after a pulse until 12.5 ms after it published the
pulse's second frame, also when card marks either frame invalid (pandad sends sendcan whatever the valid flag). Codex's
card test drives card's own control update with a Sonata Hybrid on stock cruise at 95 degrees; three of its four cases
fail on Codex's first version (7ff1e1d52), which skipped the hold for invalid frames. Still to see on the car: every
reset acknowledged on a turn past 90 degrees.

Lane changes.
- Minimum speed. StarPilot `testing` has the Galaxy slider (5 mph default), but its hidden Turn Signal Guidance (added
  and turned on by default Oct 22, 9b1bbf7d2 and 5ac0bbab4; no Galaxy switch) lifts every lane change to at least
  20 mph: run with the default settings, StarPilot's own code gives no prompt and no lane change at 6, 12 or 19 mph and
  both at 20. That is why the Sonata has its own rule below 20 mph (owner, Dec 5: "i just want lane changes to still
  work above 5 mph like my slider says"): the slider is the minimum, a fresh signal at or above it shows "Steer ... to
  Start Lane Change" and a nudge changes lanes. Below 20 mph only, the nudge counts with the wheel within 10 degrees of
  straight, and switching the signal off (or the hazards on) ends the lane change.
- Removed (owner): Codex's cancels of a lane change already started when a car enters that side's blind spot, the
  driver steers against it, the signal moves sides, the hazards come on above 20 mph, or CAN goes invalid. StarPilot
  has none of them; it refuses to start a lane change toward a detected blind spot, which stays. The owner checks
  before nudging, and the cancels could stop a lane change halfway (once mostly across, that side's sensor watches the
  next lane over; a firm grip as the car moves over reads as steering against it).
- Held signal. A signal already on before the minimum speed is a turn: it never becomes a prompt, and a new signal is
  needed for a lane change (StarPilot does the same at its own minimum). Below 20 mph the Sonata remembers that signal
  even while steering is not yet active (Codex's rule), so a turn signalled at a stop stays a turn however late steering
  comes on; from 20 mph StarPilot's own rule applies, so a signal on when steering comes back shows the prompt there,
  as on StarPilot.
- Tests (`selfdrive/controls/tests/test_desire_helper_nudge_below_guidance.py`): a started lane change carries on at
  12 and 45 mph through each of those events, the same as StarPilot's own code path at 45 (fail with Codex's cancels);
  hazards end it at 12 mph only; a detected blind spot still blocks the start at 12 and 45; a turn signalled at a stop
  stays a turn with steering coming on at 0.7, 8 or 15 mph (8 and 15 fail with StarPilot's line); from 20 mph a held
  signal behaves exactly as on StarPilot (fails with Codex's line).

## Dec 6 (night): Codex's `chat` 630d51ae on besttest; StarPilot 0c955879c; Auto Tune report; routes 15 and 16

besttest now carries Codex's `chat` 630d51ae: StarPilot `testing` through 44286de23 (on-road UI draw time and frame
pacing, Boost and border animation, stop signs kept when a rolling lead clears the line, alert subtitles), lane
changes as StarPilot's, and the Auto Tune report fix below. Then StarPilot 0c955879c (confirmed updates back up
conflicting untracked files); one conflict, the prebuilt receipt, recomputed.

Lane changes. The owner (Dec 6): "Lane changes still didn't work under 20 mph so it's whatever now, just make it
like upstream". `selfdrive/controls/lib/desire_helper.py` and `selfdrive/modeld/modeld.py` are StarPilot's files
byte for byte; `test_desire_helper_nudge_below_guidance.py` is gone. With StarPilot's hidden Turn Signal Guidance on
(its default), lane changes start from 20 mph or the Galaxy minimum, whichever is higher. The FLM source-hash table
(`producer_clock_equivalence.py`) pins modeld.py's new hash (Codex); it is only read by a private FLM experiment the
driving code never calls, but `test_upstream_producer_transport.py` fails when it is stale.

Auto Tune "The device returned an unsupported training report." The Galaxy page checks every field of the device's
report and refused all of it when one field failed. The device's own limits are looser in places (texts 512 bytes
vs the page's 500 characters, keys 96 vs 80 characters, lists and nesting the page limits to 16 items and two
levels). Which field failed on this car is not known: the live report needs a Galaxy sign-in. Now
(`trainingReportForDisplay`, Codex, extended here): unreadable parts are left out and the rest is shown; single
detail fields, the learning preference, saved tune history, history rows and live tracking views each go alone,
except the four suggestion fields, which refer to each other and go together. A notice on every tab but Live plots
names what was left out ("Some parts of the device report could not be read and are hidden: ..."): that name is
the field to fix on the device. What is shown still passes the original strict check; a report whose core
(version, status, reason, progress, fit, application) is malformed is still refused with the old message.
Tests: galaxy/tests/test_flm_report_omissions.mjs (in the flm-offroad workflow) and test_flm_ux_browser.mjs.

Route 16 (Dec 6 evening, besttest 997fd5b0c): ten "TAKE CONTROL IMMEDIATELY / Driving Model Lagging" alerts,
segments 5 to 9. The alert fires when modeld's filtered frame-drop rate passes 1 % (comma's own threshold, same in
StarPilot); each was a frame the model finished too late (47-49 ms of the 50 ms budget). Not this fork's code:
- Route 15, the same commit four hours earlier: model 39-40 ms per frame for all 27 segments, no alert. No alert
  on any drive since Nov 29 either (14 drives).
- Route 16 from about two minutes in: card, selfdrived, modeld, controlsd and the driver-monitoring model all got
  slower at once for the rest of the drive (model 41 -> 45 ms); modeld waited on the GPU (20 ms of CPU inside 47 ms).
  Temperatures normal (37-70 C), memory 61 %. The logs record no CPU or GPU clock.
- Jetlink (StarPilot's phone/Jetson model link) logged "no phone dialed in, retrying" all drive on route 16, so
  the comma ran the model itself. Route 15 logged exactly the same all drive and ran at 39-40 ms with no lag, so
  Jetlink does not explain the difference.
What made the device slower on route 16 is not visible in the logs.

Steering past 90 degrees (the Dec 6 reset-pulse pacing): route 15 had 25 turns past 90 degrees with steering
active, up to 420 degrees of wheel and 8 s long (8,480 carState frames past 90 degrees with steering active), and
no steering fault in any of the drive's 156,531 carState frames.

## Dec 7: StarPilot testing 616973eaa (81 commits)

Merged StarPilot `testing` through 616973eaa: StarPilot's UI ported to Software Raylib (comma-deps-raylib post115)
with less border, glow and side-camera draw work; AGNOS 20.8.2; comma's upstream (driver-monitoring sleep policy,
long MPC fallbacks and both leads, selfdrived reading the Jetlink "chestnut" settings in its settings thread instead
of the 100 Hz loop, mici UI fixes); "Preserve steering through creeping turns"; Jetlink falling back resets
Chronos history; plus other cars' fixes (Bolt, Pacifica, Sportage, EV6, Mach-E, VW). Conflicts: the prebuilt
receipt (recomputed) and `ui/tests/test_covered_camera.py`, where besttest had an earlier test-only fix for the
same assertions; StarPilot's version is kept.

Driving Model Lagging (route 16, Dec 6). No commit says it fixes this alert. The ones that bear on it: the UI is now
drawn by Software Raylib with less draw work per frame, which takes the UI off the GPU the driving model runs on
(route 16's slowdown showed modeld waiting on the GPU), and selfdrived no longer reads settings in its 100 Hz loop
(selfdrived's CPU use rose with the others on route 16). Whether the alert is gone can only be seen on drives.

Creeping turns (eac2a780b, every car including this one): below 2.5 m/s (5.6 mph) with steering active, in Drive,
no driver torque, brake or steering fault, modeld adds up to 0.016 1/m of curvature where the model's planned path
supports more turn than its action asks for; filtered, and faded in from the low-speed steering limit and out by
2.5 m/s. It applies to the stock model (ModelState) and catalog models with behavior v15/v16.

`modeld.py` and `car/volkswagen/model_smoothing.py` are StarPilot's byte for byte; the FLM source-hash pins (`producer_clock_equivalence.py` and
`test_upstream_producer_transport.py`) name their new hashes. `test_sonata_dec5_fixes.py` now allows StarPilot's creeping-turn
gate `sm.all_checks(["carState", "carControl"])` and still fails on any other frequency check in modeld's main().

Then StarPilot 9a39e13cb (3 more commits): AGNOS 20.8.3, which ships the tuned software renderer, and Galaxy's local
routes list shows the newest routes first when the scan is capped. `drive_history.py` merged without conflict; its
tests pass (11), and the Galaxy suite fails the same 18 tests on plain StarPilot in this test setup.

## Dec 7 (later): StarPilot testing 4be7cbf3d (12 commits)

Merged without conflicts; every file it touches was StarPilot's byte for byte. GPU drawing comes back only for
high-resolution comma panels (short side 1080 px or more) and StarPort's car view; the comma four's own screen keeps the
software renderer. The Hyundai changes are for the Kona EV without SCC and the Sportage, the steering change for SmartDSU
Siennas, and the rest is UI (Large UI, Horizon, speed-limit sign) and Galaxy layout. No FLM-pinned file changed. In the
UI, Galaxy, StarPort, lateral, Hyundai and modeld tests the branch fails nothing plain StarPilot passes, apart from two
parallel-run flakes that pass alone: test_plots' 0.1 s worker-release timing (identical to StarPilot), and an xdist
serialization error for test_sonata_turn_assist's enum subtest parameter.

## Dec 8: Auto Tune findings stay inside StarPilot's combined 25% limit

The owner could not accept a partial-drive finding (Left turn-in boost 6.3% -> 8.7%, drive 00000017--c41d1a3206);
Galaxy showed "Composed route FF envelope exceeds 25%". That is StarPilot's own check (`offroad_surface.py`, unchanged):
a saved tune's left or right FF settings (FF gain, turn-in boost, unwind taper, both center tapers, the curvy trims
and crawl boost) may add up to at most 25%, and the friction-threshold curve stays in its 25% band. Findings were
only checked one setting at a time, so a finding could be shown that the whole-tune check refuses on Accept.

- `flm/combined_limit.py` asks StarPilot's check about the complete tune. The overall review (`recent_findings`)
  now offers the largest 0.1% step toward a finding that the check accepts, or holds the finding back when there is
  no room. Capped and held-back findings are reported as "Suggestions held to the combined steering limit".
- Galaxy shows a capped finding's offered value with "Drives pointed to" and "Why it is lower", and lists a held-back
  finding with what to change. Drives that agreed but hit the limit are not counted as disagreeing.
- A refused Accept now says which side is full and that nothing was changed, instead of the internal message.
- The 25% limit itself is unchanged.

## Dec 8 (later): a finding with no room stays in the review

After the change above, the owner saw the review empty itself ("nothing you need to do") and the 8.7% finding
disappear. A finding with no room under the 25% limit was taken out of the review list and only mentioned in a note,
so when every finding was held back the review counted none and said no change was supported.

Two fixes for this were made at the same time (Codex 037a01841 and Claude f51ef32b0). Codex's is kept, because it
was already on besttest and still reads the older 4-field report rows:

- `recent_findings` reports each held-back finding with its source drive and evidence windows.
- Galaxy lists it as a finding ("Combined steering limit") with the starting value and what the drives pointed to,
  without an Accept button. When every finding is held back, the review says the drives supported changes that
  exceed the combined limit, instead of "nothing you need to do".
- The 25% limit and the Accept check are unchanged: a held-back finding still cannot be saved.

## Dec 9: findings the old check cut down come back at their original value (best)

Codex's phase-aware check (ca83d8529) lets the Sonata controller take findings the old 25% sum check refused, such as
Left turn-in boost 6.3% -> 8.7% on the owner's tune. A finding the old check had held back entirely came back, but one
it had cut down (8.7% -> 6.9%) did not: the review saved the cut-down copy, the next drive's review carried that copy
forward under the original drive's name, and the newest copy won the vote.

- `recent_findings` now reads each kept review's record of a cut (original target, cut-down value, source drive) and
  votes with the original. The current check then decides what is offered, so on a non-Sonata controller the finding
  is cut again as before. Both saved record formats are read. If the review that made the cut is no longer kept
  (more than 16 reviews ago), the original cannot be recovered.
- The Sonata refusal message now names the side and what to lower, like the older message.
- Tests: the owner's exported 35-value tune takes both full findings (8.7% and 4.75%) inside the per-frame 25% limit;
  reviews recorded under the old check are recreated with the real code and restore 8.7%.

Routes 26-28 (Dec 13-14), the owner's report: lane wandering, a pulsing brake feel or very late/no response to red
lights and cars, and left turns that start too early (across the double yellow, toward curbs). Automatic Turn
Initiation and TurnAssist stay on: the owner turned them on because without them the car does not start a turn.

Fixed: a brake jab while turning (route 27, 357.1-358.3 s, right turn at 10.7 mph). The camera saw a car 12 m ahead
driving away at 12-15 mph; radard paired it with a radar return 2-3 m to the side that was coming toward the car at
1-9 mph (the pairing allows a 10 m/s speed disagreement), and the plan braked to -1.5 m/s^2. For the Sonata Hybrid,
radard no longer pairs a camera lead driving away faster than 3 m/s with a return coming toward the car faster than
1 m/s; the camera's own lead is used. Replaying radard over all three drives (99% frame-for-frame agreement with the
logged leads when off) changes the lead in exactly those 12 frames and the second lead nowhere; the return it unpairs
passed 2.0 m to the side. Replaying the planner, the request there goes from -0.6..-1.5 to -0.1..+0.5 m/s^2 for
357.1-357.7 s and from -2.4 to -0.7 at 358.2 s. A dip at 357.8-358.1 s stays: it comes from the low-speed
close-object rule, and excluding approaching returns from that rule also changed a moment on route 26 (620.5 s) where
the return came to 0 m almost straight ahead, so that rule is unchanged. Upstream's path-aware version of that rule
(Corolla only) was checked too and not enabled: it would have dropped objects the car really stopped behind (4 m
ahead at a stop on route 28, 1.7 m ahead on route 27 at 703 s).

Not fixed, with the reason:
- Early left turns: below 20 mph Automatic Turn Initiation tells the model to turn as soon as the blinker is on; the
  model starts steering 2.7-4.3 s later (12-15 mph, roughly 15-25 m), and the steering command matches the model's own
  path (turn assist adds nothing). This path is identical to upstream. No model output marks where the corner opens:
  the turn-side lane line's confidence fell below 50% within 0.5 s of the wheel starting in the two bad turns, and the
  road edges are drawn straight ahead so every turn, good or bad, crosses them 15-30 m out. The model's own turn
  forecast rises only once it is already turning (600.4 s on route 28), so gating on it would not move the turn.
- Red lights at night in rain (route 27): the plan followed the driving model, which never predicted the stop; besttest
  has no traffic-light detector apart from the model (the sign reader reads speed limits and STOP signs).
- The one driver brake with a car ahead (route 28, 247.8 s): radar kept the lead on an object 25 m ahead whose gap was
  opening while the camera saw the lead slowing and closer; it switched 0.5 s after the driver braked. Upstream code.
- Brake feel: while braking, measured deceleration wobbles +/-0.11 (route 26) to +/-0.18 (route 27) m/s^2 at about
  1 Hz around a smooth request; the request sent equals the plan. How the car carries out a request cannot be
  checked from the logs, so the CAN braking request (comma's standard jerk limits) is unchanged.
- Lane position: the steering follows the requested curvature closely; on route 27 in the rain the model's own path
  10 m ahead moved 23 cm (standard deviation).

## Dec 16: route 29, checked against routes 20-28 (169 more segments)

Fixed: the pulse in the last few feet of a stop. Under 1 m/s the soft stop eased its request toward the G90 hold table,
down to -0.18 m/s^2 at 0.16 m/s. There the hybrid's creep torque can win. The device accelerometer shows the car going
from -0.4 to +0.7 m/s^2 at 396.3-396.7 s (request -0.18 to -0.23) and from -0.4 to +0.24 to -0.37 m/s^2 at 546 s
(request about -0.3). On route 26 the car crawled at 0.3 m/s for 2 s with -0.30 requested. Requests of -0.43 to
-0.53 at 0.4-0.55 m/s braked cleanly on routes 26 and 29. While the wheels still roll, the soft stop now never eases
below -0.45 (`ROLLING_HOLD_MIN`). It still never brakes harder than the planner asks, and once stopped the hold
returns to the planner's at 1 m/s^3 as before. Replaying old and new code over all 8 routes (1.1M frames):
- 5,610 frames change, all in the stopping state below 0.8 m/s.
- None brakes harder than the planner, and none eases braking.
- StopReq is identical in every frame.

Checked and not changed, with the reasons:
- **Lane wander.** The Sonata controller was active on all 8 routes, and replaying it reproduces the logged torque
  (route 29: RMS 0.0031, 98.9% of frames within 0.01).
  - Across 77 clean minutes, lane position wanders 0.14-0.22 m (std), mostly slowly (periods over 10 s).
  - The car reaches the model's planned position 1 s ahead within 0.05-0.13 m with no bias. The model's own path
    10 m ahead carries 72-108% of the car's offset.
  - Steering tracking error explains only 3-13% of the lane-offset change over 2 s.
  - A closed-loop simulation (stick-slip column, checked against held-out routes 20, 22 and 23) puts StarPilot's
    controller within about 5% of the Sonata controller, and the sign of the difference changes between routes. That is
    inside the simulator's own error.
  - Lowering the friction threshold or removing the centre tapers helped route 29 but not the held-out routes.
  - The column has stick-slip friction near centre: breakaway about 0.08 of max torque, plus a +0.054 bias.
  - So the wander comes from the model's path, not the controller, and no controller change is supported. **Wrong in part:
    see Dec 22.** The request already contains the model's reaction to the car's late answer, so the two always look alike.
- **Takeoff from a stop.** The wheel-speed accel spike of 2-2.7 m/s^2 just after the car starts is a sensor artefact.
  The wheel speeds read 0 until about 0.3 m/s, and the accelerometer shows a smooth 1.4-1.7 m/s^2 starting
  0.3-0.4 s earlier. What remains is the planner's own request (0.8-2.0 m/s^2 over 19 takeoffs) when a lead pulls away (Experimental
  mode allows up to 2.0). The StarPilot setting "Selected Acceleration Profile: Eco" caps it at 1.29-1.44 m/s^2
  between 5 and 13 mph, and the cap reaches both the lead-following MPC and the cruise limit. That is a setting, not a
  code change.
- **SET at low speed jumps to 25 mph** (engaging at about 13 mph on route 29). This is upstream's 40 km/h initial floor. The
  StarPilot setting "Low-Speed Cruise Start" (off on this drive) sets the current speed instead.
- **Speed under the set speed.**
  - Route 29 spent 106 s more than 2 mph under the set speed:
    - 32 s following a lead inside the needed gap;
    - 8 s behind a lead 40-60 m ahead (3.7-4.8 s), just inside Converge To Set Speed's 60 m distant-lead floor;
    - the rest accelerating toward a new set speed, or slowing for stops and curves.
  - Behind a slower lead the car cannot hold the set speed anyway; lowering the floor would only shorten the gap.
  - Uphill, the car delivers what is requested. Delivered minus requested accel (median, request delayed by the
    best-fitting 0-0.3 s lag):
    - grades of 2-4%: -0.01 to -0.04 m/s^2 on 7 routes, +0.06 on route 28;
    - grades over 4%: -0.01 to -0.04 on 6 routes, -0.14 on route 26 (16 s).
  - The steady 1.5-2.5 mph shortfalls uphill with no lead (route 27 at 206-212 s, 293-298 s and 572-576 s, scan time
    minus 23 s) come from Experimental Mode. The plan source is e2e: the driving model holds about 30 mph against a
    32.6 mph set speed while the cruise plan would accelerate.
  - Converge To Set Speed (on, Standard personality, boost strength 50%) is upstream's correction for this. By design
    it starts only once the car is 0.75-1.0 m/s (1.7-2.2 mph) under the set speed. Its strength is the setting to
    change, not besttest code.
- **Downhill engagement after releasing the gas.** For 0.8-1.8 s the car over-delivers by about 0.3 x g sin(grade)
  (12 downhill engagements; median overshoot +0.47 m/s^2 downhill against +0.19 on flat road). It is not changed: it
  follows only the driver's own gas release, and a fixed grade correction could not be verified from logs.
- **AEB/FCW with openpilot longitudinal.**
  - When alpha long is on, the front radar (0x7D0) is silenced at startup with UDS CommunicationControl 0x28; route 29
    shows this at 8.29 s.
  - With it go SCC11/12/13/14, FCA11, FCA12 and FRT_RADAR11, and with them factory AEB and FCW. openpilot sends FCA
    "disabled".
  - The corner radars (blind spot, rear cross traffic) keep working.
  - The radar shares bus 0 with the ESC, so its messages cannot be rerouted through the harness. UDS cannot silence
    only some of its messages, and copying an AEB request would need the panda's AEB blocks loosened. So there is no
    software-only way.
  - Ways to keep AEB:
    - stock SCC (alpha long off);
    - a harness that puts the radar on the camera side, using the existing CAMERA_SCC path, which tightens the panda
      tx list;
    - an ESCC-style interceptor board.

## Dec 16: pre-push review of the StarPilot merge

Upstream 988a8df257 turned on the model-waypoint sign stop for every car, the Sonata included, alongside
besttest's camera sign path. A review of the merge found two bugs where the two paths meet. Both are fixed in
`enhanced_stop.py`, with tests in `test_waypoint_sign_path.py`:
- **The waypoint's 10 s sign memory erased the sign path's hold.** When the model gives no slow point, the sign path
  stops the car. The waypoint's memory stops refreshing while the car stands, and after 10 s its expiry called
  `reset()`, releasing the hold. Upstream's own `test_vision_stop` fails this way on official/testing.
  Now the expiry clears only the waypoint state while the sign path is forcing or holding.
- **A lead froze the sign path.** When a lead is present, the waypoint path answers "no stop" and returned before the
  sign path ran. So a slow lead no longer cancelled the sign stop, and its distances stopped counting down. In
  simulation the stop resumed about 5 m past the line.
  Now the sign path still sees those frames, applying its own lead rules and bookkeeping, and the waypoint's answer is
  returned unchanged. With no model waypoint, the sign path's output and state now match the sign path running alone,
  frame for frame (slow lead, departing lead, a 15 s hold).
- `test_stop_sign_light_handoff`: upstream 3488f1ecdc lets a lead that is already driving away no longer cancel a
  stop. The "lead ahead" case now uses a queued (stopped) lead, and a new case checks that a departing lead does not
  block the stop.

Full suites were run on three trees: this merge, origin/besttest and official/testing. Every failure here also fails
on one of the other two.

## Dec 16 (later): launches, holding the set speed, the hybrid's creep, and what the lane wander is

Data: fork routes 0a, 0e, 21-29 and StarPilot routes 22, 27, 28 (Nov), plus samples of routes 0b, 0d and 16.
All downloaded, analysed and deleted.

### How this car follows an acceleration request (measured, 3,900 s with openpilot in control and no pedal)
The Sonata Hybrid runs with no longitudinal feedback gain (kp = ki = 0): the request goes to the car as it is.
- Rolling above about 7 mph the car delivers it: actual = 0.98 x request, 0.15 s later, with a steady error
  under 0.03 m/s^2 from 10 to 60 mph on straights, gentle curves, tight curves, sharp curves and turns alike.
  It holds the request on grades too (error -0.04 on 5-12% uphill, +0.01 downhill), so no hill or gain
  correction is needed. Regen-range braking and firmer braking both follow within 0.15-0.20 s.
- **Below 3 m/s the electric creep adds to the request** (13 no-pedal takeoffs, acceleration from wheel speed):

  | Speed | Actual acceleration |
  |---|---|
  | 0-0.6 m/s | 1.06 x request + 0.81 |
  | 0.6-1.5 m/s | 0.95 x request + 0.51 |
  | 1.5-3 m/s | 0.98 x request + 0.09 |

  A request of 0.4-0.6 as the wheels began to turn gave 1.4-1.9 m/s^2 (peaks to 2.7) at 7-17 m/s^3. This is
  the hard launch. The car also waits 0.5-0.9 s after the first positive request before it moves, and that
  wait did not depend on how large the request was (r = 0.2).
- No drive on record has openpilot controlling speed above 61 mph (highway drives were steering-only), so
  nothing above that is measured. Nothing added here changes the request above 33 mph except the set-speed
  tune, which is simulated from 18 to 90 mph.

### Launches (`SonataLaunch` in `sonata_longitudinal.py`, wired in `carcontroller.py`)
A ceiling on positive requests below 15 m/s, and a rise limit of 1.2 m/s^3. Below 3 m/s the ceiling is the
wanted 1.1-1.25 m/s^2 minus the creep surplus (0.30 at rest, 0.45 at 0.6 m/s, 0.85 at 1.5, 1.05 at 2, 1.25 at
3), then 1.4 at 7 m/s, 1.6 at 11, 2.0 at 15. It can only lower a positive request; braking, stopping, the
driver's pedal and every other car are untouched. On the route 29 launch, with the measured car model:

| | Before | Now |
|---|---|---|
| Actual acceleration, first second | 1.5-1.9 m/s^2 | 1.1-1.2 |
| Speed 1 / 2 / 3 s after moving off | 4.1 / 8.1 / 12.1 mph | 2.6 / 5.3 / 8.1 mph |
| Time until the car moves | unchanged | unchanged |

The surplus was measured on level and gently graded launches. If the ceiling has been holding a request down for
1.5 s under 3 m/s and the car is accelerating at less than 0.6 m/s^2 (a steep hill, a kerb), the ceiling rises at
0.8 m/s^3, up to 2.0, until it does, so the car is never held back. Tested on simulated grades to 22%. Creeping
behind a lead on a small request does not count towards the 1.5 s, and the allowance is withdrawn as soon as the
ceiling stops limiting. On a climb steeper than about 15% the car is always treated as not pulling away, because
wheel speed cannot tell rolling back from moving off. Faster Lead Takeoff is bounded by the same ceiling on this car.

### Holding the set speed (`SONATA_HYBRID_TUNE` in `starpilot/longitudinal/encouragement.py`)
On a clear road in Experimental Mode the car sat 1-3 mph under the set speed for about a third of the time.
Converge To Set Speed only began helping 1.7 mph under, waited 1.5 s, built at 0.25 m/s^3, and started over
after every brief interruption. For the Sonata Hybrid with Converge To Set Speed on, **on a straight or a gentle
curve with no slowdown forecast**, help now begins about 0.9 mph under, waits 1.0 s, builds at 0.4 m/s^3 and
tapers over a shorter range. In tight curves, turns and where the model forecasts slowing, the Sonata gets exactly
the stock answer: the stock calculation runs alongside on the same inputs and is what is used off a steady road, so
help that built up sooner on a straight is not carried into a curve.
The largest boost and Boost Strength are unchanged, as are all lead, stop, pedal and plan ceilings. Every other
car, and the Sonata with the setting off, behaves exactly as before.

Planner replay (real solver; the default-tune replay matches the logged plan at r = 0.98-0.997), clear road:

| Under set by | Route 26 | Route 27 | Route 29 |
|---|---|---|---|
| 0.9-1.7 mph | +0.04 -> +0.08 | +0.05 -> +0.11 | +0.05 -> +0.09 |
| 1.7-2.2 mph | +0.09 -> +0.14 | +0.11 -> +0.21 | +0.11 -> +0.17 |
| 2.2-4.0 mph | +0.07 -> +0.13 | +0.10 -> +0.21 | +0.11 -> +0.12 |

(planned acceleration in m/s^2, old -> new). Closed loop with a one-cycle interruption every 6 s, the default tune
settles 1.4 mph under and the Sonata tune 0.7 mph under, at 18, 33, 60, 75 and 90 mph, on a straight and on a
0.5 m/s^2 curve; neither goes over the set speed. At 1.3, 1.9, 2.0 and 2.6 m/s^2 of lateral acceleration, and with
a slowdown forecast, the Sonata's output equals every other car's, cycle for cycle, including when the curve or
slowdown begins after ten seconds of help on a straight.

What the tune does not change: on route 29, 28% of the time spent more than 1.7 mph under, the driving model itself
was saying "no throttle" (`allowThrottle` off), and 10% it was braking. Those are the model's decisions and are
left alone.

### Steering by speed and road type (no change made)
Car lateral acceleration against the request, steering active, hands off:

| | Straight | Gentle curve (0.3-1) | Tight curve (1-2) | Sharp (2+) | Turn |
|---|---|---|---|---|---|
| 10-20 mph | rms 0.05 | 0.74, rms 0.23 | little data | - | 0.82, torque at its cap 20% |
| 20-30 mph | rms 0.05 | 0.95, rms 0.08 | 0.89 | 0.85, cap 32% | 0.74 |
| 30-45 mph | rms 0.05 | 0.98, rms 0.07 | 0.96, rms 0.10 | little data | - |
| 45-60 mph | rms 0.07 | 0.99, rms 0.06 | 0.97, rms 0.08 | 0.89 | - |
| 60-75 mph (StarPilot drives) | rms 0.07 | 0.95, rms 0.07 | - | - | - |
| 75+ mph (StarPilot drives) | rms 0.08 | 1.00, rms 0.08 | - | - | - |

From 20 mph up the car delivers 95-100% of the request in gentle and tight curves. In 30 episodes asking for
1.5 m/s^2 or more it delivered 91% overall; the shortfall is on tight ramps at 22-30 mph asking for 2.7-3.6 m/s^2,
where steering torque is at the car's cap. That cap is a safety limit and is not changed. The model chose those
speeds (plan source e2e); Curve Speed Controller is a setting that slows for such curves.
Tyres: steer ratio (learned 13.9-14.1 against a nominal 15.26), friction and lateral gain are learned live per car and
persist (stiffness is learned too, but starts at 1.0 on every drive), so the CrossClimate 2s are already in the learned values. No steering change is supported
by the data.

### Lane wander and the published steering request

**Follow-up on December 17, 2026.** Across 59 intact segments of routes 26-29, 32 non-overlapping
20-second stretches qualified for a near-straight check (mean speeds 17.8-43.3 mph). The model request
and controller target both stayed within 0.34 m/s^2, steering was active, and the driver did not brake,
signal or override. After detrending and Hann windowing, the pooled RMS amplitudes were as follows.

| Band | Published request | Controller target | Calibrated yaw rate times speed |
|---|---:|---:|---:|
| 0.10-0.20 Hz | 0.0731 m/s^2 | 0.0730 m/s^2 | 0.0630 m/s^2 |
| 0.30-0.50 Hz | 0.0169 m/s^2 | 0.0169 m/s^2 | 0.0248 m/s^2 |

The slow component was already present at `modelV2.action.desiredCurvature`. The faster response exceeded
the request in 26 of 32 stretches. A model can react to vehicle movement and road geometry, and yaw measures
turning motion. These signals alone cannot identify the cause or establish a lane departure.

The simulated nearest-speed friction threshold step of -2.4 percentage points reduced mean slow displacement
from 92.33 to 92.12 mm with simplified lane feedback across four vehicle models. Fixed-request simulations
underestimated the faster response by 35-40%. The evidence supports little benefit from that particular step.
The relative contributions of the steering controller, model, lighting and road remain uncertain.

The driver highlighted segments 27/8-11, 28/2-7 and 29/8-9. In the ten qualifying 20-second stretches
there, the yaw/request ratios were 0.87 for slow sway and 1.37 for faster wobble. In the other 22 they
were 0.86 and 1.53. A separate 10-second check in the examples gave 0.80 and 1.06, so the faster ratio
is sensitive to window length. Across five GPS-matched, same-direction 10-second stretches on routes
23 and 27 with mean speeds within 5 mph, the slow request increased on three passes and decreased on two.

Replaying the 43 overlapping Auto Tune detections (25 within the examples) with the same nearest-speed
step gave 68.18 to 67.96 mm for slow sway and 11.159 to 11.162 mm for faster wobble. All four drives
had incomplete final segments. These are offline diagnostics. Changing the six saved turn settings from
route 28 to route 29 on identical inputs across the 32 longer stretches changed simulated slow sway by
-0.16 mm and faster wobble by +0.08 mm. The saved center adjustments matched across all four routes.

Auto Tune now records the Sonata predictor state for replay. A pooled wander trial requires agreeing drives
and controller and encoder checks on separate training and held-out straights. A detection alone does not
establish that a tuning change will help. The earlier findings below describe the previous build.

#### Earlier comparison across builds
- The car follows the model's steering request equally well on both builds (gain 0.8-1.2), and nothing between the
  model and the controller alters the request. Replaying each controller on the other's drives reproduces the
  logged torque (r = 0.97-0.99).
- On Dec 5 the StarPilot controller and the Sonata controller were driven back to back on the fork: same wander
  (0.101 m vs 0.099 m).
- What differs is which model drove. Jetlink (iPhone) was on for every fork drive, but the phone's big model drove
  on only two of nine: route 21 (72% of frames) and route 23 (87%). On routes 0a, 0e, 22 and 26-29 it never joined
  ("no phone dialed in"; on route 22 "the model index does not know" the phone's model), so the comma's small
  model drove the whole way. The owner confirms this is by choice: the phone is only connected occasionally.
- Side-to-side movement against the nearest lane line or road edge (20 s windows, 0.03-1 Hz):

  | Speed | StarPilot (Nov) | Fork, phone's big model | Fork, small model |
  |---|---|---|---|
  | 18-30 mph | 0.060 m | 0.052 m | 0.093 m |
  | 30-45 mph | 0.064 m | 0.060 m | 0.086 m |
  | 45-60 mph | 0.054 m | 0.060 m | 0.093 m |

  With the big model driving, the fork matches StarPilot (p = 0.4-0.9). With the small model it is 1.4-1.8 times
  worse (p < 0.0001 at 18-30 mph), and the model's own steering request is twice as busy there.
- **That table hides the lighting, and lighting is most of it** (second pass, same day). Every small-model fork
  drive was at night; four of the five StarPilot drives were in daylight. Regrouped (10 s windows, 0.1-1 Hz):

  | 18-30 mph | Light | Position | Model request |
  |---|---|---|---|
  | StarPilot, `spz_polaris_vega2` | day | 0.026 m | 0.018 m/s^2 |
  | StarPilot, `spz_polaris_vega2` (route 28, Nov 29) | night | 0.057 m | 0.065 |
  | Fork, `ch3` | night | 0.056 m | 0.052 |
  | Fork, `chronos` (Dec 5) | night | 0.049 m | 0.069 |
  | Fork, phone's big model (route 21) | night | 0.040 m | 0.042 |

  On the same roads at night, fork + `ch3` against StarPilot + Polaris: position 1.08 (95% CI 0.95-1.30), request
  1.03, steering-angle activity 0.82, over 33 matched windows. Same StarPilot build and model, night against day
  at 18-30 mph: 2.3 times the movement. The night excess is a 5-10 s sway (0.10-0.20 Hz, peak 0.15 Hz at every
  speed) that is in `modelV2.action.desiredCurvature` itself and is not a reaction to position (coherence
  0.02-0.17 at night, 0.47-0.65 in daylight). Lane-line uncertainty from the model is 0.04-0.05 m by day and
  0.11-0.15 m on these roads at night.
- Nothing between the model and the steering request alters it (gain 0.999-1.004, lag 0.02-0.03 s), and the delay
  the software assumes (0.30-0.34 s) matches what the car does (0.31-0.37 s) on both builds.
- Models: the November StarPilot drives used `spz_polaris_vega2` ("Polaris Vega 2"). The fork drives used `chronos`
  on Dec 5 and `ch3` (the shipped default) from Dec 12. Polaris Vega 2 is not in the bundled catalog but is in the
  online one (manifest v29) and still downloads; it can be chosen again in the model manager. Model, camera and
  modeld code on besttest are identical to StarPilot's.
- Not known: whether `ch3` is worse than Polaris on the highway at night (route 22 at 45-60 mph is 1.7-1.9 times
  the daytime groups, with no night comparison at that speed), and how `ch3` does by day (19 s of data).
- Auto Tune cannot see or fix this. On all nine fork drives no analysis window qualified, so center chatter, center
  wander and tracking oscillation never ran: the review cannot record the Sonata controller's state
  (`SonataTorquePolicy.predictor`, reason `snapshot_unavailable` on every frame), and it requires the live-learned
  torque values to be identical across a window while they change four times a second (this second gate is
  upstream's and also empties StarPilot routes 27b, 27c and 28). With the gates bypassed, center wander fires at
  its current 0.85 gate on every drive, as often on big-model and StarPilot driving as on the small model, so no
  gate value separates them; its remedy (friction threshold -0.6% to -2.4% a review) moves the command by under
  1%. Center chatter requires a calm request by design, so a slow sway in the request is excluded. Auto Tune does
  not read `modelV2`. Nothing was changed in Auto Tune.
- No change shipped for this. A "Big Model Not Connected" road-screen notice was built and then removed again
  the same day (the owner knows which model is driving), so `selfdrived` is as it was. The wander on the small
  model is still open.

### Pre-push review of this change and of the StarPilot 35008390bd merge
- Upstream 3d45f7247f ("Follow the model through zero-offset Enhanced Stops") leaves the last metres of a light
  stop to the model in Experimental Mode with no stop offset, which is this car's configuration. Its condition did
  not know about besttest's pending STOP sign: a stop kept for a sign awaiting its second sample would have been
  dropped. The condition now excludes `sign_pending` (`test_pending_sign_is_not_handed_to_the_model`, which fails
  without the fix).
- The first version of the set-speed tune also lowered the gap at which a deeper model coast is overridden. That is
  back at the stock value.

A second review, of the creep compensation and of the StarPilot 6a465ef769 merge, found:
- The hill allowance timed every moment under 3 m/s, so five seconds of creeping behind a lead on a small request
  left the launch ceiling switched off when the lead pulled away. It now runs only while the ceiling is limiting
  the request (`test_creeping_behind_a_lead_does_not_arm_the_stall_allowance`).
- The CAN-level launch test never fed the limiter a measured acceleration, so it would have passed with the ceiling
  removed. It now drives the measured car model and checks the frames against the table.
- Help built on a straight could carry into a curve (up to about 0.13 m/s^2 more than stock). Fixed as described
  under "Holding the set speed" (`test_help_built_on_a_straight_is_not_carried_into_a_curve_or_slowdown`, which
  fails without the fix).
- The 6a465ef769 merge changes GM safety code only. Panda firmware was rebuilt from the merged source: upstream's
  own binaries reproduce byte for byte with the same compiler, the merged build is deterministic, and its only
  source difference from upstream is the `hyundai_daw.h` coffee-break fix.
- StarPilot testing moved again the same evening (24b731b86a: Subaru Gen 2 steering limits and matching firmware,
  legacy Volt brake routing, a Honda Odyssey EPS firmware id). Merged, firmware rebuilt the same way (upstream
  reproduces byte for byte, merged build deterministic). Full suites rerun on the merged tree and on upstream's:
  the one test that fails here and not there needs the real planner solver, and passes with it (407 passed).

## Dec 16 (night): speed humps the camera does not see in the dark

The complaint: on dark roads the car slows late for speed humps or not at all.

### What the drives show (nine drives, 214 minutes, 45 hump crossings at 9 places, 42 of them at night)

- With openpilot controlling speed and no pedal (16 crossings): the model's speed forecast first dips a median 2.7 s
  (about 24 m) before the hump, the car sheds 2.5 mph in the last 3 s and crosses at a median 18.9 mph with a
  4.2 m/s^2 vertical hit. Four crossings had no slowing at all (19-25 mph, hits of 3.9-6.2 m/s^2).
- The owner crosses the tall humps at 11.8 mph (3.9 m/s^2) and the standard ones at 19.4 mph (3.1 m/s^2).
- The model's planned pitch one second ahead carries 0.30 of the real pitch excursion by day and 0.07 at night.
- The camera is not out of range at night: gain sits at a median 1.12x of a possible 8.5x, with the exposure time at
  or near its maximum 64% of the time. There is no user exposure control in camerad and no fork has a vision fix;
  the ones that slow for humps do it from map or navigation data, which mapd here does not carry (it drops node tags).
- So nothing was changed in the camera or the model. What the data supports is remembering where the humps are.

### What was added (`starpilot/longitudinal/bump_memory.py`, `bump_runtime.py`, a hook in the planner and plannerd)

- **Feel.** A hump is a nose-up pitch followed 4.3-6.2 m later by a nose-down one, 3.5-6.1 degrees peak to peak, the
  same at 7 and at 25 mph. The detector reads the 20 Hz pose (`deviceMotion`) against distance travelled and rejects
  dips and potholes (they start nose-down), one-wheel events (roll), braking and launching (too slow), rough road
  and hard steering. On the nine drives: 43 of the 45 crossings found, none reported anywhere else.
- **Remember.** Each hump is filed by GPS position and direction of travel in `bumps/bumps.json` under the StarPilot
  data folder on the device (owner-only file and folder). It is never uploaded and the drive log lines carry no
  coordinates. A hump felt twice (at least a minute apart) becomes active. Four clean passes in a row without
  feeling it, or more misses than hits, drop it. A pass only counts as a miss when the detector could have felt a
  hump and weighed nothing at all there: pose arriving and valid, 7-35 mph, inside the hump's own lane, and no
  candidate it turned down within 15 m (braking over a hump, or rough road, is not proof the hump is gone).
  Nothing is ever dropped because of the date. 300 at most.
- **Where it applies.** Only on the hump's own line of travel: within 6 m to the side, heading the same way within
  35 degrees, and only as far back as the car is known to run straight at it (remembered per hump from the last
  five approaches, up to 200 m; a hump just round a corner is only slowed for after the corner). Two more things
  are learned from passes that started on that line and did not meet the hump:
  - *A fork.* The car left the line with distance to go (a bend, a turn-off, a road that parts at a small angle).
    From then on nothing is asked before the place where the roads part, and after it only inside the hump's lane.
    One pass is enough. Four crossings in a row with no turning off in between forget it. Where the roads part at
    least 50 m before the hump, each further time the car turns off there adds four more (8 after the second, 12
    after the third, 16 at most), so a road taken now and then stays known instead of being learned and forgotten in
    turn; the hump's street is still slowed in full after such a fork from 25 mph. A nearer fork is always forgotten
    after four: keeping it would cost the hump's street its slowdown (from 25 mph, 14 mph on the hump for a fork 40 m
    out, 17 for 30, 20 for 20), and a car turning off that close to a hump slows for the turn anyway. A turn more
    than 15 m nearer the hump than the remembered fork counts as a new place, seen once.
  - *A road alongside.* The car went by 6-12 m to the side of the hump and nothing was there. The hump's lane then
    ends half way to that road (never narrower than 3 m). A hump felt out on that road gives the side back.
  An approach ends when three fixes in a row, over at least a second, are more than 12 m off the line or heading
  another way, or when the car is 12 m past the hump. A fork needs 20 m on the line first, or 8 m when the car
  plainly turned away (heading), so a turn-off soon after the approach starts is still seen. A road alongside is
  only learned on a pass where the detector could have felt the hump (pose arriving and valid); rough road does not
  stop it. Neither is written straight away: only 10 s later, if the car was seen to be somewhere else (15 m off the
  line, 20 m back along it, or past the hump to the side), no hump was felt, and the car did not come back onto the
  line. A hump felt but not placed (GPS gap) cancels whatever is waiting. If the hump is felt within 30 s after
  all, it is taken back. So a burst of bad GPS fixes, one stray fix, or a stop before the hump teaches nothing.
- **Slow.** From the third pass on, the planner gets a speed ceiling that comes down at 0.8 m/s^2 to the comfort
  speed 10 m before the stored point: 10.9 mph for the tall humps, 17.9 mph for the standard ones (the speeds at which
  the measured hit is 3.6 and 3.2 m/s^2). It is read 1.15 s ahead of the car, because the planner's cruise law
  follows a falling ceiling a second behind and the car answers 0.15 s after that. The ceiling is never more than
  1 m/s under the car's speed (or, with the car above the set speed, a quarter m/s under the set speed), so one
  that shows up late (after a corner, GPS back, engaging close to the hump, a set speed above 38 mph) asks for at
  most 1 m/s^2 and does what it can instead of braking hard. It holds until the hump is felt or the car is 12 m
  past. Where no other road is known for a hump it rides out GPS wander up to 12 m to the side.
- **Limits.** The planner works out its ordinary cruise request untouched, then the same cruise law aimed at the
  ceiling with the braking capacity of a navigation approach (1.0 m/s^2), and keeps the lower of the two. So on any
  frame the request with a ceiling is never higher than without one, and nothing else in the planner changes.
  Nothing is issued unless openpilot is controlling speed with no pedal pressed and the car moving. The gas pedal
  cancels it at once, and pressing it while the car is being held back for a hump leaves every hump being
  approached alone for the rest of that pass (it does not count against them). Sonata Hybrid only: the thresholds
  and the comfort speeds are this car's. Learning runs whether or not openpilot is driving. Without a believable
  date (GPS date or device clock inside the range the rest of the system accepts) nothing new is learned, and
  known humps are still slowed for.
- **Off switch.** `bumps/settings.json` next to the memory, read when a drive starts. No file means on. A file that
  says `{"enabled": true}` means on. A file that says anything else, `{"enabled": false}` included, or that
  cannot be read, means off. The drive log says which (`bump_memory_start`). There is no Galaxy switch yet: a new
  params key needs the prebuilt binaries rebuilt, which is not possible from here.

### Checks

- Four independent reviews, each attacking the version before it. The first found six things (a hump on a
  parallel road slowed for and never unlearned; passes the detector could not feel counted against real humps; a
  late ceiling braking at the brake limit; a side-street hump slowing the through road; one wrong date emptying
  the memory; the off switch failing open). The second found that a through road forking away at a small angle
  was slowed on every pass, that GPS wander switched the ceiling on and off, that a car above the set speed got no
  ceiling, that braking over a real hump counted against it, and that the planner hook could on some frames ask
  for more than without it. The third confirmed the planner side (1,500 random scenarios with the real solver, no
  frame where the request was higher or below -1.0), the floor, the miss logic and the noise handling, and found
  the fork logic still slowed the through road and could switch a real hump off. The fork and road-alongside
  handling described above is the rewrite that came out of that; the third reviewer's own scripts were rerun
  against it (through road: 0 slowing cycles from the second pass on for forks 60-200 m before the hump at
  3-20 degrees, the hump's own street still slowed; random-input fuzz of 215,681 cycles: no exception, no
  ceiling outside its bounds). The fourth attacked that rewrite and found: a road parting late beside the hump
  learned as neither a fork nor a road alongside; a short approach at a roundabout teaching nothing; an old
  approach giving a false fork; rough road stopping a road alongside from ever being learned; a fork on a road used
  now and then learned and forgotten in turn; and a hump felt but not placed leaving a waiting leaving to be
  written. All six are fixed as described above, and its scripts were rerun against the fix: the nine drives give
  the same 43/45, no extra, and the same ceiling frames; random input over 1.8 million cycles and 1,200 damaged
  memory files gave no exception, no non-finite value and no ceiling outside its bounds. It then found that a single
  turn much nearer the hump inherited the long memory a regular turn-off farther out had earned (the hump's street
  then taken at 19.5 mph for 16 crossings), and measured what keeping a near fork longer costs, which is why longer
  memory is now only for forks 50 m or more out. Its 29 new tests are in; of 45 deliberate mutations of the code
  (each rule broken in turn, each fix undone), the tests catch every one.
- Tests: 664 in the two files (520 memory, 144 runtime and planner), passing with the real solver.
- Replay of the nine drives in order through the real adapter, empty memory at the start: 43/45 detected, 0 extra,
  14 entries (7 places, both directions), all at real humps, no fork, no road alongside and no miss recorded. A
  ceiling below the car's speed was produced on 1,716 frames, every one of them on an approach to a hump that was
  then crossed; none anywhere else. The remembered straight runs are 73-200 m, except one tall hump 10 m after a
  corner, which is therefore not slowed for (the car is at 7-10 mph there anyway).
- Routes 26, 27 and 29 again, this time the logged messages themselves through the adapter and the real planner
  (once without the ceiling, once with): every hump found (14, 2, 9). Before the first ceiling of each drive the two
  planners are identical to the last digit. With a ceiling the plan was never higher than without and never below
  -1.00 m/s^2. Example, route 27 at 104 s: 48 m out at 18.7 mph, plan without +0.07, with -0.90 on average over
  the approach.
- Closed loop through the real planner, set speeds of 25 and 35 mph, chill and experimental: on the hump at
  11.0 mph for a 10.9 target and 18.0 for 17.9, peak braking 0.80-0.81 m/s^2, jerk at most 1.4 m/s^3. GPS back only
  40 m before a tall hump at 30 mph: 1.0 m/s^2 and no more, crossing at 23.6 mph.
- Not measured: anything on the road. The first slowed pass at any hump is the third one. The two humps that were
  missed are the only two off the main streets, so other hump shapes may be found less often than 43 of 45. A
  hump reached by a curving road is only slowed for on its last straight stretch. A hump within about 25 m after
  a fork is not slowed for while both branches are in use (the two roads cannot be told apart in time). A road
  alongside within about 10 m can still get a brief, small slowdown when GPS is poor (in simulation with 1.5 m of
  wander: under 2 s and 1-3 mph on some passes; the first pass on such a road can be slowed like the hump's own
  street). A removed hump on a road rough enough that the detector keeps weighing things there is not forgotten.
  With 1.5 m of GPS wander a pass on the hump's own street is, rarely, taken for a fork (4 of 128 simulated
  passes); until four crossings forget it, that hump is slowed for only from the fork point on (later, never
  harder than 1 m/s^2). Where a road alongside has narrowed a hump's lane, a day with GPS steadily 2-4 m off toward
  that road can leave the car outside the lane, and the hump is then crossed with little or no slowing (in
  simulation at a 24.6 mph set speed: on average 14-23 mph, at worst the set speed). Humps with no other road known,
  which is all of them on the nine drives, are not affected (11.0-11.3 mph with the same GPS errors).

## Dec 17: left turns start by themselves again; the request waits for the corner where one is known

**Removed on Dec 23** together with the remembered corners and the queue rule of "Dec 17 (late)": see the section "Dec 23" at the end.

Codex's push of Dec 16 (ada1cd22c4) made the Sonata wait for the driver to start steering before a signalled left turn
was passed to the model, and blocked Turn Assist's low-speed lead for left turns. The owner: "Ati should start left turns
by itself also. Find an alternative fix for the early turning". Both parts are removed; his other changes stay.

What the drives show (14 drives, about 6.8 h, Automatic Turn Initiation and Turn Assist on; 105 signalled turns below
20 mph). The corner of a turn is where the straight line the car drove in on meets the straight line it drove out on
(device GPS; repeat visits put it within 0.6-2.3 m of the same place). No map data is logged on any drive.
- 34 left turns of 60 degrees or more; 27 had the request sent to the model. Measured as the distance before the corner
  where the car began to turn, scaled to a 90-degree turn: 21 early (over 16 m), 4 on time (9-16 m), 2 late.
- The owner's own left turns begin 11-15 m before the corner. The model began 90-degree left turns 16-26 m before it,
  sharp ones up to 44 m.
- The request goes out the moment the blinker is on, 28-104 m before the corner on 24 of the 27 turns, and an earlier
  request gives an earlier turn (one place: requests 43 / 70 / 80 / 71 m out, turns begun 32 / 36 / 41 / 44 m out).
  A request sent close to the corner is acted on 1.4-2.4 s later.

Triggers compared on those 27 turns (early turns made on time / good turns made late / released past the corner):
remembered corners 8 / 0 / 0 (chosen); the same, from the same turn only 6 / 0 / 0; left lane line fading 5 / 1 / 0;
a fixed 2 s delay 6 / 1 / 0; 4 s 5 / 7 / 1; slowing below 10-12 mph 4 / 9 / 4-5; braking 4 / 7 / 6. The model's own
turn forecast is already high 100-120 m out. Remembered corners plus the lane-line cue where nothing is remembered
scored 10 / 0 / 0, but the cue alone made a turn late and would need a change to modeld.py, whose contents the Auto
Tune collector checks; not done.

Now, on the Sonata Hybrid only (starpilot/navigation/turn_corners.py, called from TurnIntent):
- A low-speed left or right turn can teach where the two roads cross using the device GPS (positive accuracy
  within 5 m, straight runs in and out). Only a single signal with fresh, valid vehicle data in Drive counts.
  Kept in `turns/corners.json` under the StarPilot data folder (owner-only, 300 at most, a corrupt
  file counts as empty). Nothing about it is written to the drive log; deleting the file forgets every corner.
- With the left signal on and a remembered corner of a road going off to the left ahead, the request waits until the car
  is 14 m x tan(angle/2) + 2 s x speed from it (24 m for a 90-degree turn at 11 mph); 4 m sooner when the corner was
  learned from a different turn there.
- With Automatic Turn Initiation enabled, an eligible left signal can send a model request without driver torque.
  No known corner or no reliable GPS fix means no extra wait. Driver input can end the wait early. The timing
  limit is the planned travel plus 15 m or 20 s of eligible driving. A steering fault blocks the signal request.
  A temporary interruption after the request cannot send another pulse on the same signal. A confirmed stop
  with active lateral control or a fresh reading with both signals off can rearm it. This car drops lateral control
  below about 0.3 m/s (route 23: at all 7,196 stopped frames), so such a stop is judged when lateral control comes
  back (see "review of Codex's Dec 17 fixes" below): at a red light the request goes again at the green, as on any
  StarPilot car; creeping in a queue behind a car ahead it does not. A signal switched to the right ends the left
  episode. The car must be moving again with lateral control active and the stop request clear before an unsent
  request can go out.
- A request does not guarantee that the model will steer, choose the right opening or complete a turn.
  The separate low-speed Turn Assist feature requires a qualifying sample at or below 2 mph with the signal on.
  Driver braking, stop requests, steering intervention and blind spots still inhibit that assistance.
- Right turns, lane changes, navigation turns and every other car are unchanged.

Replay of the 14 drives in order from an empty memory: 11 of 27 requests held (1.4-9.9 s); held turns begin 2.9-7.2 m
later on average; none later than on time. Learned corners were a median 2.1 m from the measured ones (two about 10 m
off; the worse one still gave an on-time turn). CPU on the PC: 0.006 ms per model frame, 2.7 ms for the file save after
a learned turn. Tests: navigation/tests/test_turn_corners.py; lateral/tests/test_sonata_dec5_fixes.py now checks that
Sonata turns start exactly as on any StarPilot car and that the driver-start rule is gone.

Limits: not driven. The replay is open-loop and how the model answers a later request comes from 3 turns. First visits
behave as before (13 of the 27 turns stay early). A remembered corner further on can hold the request past a nearer
opening not yet learned; the driver's push or the distance and time limits end the hold. Turn Assist's low-speed lead
is active for left turns again, as before Codex's change.

## Dec 17: Auto Tune wander trials are judged by the wander itself, bounded, and undone when they cannot be judged

Codex's wander trials (a pooled center-wander vote on the Sonata controller tried for one drive) are kept, with four
changes (`flm/offroad_worker.py`, `offroad_store.py`, `offroad_stable_bridge.py`; Sonata controller and wander trials
only, ordinary trials and other cars unchanged, still 16 routes, no new Params key):
- **Kept only for less wander.** The drive after the step must show its own wander rate (wander events per straight-run
  window, inside the speed zone where the voted setting acts, from runs driven with the trial values) at most half the
  rate of the drive that voted, and so low that chance alone would give it less than 1 time in 10 (made true for a
  fairly sampled voting drive by the review below; the first version reached 1 in 5, and 1 in 3 with its band choice).
  A rate that is not
  lower rolls it back. Straights tracked the same (neutral drives) never keep it, and better straight tracking alone
  does not either. Before, two neutral drives kept a step, and steps could walk on to -0.24.
- **Bounded.** Each setting walks at most 2 steps and 0.048 from its value before the first wander step. A vote that was
  rolled back is not tried again while the tune is unchanged. The car's own quality guard returns the whole walk.
- **Undone when it cannot be judged.** A wander trial still waiting after 3 counted drives returns to its before value,
  and so does one saved for other software or another car setup as soon as a newer drive is reviewed. Before, a waiting
  trial waited for good.
- **Validated in its own speed band.** Only a straight cohort in the band where the voted setting acts can validate the
  vote, and the vote's own symptoms decide whether it is a wander vote (so a vote that shares its setting with another
  symptom is still validated on straights only).

Checks: the 9 drives give the same result as before the change (all collecting, tune unchanged). Lifecycle runs through
the real worker cover each rule above. Auto Tune and Galaxy tests: no new failure against the baselines, 19 in the two
wander test files. Limits: the before rate comes from the drive that voted, which tends to be a worse drive than usual,
so a kept step can be partly luck (bounded by the 2 steps). A trial is only judged when two drives in a row run the same
steering software and car setup; on these nine drives that never happened, because the software changed between drives.

## Dec 17 (later): review of Codex's Dec 17 fixes

Codex reviewed the branch and pushed six commits (StarPilot merge 35de4a3463, then 76967194d3, 838727366e, ab6372c22a,
741f7cfbf8, 16435060dd). Each was checked again here with three separate reviews (left turns, wander trials, humps),
the route 23 drive (32 segments) and the full test suites. What Codex fixed holds:
- **Left cues** (76967194d3, 838727366e): an interruption cannot send a second pulse, only fresh readings count, and a
  stop with lateral control off clears a waiting request. The last was a real bug in the earlier left-turn change: after
  the planner held the car at a stop, the request never went out.
- **Wander trials** (ab6372c22a): independent wander slices across a whole run, only checked windows as exposure, a
  replaced setting leaves the walk, the guard's withdrawal of a walk in one write.
- **Humps** (741f7cfbf8): a negative speed, a stale course (2.5 s), messages more than 100 ms from the model frame, CAN
  not valid, or an oversized off switch file give no ceiling. On route 23 only 2-3 of 37,605 frames are over 100 ms
  (worst 131 ms) and CAN is never invalid; the ceilings are frame for frame the same as before.
- **Galaxy** (16435060dd): the preview's "ACC" label matches the onroad screen.

Fixed here (Sonata only; other cars, right turns, Params keys, modeld.py and the 16 routes unchanged):
- **Left turns after a stop with lateral control off.** (Replaced on Dec 23: no queue rule, no 90-degree limit and no remembered
  corners any more; the note of a stop is what is left, for both sides.) This car drops lateral control below about 0.3 m/s, at every
  stop (route 23: 7,196 stopped frames, none with it on), so Codex's stop rule never let a request go again: at a red
  light the turn was not started at the green, where StarPilot starts it. Now the stop is judged when lateral control
  returns (within 2 s of the last slow frame): the request goes again, unless the car was creeping in a queue (radar lead
  within 10 m and not oncoming, on 20 or half of the slow frames; stale or invalid radar counts as a queue) or had
  already swung 90 degrees into the turn. A request still held for a remembered corner restarts its time and distance
  limits when the car moves off; one with no corner ahead is released. A signal switched to the right ends the left
  episode. turn_corners' own SubMaster now also reads radarState. Route 23 replayed through the real TurnIntent: 6 of 6
  left and 6 of 6 right requests at the same moments as StarPilot, including a re-request after waiting for an oncoming
  car (radar 27 m at -8 m/s). Not driven: the queue rule and the 90-degree limit.
- **Humps: turn-offs at a crawl or after a stop are learned again.** Codex's stale-course rule also dropped every
  approach and skipped settling a leaving, so a turn into a driveway at 3.4 mph, a stop sign at the turn, a long light
  after it or parking after it was never learned, and that road was slowed from 198 m out on every later trip (4 of 6
  turn-off cases). Now position alone still follows an approach and settles a leaving; a stale course still starts no
  approach and gives no ceiling. Existing tests, Codex's included, pass; all 45 of 45 deliberate code mutations are
  caught (one survived Codex's version); route 23 ceilings and pull-away speeds are unchanged.
- **Humps: an off switch that is not a plain file.** A FIFO named `bumps/settings.json` made plannerd wait forever at
  start (openpilot could not engage). It is now opened without waiting, and anything but a plain file means off.
- **Wander trials: "less than 1 time in 10" now holds.** The verdict took the voting drive's few events as the true
  rate, looked up to three times at the full 1 in 10, and judged the band that happened to show the most events: a step
  that changes nothing was kept 16-34% of the time at typical rates (up to 98% when the voting drive had a single
  event). Now it is a conditional test on all events before and after (0.08 per look) over the setting's whole speed
  zone; the band only picks the guarding straights. Exact enumeration with the real code, a step that changes nothing:
  at most 0.098 with 5 or more straight windows before (919 cases; drives of uneven length at most 0.087), and in no
  case of 644 more often than the old verdict (mean 0.07 against 0.27). The price: a step that truly halves the wander
  is kept 17-63% of the time instead of 50-67%; one that ends it, 57-100%. What remains, under both verdicts: the trial
  starts because the voting drive showed wander, so with very few straights in the zone or very rare wander that drive
  overstates the rate and a kept step can be luck; the 2 steps / 0.048 bound it.
- **Wander moves the tune only through wander trials.** A straight stable cohort could still turn center wander into an
  ordinary trial (no 0.048 / 2-step bound, no wander verdict, kept by two neutral drives). On the Sonata, center wander
  is now counted from whole center runs only.
- **The guard's withdrawal of a walk always completes.** Restoring the walk on top of a setting changed in between
  could break StarPilot's 25% envelope, and the review then failed on every drive in that scope. It now undoes the last
  step instead (a saved, checked profile).
- **Other cars unchanged.** Codex's new wander count also changed center-run findings on every other car; it now
  applies to the Sonata only (other cars give exactly the findings they gave before).

Checks: the new tests that show each bug fail on Codex's version and pass here (4 hump, 17 wander, 12 left-turn; the
others pin what already worked, such as right turns and queues); a new aisle test catches the mutation that survived.
Route 23 hump replay: 0 frames differ from Codex's version in 3 passes. Left-turn, hump, wander and Auto Tune suites
pass; lint clean.

Upstream merged with these fixes (StarPilot testing 11fec82a94, 42c03a3ff9 and 47b8f8dc7a):

- **What reaches the Sonata.** One upstream change does: the dashboard speed limit (`Navi_HU`) is now read on classic CAN
  Hyundai cars. It is an optional message, so drives where the car does not send it are unchanged. The new steering
  damping applies only to the Tucson, Santa Fe Hybrid and Ioniq 5, and the Sonata controller is untouched. The width-dip
  pause applies to automatic lane changes.
- **Upstream's own failing tests.** Two of upstream's tests fail at 47b8f8dc7a, and they fail identically on an exact
  copy of upstream's tree:
  - The FLM producer source pin (40 tests). The width-dip commit changed `modeld.py` without updating its hash. The
    pinned contract is used only by a private experiment; the live source path brings its own clock contract.
  - `test_tucson_stock_camera_damps_back_and_forth_corrections_on_steady_roads`. The Tucson damping changed but its
    test did not.
  Both are left as upstream has them.
- **Results after the last merge:**
  - Full suite: nothing new against Codex's version except those upstream tests and known load timeouts (tinygrad
    signal waits, two Ford alert-timing tests). The Ford tests pass 3 of 3 run alone.
  - Real-solver suites: left turns 578, humps 688, wander and Auto Tune 174, all passing.
  - Hyundai and CAN suites: no new failures; 4 fixed by upstream.

## Dec 18: routes 32 and 38 (Jetlink on the laptop, switching big models, the coffee-break popup, highway steering, Converge, cut-ins, curves)

Two drives, downloaded and read: route 00000032 (25 min, 26 segments, all full logs) and route 00000038 (2 h 19 min,
140 segments, of which 41 are only qlogs: 5, 7-9, 11-17, 19-33, 35-45 and 49-52). StarPilot testing f438c344 was
merged first (de442c49).

### Which model drove when

- **Route 32**: the small model the whole drive. Jetlink tried to join all the way through. Every 30-60 s it tried
  again: "only 0 of 32 bytes arrived in time", twice "host dropped the gadget configuration". The laptop never answered.
- **Route 38**: the big model was the one the JetlinkModel setting names Impala 1.2. Its ONNX (1c0b59d6) is the file
  Jetlink's own index lists as Impala 1.3 (December 17); the index has no 1.2 entry.

  | Time | Model | What happened |
  | --- | --- | --- |
  | 0:00-20:30 | small | The swap waited while openpilot or lateral was in control, including 15:46-17:16 when only lateral was on. When the link became ready is not in the logs: segments 19-33 are qlogs only, and the retries stop after 6:50. |
  | 20:30-22:19 | big | Swapped in at the first moment nothing was in control. |
  | 22:19-24:21 | small | Handed back; the qlog does not show why. |
  | 24:21-63:30 | big | A 0.3 s try at 24:21, then big from 24:23. |
  | 63:30-79:31 | small | The link dropped. Every 50 s the comma re-plugged the USB gadget: "no jetson attached within 45 s", "half enumerated". |
  | 79:31-139:07 | big | Rejoined by itself. Handed back after 5 late frames in a row. |
  | 139:07-end | small, then big | Three quick rejoins: two fell behind within 0.35 s; the third was still driving when the log ends. |

  The comma's logs cannot tell whether the laptop slept at 63:30; its failures then were the laptop's USB side not
  answering at all, where route 32's link answered but sent nothing.

### Latency: the laptop side, not the GPU's 45 W and not the comma

Jetlink's telemetry on route 38 (RTX 2080 Super Max-Q, TensorRT 11.3, power limit 45 W):

- **GPU:** 30.4 ms per frame (p95 30.7 ms, max 33.4). Clock about 1,460 MHz, load 61%, 51 C.
  - Power p50 34 W, p95 41 W; at or above 45 W 2.4% of the time (max 55 W).
- **On the comma:** a frame took 36.6 ms (p99 about 41 ms) of its 50 ms. 0.77% of frames were held (late past 46 ms).
- **Late frames do not follow the GPU.** The share of late frames does not track clock, power, load or temperature
  (|r| ≤ 0.03).
- **Where late frames lose the time.** In the 344 late frames the inference wall seen from the comma (send to result)
  was 47 ms, against 36.6 ms for the frame before, while the GPU's own time stayed about 30 ms. The time is lost
  between the comma sending the frame and getting the answer back: the USB link and the laptop around the GPU.

The likely cause is the laptop's CPU being busy with other programs (which fits "Jetlink runs fine if nothing else is
running"); the comma's logs do not show the laptop's CPU, so this is not proven. 45 W is enough for an Impala-size
model. What helps is the laptop setup below and the split plans, and `bench.sh` measures it on the laptop itself.

### Jetlink 0.11.1, the laptop setup and the comma's downloads

- **Jetlink 0.11.1** (`jetlink_repo`, synced from upstream). The comma warps and sends the camera frame ahead of the
  request ("early warp"). The host can split the TensorRT plan, so the vision part starts as soon as the image is there.
- **Early warp on in StarPilot.** It needed two pieces:
  - Jetlink's own camera clients (`jetlink_adapter.camera_clients`);
  - a lock around the small model's warp (`runner.WARP_GUARD`), so Jetlink's warp thread and a hand-back never
    dispatch the JIT at the same time.
- **`tools/jetlink_host/` (new, run once on the laptop; README there):**
  - **Linux:**
    - keeps the laptop awake, lid closed included, while the comma is plugged in, and for 15 minutes after;
    - runs `jetlink-server` at nice -10 and its threads at real-time priority (SCHED_RR 20) while it serves frames,
      put back to normal while it builds or loads an engine (a TensorRT build is minutes of CPU at RT otherwise);
    - sets the CPU energy preference to performance while it runs;
    - sets `JETLINK_TRT_SPLIT=1`;
    - `resplit.sh` prepares the downloaded models again as split plans, keeping each old engine until its new one is
      built (a failed or interrupted build puts the old one back);
    - `bench.sh` measures idle, busy and busy-with-the-new-scheduling on the laptop itself.
  - **Windows with WSL2:** a sign-in task does the keep-awake and re-attaches the comma to WSL (usbipd) whenever it
    reconnects. usbipd's messages on stderr no longer stop it (Windows PowerShell treats them as errors), and an error
    in one round is logged and the next round tries again. Not run on Windows here: checked by static tests only.
- **Model downloads on the comma: not on cellular** (`fetch.network_block`; also not with no route; Wi-Fi, Ethernet
  and unknown interfaces are allowed). A big model is most of a gigabyte. The laptop downloads its own copy, and the
  next Wi-Fi resumes the pieces already downloaded. The rule is checked before any request goes out (the download's
  own check came about a second in, by when a fast LTE link had pulled about 5 MB), and a run that waits for Wi-Fi
  says "waiting", not "failed".
- **Our edits to the vendored Jetlink.** `jetlink_repo` is upstream 4fc882e8 (0.11.1) plus local edits in 11 files.
  `tools/vendor/sync.py` carries them through its three-way merge on the next update, but review them then:
  - `joining.py`, `model_state.py`, `link.py`, `events.py`, `status.py`: the engaged rejoin (the warm-up beside the
    small model, below; `joining.py` also checks the takeover again on the frame that takes over, from Codex's
    75a837b3, and hands both models' action functions to the agreement test) and stopping Jetlink during a USB host
    wait (Codex's 9d978119) or after a Wi-Fi dial;
  - `client.py`: late-reply timings, a held frame's log line names the reply whose timings it shows, and a reply to a
    frame an earlier session left unanswered is dropped instead of ending the link (Codex's 75a837b3);
  - `fetch.py`, `models.py`, `provision.py`: no downloads on cellular, checked before any request, "waiting" not
    "failed";
  - `comma/owner.py`, `openpilot/__init__.py`: Codex's USB interface that comes up after modeld (9d978119) and the
    parked USB host recheck (ae849063), plus `link_step`'s optional `offroad` argument.

### The big model comes back while engaged

Before, a link that came back while openpilot or AOL was in control waited for a disengagement. That is why AOL and
cruise had to be off to connect, and why route 38's first swap waited until 20:30, the first moment nothing was in
control.

Now (`jetlink_repo/jetlink/openpilot/joining.py`; the plan and load checks are `starpilot/models/jetlink_shadow.py`):

- **Warm-up beside the small model.** A link that is ready while something is in control starts the big model beside
  the small one. The small model keeps driving and publishing. The big model's early warp waits until it drives.
- **Taking over.** After at least 60 frames (3 s of history) and then 10 frames in a row whose plans agree, each
  answered in time, the big model drives from the next frame. Agree means:
  - 1 s ahead, the paths are less than 0.3 m apart;
  - lateral acceleration over 0.2-1.5 s differs by less than 0.25 m/s^2 on average;
  - acceleration over the first second differs by less than 0.35 m/s^2 on average;
  - no turn or lane change is in progress;
  - openpilot's messages (and AOL's, on a car that publishes them) are fresh and valid;
  - for a model that steers from an action head (Scarab, the shipped default, and the other v14-v16 catalog models),
    the commands agree too, each read by the model's own action function: under 0.25 m/s^2 of lateral acceleration
    and 0.35 m/s^2 of acceleration apart. Plans alone say nothing about those commands. 75a837b3 had such models
    wait for a disengagement instead, yet still ran 20 s warm-ups that could never switch (after 15 s, then doubling
    to every 4 min: 17 in an engaged hour). This car's small model is Scarab: modeld's `modeld.loaded` line on
    routes 32 and 38 names ch3 (sha 84905ee2). Something was in control for 98.5-99 % of both routes (route 38:
    2.3 h in 5 unbroken stretches, the longest 60 min), so a link back at a random engaged moment would wait a
    median of 12-19 min for a disengagement. Route 38's two returns while in control each got one within 17 s.

  The frame that takes over checks the load, the lane change and the messages again; if one fails, the run of
  agreeing frames starts over within the same 20 s.

  At the takeover the big model's late-frame count and its late-reply tally start afresh, and selfdrived reads Jetlink's record every tick from
  the first big frame until it shows Jetlink driving (0.2 s at most), so a quick hand-back is not taken for a failed
  big model.
- **The laptop's first answer.** It carries the history reset and can be slow (a Mac's is about 100 ms; this laptop's
  took 32-51 ms on routes 32 and 38). Until it arrives one frame is out at a time, and the late-frame count starts
  there. Before, frames queued behind a slow first answer and every warm-up on such a host ended at frame 4.
- **Ending the warm-up, keeping the link.**
  - The comma short of time: the driver monitoring model under 18 Hz over the last 2 s (selfdrived's floor is 16 Hz),
    or modeld dropping a camera frame. Every driver monitoring message is counted, on a socket of its own: it
    publishes on both sides of modeld's frame (on routes 32 and 38, 17-33 % of frames saw two messages or none), so
    reading the newest one per frame counted a steady 20 Hz as 13-17 Hz and would have blocked every warm-up. On the
    routes' own timing the count never blocks at 20 Hz and catches 17 Hz within a frame or two. Jetlink's author
    measured sending frames during the small model at about 9 ms of every frame, enough to starve driver monitoring.
    After 3 such ends the drive waits for a disengagement.
  - Plans that do not agree within 20 s.
  - Either way it tries again after 15 s, doubling each time up to 4 min.
- **Ending it as a demotion:** a failed or non-finite answer, or falling behind by the hold rules (a late frame among
  frames 4-20, 5 in a row, or more than 20 in 10 s).
- A disengagement swaps the warm model in at once.
- Galaxy's Jetlink line reads "ready to switch" while a ready link waits (it read "re-engage to switch"); during a
  warm-up the card shows "Fell back · retrying".
- `JETLINK_ENGAGED_SWAP=0` in modeld's environment keeps the old rule.
- **On the road once, with a fault (route 3d, 4:31.8, 20 mph; fixed Dec 22).** The takeover itself was smooth (.007
  m/s^2 of lateral acceleration and .025 m/s^2 of acceleration apart), but the car let go of the wheel for 16.6 s. The
  one-second "no engaging after a swap" event (`bigModelLoading`) is also a reason to turn off the axes that are on.
  Upstream only swaps with nothing on, so there it does no harm. While engaged it took steering, gas and brake away
  for 1.01 s without a word and cleared the AOL latch; with only steering on, steering stayed off until LKAS was
  pressed. Now `helpers.update_jetlink_swaps` raises it only when nothing was in control at the switch, decided once,
  so a button pressed later in that second still waits. The real card, selfdrived, controlsd and panda code keep
  steering, gas and brake through the switch (engaged, braking, steering only, big-small-big within a second).
- **"Big Model Lost" shows with only steering on too (Dec 22).** It was typed as an ordinary warning, and those are
  cleared while openpilot itself is off: on 3d the driver was not told at 4:25 and 101:22.

### Switching big models in Galaxy without deleting

Under Jetlink, Active Big is the model the laptop runs, so there is nothing to download on the comma. Since the
StarPilot merge of a9474c44 this is StarPilot's own design (0a138f1b), with four of ours kept on top.

- **Galaxy > Models > Needs GPU or Jetlink > Jetson** lists every model in Jetlink's own index (Impala and others
  StarPilot's catalog does not have), with favorites, the size, and where it is: built on the host, already on the
  comma, or downloaded by the host when picked. StarPilot's word for the host is "Jetson"; here it is the laptop.
- **"Use on Jetson"** picks one (`JetlinkSettings.choose`: the ONNX's hash, the name and the index's commit). Nothing is
  deleted on the laptop: it keeps every model it built. The comma's own copy of an ONNX is deleted once the laptop has
  built that model (StarPilot's `drop_comma_copy`); the comma downloads it again, on Wi-Fi, only once the laptop no
  longer has it built.
- **Kept from besttest:**
  - **Impala v1.3 is listed.** Jetlink's index lists it (1c0b59d6, the model route 38 drove) from a guessed commit;
    StarPilot left such models out. It is listed and picked by the commit the index matched to its weights
    (d26b88a9, the one the Jetlink app already picked it by), or by its ONNX alone where the index has no such commit
    (`jetlink_catalog.py`).
  - **Only the model the laptop built counts as built** (`JetlinkSettings.built_sha256` reads `ready` in the spec record,
    as jetlink does). The picked row says "Waiting for Jetson" until the laptop has built it, and the Jetlink card says
    "{model} is not prepared on the laptop yet. {model still driving} drives until it is".
  - **The model index refreshes with the catalog** while Jetlink picks the big model (`ModelManager._refresh_jetlink_index`);
    jetlink itself fetches it again only for a pick its copy does not know.
  - **The comma's own screen** lists the same models under Active Big and names the active one
    (`models_state.with_jetson_models`).
- Galaxy's running model reads "Jetlink · {model}".

### Coffee-break popup (route 32, 8:28-8:48)

- **What the camera sent.** LKAS12 (0x53E) byte 5 bit 4 is the camera's rest-recommendation request. It went
  0x81 -> 0x91 -> 0x81 for 20 s, and that is what pops up "Consider taking a break".
- **Why the earlier panda fix missed it.** It hid the attention level (bits 0-2) but copied bit 4 from the camera as an
  unrelated bit.
- **Now.** `opendbc/car/hyundai/daw.py` clears it at every level, and the panda's `safety/modes/hyundai_daw.h` refuses
  an openpilot frame with it set and replaces the camera's frame with openpilot's cleared copy while that copy is
  current (100 ms); without it, the camera's frame passes unchanged. The DAW tests (392) pass. The panda firmware is
  rebuilt in this commit, and the comma flashes it at the next start. Turning off Driver Attention Warning in the
  car's settings also stops the popup, with no firmware.

### Holding the set speed: the dash reads 1-2 mph high

True speed holds the set speed on a free road. Two examples:

| Route | Set | True speed (median) | Dash |
| --- | --- | --- | --- |
| 32 | 117.5 km/h = 73.0 mph | 73.0 mph | 75 |
| 38 | 108 km/h = 67.1 mph | 67.1 mph | 68 |

- **Why the dash reads high.** The cluster's speed (`CF_Clu_VehicleSpeed`, km/h) is shown in mph as
  floor(km/h x 0.621 + 0.621), like the car's own speedometer. That is 1.0-1.8 mph over true speed at 60-80 mph, and the
  onroad screen shows the same value.
- **Why the set speed is in km/h steps.** openpilot keeps it in km/h: 120 km/h is 74.6 mph and shows as 75.
- **Real overshoot is downhill.** It is Coast Downhills with Downhill Speed Surplus at 6 mph (Galaxy). Set it to 0-1 to
  stay at the set speed downhill.
- **"Sits at 70, then catches up."** 87 of 91 such stretches were behind a slower lead.

### Not engaging before e1da7ae

- Codex's 65d6773 (`retain_firmware_order`) reordered `CarParams.carFw` after Classic LONG had taken its startup
  snapshot of CarParams.
- `seal_publication` then found CarParams different from the prepared decision and raised, and card crashed at start:
  no engagement.
- Fixed in e1da7ae. Neither route ran an affected commit (route 32 ran 86396c1, route 38 e1da7ae), so the crash
  itself is not in these logs.

### Alpha long: gentler help toward the set speed, cut-ins, curves

The results below come from replaying route 32 and route 38 from 53:00 (the part with full logs: 10.2 and 55.6 min
with openpilot in control, of about 105 min on route 38) through the real planner in a closed loop on the car's
measured response. Open loop, the replay reproduces the logged Converge help at r = 0.995-1.000 and the planned
acceleration at r = 0.96-0.98. The counts of cut-ins, the worst case and the curve speeds come straight from the logs.

- **"Requests a lot of speed" was Converge To Set Speed.**
  - On the small model, 52-62% of the positive acceleration was Converge's help: the model asked for 0.05-0.10 m/s^2
    while the plan sent 0.36-0.60. 99.8-100% of the requests above 0.4 came with more than 0.2 of help.
  - "Then brakes" rests on 2 boost-then-brake sequences (58:03 on the big model, 65:12 on the small), none on route 32.
  - The Sonata ceiling is now 0.40 m/s^2, with 0.20 extra far under the set speed, built at 0.20 m/s^3. Before, it
    was 0.6 + 0.4, the stock values (`SONATA_HYBRID_TUNE` in `encouragement.py`). The same ceiling bounds the stock
    path off steady roads (`stock_tune`).
  - Boost Strength in Galaxy still scales it.
- **Cut-ins (`starpilot/longitudinal/adjacent_gate.py`, new; plannerd subscribes to `radarTracks` for this car
  only).**
  - 36 cut-ins on the two drives (35 on route 38); 9 needed 0.5 m/s^2 or more of braking, all on route 38.
  - In at least 8 of those 9 the radar had tracked the car in the next lane before it moved over. In 2 (58:03 and
    65:20) Converge was adding help meanwhile (up to 0.54 m/s^2); in the other 6 it added nothing.
  - Worst case, route 38 at 58:03: Converge added up to 0.54 m/s^2 (plan 0.60, model 0.1) while a car in the right
    lane was 44-52 m ahead and about 2 m/s slower. It moved over 26 m ahead, and the car braked at -2.1 m/s^2
    (74 -> 61 mph).
  - Now, while a car 1 m/s or more slower is ahead in either next lane, help is capped at 0.10 m/s^2 (before Boost
    Strength): help above it drops to it, and below it, it does not grow on a steady road. "Ahead" means within 2 s or
    30 m, whichever is farther, and 1.6-4.8 m from the planned path. The help is capped, not reset, so it carries on
    once the car is passed.
  - The radar cannot tell which neighbor will move over (offset and drift look the same before a cut-in as at any
    other time), so every slower neighbor in reach caps the help.
  - Nothing here brakes. Missing or stale radar tracks change nothing.
- **Result, route 38:**

  | | before | now |
  | --- | --- | --- |
  | time above 0.4 m/s^2 | 2.57% | 1.48% |
  | 99th-percentile request | 0.60 | 0.47 m/s^2 |
  | speed up then brake within 5 s | 4.3/h | 3.2/h |
  | total braking | 471 mph | 449 mph |
  | following gap the car was closer than 0.1% of the time | 0.59 s | 0.73 s |

  Route 32: time above 0.4 m/s^2 2.05% -> 0.41%; 99th-percentile request 0.60 -> 0.40.
- **Result, the 35 cut-ins replayed (of the 36 in the logs):**

  | | before | now |
  | --- | --- | --- |
  | mean hardest braking, the 12 that reached -0.5 in the replay (-3 to +15 s) | -0.94 m/s^2 | -0.88 m/s^2 |
  | total braking | 149 mph | 141 mph |
  | shortest time to collision | 4.7 s | 7.0 s |
  | worst cut-in (58:03) | -2.14 m/s^2 | -1.53 m/s^2 |
- **The price: more time under the set speed on a clear road.** Counted on the same frames for every version (the
  clear road of the unchanged replay: 11.9 min on route 38, 8.1 on route 32):
  - 2+ mph under on 15.9% of the clear-road time instead of 10.3%. The mean shortfall is 1.0 mph instead of 0.7.
  - Route 32: 8.4% instead of 5.5%.
  - A 0.35 ceiling was gentler still, but (without the cut-in cap) 14.0% under against 12.8% for 0.40.
  - Raise Boost Strength if the climb back feels slow.
  - The caps alone, without the cut-in cap, made speed-up-then-brake more frequent (4.3 to 5.4 an hour); the 3.2 above
    is with both.
- **Not changed:** the stock MPC's -0.8 to -1.1 m/s^2 for a slower lead 85-108 m ahead (relaxed follow 1.75 s).
- **Curves (`starpilot/curve_speed/target.py`, Sonata Hybrid only).** The Curve Speed Controller slowed the car for
  gentle curves it can take at the set speed. Its 15-25 mph slowdowns were on tight curves (radius 93-161 m) that would
  need 4.3 m/s^2 or more at the set speed; those still slow it. Two changes:
  - **A low comfort value.** For gentle highway curves the learned comfort was still the 1.5-1.8 m/s^2 starting
    value: on route 32's 476 m sweeper at a 73 mph set speed the target dipped to 64.7-65.5 mph and the car slowed to
    66.5. Gentle curves now allow at least 2.2 m/s^2 for a radius over 333 m and 2.0 at 167 m. That fades out by a
    133 m radius, where the learned value takes over.
  - **A tightness margin it did not need.** Any curve tighter than a 250 m radius at least 30 m ahead was taken as
    1.23 times tighter than the model predicts. Measured against the curvature then driven, neither model
    under-predicted by anything near that (route 32's means reach 1.10 at most). That margin is off for this car.
  - **Result, scored with the real code over route 38's curves:**
    - more than 10 mph under the set speed: 165 s -> 129 s;
    - more than 15 mph under: 125 s -> 112 s.
  - The route 32 sweeper is no longer slowed in the scoring (route 32's speed reconstruction is rougher: median error
    2.1 m/s against 0.48 on route 38).
  - Tight curves (radius 93-161 m) change little: +0.8 to +2.4 mph.
  - Pressing the gas through a curve still teaches the controller a higher comfort.

### Codex's four commits on besttest (checked, kept with fixes)

Codex pushed 71f03f2c, 69b8c515, 6e8a81d0 and be6cd956 while this work was in progress. This commit builds on them
(a fast-forward). Each was reviewed, tested in its own tree and replayed on routes 32 and 38.

- **71f03f2c (its merge of StarPilot testing): two regressions, now undone.**
  - It replaced the coffee-break fix in `hyundai_daw.h` with upstream's mask, deleted the test for it and flipped
    another test to expect the leak. With upstream's mask the camera's frames whose low bits roll are forwarded
    (22 extra advisory frames on route 38), and with the rest-request bit now cleared (above) route 32's whole 20 s
    request (200 frames) would pass too. Its firmware was upstream's unchanged. The branch's mask and its tests are
    back, and the firmware is rebuilt from this tree; its only safety-source difference from upstream is still
    `hyundai_daw.h`.
  - Galaxy's Long Auto Tune page lost its button and pill styling when upstream's f438c344 unified Galaxy's styles
    (its colors no longer existed and two shared classes were dropped). Restored, and its history bars now use the
    shared progress bar.
  - Kept: its test-fixture fixes, the planner provenance hash, the prebuilt receipt and its late-reply attribution.
    A new link session now also clears the held-frame set and the late-reply count.
- **69b8c515 (retry as soon as the laptop configures the comma's USB gadget again): kept, one fix.**
  - It only shortens the 5 s pause after a failed connect when the laptop re-enumerates during it. It does not
    change the route 32 or route 38 failures (route 32: the laptop enumerated but its server never answered; route
    38 at 63:30-79:31: the laptop stayed half-enumerated through every pause). Replayed, it saves at most a few
    seconds.
  - It shared the once-per-run replug flag with the backoff after a lost link, so once it had used it, a later short
    link lost to a replug waited out the whole backoff. It now has its own flag, cleared when a connect succeeds.
- **6e8a81d0 (no jump on a set-speed tap): kept.** A 1 mph tap released the stored help in one frame (0.16-0.29
  m/s^2); it now climbs 0.02 m/s^2 per frame.
- **be6cd956 (the same when a lead pulls away): kept, reworked.** Its trigger also held back help that was still
  building (39 of 42 trims on route 38), at a fixed 0.02 m/s^2 a frame. Now:
  - the climb is as fast as the help itself builds, fast recovery and Boost Strength included;
  - it carries across a frame off the steady road (one such frame released the whole reserve) and through
    speed-limit following (which stepped);
  - target changes under 0.1 m/s (radar noise on a distant lead) are ignored.

  On the replays the two versions drive the same: route 38 differs on 1.6% of the frames, by 0.6 mph at most, and the
  time under the set speed is 15.9% with either (route 32 is identical). An earlier count here (19.7% against 20.2%)
  compared different stretches of road. The rework is for the cases above, which `test_sonata_extra_step.py` covers
  (15 new or changed cases, which fail on the previous version).
- **Also after both merges:** a Sonata firmware module was missing from the Tesla card's preimport list
  (`test_preap_card_io` failed). Added.

### Codex's rounds 2 and 3 on besttest (be6cd956..062ceee7: checked, kept, a few fixes)

Codex pushed 21 more commits while this work was in progress (round 2 ending at b1b71a43, round 3 at 062ceee7), then
e5f7c18f (round 4, below). This commit builds on e5f7c18f (a fast-forward). Each area was reviewed and then checked
independently.

- **None of it changes how the Sonata Hybrid steers or brakes on the road.** The lateral code is unchanged.
  b1b71a43's card.py change is comments only, its planner change is redundant, and its Palisade, Tesla, StarPort and
  controller-binding guards do not run on this car.
- **9d978119 (Jetlink when the comma's USB interface comes up after modeld): kept.** Correct, and it composes with
  the engaged rejoin: a test now drives that path with openpilot engaged through the warm-up to the handover. It does
  not touch what failed on routes 32 and 38 (the laptop's server never answering hello; route 38's 15 minutes of
  half-enumeration): both remain open.
  - Its tests needed jetlink 0.11 fixture updates. Combined with this work, stopping Jetlink now also cancels after a
    Wi-Fi dial, not only during a USB wait.
- **ae849063 (parked USB host recheck): kept.** A test now drives whole owner steps (USB, Wi-Fi, USB) to guard the
  hand-merged `Owner.step`.
- **a01b69f1 (StarPilot testing through 71b8064d, 15 commits): kept.** Resolved correctly; no panda or safety source
  changes, so the firmware built here still matches its sources. What reaches this car:
  - the classic Hyundai cluster-outage frames (ff412dd6): when CLU11 drops out with alpha long active, inactive LKAS11
    and SCC frames continue for up to 2.2 s with continuous counters. It never triggers on routes 32 and 38 (longest
    CLU11 gap 41 ms). Upstream's test did not cover the Sonata Hybrid; a test for it, across apply, outage and apply,
    is added;
  - e842f122: with "set speed to the limit on engage" on, engaging while an automatic map-limit update is pending sets
    the new limit (off by default);
  - label changes on the driving-mode widget.
- **d3eff385, 1d843878 (center chatter in Galaxy's parked review and in center-trial selection): kept, the rollback
  rule changed.** The chatter count is display-only and right. Most flags follow an oscillating request from the plan
  (route 38: 26.7% of checks under Jetlink, 5.2% under the comma model). The new rule that rolls back a center trial
  when chatter rises compared one drive with the next as if every eight-second check were independent: with the tune
  unchanged it rolled back 70% (two one-hour drives) to 98% (two-hour drives) of the time on the owner's own drives.
  The rule is replaced (`recorded_model_matched_rate_margin_v3`):
  - each check now carries the driving model's recorded identity (modeld's load receipt), and checks of different
    models never compare;
  - a trial is rolled back only when, on one recorded model, both its whole chatter rate and its rate within matching
    speed, speed change and steering demand rose by at least 15 points (one-sided 95% bound, the minute as the unit,
    10 minutes a side);
  - a first rollback allows one more try from the same tune; a second rules the change out.

  Resampled from the owner's drives with the tune unchanged, it rolls back at most 3% of the time in every zone and
  drive length (up to 5.7% in the fast center deadband when one drive is ten times the other). Before, route 38 to
  route 32 on the comma model rolled back 68-100% of drive pairs of one to four hours.
  It still catches a large rise (+25 points on the comma model: 81-100% of drives of an hour or more), not a small
  one, and Galaxy says so. Jetlink's big model records no identity, so its minutes never compare: on Jetlink drives
  the veto does nothing, as before 1d843878. Galaxy shows the counts, the minutes and why it did or did not roll back.
- **b1b71a43's Auto Tune parts:** the split of offroad_worker.py is a pure move; archived settings are validated without
  losing old outcomes.
- **2dba05e0 updates a stale pin on modeld.py** (since 41ca7d33). The pin is read only by the original-source capture
  in `flm/steerlearnerd.py`, which no process launches (the manager's `steerlearnerd` entry runs `flm.offroad_daemon`),
  so Auto Tune on routes 32 and 38 was not affected: their logs show it collecting for the parked review throughout.
  (Corrected on Dec 20; this line said the drives ran with the learner refused.) Kept.
- **Round 3, the rest: kept.** The sound-pack download no longer refuses a retry right after a cancel (60 of 300 before,
  0 after, in a stress run); the comma's hotspot gets a random 24-character password only when it has no profile yet
  (an existing one is never replaced; Jetlink does not use it); the worker fault log closes cleanly. One lint error in
  its new test fixed.
- **Galaxy:** the new chatter disclosure uses the shared disclosure style.

### Codex's round 4 on besttest (e5f7c18f: checked, kept, one caption reworded)

- **Sonata Hybrid cluster speed when the speed unit changes: kept, no effect on this car's drives.** CLU15 is in km/h
  (1.017x the wheel speed in km/h on both routes), and the cached sample is now re-read when CLU11's unit bit flips, so
  a km/h number is never read as mph for up to 210 ms. The unit bit was mph in all 371,003 CLU11 frames of routes 32 and
  38, and replaying every log through the old and new code gives the same `vEgoCluster` on every frame. It only feeds
  the speed shown on screen here: the Speed Limit Controller, its one driving reader, was off on every frame. The new
  firmware test matches the car's recorded firmware; fingerprinting is unchanged.
- **The parked chatter recheck at the full sample rate: kept, display only.** It reruns the band-level wheel and torque
  test on every recorded sample (about 100 per second) to catch fast vibration that looks like slow wobble at 20 per
  second. Auto Tune's inputs are identical with and without it (the same rows, flags and trial comparison, checked on
  both routes). It confirmed 13 of 13 flags on route 32 and 78 of 79 on route 38; the one left was a check at the edge
  of its limits, not vibration, so the Galaxy caption now says either can be the reason. It reruns only the band test,
  not the peak and excursion gates, and rejects aliasing only below half the recorded rate (the docstring says so).
- **Jetlink: a new session clears the last one's reply timings and telemetry: kept.** On route 38, after each of the 3
  rejoins that reused the client, the first frame logged the old session's GPU telemetry; this removes that. It
  composes with this work's reply-frame change (both are cleared together).
- **Noted, not changed:**
  - a reply to an old session's frame that arrives after the new session's hello kills the link in `drain()` (the
    other read path drops it). This predates the commit, and whether the laptop's server can send one is unknown;
  - the parked status report can now hold 63 of its 64 details in the fullest case; one more would drop the whole
    report;
  - the diagnostic history keeps the first 64 counts, so the 3 new ones make it likelier that the wheel-trial counts
    are cut there (Galaxy's parked report reads them all).

### Highway steering: what the drives show, and why the tune stays

**Replaced on Dec 22** (new road law). The simulator used here had a wheel that hardly sticks.

**The drives.** These are 20 s windows with openpilot steering, nothing pressed and no curve. The table gives the
lateral acceleration in m/s^2 RMS, split by frequency (medians):

| 60-83 mph | small, route 38 (85) | big, route 38 (125) | small, route 32 (34) |
| --- | --- | --- | --- |
| request <0.5 / 0.5-1.5 / 1.5-5 Hz | .105 / .020 / .004 | .076 / .044 / .009 | .096 / .021 / .004 |
| car <0.5 / 0.5-1.5 / 1.5-5 Hz | .077 / .023 / .007 | .064 / .036 / .010 | .089 / .023 / .007 |
| lane position std | 9.0 cm | 5.5 cm | 6.4 cm |

- **The visible back-and-forth (0.5-1.5 Hz, one swing every 0.7-2 s) on the big model is asked for by the model.** It
  asks for twice the small model's, and the car follows with a little less than asked (0.036 for 0.044).
- **On the small model the car moves more than asked** at 0.5-5 Hz (0.023 for 0.020, 0.007 for 0.004). That is the
  road, the wind and the controller.
- **The big model held the lane tighter on route 38** (5.5 cm against 9.0 cm). But route 32's small-model highway was
  6.4 cm, so the road and the traffic matter as much as the model.

**The simulator.** It is closed-loop and runs the real Sonata controller:

- the highway wobble suite: 288 cases with each model's request jitter, wind gusts and truck buffets;
- the broad suites: 935 cases and 243 scenarios.

What I tried:

- **A search over the center tapers, the friction deadband at highway speed, P/I/D at 45 and 67 mph, and the request
  smoothing.** The highway suite liked its best result: steering-torque rate 11-14% lower on straights. The broad suites
  rejected it:
  - lane centering in 35-45 mph curves 16% worse;
  - lane centering on highway straights about 5% worse;
  - overall 1.748 against 1.650 (lower is better).

  Widening the friction deadband at highway speed changed nothing (0.2%).
- **Four narrower versions.** Each cuts the torque rate, but each costs lane centering, curves or maneuvers somewhere:

  | | torque rate, small / big | wheel wobble, small / big | lane position, small / big | worst cost | overall |
  | --- | --- | --- | --- | --- | --- |
  | center output taper 0.088 -> 0.118, less D at 45-67 mph | -7.2% / -5.7% | +0.5% / +0.5% | 0.0% / +0.2% | lane changes +2.9%, 55-65 mph curve drift +2.3% | 1.643 |
  | the same, plus softer P and I at 67 mph | -9.1% / -7.8% | -0.8% / -0.9% | +0.4% / +1.2% | highway straights centering +3.3-4.9%, gusts +3.6% | 1.632 |
  | less D only | -5.5% / -3.7% | +0.7% / +1.5% | -0.3% / 0.0% | lane changes +3.2%, 55-65 mph curve drift +2.5% | 1.647 |
  | taper only | -1.7% / -2.1% | -0.2% / -1.0% | +0.2% / +0.5% | winding roads wobble +1.8% | 1.643 |

Every setting that calms the wheel lets the car wander more, and the drives show both. So none is kept: the Sonata
controller is unchanged. What improves the steering in this commit is more time on the big model:

- the big model rejoins while engaged;
- the laptop stays awake;
- the laptop setup.

### The wheel wobbles more when braking: not the hands, and no fix yet

An earlier look said the hands on the wheel explained most of the extra wobble when braking. That was wrong: the
owner held the wheel because it wobbled. This was re-checked with the hands as a possible reaction, on every braking
and speeding-up moment at 20 mph and up with openpilot steering (routes 32 and 38, full logs).

- **Hands are not the cause.** With the hands strictly off, the wheel's slow back-and-forth (0.5-1.5 Hz) around
  highway braking was 1.55x matched hands-off cruising (n=24), 1.8x at 50+ mph (n=16). The earlier look was misled
  twice:
  - braking moments held more hands-on time, and hands-on driving is 2.4x calm whether or not the car brakes;
  - in hard braking the column's 8-25 Hz vibration read as a grip.
- **Holding the wheel fits a reaction or an anticipation.** Where a hand came on during braking, the wheel was already
  1.6-1.8x calm in the 3 s before braking (1.1-1.4x where the hands stayed off), and a hand is placed four times as
  often while braking as when calm. The logs cannot show each grab's reason. Once on, the hands add 10-15%.
- **Where it happens:** mostly at 50+ mph, braking where a curve starts or ends (20 of 30 hands-off highway brake
  onsets) or braking hard for traffic (route 38 58:04, a cut-in at 2.2 m/s^2). Below about 45 mph there is no clear
  change, and moderate braking on a straight road shows none. Timed from the start of braking, the wobble rises no
  more than at curve transitions without braking, so the braking itself is not shown to cause it: it is higher
  around these moments.
- **What moves the wheel:**
  - about half is openpilot following the model's request, whose slow wiggle is 1.25-1.3x at brake onsets. The
    controller passes it through: its speed-dependent parts carry 1-3%;
  - the other half is the wheel moving more than commanded, around curve transitions and in hard braking. Its physical
    cause is unknown. Candidates: steering friction, and the friction brakes in hard stops (40-93 kW asked against
    about 39 kW of motor).
  - Ruled out: torque steer, ABS/ESP/VSM (never active), loss of grip, the roll and offset estimates, StarPilot's
    curvature changes between the model and the controller.
- **Speeding up:** moderate acceleration with the hands off adds nothing (1.00x, n=21). Hard acceleration (1 m/s^2 and
  more) happened only with the hands on, mostly in merges and lane changes, so these drives cannot separate it.
- **Nothing ships.** Eleven candidates cut the request's look-ahead, the friction term, the gain or the damping while
  braking at speed, near center. In the simulator the best removed much of the braking wobble, but:
  - replayed through the real controller with the logged drives, it cut the steering command by only 7-9% at the 30
    hands-off highway brake onsets (13-18% in the 6 hard ones), and the wheel would move less than that;
  - it also softened steering with no braking disturbance at all, so it is a general softening, not a targeted fix;
  - braking hard into a sharp curve, it tracked worse (median peak path error 74 cm to 97-135 cm). Gating it on the
    undelayed request did not remove that.
- **Next:** a drive with full logs (route 38 has 41 qlog-only minutes) with some hands-off highway braking, on a
  straight road and through curves, would settle what the braking itself adds. A buzz or shudder through the wheel in
  firm stops would make a front rotor and tire-balance check worth doing; its link to the slow wobble is not shown.

### Why Auto Tune did not fix the chatter

Auto Tune did notice the quick back-and-forth on both drives. Run over them the way Auto Tune reads a drive, it found
22 chatter windows on route 32 (mid 11, fast 5, highway 6) and 21 on route 38 (fast 3, highway 8, and 10 of sustained
tracking oscillation). It drafted a small softening of the straight-road center: +0.024 on the center taper and the
center deadbands for those speeds. It was not allowed to try it, for two reasons:

- **The car's own steering calibration was still settling partway through both drives.** On route 32 the
  steering-delay estimate switched from its initial value; on route 38 the torque learner finished learning. Auto Tune
  won't test a change from a drive on a moving calibration, and it won't count that drive toward a later change.
- **The same speeds also showed slow wander** (the gentle weave): 7 independent wander votes on route 32 and 22 on
  route 38, mostly at 52-77 mph. Wander needs the opposite fix, a firmer center, so Auto Tune held the settings both
  would move (8 on route 32, 6 on route 38: the center tapers, the center deadbands and the friction thresholds).

The suggestions are still listed in Galaxy, and they can be applied by hand while parked. Auto Tune only changes a
setting itself when at least two drives on a settled calibration agree, with no slow wander in the same speeds. The
simulator measures chatter and wander on the same car, and it found no setting that lowers one without raising the
other (above).

### Checks

- **Results with this work, against Codex's trees alone:** nothing new fails.
  - On e5f7c18f: opendbc Hyundai 10751 passed; Hyundai safety 2578; Auto Tune 4210 (with the wheel-chatter rule);
    Jetlink 183; Galaxy Python 1632 and node 116 of 116. The browser check cannot start ChromeDriver here, in either
    tree.
  - On 062ceee7 (e5f7c18f changes none of these): longitudinal, models and car state 2923 passed; AOL 15027; lateral,
    controls, car and audio 2492.
  - Failing in both trees, so not this work: 4 Ioniq 6 long-only tests; the UI CI suite without a display (17
    failures and 1 error here, 18 and 1 in Codex's tree).
- **Lint:** no new findings. Four of Codex's are fixed, three of them in the vendored Jetlink.
- **Prebuilt receipt** computed from the committed files and checked.
- **Panda firmware:** no panda or safety source changed after its rebuild, so it still matches.

## Dec 19: Codex's rounds 5 and 6 (75a837b3, a40f00bd..dd25b9b0) and StarPilot bf9552cc (the Volkswagen panda change)

Codex merged StarPilot testing through 740235a0 into besttest with its own changes (75a837b3). One more upstream
commit, bf9552cc, came after it and conflicted only in the built panda firmware. Codex then pushed four more commits
(a40f00bd..dd25b9b0). All were checked against routes 32 and 38 and merged here.

### Codex's round 5 on besttest (75a837b3: checked, kept, three fixes)

- **Converge: stored help climbs back as a cruise or MPC ceiling clears: kept, one gap closed.** When the previous
  steady-road frame's help was clipped by the MPC or cruise ceiling, the help now climbs back at the rate it builds
  (0.020-0.030 m/s^2 a frame at 100 % Boost Strength) instead of arriving at once: a 0.06 to 0.54 m/s^2 jump in one
  frame becomes about 0.9 s of climb, at a cost of about 0.4 mph for a moment. It only ever lowers help; braking, a
  lower ceiling, a block and the model's own request pass on the same frame. The gap: a ceiling that cleared on the
  first steady frame after a curve, turn, forecast slowdown or capped frame still let the whole help through in one
  frame (+0.37 m/s^2 in a synthetic case), because that path stored the ceiling as not binding. It is now stored as
  binding when what was sent sat at the ceiling, with a test. Replaying routes 32 and 38 closed-loop (63 and 10 active
  minutes) gives the same acceleration on every frame for 1769fea9, 75a837b3 and the fix: the new limit never acted on
  these drives. The rest of the planner and MPC changes in the merge are upstream's (the EV6 stopped-lead gap and the
  Ioniq 6 damping), gated to those cars; for the Sonata they add only a `stoppedLeadGap` log line every 5 s.
  - Noted, not changed: while the slower-neighbor hold is on, a ceiling that clears keeps help at the clipped value
    until the hold ends (conservative); and if the released ceiling still binds and keeps falling, help stays at the
    first step, by the existing falling-ceiling rule.
- **Jetlink: the switch to the big model while engaged works again for this car's small model.** Codex's change kept
  any model that steers from an action head (or v9's curvature, or planplus) on the small model until a
  disengagement, because similar plans do not prove similar commands. This car's small model is Scarab (ch3, catalog
  v16), which has an action head: `modeld.loaded` names it on both routes. So a link that came back while openpilot or
  AOL was in control could never switch, yet 20 s warm-ups kept starting (17 in an engaged hour), each with a fresh
  handshake, and Galaxy's panel flipped between "connecting" and "waiting for the models to agree". Something was in
  control for 98.5-99 % of both routes, and a link back at a random moment would have waited a median of 12-19 min
  for a disengagement. Now, for those models, the commands must agree as well as the plans: each model's own action
  function reads its command, and they must be within 0.25 m/s^2 of lateral acceleration and 0.35 m/s^2 of
  acceleration. That is stricter than before Codex's change, which switched on plans alone. A probe with the real
  timings: one warm-up, then the big model drove 71,937 of 72,000 frames. Not tried on the car yet, and how often
  Scarab and Impala agree that closely on these roads is unknown (the logs hold one model per frame); if they rarely
  do, warm-ups end without a switch, as before. The check costs about 0.16 ms per warm-up frame on a PC, not measured
  on the comma.
  - Also kept: the switching frame rechecks the load, lane change and messages (sound: a failed recheck restarts the
    run of agreeing frames inside the same 20 s); and an old session's reply after a new hello is dropped instead of
    ending the link. That one now also survives a hello retried before any frame, which forgot the first hello's
    frames. Over USB the laptop answers in order, so this only mattered for a phone's datagrams.
  - Fixed for other cars: Codex's freshness check required AOL's messages, which a car without AOL never publishes,
    so such a car could never switch while engaged. AOL's messages now count once heard; this car hears them at 100 Hz
    (ready on 99.99 % of engaged frames either way).
  - Noted: an error message (not a reply) addressed to a retired frame still ends the link; JETLINK.md now points
    laptops to Jetlink 0.11.2, whose protocol is the same as the comma's 0.11.1 (only the version string differs in
    the Python package).
- **Hyundai, radar and the coffee-break test: kept, no change on this car; the test tightened.** Replaying both
  routes through CarState, CarController and the radar with 1769fea9's and 75a837b3's Hyundai code gives the same car
  state on all 741,943 frames, the same sent CAN on every control frame, the same radar tracks (148,344 publications)
  and the same cut-in decisions. Upstream's radar edit only renames a lookup for this radar. Codex's edit to the
  coffee-break safety test lets it pass on a release safety build (the safety-release suite runs it), where this
  car's profile (hyundai 0xC06) is denied outright. But it chose that branch by which library was loaded, so a release
  build that gave the profile authority without the coffee-break replacement would also have passed. The branch now
  requires the profile to be denied (no RX checks), and the test catches that case on both builds. The car runs a
  debug panda build, where the full checks apply: replaying route 32's CAN, all 200 rest-request camera frames are
  blocked and none of the comma's own copies carries the request.
- **The rest (setting descriptions, Galaxy, generic steering modes, Panda device selection, the Windows host test):
  kept.** Codex's resolutions equal a plain three-way merge of both sides, and no test or assertion from either side
  was lost. The two Panda device tests failed on 1769fea9 (a missing module) and pass again.

### StarPilot bf9552cc: the Volkswagen panda change, merged with the firmware rebuilt

- **What it is.** One new commit on StarPilot testing ("Isolate gateway MQB cruise engagement for the closed-course
  Alpha Long trial"). It is on GitHub; the GitLab mirror still stops at 750e5d53. For a Volkswagen MQB on openpilot
  longitudinal through the gateway, on a non-release build, card sets a new safety-param bit (0x40). With that bit
  the panda clears the Set and Resume bits in the copy of the driver's cruise buttons it forwards to the radar side
  and redoes the checksum, so the car's own cruise cannot engage alongside openpilot's; the car and openpilot still
  read the real buttons. The older F4 panda's CAN driver (bxcan) gains the same rewrite path the H7 driver already
  had, and the VW AOL policy in pandad accepts the new parameter values.
- **Why it conflicted.** Only in the built firmware. Both sides rebuilt all 17 panda images and their bootstubs and
  stamped them with their own version (`DEV-be6cd956` here, `DEV-0b9677be` upstream), and git cannot merge binaries.
  Every source file merged without a conflict. This branch's one panda-side source change since the last merge is
  the coffee-break change in `hyundai_daw.h`; upstream's are the VW and bxcan files.
- **Taking upstream's images would have dropped the coffee-break fix.** The functions of this branch's
  `hyundai_daw.h` occur in 75a837b3's H7 images and not in bf9552cc's, which carry upstream's version.
- **So the firmware was rebuilt from the merged sources**, with the same compiler, flags and debug signing as the
  panda build:
  - rebuilding bf9552cc's own sources gives its 17 committed images and bootstubs byte for byte, and rebuilding
    75a837b3's gives this branch's byte for byte, so the build matches both sides;
  - the merged firmware sources differ from bf9552cc's in one file, `hyundai_daw.h`;
  - the new version is `DEV-75a837b3-Pf38f504f-DEBUG`, still a debug build (this car's safety profile has authority
    only in one). The comma flashes it at the next start, as with earlier rebuilds.
- **What reaches the Sonata: nothing.** The comma 4's panda is a cuatro (H7), whose CAN driver this commit does not
  touch. In its debug image the only code changes are the new VW functions and one extra safety-mode compare on each
  received frame before the unchanged Hyundai path. card's new call runs only for Volkswagen, and the other changed
  Python is Volkswagen-only.
- **The two other binaries are upstream's builds.** `pandad`: this branch has no native-source changes of its own,
  so upstream's build matches the merged inputs (only the VW policy header changed). `libpanda.so` is the panda
  host-test library, not used while driving. Like the copy it replaces, it predates the coffee-break change, and it
  can only be rebuilt on an arm64 machine.
- **Two tests bf9552cc broke, fixed here:**
  - 8 Volkswagen discovery tests still expected safety param 9 or 25 for a gateway car on alpha long, and now get 73
    or 89 (the new bit). The expectation now includes the bit.
  - 36 Auto Tune (FLM) source-pin tests: the pin of `volkswagen/model_smoothing.py`, which bf9552cc changed, is
    updated, as this branch did for `modeld.py`. It is read only by an experiment no process starts, so Auto Tune
    itself was never affected.
- **Noted for upstream, not changed:**
  - on an F4 release build, the new bxcan branch is always false and adds 2 MISRA style findings. A guard was checked
    (it leaves every debug image the same), but it is left to upstream, since this branch ships only debug H7
    firmware;
  - upstream's loggerd settings snapshot records the lateral controller only as 'standard' or 'starpilot', so this
    car's 'sonata' mode is missing from route snapshots (diagnostic only; fixing it needs a loggerd rebuild on the
    comma);
  - the Converge to Set Speed description is now upstream's "Encourages End to End to always reach the set speed."
    Here leads, stops, limits, curves and the slower-lane hold still come first.

### Codex's round 6 on besttest (a40f00bd..dd25b9b0: checked, kept, fixes)

Codex pushed four more commits while the above was being checked. They were checked the same way, against routes 32
and 38, and merged on top.

- **Acceleration after the lash ramp (a40f00bd): kept. It is safe, but it almost never acts.** (Removed on Dec 23.) At 15 m/s or more,
  on a clear road in PID, a request that jumps 0.06-0.30 m/s^2 right after the soft-stop lash ramp (or a limited
  launch) lets go now sends part of the step one SCC12 send later. Replaying routes 32 and 38 through the car code
  (740,527 frames; 99.2-99.3 % of sends match the car's own exactly):
  - It acted 6 times in 76 minutes of long-active driving. Five times one send was 0.01-0.05 m/s^2 lower; once the
    request rose again on the next tick and nothing sent changed.
  - No frame sends more acceleration, and braking and the stop request never change. A million-frame fuzz of the
    real CarController agrees.
  - Converge help was active at 5 of the 6, mostly in the second after a lead pulled away, 7-11 mph under the set
    speed. The split turns one large step into two medium ones: the largest step on route 38 goes from 0.22 to 0.17
    m/s^2, but there is one more step over 0.065. It is not a fix for a surge you would feel. The climb after the
    exit (0.6-0.9 m/s^3) is the planner's, and this does not touch it.
  - Added tests: the split never adds acceleration (randomised), the lower value holds when speed drops under 15 m/s,
    and the brake pedal, FCW alert and gas-override cases. The original 43 tests missed all of these. The
    description now says what it does and how often.
- **Jetlink: Codex's command check for plan-only models, combined with this branch's (a40f00bd).** Codex compared
  the two models' actions before a switch, but only for models without an action head; models with one still wait
  for a disengagement there. The merge keeps both checks:
  - Models with an action head (this car's Scarab and Impala) go through this branch's raw-command check, which now
    also requires the same stop request. With Codex's version alone the big model never came back while engaged on
    this car; with the merge, a probe on real route-38 Scarab frames switched at 3.15 s.
  - Plan-only pairs on the Sonata go through Codex's check, which compared smoothed actions: acceleration is smoothed
    to 0.15 of each step, so a raw difference up to 2.3 m/s^2 passed. In a probe, a big model asking 2 m/s^2 less than
    Scarab switched in at 3.15 s, and two seconds later the car was asking 2 m/s^2 less. Both checks now compare raw
    commands, and that case is refused.
  - From the logs: Scarab's own command agrees with its plan within the limits on 97-99 % of engaged frames, and
    Impala's on 96 %. So models whose plans agree will mostly pass the command check too. How often Scarab and
    Impala agree with each other is still unknown, because the logs hold one model per frame.
- **Auto Tune: long parked reviews and conflicting trials (ca0edf7a): kept.** A 6 s view is now counted once against
  the window limit. On route 32 with the limit lowered to 700, the old code stopped ('window bound exceeded') and
  the new one finishes. The full route 38 would come to about 4.7k windows before (over the 4096 limit) and about
  3.6k now (estimated from the qlogs). The stricter model attribution of wheel checks (a40f00bd) changes nothing on
  these drives.
- **Auto Tune: windows after a calibration change (77c50f9d): kept, two gaps closed, one held.** When openpilot's
  live steering estimates (torque response and delay) change partway through a drive, Auto Tune used to hold every
  trial for that drive. Now it reviews the part after the change. Route 32 changes at segment 18 and keeps 166 of
  624 tracking windows; route 38 changes at segment 96 and keeps 961 of 2503.
  - The whole drive's slow-wander votes stopped counting. On route 32 they voted the mid, fast and highway friction
    thresholds down (7 votes, 28-74 mph). The part after the change offered a Recommended profile raising all three,
    and the real parked worker saved it as next drive's trial (+0.0007/+0.0010/+0.0010). Now an earlier wander vote
    keeps a setting off ordinary trials (it never adds a vote or a trial), and a later profile moving against it is
    shown as conflicting, as the whole drive showed it before. Route 32: no trial.
  - The chatter findings after the change were dropped. Each segment's first window starts before that segment's
    first delay estimate, so every group had one unproven window and was thrown away. Route 32 showed no chatter
    suggestion (5 before). Groups wholly after the change now keep their proven windows, and route 32 shows the
    highway center taper and deadband +0.024 again, display only.
  - Route 38: no trial with any version. Its chatter suggestions after segment 96 are still gone. There, every
    window is dropped because the live learned torque changes inside it, which is an older rule. Not changed here.
  - Noted, not changed: route 32 ends still in the first calibration phase, so a trial chosen there would be judged
    on a next drive that settles differently if that drive is long. It would stay pending for up to 3 drives, then
    roll back. A drive that changes phase is also not kept in the evidence bank, so neither of these two drives
    pools with later ones. After the change, the recorded-model wheel veto has too few checks on route 32, and only
    big-model checks (no model identity) on route 38. The parked review of a route-38-sized drive takes about 3x
    longer on a PC (23 min vs 8), because the fits now run.
- **Galaxy: the cumulative review and downloads (dd25b9b0): kept, fixes.** Nothing here touches driving.
  - After a restart the restored review lost its suggestions: the stored copy was pooled again, and the newest
    drive cast no vote. This applies to this car now, because no Auto Learn trial is saved yet. Fixed; the two tests
    dd25b9b0 broke pass again.
  - A failed or skipped recording dropped "Next-drive tune is ready" from a saved trial. That state is now kept. A
    failed review reads "Drive review could not finish" only when a review was shown; a parked interruption still
    reads "Waiting to analyze your drive".
  - A drive that failed after it was read showed the earlier review as the latest drive's. It is now shown as an
    earlier drive's review, with the failed drive named.
  - Accepting a value while a parked backlog runs changes the saved tune, so every recording is read again (10-25
    minutes of parked time on a PC for a route-38-sized drive). The accept dialog now says so.
  - Download errors no longer all blame Wi-Fi: a device error, a timeout and an incomplete download each get their
    own message.
  - Wording: the queue caption that contradicted the accept dialog, the calibration caption ("StarPilot's live
    steering estimates (steering response and delay) changed in segment 96 ... A trial comparison uses only checks
    recorded after the change"), and "1 drive reviewed".
  - Not changed (product choices): the suggestion queue also shows on completed reviews; the card shows two
    different center-chatter numbers; route 38's truncated last segment hides the rolling-review text but keeps the
    "CUMULATIVE" label.

### Checks

- **On the merged tree (bf9552cc and Codex's round 6, with the fixes above), against 75a837b3 before the merge:**
  nothing new fails.
  - opendbc safety 8650 passed, including upstream's 13 new VW safety tests; VW and Hyundai car tests 11222;
    longitudinal, controls, controllers and lateral 4501; models, Jetlink and the laptop tools 642; Galaxy, UI and
    Auto Tune 10090; AOL, VW, car and Panda device 15810; Galaxy's node tests 117 of 117.
  - The coffee-break safety test passes 272 of 272; the AOL protocol C++ test passes.
  - Failing in both trees: 4 Ioniq 6 long-only tests; 10 UI tests that depend on the display or fonts here (which
    ones varies from run to run, and some pass when run alone) and one Galaxy UI-constructor test; the MISRA
    mutation test (no cppcheck here); and a GM Volt safety test that fails only under parallel load and passes alone.
  - Fixed here: upstream's own 8 VW discovery tests and 36 Auto Tune pin tests, and the 2 Auto Tune status tests
    Codex's dd25b9b0 broke.
  - Route 32 through the real parked Auto Tune worker: Codex's round 6 saves a friction trial the drive's own
    wander votes oppose; with the fixes no trial is saved and the highway chatter suggestions are shown.
- **Lint:** the changed Python files are clean.
- **Panda firmware:** rebuilt as described above; the H7 image reports `DEV-75a837b3-Pf38f504f-DEBUG`. Codex's round
  6 changes no panda source.
- **Prebuilt receipt** computed from the committed files and checked.

## Dec 20: StarPilot a9474c44 (54 commits: the panda checks its safety twice, Jetlink's model list)

StarPilot testing moved 54 commits past bf9552cc on GitHub (to a9474c44) while the Dec 19 merge was being pushed. All 54
were checked against routes 32 and 38 and merged. Most are speed-ups to the planner, controls, locationd and modeld that
are meant to give the same outputs; three bring new behaviour this car can reach (the panda's paired safety, the
crawl-away turn and a brake-lamp wheel indicator), and one (0a138f1b) built the Galaxy Jetlink model list again, in its
own way, on top of the same feature this branch added on Dec 18.

### The panda now runs its safety code twice, and the coffee-break fix still holds

- **What it is** (e8b4647f, c4db5a7e). Every H7 panda image, including this car's cuatro, now holds two copies of
  opendbc's safety code and runs each received frame, forwarding decision, send, mode change and the 1 Hz state check
  through both. If they ever disagree, the panda latches a fault: controls off and nothing sent at once, and within
  1 s it goes silent (relay open) until the comma restarts it; pandaStates reports `safetyRedundancy`. 479d9847 and
  d858ec11 add an opt-in paired image for the C3's older panda (only with `/data/starpilot-c3-paired` on a C3; not
  this car).
- **The conflict was the built firmware again**, and taking upstream's images would have brought the coffee-break
  popup back: they carry upstream's `hyundai_daw.h`. Replaying route 32 with this branch's comma side and upstream's
  panda code lets 201 rest-request frames reach the cluster (the popup at 8:28-8:48) and rejects 1,936 more of the
  comma's clean copies.
- **So all 25 images and 17 bootstubs were rebuilt from the merged sources** (`DEV-4bc6367f-Pf38f504f-DEBUG`, still a
  debug build). The build reproduces upstream's committed files byte for byte from their own sources (they come from
  three source states: the H7 images from e8b4647f, the paired ones from 479d9847, the older ones and the bootstubs
  from bf9552cc), and an independent run of upstream's own SCons build on the merged sources gives the same 44 files.
  The only firmware source that differs from upstream is `hyundai_daw.h`.
- **Proof on this car's drives.** A host build of the merged firmware with both copies replayed route 32 (25 min,
  7.2 million frames) and route 38 (2.3 h, 28 million) with this car's safety mode (hyundai 0xC06, AOL):
  - the paired check never faulted, and every decision equals one copy alone and the firmware the car runs now;
  - route 32: all 7,393 rest-request or low-attention camera frames blocked, and none of the comma's accepted copies
    carries a request. controls_allowed matches the logged panda on all 15,079 samples;
  - route 38: one frame passed, right after a gap in the log and before the comma's first copy. That is the existing
    fail-open (a copy more than 100 ms old lets the camera's frame through), the same with both firmwares;
  - a second copy built from upstream's `hyundai_daw.h` faults on the first rest-request frame, so the check does
    catch a real difference.
  - About 0.4-1.0 % of the comma's copies are refused because the camera frame they answer is just over 100 ms old by
    the panda's clock. They count only in `safetyTxBlocked`, nothing reads it, and the camera frame stays blocked.
- **Costs** (estimated from the host build, not measured on the panda): about 2.2 times the safety work per CAN frame,
  roughly 9-26 % of the panda's CPU at this car's 4,800 frames/s; the image grows from 235 to 436 KB (fits); RAM
  +18 KB; one pass of the flash self-check takes about 54 s instead of 29.
- **What to look at after the first drives:** no `safetyRedundancy` fault in pandaStates; `interruptLoad` (31 % on the
  old firmware) well under 70 %; `totalRxLostCnt` in canState still 0. If the paired check ever faults, the car shows
  LKAS/SCC fault warnings until the comma restarts.

### Jetlink's model list: StarPilot's design, with this branch's fixes on top

- 0a138f1b lists Jetlink's own index under Models > Jetson, with favorites, progress and where each model is. It does
  what this branch's Dec 18 change did, so StarPilot's version is kept and this branch's duplicate is removed
  (`index_models`, the Jetlink rows in the catalog list, "Use with Jetlink"). Merging only the marked conflicts would
  have left this branch's lines calling functions StarPilot removed, and every Models page would have failed.
- Fixed on top of it (see "Switching big models in Galaxy without deleting" above):
  - Impala v1.3 (1c0b59d6, the model route 38 drove) was missing: StarPilot skips models the index lists under a
    guessed commit. With the merge alone you could not see or pick the model you drive. It is listed again, under the
    commit the Jetlink app already uses.
  - The false "built" came back: git kept both versions of `built_sha256`, and StarPilot's, which ignores Jetlink's
    `ready` flag, won. Only the model the laptop has built now counts.
  - The index refreshes with the catalog; the comma's own screen lists the models under Active Big and names the
    active one ("Big: Impala v1.3" instead of a raw id); each Jetson row shows where the model is, not only in a
    tooltip.
- New from StarPilot: once the laptop has built a model, the comma deletes its own copy of that ONNX (about 764 MB for
  Impala v1.3, if the comma holds one). The comma downloads it again, on Wi-Fi, only if the laptop loses the build.
- Upstream slip fixed: its new `drop_comma_copy` took the cache decorator that belonged to `_adapter_class`.

### Driving: no change on this car's drives

- **Measured identical, StarPilot's new code against the Dec 19 code on routes 32 and 38:** the closed-loop
  longitudinal planner, MPC and PID (144,310 frames, every recorded field); the MPC alone on 147,959 logged frames
  with fuzzed settings; calibrationd, locationd, lagd and paramsd record by record, and torqued with its random
  sampling seeded; radard's lead matching (584k calls); CarState and every CAN send (742k frames); the pose transforms
  controls uses (144,788 frames); the CAN packer (514k operations on all Hyundai DBCs); model output parsing and every
  model's action function (which the Jetlink switch check also uses).
- **Crawl-away turns** (5022c74b) reach this car on the small model only (Scarab; Jetlink's big model is not touched).
  It changed no frame on these drives. Pulling away from a crawl into an unsignaled tight corner, the wheel now winds
  in about twice as fast for the first second (up to about 15 degrees more wheel at 0.7-0.9 s in a simulation); with the
  blinker on, this branch's turn hold mostly decides. If crawl-away corners feel eager, this is the change to look at.
- **Not reached here:** the Turn Assist ramp into signaled departures (with Turn Assist on, this branch's model turn
  assist handles turns), EV9 temporary steering, Ioniq 5 and Ioniq 6 changes, Tesla, the Kona fingerprint.
  9bbd04fa moves where controls reads the lateral-pause and switchback settings; the values are the same.
- **Brake-lamp wheel indicator** (ed8c2118, off by default): after the first drive a "light wheel with brake lights"
  setting appears. On this car the lamp signal it reads (TCS13) follows openpilot's own braking at about -0.7 m/s^2 or
  harder and some stops, not the brake pedal, and while it is on the wheel's pedal and acceleration colours are off.
  Best left off.

### Galaxy

- **TCP window scaling** (41a74d74): Galaxy now checks once at start, on a network change and every 10 minutes
  whether the carrier strips TCP window scaling (a connection to 1.1.1.1:443, no data), and turns window scaling off
  for the whole device if it does. Jetlink over USB is not affected. Fixed here: stopping Galaxy now ends its remote
  tunnel before waiting for a check in progress, which could otherwise outlast the manager's stop and leave the
  tunnel running.
- **Live-view relay credentials** (7a3b6a20) are fetched from Cloudflare in the background, only when a remote relay
  is set up.

### Tests StarPilot broke, fixed here

- 40 Auto Tune pin tests: StarPilot changed `modeld.py`, `fill_model_msg.py` and `locationd.py`; their pins are
  updated. The pins are read only by an experiment no process starts, so Auto Tune itself is not affected (the Dec 18
  note about 2dba05e0 is corrected).
- 8 AOL panda-memory tests: their test build now takes the panda's new safety-access macros from the panda source.
- 4 Ioniq 6 parser tests: the test car gets the new lamp reader.
- The settings-description inventory (the new WheelBrakeLights text) and the log schema policy (the new
  `safetyRedundancy` fault value): 1 and 8 tests.
- 16 Subaru smoothing tests read `modeld.py`'s action loop line by line; StarPilot's crawl-away turn added a line
  that keeps the previous curvature, which the check now allows.
- 1 Tesla Pre-AP test: EV9 temporary steering added a function-level import on card's path, now in the preimport
  list so it is not read from flash mid-drive.

### Noted for upstream, not changed

- `built_sha256` ignores Jetlink's `ready` flag; models listed from a guessed commit are dropped; the cache decorator
  moved to `drop_comma_copy`.
- The committed `version` and `gitversion.h` do not describe the committed images, which come from three source states.
- After a paired-safety fault, forwarding stops at once but the relay opens only at the next 1 Hz tick.
- The FLM pins and two CI pins (`replay_fixture_cache.py`, `custom_pytest_workloads.json`) are stale in upstream too.
- The Galaxy text calls the Jetlink host a "Jetson".

## Dec 20 (later): routes 39, 3a and 3b (System Lagging, slow climbs, the hard stop) and Codex's 0b90b201 and 70b9b0e7

Owner: "i keep getting a lag error and it wont engage ... braking is significantly harsher (the final brake command
feels like it starts at 4 mph). it wont accelerate like it did ... i had speed set to 50+ and no lead cars or anything
around me but it would only stay under 50 for a bit", then "i want it to drive similar to how it drove the other day,
but with smoother inputs like i had requested".

### System Lagging and "won't engage": card ran out of time on two slow boots

- **What happened.** card (the 100 Hz car loop, alone on core 4) used 97-99.7 % of its core on route 3a segments 16-35
  and all of route 3b, against 77-87 % on routes 38 and 39. When it misses its 10 ms, carState comes less often than
  100 Hz and selfdrived raises System Lagging (no engagement, and an engagement is ended): 5 times on 3a (segment 22)
  and 17 on 3b (segments 20, 22, 23). Every lateral engagement on 3b ended 0.9-1.0 s after it began. No SET/RES was
  pressed on 39 or 3b, so op long was never asked for there; on 3a it engaged twice (4.1 min).
- **Why.** The same code ran on 39 and on 3a/3b. On the 3a and 3b boots the big cores did the same work about 24 %
  slower once warm (the reported clocks were the same; the slowdown grows with temperature, cause not known). About
  two thirds of card's time is StarPilot work (Auto Tune's feedback capture, AOL's transport check, the Sonata CAN
  projection), so there was little headroom to lose. The 271 cruiseMismatch events are normal (every op-long
  engagement has them).
- **Fixed:** card does the same work in less time, with byte-identical outputs.
  - 0b90b201 (Codex): about 5 %.
  - This change: about 8-9 % more (x86 measurement; per 10 ms step 1555 -> 1410 us median over four windows of routes
    3a, 3b, 39 and 32). The classic-long AOL checks are cached on the car's parameters; three per-frame numpy clips
    use a plain-number path that returns the same value (numpy keeps NaN, infinities, signed zeros and numpy types);
    Hyundai flag tests read the flags once; Auto Tune's typed-JSON digest text is built directly (same text, same
    hash); the steering projection is converted once per step instead of twice.
  - Checked identical: every card output (carState, carOutput, sendcan, radarTracks, starpilotCarState with Auto
    Tune's digests, aolIntentWire, the SLC messages) on 8 windows of routes 3a, 3b, 39, 32 and 38, and CarState,
    sends, RadarData and actuators over every CAN frame of routes 3a, 3b, 32 and 38 (1.28 million cycles). Learned
    torque still applies (same evidence hashes). Fuzzed: the clip against numpy (400k), the digest text against the
    original (60k bodies), the cached checks against uncached (3000 parameter changes).
  - Together, roughly 13 % less card time than the Dec 19 code: about 86 % of the core on a 3b-like boot instead of
    99 %, if the device scales like x86. Not measured on the device; a hotter or slower boot can still run short.
- **Not changed:** the AOL lateral re-latch right after a lag (it comes back as soon as carState is on time again, while
  the "System Lagging" alert is still up) is StarPilot's design and its tests require it.

### Acceleration: closer to route 38, and help is let go gradually instead of in one frame

- **Why it was slow.** The Dec 18 hold for a slower car in the next lane (adjacent_gate) capped the help at 0.10 m/s^2
  for every such car within reach, including cars being passed. At 3a 27:34-27:47 (40-50 mph, set 57) the help sat at
  0-0.1 for 13 s while the car drew level with a right-lane car 1-2.5 m/s slower. The Dec 18 ceilings (0.40 + 0.20)
  are a small part.
- **Changed (Sonata Hybrid only):**
  - The next-lane cap is 0.20 instead of 0.10.
  - A car we draw level with in under two seconds no longer holds the help.
  - Help that goes for a reason that is not urgent (the next-lane cap, the end of a steady road, the fast-recovery
    extra, a far lead pulling away or closing slowly) falls at 0.5 m/s^3 instead of in one frame. Every urgent reason
    (a near, braking or fast-closing lead, a cut-in, the model asking to slow, gas or brake, a stop, stale inputs)
    still ends it at once, as before.
  - 70b9b0e7's post-pass recovery is removed: it never acted on routes 32, 38 or 3a (a replay without it is
    frame-identical) and it had a one-frame step. Its rolling lead buffer is kept (on 3a it changes about 70 frames
    by 0.013 m/s^2 at most, slightly gentler; removed on Dec 23).
- **Measured** (closed loop with 0.1 s dead time and a 0.3 s lag, the logged model, radar and owner inputs):

  | | Dec 19 code | Now | Route-38 code |
  |---|---|---|---|
  | Route 38 clear road, share of time 2+ mph under the set speed | 14.2 % | 13.1 % | 9.5 % |
  | Route 32, same | 8.2 % | 7.5 % | 5.6 % |
  | 3a 27:34, 40.5 -> 50 mph | 17.9 s | 15.9 s | 5.8 s |
  | Throttle cuts over 0.25 m/s^2 within 0.25 s, all three routes | 13 | 1 | 15-18 |
  | Route 38's 42 replayed cut-ins: worst braking, shortest time to collision | -1.58, 4.0 s | the same | -2.14 (58:03) |

  The one cut left is a curve ahead blocking all help at once (route 38, about 2:05:00).
- **Why not more.** Most of what route 38 had beyond this is help beside slower next-lane cars, and that is what ran
  0.54 m/s^2 of help into the 58:03 cut-in. The logged cut-ins do not test the cap (the help was 0 when the hold began
  in all but one), so it was checked in a synthetic closed loop where a slower next-lane car moves over:

  | Closest gap or braking | Dec 19 code | Now (0.20) | 0.30 + 15 m floor (rejected) |
  |---|---|---|---|
  | 1 m/s slower, moves over 12 m ahead at about 25 m/s | 7.1 m | 5.6 m | 4.1 m |
  | 0.5 m/s slower, paces 14 m ahead, moves over 6 m ahead | 2.9 m | 2.1 m | 0.2 m |
  | Help already built, 2 m/s slower, moves over 26 m ahead at 30 m/s | -1.5 m/s^2 | -1.7 m/s^2 | -2.0 m/s^2 |

  The 0.30 cap with no hold under 15 m (the first proposal in this round) climbed 3a in 12.2 s and had 11.4 % on route
  38, but gave those cut-ins up. A 0.10 cap gains nothing on these climbs. NEIGHBOR_MAX_BOOST in encouragement.py is
  the one number to change for more or less.
- **Tests:** 40 new or parametrized cases (the draw-level boundary, gentle release and its limits, every urgent reason,
  other cars unchanged, a 12 m planner cut-in after a held neighbor). The tests that asserted the old one-frame drop
  now run with and without the gradual release, and with it off they assert exactly what they did. Other cars and the
  Sonata Hybrid with Converge off replay frame-identical.

### The hard stop at 4 mph

- The only op-long stop on these drives (3a at about 29:42) braked to -2.6 m/s^2 from 8.8 to 4 mph for a stationary
  radar return the car then drove over, while the camera's lead was 14-15 m ahead. Below 4 m/s radard takes any close
  return in the path as the lead. The route-38 code does exactly the same; braking did not change.
- Not changed: a guard that ignores such a return when the camera disagrees would also have ignored a return on 3b
  (segment 17, a right turn) where the driver braked hard for something that may have been real.

### Owner side, routes 39-3b

- The big model never ran: Jetlink logged "gadget up, waiting for the jetson to enumerate" and the laptop never
  appeared, so all three drives used Scarab. JetlinkModel changed from Impala v1.2 to v1.3.
- Settings changed since route 38: personality Relaxed -> Standard, Coast Downhills on -> off, Faster Lead Takeoff
  off -> on, Lead Approach Buffer off -> on, SLC priority 3 Off -> Dashboard. Nothing in the code writes these.

### After the update

- The comma flashes the new panda firmware at the next start.
- Like every update that changes steering code, this one changes the source revision Auto Tune records with a drive.
  Not checked on the device: whether values Auto Tune saved under the previous software are still applied after it
  (a pending wander trial from the previous software is rolled back by design).
- What to look at after the first drives: no `safetyRedundancy` fault in pandaStates; `interruptLoad` well under 70 %;
  `totalRxLostCnt` still 0; card's CPU in procLog (it was 77-87 % on route 39 and 97-99.7 % on 3a and 3b); no
  selfdrivedLagging events. If System Lagging comes back on a warm day, the device's temperature at the time is the
  next thing to look at.
- For the big model, the laptop has to be connected and Jetlink running before the drive (on 39-3b it never appeared).

### Checks

On the merged tree with both Dec 20 commits (x86, pytest):
- opendbc safety 8,650 passed (the 2 known MISRA mutation failures); VW, Hyundai, opendbc car and CAN 13,270 passed;
  longitudinal, lateral and controls 4,564 passed; models and Jetlink 647 passed; AOL 15,046 passed; pandad and the
  panda host tests 102 passed; StarPilot car 12,160 passed (2 collection name clashes from running whole folders,
  as before the merge); selfdrive car 645 passed (the 4 known LKAS-long-only failures).
- Galaxy, UI and Auto Tune: 10,443 passed, 6 failed (11 before this update); all are font or render tests that pass
  when run alone. Galaxy's 117 node tests pass.
- locationd, modeld, CI tools and StarPilot tests: 3,615 passed; the 24 failures and 1 error are the ones before this
  update (locationd scenarios, CI artifact and network checks) plus one sandbox git test that passes when run alone.
- Panda firmware: the 44 committed images and bootstubs are byte-identical to the build described above.
- Lint: the changed Python files are clean (parser.py keeps its 2 existing zip warnings).
- Prebuilt receipt and vendor layout checked on the commit.

## Dec 20 (evening): route-38 acceleration back, the next-lane rule removed

Owner: "ignore the cars in the next lane when i switch lanes. that fix or problem should only look out for cars that
have their blinkers on, which aren't trained yet. so it doesnt make sense to input that rule for all cars that are in
the next lane ... i'd rather be driving like route 38 than the stuff we did over the past couple days".

### Changed (Sonata Hybrid with Converge To Set Speed only)

- **The next-lane rule is gone.** `starpilot/longitudinal/adjacent_gate.py` (Dec 18) held Converge's help at 0.10 m/s^2
  (0.20 since earlier today) while any slower car was ahead in either next lane. The radar cannot tell which of those
  cars will move over, and the model does not read turn signals, so it held for every one of them. The module, its
  wiring in the planner and plannerd's `radarTracks` subscription for this car are removed. `NEIGHBOR_MAX_BOOST` no
  longer exists.
- **Help ceilings are route 38's again:** 0.6 m/s^2, plus 0.4 extra far under the set speed (built at 0.35 m/s^3).
  These are every car's values (Dec 18 had lowered them to 0.40 + 0.20, the extra built at 0.20 m/s^3). The Sonata's earlier, firmer onset from
  before route 38 is unchanged.
- **Kept from the last few days:**
  - help that goes for a reason that is not urgent is let go at 0.5 m/s^3 instead of in one frame (earlier today);
  - Codex's ramps (no jump after a set-speed tap or when a lead pulls away);
  - the Dec 18 curve change, which slows less for gentle curves;
  - Codex's rolling lead buffer (it changes about 70 frames on 3a, by 0.013 m/s^2 at most; removed on Dec 23).

### Measured

Closed loop with 0.1 s dead time and a 0.3 s lag, on the logged model, radar and owner inputs. All three versions were
replayed with the same script on the same frames.

| | Route-38 code (e1da7ae6) | Dec 20 release (d65605f2) | Now |
| --- | --- | --- | --- |
| Route 38 clear road, share of time 2+ mph under the set speed | 8.9 % | 13.1 % | 8.9 % |
| Route 32, same | 5.6 % | 7.5 % | 5.6 % |
| 3a 27:34, 40.5 -> 50 mph | 5.9 s | 15.9 s | 5.8 s |
| Clear-road peak request | 1.00 m/s^2 | 0.66 m/s^2 | 1.00 m/s^2 |
| Throttle cuts over 0.25 m/s^2 within 0.25 s, all three routes | 18 (largest 0.74) | 1 (0.32) | 4 (0.47) |
| Speed up then brake within 5 s, route 38 | 1.8/h | 0.9/h | 1.8/h |
| Route 38's 42 replayed cut-ins: worst braking, shortest time to collision | -2.14 m/s^2, 4.0 s | -1.58, 4.0 s | -2.15, 4.0 s |

- **Acceleration.** It accelerates like the route-38 code. It is smoother where the help ends: the 4 throttle cuts
  left are each for an urgent reason or the car reaching its set speed:
  - a far lead starting to brake;
  - a second lead;
  - all help blocked;
  - the cruise law at the set speed.
- **Cut-ins.** Each of route 38's 42 cut-ins is answered as the route-38 code answered it. The worst is 58:03: 0.54
  m/s^2 of help toward a slower right-lane car that then moved over 26 m ahead, followed by -2.15 m/s^2.
  - Six synthetic cases, where a slower next-lane car moves over in front, give exactly the route-38 code's numbers.
  - In the hardest case, a car doing 47 mph moves over 12 m ahead while we close in toward a 69 mph set speed. The
    hold had kept a 4.1 m gap in one of the two timings tried; in the other, the gap closed completely even with it.
    Without the hold the car arrives about 8 m/s faster and the simulated gap closes in both, as with the route-38
    code. A car moving over that close and that much slower needs the driver either way.
  - A car that moves over still ends the help in its first frame.

### The hard stop at 4 mph and the System Lagging error

- **Not changed: the hard stop at 4 mph** (3a at about 29:42, a stationary radar return the car then drove over).
  Below 4 m/s radard takes any close return in the path as the lead. That is upstream openpilot's low-speed rule,
  the same on route 38. Ignoring such returns when the camera disagrees would also ignore something real that the
  camera's lead model does not see, such as a pedestrian, a post or debris. The one other case on these drives (3b
  segment 17, a right turn, the driver braking hard) may have been real.
- **The panda firmware did not cause System Lagging.**
  - Routes 39, 3a and 3b ran the same software (dd25b9b0) and so the same panda firmware, and 39 never lagged.
  - The lag was card on the comma missing its 10 ms deadline, not the panda, which is a separate chip.
  - Today's card speedups are in d65605f2. The firmware stays as it is.

### Checks

On the tree with this change (x86, pytest):
- longitudinal, lateral and controls 4,533 passed. That is 31 fewer than before: the next-lane tests were removed.
- These were rewritten without the next-lane rule:
  - the gradual-release tests;
  - the planner cut-in tests (help at its ceiling, then a car moves over 26 m or 12 m ahead: the help is gone in the
    first frame and the plan brakes within half a second).
- Two of Codex's extra-step tests were calibrated to the lower ceilings:
  - the ceiling-release test runs 0.9 s longer, so the larger help has time to climb back to 0.8;
  - under 1 m of radar noise on a far lead, the help averages 0.02 m/s^2 higher with the release (0.008 lower without
    it). Its largest frame-to-frame step is 0.05 m/s^2, against 0.16 without the release.
- Lint: the changed files are clean.
- Prebuilt receipt and vendor layout checked on the commit.

## Dec 20 (evening): Codex's 42dfd16d (recording cleanup, Galaxy drive history)

Checked and kept, with one fix to the cleanup.

### Recording cleanup: the drive being recorded is deleted last, not never

- **The problem Codex found is real.**
  - The comma boots with its clock at 2026-10-15 and corrects it only when GPS locks: during segment 8 on 3a,
    segment 1 on 39, segment 0 on 38.
  - Storage sat at the 10 % cleanup threshold through all of 38, 3a and 3b, so cleanup runs all through a drive.
  - It deletes the oldest drive first, and before the clock is corrected the drive being recorded looks two months
    old. So cleanup deleted its first minutes:
    - comma's server has no file at all (not even qlogs) for 3a segments 0-6, or for segment 0 of 39 and 3b;
    - on 3a the clock was corrected early in segment 8; from then on the drive counted as the newest.
- **Codex's change** protected every segment of the drive being recorded (`CurrentRoute`, or any segment with a
  lock file) from cleanup entirely.
- **Fixed here** (`system/loggerd/deleter.py`). Never deleting it means that once nothing else is left, the disk fills
  during the drive; upstream deletes oldest-first to prevent exactly that. The drive being recorded now goes last:
  - after every other drive, bookmark and boot or crash log;
  - then its oldest closed minutes, as upstream;
  - its open minute (lock file) never.
- **Tests:** Codex's three tests are rewritten to that order, plus one for his 1 s back-off when nothing can be
  deleted. Codex's version fails the two "last" tests and the version before it fails all four. Stale lock files are
  cleared at every boot (uploader), so a crash cannot leave a drive marked as recording.

### Galaxy drive history: kept as Codex wrote it

- Every drive on this comma has that clock jump, and Galaxy's dashboard rejected them all ("Conflicting logged wall
  clocks"); drives missing their first minutes were rejected too.
- Codex allows one clock jump when sustained GPS agrees, only for the dashboard. Those drives are not used for
  longitudinal Auto Tune data, and receipts are unchanged.
- Run on copies of the qlogs of 39, 3a and 3b:

  | Route | Before | Now |
  | --- | --- | --- |
  | 39 | rejected | partial, starts 22:36 UTC |
  | 3a | rejected | partial, starts 23:38 UTC (7 minutes in), 256 s engaged |
  | 3b | rejected | partial, starts 02:05 UTC |

- Footage starts at the first saved segment, with "try the other road camera" and "next saved segment" buttons.

### Correction to the earlier checks

`test_borrowed_authority` was not a render test that passes when run alone, as reported above. Its stand-in for the
UI layout lacked `controller_button_actions`, added on Dec 18. The real layout has it, and Codex's commit updates the
stand-in. The UI tests that do crash here (`test_dinish_speed`, `test_layout_widget_art`) crash at random in this
container's virtual display: one of them crashed in 4 of 6 runs before this commit and 3 of 6 after.

### Checks

On the tree with both commits (x86, pytest):
- loggerd 74 passed. The one failure needs the C++ `test_model_metadata` binary, which this x86 tree does not build;
  it fails the same without these commits.
- Galaxy, UI and FLM 10,411 passed. The 14 failures are the render tests above.
- Galaxy's node test passes.
- Lint clean; prebuilt receipt and vendor layout checked on the commit.

## Dec 20 (night): Codex's da6ea3fe and 8f7881e6 (cut-ins, refused uploads)

Codex added three things. Two are kept, with changes to one of them; the third is cut down to the part the owner
asked for.

### Next-lane cars: only a car that moves over counts

(Removed on Dec 22 with `merge_risk.py`: no rule for next-lane cars is left.)

Codex's `starpilot/longitudinal/merge_risk.py` reduced Converge's extra help (never the model's own request) for
either of two reasons:
- a next-lane car moving toward our lane;
- closing quickly on any slower next-lane car, even one that stays in its lane: faster than 2.25 m/s, or 11 % of our
  speed if that is more.

The second reason is the rule for every slower next-lane car that the owner asked to remove on Dec 20 ("it doesnt
make sense to input that rule for all cars that are in the next lane"). **Removed.**

The first stays. It needs the car to move at least 0.3 m toward us within half a second, both in the radar's own
frame and relative to the model's path. A car that has its blinker on and starts over does exactly that. **Changed:**
Codex's version also ran while the owner changed lanes. It is now off while either blinker is on or the model reports
a lane change, and for 2 s after ("ignore the cars in the next lane when i switch lanes").

Replayed as on Dec 20 (closed loop, same frames, same script):

| | Route-38 code | Before these commits | Codex's version | Now |
| --- | --- | --- | --- | --- |
| Route 38 clear road, time 2+ mph under the set speed | 8.86 % | 8.91 % | 10.1 % | 8.93 % |
| Route 38 climbs that reach the set speed | 2 of 2 | 2 of 2 | 1 of 2 | 2 of 2 |
| Route 38, help taken away by the new rule | none | none | 9.4 m/s per hour | 0.3 m/s per hour |
| Route 38's 42 cut-ins: worst braking, shortest time to collision | -2.14 m/s^2, 3.95 s | -2.15, 3.95 s | -2.14, 3.95 s | -2.15, 3.95 s |

Routes 32 and 3a: all four versions are the same, except that route 32's two climbs averaged 0.3 s longer with
Codex's version.

- **What the removed reason did.** About 3 minutes into route 38: 62.5 mph, set speed 67 mph, passing a car in the
  next lane that was 8 mph slower. Codex's version cut the help from 0.6 to 0 m/s^2 for about 5 s and stayed about
  3 mph under, while the route-38 code was already within 1 mph of the set speed. It did not help any real cut-in: worst braking and
  time to collision are unchanged.
- **What stays.** Of the 46 cut-ins on 38, 32 and 3a, the remaining rule noticed 6 in the 4 s before the car moved
  in. None of the 6 had help running, so nothing changed. Its false alarms are radar jitter on cars being passed:
  in 1.3 engaged hours, 3 took away help, at most 0.16 m/s^2 for under 2.5 s.
- **Limit.** Sideways movement slower than about 0.8 m/s does not register.
- **Synthetic cases.** The six where a slower next-lane car moves over give the route-38 code's numbers exactly.
  Codex's version kept a 3.0 m gap in one of them where the route-38 code and this version close it: the 47 mph car
  that moves over 12 m ahead with the earlier timing. That car sat in its lane until it moved, so only the removed
  reason could act on it. That is the trade the owner chose when the blanket rule came out on Dec 20.

### Firmer braking after a collision warning: kept

(Since Dec 22 in `lead_transition.py`.)

`LeadTransition` acts only after the planner itself has raised a forward collision warning. That needs a new lead
that radar and camera agree on, in our path, close and closing fast, with no pedal or blinker. Then, for half a
second, the MPC's penalty on changing acceleration drops to 0.6 of normal. It needs experimental mode.

- Every command up to the warning is the same as without it.
- After the warning it brakes harder. When a car cuts in 28 m ahead, 16 mph slower, at 45 mph: -3.34 instead of
  -3.27 m/s^2, and the closest gap is 1.4 m instead of 0.9 m.
- Cut-ins 20 to 24 m ahead and 18 to 22 mph slower brake harder too (down to -3.5 m/s^2), but in this simulation the
  gap closes either way (see the note below).
- It never acted on routes 38, 32 or 3a: none of them raised a warning while moving.

**Noticed while checking it (not changed):**
- Codex's own simulations have a car cut in 28 to 32 m ahead, 6 to 9 m/s slower, while the test's model keeps
  asking for +0.05 m/s^2.
- In them the planner's braking builds up too slowly and the gap closes. That happens with Converge on or off,
  before and after these commits.
- Codex's removed reason had made those tests pass by holding the help back before any car moved.
- The real model sees a car moving over, which the test's model does not, and every real cut-in on these drives was
  answered. Those tests now use a car that moves over (and a lead at the set speed for the warning tests).

### Refused uploads: kept, with retries limited

- **Before.** A file the server refused with 401 or 403 was marked as uploaded and never sent. That is upstream
  behavior. A 204 reply counted as a failure.
- **Codex's change.** The file stays pending and is retried with a fresh link and token, and 204 is a success.
- **Fixed here.** A file the server kept refusing was sent in full again every 30 s while other files uploaded, or
  every 2 to 4 minutes otherwise, with no end. Each refusal now doubles that file's wait, from 30 s up to 30 minutes,
  and the file is not sent before then. The waits start over at each boot.
- **Unknown:** whether this comma has had refused uploads. The uploader's messages are not in the drive logs.

### Checks

On the tree with these commits and the changes above (x86, pytest):
- Longitudinal, lateral and controls: 4,612 passed (Codex's 79 cut-in tests included).
- Loggerd: 76 passed. The one failure is the C++ `test_model_metadata` binary, which this x86 tree does not build, as
  before.
- Rewritten tests:
  - a slower car that stays in its lane gives the same commands as an empty lane (six cases);
  - a car that moves over before cutting in leaves more room;
  - our own blinker or lane change: the same car moving over is ignored, then counts again 2 s later;
  - a file the server keeps refusing waits 30 s, 60 s and so on up to 30 minutes, and is not sent before then.
- Against Codex's version, 10 of the new cut-in tests and both upload tests fail.
- Lint: the changed files are clean.
- Prebuilt receipt and vendor layout checked on the commit.

## Dec 21: routes 3d, 42 and 43 (early braking for far cars, a car that never came over, the dash speed, wobble)

Routes 0000003d (165 min, 66 min with openpilot longitudinal, big model to 101:22 and then the small model), 00000042
(38 min, 5 min longitudinal) and 00000043 (32 min, none: SET was never pressed), all on 24bea4db. The routes were
analysed first without the owner's notes. The findings are compared with the owner's notes at the end.

### Found

- **Early braking for a slower car far ahead.** At 70-80 mph, approaching a car 60-120 m ahead and 5-15 mph slower,
  the plan braked at once at two to three times the steady deceleration that brings the car to its following gap at
  that car's speed. Examples (time into route 3d):
  - 67:56: -0.93 m/s^2 for a car 109 m ahead and 15 mph slower, where about -0.4 would have done;
  - 77:08: -1.15 for a car 101 m ahead and 15 mph slower;
  - 119:04: -0.98.
  The driver pressed the gas after the first two. The deceleration profile (Eco, 0.6 m/s^2, the default) is off
  whenever any slower car is ahead (`slc_coast.braking_lead_relevant`), so with a car in view only the plan decided.
  This code is the same as route 38's.
- **Route 42, 13:43-14:03.** The car held 66 mph with the set speed at 77 for 20 s on a long, gentle left bend. The
  model asked for -0.05 m/s^2 while the plan allowed +0.5. Camera and radar agreed on a car in our lane 65-95 m ahead,
  itself doing 61-68 mph. Converge's help behind a car waits for a straight (0.8 m/s^2 of lateral acceleration, also
  over the model's forecast), so it never came. The driver pressed the gas at 14:03. Nothing in openpilot reads other
  cars' turn signals.
- **The set speed is held exactly; the dash reads over.** True speed 78.3 mph at a set 78. The cluster, which the
  comma also shows, read 80 at 78 and 59 at 57: about 2.2 % over. Stock openpilot holds the true speed too.
- **Lane changes.** At 67:50 it braked -0.78 m/s^2 during a lane change for the car in the lane it was leaving.
  "Close lane-change gap" is off (`LaneChangePreferences` is empty).
- **Pumping, 130:52-131:02 (not changed).** Converge's help pushed +0.6 to +0.84 toward a car pulling away, overshot
  that car's speed (71.9 against 69.5 mph), then the plan braked -0.82 when that car slowed at a 2.2 s gap. The
  driver pressed the gas at 131:04. This is route 38's code.
- **57:14 was real.** A car ahead dropped from 45 to 30 mph; -2.3 m/s^2, then the driver braked.
- **No phantom braking with longitudinal engaged.** Every frame under -0.25 m/s^2 with no slower car ahead was
  checked. Only 107:17 (over the set speed, the cruise law) and 68:33 (-0.47 right after the gas was released, the
  plan restarting from the car's acceleration, as upstream) remain.
- **Steering (not changed):**
  - The car rides left of centre: a median of 22 cm in the middle lanes of the highway.
  - The driver pushed right against the controller 42 times (59 s in all), mostly at 71:08-74:49 and 95:12-95:33.
  - Lane Centering is off.
  - On straights the response near centre lags 0.56-0.65 s (about 0.3 s in curves), a slow ping-pong of 5-7 cm.
  - The big model's request has 2.5 times the small model's 0.5-2 Hz jitter (0.038 against 0.015 m/s^2), in bursts
    at 62:12, 63:26, 69:07, 79:07 and 83:23.
- **Calibration reset (route 42).** It wiped the learned values: lateral acceleration factor 2.5 to 2.9, offset to 0,
  delay 0.285 to 0.338 s. Wobble on the same model was the same before and after. Route 42 ran on the small model
  only, which has the smaller jitter.
- **Jetlink.** At 101:22 on route 3d a frame send failed, and the laptop never attached again ("no jetson attached
  within 45s", over and over on 3d, 42 and 43). The comma kept retrying, so the laptop or its USB link had stopped.

### Changed

- **Far cars (`starpilot/longitudinal/far_lead_approach.py`, Sonata Hybrid with radar and openpilot longitudinal).** (Removed on
  Dec 23 with everything else in that file, see "Gas and brake, one version" at the end. The numbers below are of that time.)
  - The plan's braking for a slower car far ahead is limited to 1.3 times the steady deceleration that brings the car
    to its following gap at that car's speed.
  - It applies only while the approach is unhurried: a radar-confirmed car at least 6 s and 10 m (beyond the gap)
    away, and not braking. A car slowing a little counts at the speed it is heading for.
  - It fades in over the next 2 s and 10 m and as that car brakes from -0.5 to -1.0 m/s^2. It comes and goes at
    1.5 m/s^3.
  - It is gone at once when the car is 4 s away or a car ahead brakes at -1 m/s^2 or harder, and nothing is eased for
    3 s after that. Route 3d 57:14 is answered exactly as before.
  - Only the plan's request is eased; it never adds acceleration. The cruise, the model and every later limit still
    apply.
- **The 5-second rule (`encouragement.py`, Sonata Hybrid with Converge).** Once the model has held the car 5+ mph
  under the set speed for 5 s, help may come on bends up to 1.15 m/s^2 too (as on a clear road). Every car ahead has
  to be:
  - at least 15 m beyond the following gap;
  - not braking;
  - not closing in faster than 15 s to reach it.
  The plan must also allow 0.2 m/s^2 more than the model asks. The help never passes the speed of the car ahead or
  any ceiling, and anything that stops the help starts the 5 s over.
- **Dash speed (`starpilot/car/tesla/dash_speed.py`).** The Tesla learning is turned on for the Sonata Hybrid. It
  learns how far the cluster reads over at each speed (in 4 m/s bands, after 30 s of steady driving in a band, kept in
  `/data/starpilot/tesla_dash_speed.json`), and holds the true speed at which the dash shows the set speed. That is at
  most 3 % + 1 mph under the set speed. Until a band has been learned it uses this car's measured line
  (dash = 1.0263 x true - 0.41 mph; since Dec 22).
- **Tests never read or write the car's dash-speed file** unless they name one. Closed-loop replays had written a
  learned Sonata file that changed a planner test.

### Measured

Closed loop (0.1 s dead time, 0.3 s lag) on the logged model, radar and owner inputs, with the dash-speed match left
out so the rest can be compared with the pushed code:

| | Pushed (24bea4db) | Now |
| --- | --- | --- |
| Route 3d 67:56 / 77:08 / 119:04, hardest braking | -0.95 / -1.13 / -0.98 | -0.57 / -0.76 / -0.68 |
| Route 3d, braking under -0.5 m/s^2 for a slower car 60 m+ ahead | 50.3 s | 39.0 s |
| Route 3d, approaches that brake under -0.6 | 20 of 34 | 16 of 29 |
| Route 3d 57:14 (a real slowdown), hardest braking | -2.34 | -2.35 |
| Route 38, braking under -0.5 for a slower car 60 m+ ahead | 9.7 s (hardest -1.01) | 3.8 s (-0.63) |
| Route 38 clear road, time 2+ mph under the set speed | 8.93 % | 8.75 % |
| Route 38's 42 cut-ins: worst braking, shortest time to collision | -2.15 m/s^2, 3.95 s | -2.15, 3.95 s |
| Route 42 13:40-14:02, speed reached | 68.2 mph | 70.0 mph |
| Collision warnings on 3d, 38, 32 and 3a | 0 | 0 |

- Routes 32 and 3a: unchanged apart from route 32's two cut-ins, answered at -0.20 instead of -0.18 m/s^2.
- **Still braking firmly:** approaches where the car ahead itself braked hard (85:54, 126:37, 128:18, 130:30) and cars
  already near the following gap (87:01). These keep the plan's answer on purpose.
- **Trade-off.** At 121:19 a car moved in 49 m ahead just after a softened approach. The car was 2 mph faster and 5 m
  nearer than before, and braked -0.83 instead of -0.54 m/s^2.
- **Route 42.** The car ahead was itself doing 61-68 mph, so the 5-second rule added about 2 mph there. It helped at
  13:42-13:43 and 13:58-14:00.
- **With the dash-speed match**, the replay learned the cluster's over-read within a few minutes and held 75.9 mph at
  a set 78 (126:30-126:52). That is where the cluster shows 78.

### Not changed

- **Pumping behind a car that pulls away and slows again** (130:52). Converge's help is route 38's.
- **Steering:**
  - Big-model request smoothing: Nov 30 found that smoothing added highway ping-pong.
  - Lane centering: a Galaxy toggle, off.
  - Both are worth an opt-in try.

### Checks

On the tree with this change (x86, pytest):
- Controls, controllers, longitudinal, lateral and the dash-speed tests: 7,821 passed, 1 skipped.
- New tests:
  - the far-car easing (where it applies, every case where it does not, the 3 s after hard braking, how fast it comes
    and goes, never adding acceleration, a new drive);
  - the 5-second rule (it waits 5 s, nine cases where it must not help, an interruption starts it over, and on a
    straight it changes nothing);
  - the Sonata dash speed (on only with openpilot longitudinal; a set 78 is held at 76.0-76.6 mph true);
  - a test that names no file never touches the car's file.
- Lint: the changed files are clean.
- Prebuilt receipt and vendor layout checked on the commit.

## Dec 21 (later): Codex's review of routes 3d and 42, the distance button and the set speed

Codex's commits after d62d5db2 (to 84e930e6) were reviewed and replayed:
- upstream merges through 1d62d256;
- `bc193a55` and `e764639d` (far cars, Converge, gas release);
- three FLM commits;
- the Safe Mode description;
- two panda firmware rebuilds.

### Far cars: Codex's version eased only half, and a radar flicker undid it

**Removed on Dec 23: nothing eases the plan's braking for a car ahead any more, see "Gas and brake, one version" at the end.**

- **Codex's version (`far_lead_approach.py`):**
  - eased only halfway to the steady floor;
  - came in and went at half the rate;
  - dropped the easing at once whenever:
    - the set of lead tracks changed in any way;
    - any lead was not closing;
    - the blinker was on.
- **Route 38 (r38b +631 s).** A second lead appeared on the same radar track just as the approach began. A frame later
  the radar swapped the nearest car's track for one frame (to a car 127 m ahead) and back. Each drop asked for
  -0.99 m/s^2 for 0.2 s where -0.6 was enough. Codex's version undid route 38's far-car fix entirely: 9.8 s of
  braking under -0.5 for a slower car 60 m+ ahead (hardest -1.01), the same as before the fix.
- **Now:**
  - Codex's guards are kept, and they drop the easing at once:
    - fresh radar, model and car state;
    - no radar fault;
    - radar track IDs on every lead;
    - no model stop;
    - a moving lead (4.5 m/s+);
    - hard braking seen even while something else blocks the easing.
  - Codex's clamp is kept: the result is never above the current floor.
  - Easing can build at 1.5 m/s³ up to the current weighted allowance. It falls immediately when that allowance
    shrinks. With no closing lead or no eligible room, the planner keeps its entire braking request.
  - A lead that is not closing sets no floor but still counts if it is slowing. At least one closing lead is needed
    to ease.
  - **New radar tracks.** The nearest lead and every lead that limits braking relief need a second of valid radar
    observations before easing can grow. Either slot can supply the nearest car. Faults and stale samples reset
    confirmation. A confirmed track can briefly disappear from a slot and return within a second on a healthy stream.
  - **Blinker or lane change.** Existing easing can continue within the current allowance. The car being approached is usually the car being
    passed: dropping the easing braked harder for it just as the driver signalled to pass.
- **Kept from Codex:**
  - Converge builds its help more slowly on a steady road (0.32 and 0.28 m/s^3 instead of 0.4 and 0.35).
  - Behind a car, the help fades from 1.8 m/s under that car's speed.
  - AccelBoost's remembered gas preference fades out under 0.5 m/s^2 of model demand. It was at most 0.05 on these
    routes.
  - The 0.5 s coast limit after the gas is released on a clear road.

Closed loop, no dash-speed match:

| | d62d5db2 + upstream | Codex (84e930e6) | Now |
| --- | --- | --- | --- |
| Route 3d 67:56 mean / 77:08 / 119:04 hardest braking | -0.41 / -0.76 / -0.69 | -0.48 / -0.92 / -0.80 | -0.41 / -0.76 / -0.69 |
| Route 3d 130:45-131:06 hardest braking (pumping) | -0.67 | -0.67 | -0.57 |
| Route 3d, braking under -0.5 for a slower car 60 m+ ahead | 39.0 s | 45.3 s | 41.0 s |
| Route 3d, far approaches braking under -0.6 | 16 of 29 | 17 of 30 | 15 of 29 |
| Route 3d 57:14 (a real slowdown) | -2.35 | -2.33 | -2.33 |
| Route 38 +631 s far car | -0.63 | -0.99 | -0.62 |
| Route 38, braking under -0.5 for a slower car 60 m+ ahead | 3.8 s | 9.8 s | 5.0 s |
| Route 38 clear road, 2+ mph under the set speed; climb | 8.78 %; 8.38 s | 9.27 %; 8.6 s | 9.21 %; 8.6 s |
| Route 38's 42 cut-ins: worst braking, shortest TTC | -2.15, 3.95 s | -2.13, 3.95 s | -2.13, 3.95 s |
| Route 42 13:40-14:06: lowest request, end speed, gap | -0.27, 70.0 mph, 62.6 m | -0.06, 70.3, 68.0 | -0.06, 70.3, 68.0 |
| Collision warnings (3d, 38, 32, 3a) | 0 | 0 | 0 |

- The extra 1.2 s on route 38 is +4399 s. There a car 84 m ahead and 19 mph slower was met earlier and gentler:
  -1.01 m/s^2 at 84 m, then a peak of -1.47 instead of -1.68.
- Routes 32 and 3a match Codex's.

### The set speed with alpha longitudinal only

- **Stock longitudinal:** the car's own cruise holds the speed the cluster shows.
- **openpilot longitudinal:** holds the true speed, so the cluster reads about 2.2 % over (80 at a true 78). Stock
  openpilot does this too.
- The dash-speed match (`dash_speed.py`, unchanged by Codex) applies only with openpilot longitudinal. It starts
  from this car's measured over-read, refines it in each 4 m/s band while driving, and holds the true speed at which the
  cluster shows the set speed. SET stores the number on the dash, so the car keeps its speed (since Dec 22). Stock
  longitudinal is not touched.

### Personalities and the distance button

- **The plan follows the selected personality.** The MPC's following time comes from it: Aggressive 1.25 s, Standard
  1.45, Relaxed 1.75, or a custom profile's own time. Converge's 5-second rule reads the same value
  (`mpc.params[0, 4]`).
- **The distance button steps those three personalities**, as in openpilot and StarPilot (`selfdrived.py`,
  `(personality - 1) % 3`): Relaxed, Standard, Aggressive, Relaxed. The car's own cruise has four gaps, so with stock
  longitudinal there are four settings and with openpilot longitudinal three.
- **A fourth step, Traffic, was on the button for one day and is gone again** (Dec 21 to 22, never driven). Traffic is a
  mode, not a personality, and the owner asked for the button to match openpilot and StarPilot. The UI files are
  StarPilot's again, byte for byte.

### Traffic Mode

- **Turning it on and off:**
  - Hold the wheel's distance button for 2.5 s. Hold it again to turn it off. This is StarPilot's default
    (`VeryLongDistanceButtonControl` = 6) and needs no setup.
  - Or give it a tap zone: in Galaxy, Quick Select, choose "Traffic Mode" for the left, middle or right third of the
    comma 4's driving screen. No zone is set on this car yet.
  - It needs openpilot engaged and controlling gas and brake.
- **Other presses:** a tap only steps the personality, a hold shorter than 2.5 s does nothing. With Traffic on, a tap
  changes the saved personality and the bars on the dash, and Traffic stays on. The dash never shows Traffic; only the
  comma's screen does.
- **It lasts** until it is held off or the drive ends. After a disengage the screen shows it as paused, and it resumes
  with openpilot.
- **When to use it:** stop-and-go traffic, where a normal gap invites cut-ins. Leave it off on open roads: it follows as
  closely as Aggressive or closer, and speeds up gently (50 to 70 mph takes about 27 s, against about 12 s in the others).
- **What it changes** (Custom Personalities off, as on this car; `profile_runtime.resolve`):
  - Following time: 0.75 s near a stop, rising evenly to Aggressive's 1.25 s at 56 mph (25 m/s) and above.
  - Response: the same quick jerk weighting as Aggressive (0.5). Standard and Relaxed use 1.0.
  - Acceleration ceiling (`A_CRUISE_MAX_VALS_TRAFFIC_ALL`): 1.10 m/s² from a stop, 0.67 at 22 mph, 0.34 at 56 mph, on
    top of every other limit. The other three have no such ceiling on this car: with Faster Lead Takeoff on, the code
    allows 3.5 m/s², and on a clear road they ask for about 1.0.
  - Slowing for a lower set speed: up to 0.60 m/s² in all four settings on a clear road or with the car ahead more than
    about 2 s away; with a closer car 0.50, and 0.42 in Traffic. The limits on braking for cars are the same.
  - Off while Traffic is on: the takeoff helper, the gas-pedal handoff, the personality acceleration boost, the downhill
    set-speed hold (off in this car's settings anyway), and Enhanced Stops unless it is already stopping the car. The
    model can still stop for lights and signs by itself. The clear-road boost stays on, even with Converge off, at no
    more than 100 % on this car (StarPilot ships 200 %).
- **Tests:** `controllers/tests/test_sonata_distance_button.py` presses the button on the Sonata Hybrid: taps step three
  personalities and never touch Traffic, a short hold does nothing, a 2.5 s hold toggles Traffic once and leaves the
  personality alone.

### Checks

- **Panda firmware.** Every committed image was rebuilt from Codex's merged sources (paired safety included) and
  matches byte for byte: F4, H7 (the comma 4's internal panda), body and every variant. The Sonata's safety
  (`hyundai.h`) is unchanged. The new main-button engage policy is CAN FD only.
- **FLM:**
  - Overlapping lane and yaw conflicts are now vetoes.
  - Auto Learn counts only the last eight recordings.
  - Wander trials are qualified in the speed band of the repeated motion.
  - None of them changes driving. They change which offroad suggestions are offered.

## Dec 22: the weave and the stepped wheel were partly this controller; new road law

**The owner was right.** The owner reported wander or ping-pong seven times from Dec 2 on. The answer here was "the model's
path, not the controller" (Dec 5, 16, 18, 21). That was wrong in part. Those checks compared the car with the model's
request, but the request already contains the model's reaction to the car's own late answer, so the two always look
alike. The simulator behind the tune had a wheel that hardly stuck (1 % of full torque or none). The real one needs
about 8 % (30-36 of 384 units) before it moves.

### What was wrong

- **Too soft near center.** At 60-80 mph the tune passed on 0.29-0.32 of the normal force for a small correction
  (a 28.8 % center taper that acted twice on the feed-forward, and 8.8 % more on the output). So the wheel waited, then
  jumped, and the car answered the model 0.12-0.18 s later than with openpilot's own controller.
- **The wheel sticks more than others.** Friction while moving is 0.044-0.052 of full torque. The median of 2,158
  one-minute recordings with the same steering firmware is 0.020. It is the same on every drive from Dec 13 to 20.
- **Steps in curves.** In 328 recorded one-way wheel movements above 30 mph, hands off, the wheel stopped at least once in
  77-80 % of the unwinds and 46-61 % of the turn-ins (small and big model). Other owners' cars stop in 51 % and 44 %.

### What changed (`sonata_shaping.py`, `sonata_policy.py`)

Several of these values changed again on Dec 23: see "Dec 23: the steering law at speed" at the end.

- **Above 38 mph the law is openpilot's standard torque law, firmer** (proportional gain 1.6 at 38 mph and 1.0 from
  56 mph, openpilot 0.8 at 67 mph; integral 0.35, openpilot 0.15), blended in from 25 mph: full feed-forward, no center
  tapers, the error taken from the delayed request, no derivative, friction threshold 0.3, request smoothing 0.05 s.
  (Until the evening of Dec 22: gain 1.2 from 56 mph, threshold 0.2, smoothing 0.075 s. The results below were measured with
  those; "Every speed and every road" at the end has the present ones.)
  Below 25 mph those parts are as before.
- **Follow help, from 22 mph** (half at 38 mph, full from 60 mph). Friction compensation in the direction the request is
  moving. It is full once the request has moved 0.14-0.4 m/s^2 one way (by speed), and fades with a time constant of 2 s
  once the request stands still. Together with the normal friction term it never exceeds the car's friction allowance.
- **In bends 3 % of the request is held back** (`SONATA_BEND_EASE`, from 0.2 to 0.6 m/s^2, with the same blend in speed). The
  driving models cut bends to the inside, and the old tune delivered about 95 % of a bend's request on the recorded drives
  (StarPilot's in November 98 %). See "Bends" below. `controlsState.desiredCurvature` stays the model's own request, so in
  bends the measured curvature is a few percent below it on purpose.
- **Why these values.** The first version kept the help until the request turned around, and the car sat 8-13 cm beside
  its line for 20 s and more after a bend. Its smoothing of 0.1 s cost lane-change overshoot; 0.05 s cost part of the gain
  in unwinds. Help below 22 mph brought the wheel closer to a self-sustaining shake at 22-34 mph. An integral of 0.15 let
  slow pushes (road crown, wind) carry the car further: beyond 50 cm from the lane center 5.8 % of the time, 3.3 % with
  0.35 (old tune 2.3 %), at the same weave. A 1 s fade gave 2 cm after bends and more swinging in bad-car cases: not used.

### Results in simulation (not driven yet)

| | custom before | openpilot standard | new | perfect wheel |
| --- | --- | --- | --- | --- |
| Real Scarab network on the owner's recorded roads, six 50 s stretches: weave | 8.0 cm | 6.5 cm | 6.2 cm | 5.6 cm |
| the same: motor activity | 0.18 | 0.48 | 0.23 | - |
| Fast bench on recorded highway, small model: weave | 8.0 cm | 6.9 cm | 6.5 cm | - |
| the same: more than 30 cm from the lane center | 15.9 % | 17.3 % | 14.3 % | - |
| Fast bench, big model, its measured / a softer reaction: weave | 6.3 / 7.1 cm | 5.6 / 6.5 cm | 5.6 / 6.4 cm | - |
| 170 recorded turn-ins and unwinds: stops per turn-in / unwind | 1.21 / 2.14 | 1.09 / 2.03 | 1.14 / 1.78 | - |
| 3,600 cases of an off-nominal car (friction, torque, delay): lasting swings | 744 | 496 | 407 | - |

**Independent checks.** Four separate checks tried to disprove the version just before the last three settings (smoothing
0.05 s, integral 0.15, help from 13 mph). The final settings were then run on the same benches (table above).

- **15 fresh road stretches, real Scarab network:** weave 29 % below the custom tune (lower on all 15) and 10 % below
  openpilot's (lower on 14). The simulated custom tune weaves about 26 % more than the recorded cars did, so expect 10-30 %
  on the road. Largest offset worse on one stretch: a 1.5 m/s^2 left bend at 73 mph, 68 cm against 54.
- **Big model:** a real Impala run over one stretch gave 21 % less weave than the custom tune, and as much as openpilot's.
- **Curves and turns: the steps mostly remain.** Only the unwind gets better (about one stop in six less), and a second way of
  counting shows no gain at all. A wheel that did not stick would still stop about once per turn-in, because the model's
  request itself comes in steps.
- **Stress:** nothing unsafe. A steering with about 30 % less friction than measured would start to rock at 22-34 mph, about
  as early as with the custom tune and earlier than with openpilot's. Lane changes at 50-65 mph overshoot 4-6 cm more than
  with the custom tune.
- **After a bend** the car sits 3-7 cm further to the outside than with openpilot's law for about 6 s.
- **Motor:** 29 % busier than with the custom tune, half as busy as with openpilot's.

### Bends (added the same day, after the first push 812a40779e)

The big-model check found two 48 mph bends (route 38 at 120:12, route 3d at 47:12) where the first pushed version put the
car's body over the inner line. Real Scarab and Impala networks in the loop confirmed it. openpilot's law does nearly the
same there, because the line is the driving model's: whoever follows it better cuts further in.

| largest distance from the lane center, cm | recorded | old tune | openpilot | first push | 3 % held back | 6 % |
| --- | --- | --- | --- | --- | --- | --- |
| Route 38 120:12, Scarab / Impala | 74 | 58 / 62 | 98 / - | 102 / 113 | 89 / 91 | 75 / - |
| Route 3d 47:12, Scarab / Impala | 81 | 65 / 43 | 118 / - | 115 / 97 | 107 / 84 | 94 / - |
| 19 other bends drawn at random, Scarab, mean | 72 | 67 | 70 | 73 | 70 | - |
| the same: seconds with the body over the inner line | 10.0 | 5.7 | 7.8 | 12.7 | 8.7 | - |

- **Not cured:** Scarab with 3 % still crosses the inner line in both picked bends, by up to 19 cm (first push 32, openpilot
  38). No version crossed the outer line in the random bends.
- **Why not 6 %.** It was better in the two bends it was chosen on. In eight random ones it ran wide: 101 cm to the outside in a
  1.9 m/s^2 right bend at 60 mph (first push 56, old tune 63), and the outermost point moved out 11 cm on average.
- **The simulated old tune is too soft in bends.** It delivers 91 %, the real one delivered about 95 % and sat 11-13 cm further
  in. Compare with the recordings, not only with the simulated old tune.
- **Cost of the 3 %:** weave on 15 stretches +1 % (still 26 % below the old tune), lane-change overshoot about +1 cm, no change
  on straights or in the bad-car cases (402 lasting swings against 407).
- **Tried and dropped:** capping how fast the integral grows, and phasing the hold-back in over 1-4 s. Neither made a
  difference.

### The same car on StarPilot's controller (rlogs of Nov 21-29)

Ten drives (14.3 h) on StarPilot's `testing` branch with StarPilot's own torque controller, stock cruise and the same
wheel, against the Dec 14-20 drives with the Sonata controller of that time (small model, hands off, no curve):

| above 56 mph | StarPilot, Nov | Sonata controller, Dec |
| --- | --- | --- |
| Share of a 0.15 Hz request that reaches the car, and its delay | 0.83, 0.65 s | 0.72, 0.77 s |
| Wheel at rest | 27 % of the time | 28 % |
| Unwinds with at least one stop, 30-95 mph | 60 % of 238 | 77 % of 79 |
| Turn-ins with at least one stop | 42 % of 237 | 46 % of 93 |
| Weave on the same road, in the middle lane, 50 s windows (95 % range) | 6.6 cm (6.0-7.2) | 7.5 cm (6.6-8.4) |

- So the old tune really was slower and softer on the road than what the car had before, and it stopped more in unwinds. The
  difference in weave is small and not certain. The sticking wheel was there before.
- **The place in the lane is not the controller's doing.** On the same road the car sat 7 cm left in November and 16 cm left
  in December, but in every drive the car did on average exactly what the model asked (steady gap at most 0.005 m/s^2), and
  the Nov 26 drive sat as far left as December over all its middle-lane highway (13.5 cm both).
- **Which car model to trust for the steps.** The recorded motor commands were fed to both car models. Model A pauses about as
  often as the real wheel (1.1-1.7 against 1.0-1.6 per movement), also in the November drives it was never fitted to.
  Model B stands still about twice as long as the real wheel. Friction 0.7-0.85 and torque 1.1 fit model A slightly better.
- **Steering works with alpha long off.** Steering stayed on for 740 of those minutes with openpilot's gas and brake off,
  and the factory FCA11 messages kept coming on bus 0.

### What it cannot fix

- **Most of the remaining weave is the driving model's.** A perfect wheel would still weave 5.6 cm in the same test.
- **The place in the lane.** Above 69 mph the car sits 18-20 cm left on average (26-28 in the left lane, 2-12 with lanes
  on both sides, 9 to the right in the right lane). The model aims there and no controller changes it. Only Lane Centering
  does.
- **The stiff wheel itself.** An easier wheel (0.6 of the friction) would gain about as much as this change. A workshop
  check of the steering joint, column, gear and tire pressures is worth it.

### Comparing on the road

Settings > Driving > Driving Controls > Steering > Steering & Torque > the steering controller: "Stock Controller" is
openpilot's own. One tap changes it, and it counts from the next time the car is switched on. The Sonata controller keeps its
learned values meanwhile.

### Learned steering values survive the update (`schema_cache.py`)

StarPilot's 4e5b8f2aef removed one field from the saved car record. After an update from the Dec 20 build every learner
then rejected its saved values: wheel offset -3.80 to 0 degrees, steering ratio 14.75 to 15.26, delay 0.338 to 0.30 s,
torque factor 2.58 to 2.90. The one former layout is now accepted for the two records of the last car. The identification
itself is still redone. `test_schema_cache.py` rebuilds that layout and checks its fingerprint, and fails if a later field
ever takes the same place.

## Dec 22 (later): StarPilot testing merged up to 052f4a66 (7.1.5)

40 commits, from c4900078 to 052f4a66. Most are for other cars (Volt ASCM, Ioniq 6, EV6, Prius, Toyota/Lexus, Honda, RAV4).

### What reaches the Sonata Hybrid

- **Converge To Set Speed behind a lead** (e2478d4c). The fast recovery (up to 1.0 instead of 0.6 m/s^2) now needs a clear
  road or a lead that is at least 5 mph faster than the car. Before, a long free gap was enough. Taken over. The car's own
  steady-road gap, rate and settle time stay. Without the fast recovery, help also waits while the car already gains more
  than 0.3 m/s^2, so behind a lead that pulls away slowly it began up to 3 s later. The commit after this merge corrects
  that for this car.
- **Screen.** The torque bar's fill now covers the center dot. The version shows 7.1.5.
- **Galaxy.** Both border animation switches are back, the Widget Stack can be moved and removed, and FLM's suggestions from
  part of a drive are bound to the settings recorded in that drive.
- **Sounds & Alerts.** "Speed Limit Changed Alert" is a new optional chime for limits that need a confirmation. It is off.
- **No effect with the current settings:** the boost ramp for a Boost Strength above 1 (82c5172a), the faster and larger side
  camera view (080b67c4, 62b29694, ad1fb2bc; the side camera preview is off), the repeated steering-loss warning (06a97641;
  only for cars that need 25 mph or more to steer, this one needs 0).
- **CarState is faster** (8f98fc0c, e9fbfd64), with the same values.

### Left out: queue creep

StarPilot's Faster Lead Takeoff can now creep forward in a queue (1721f0b5, a1ab7596). It is switched off for the Sonata
Hybrid in `enhanced_stop_runtime.py`. On route 3d at 8:39, the one recorded queue where it would have acted, it gave a 5 cm
nudge at 0.09 m/s and a second stop, and the real departure came no earlier. To turn it on, remove the fingerprint condition
of `monitor_queue`.

### Conflicts

- `encouragement.py`, `lead_takeoff.py`: the Sonata's rates and gentle launch stay, StarPilot's lead condition and queue
  creep are added around them.
- `hyundai/carstate.py`, `carcontroller.py`, `radar_interface.py`: StarPilot's new form, with this car's parser list for
  openpilot longitudinal and the reset-button pacing.
- FLM offroad files: StarPilot's recorded-settings policy moved into this branch's split files. The receipt for GM's saved
  profiles was regenerated for the merged sources.
- `longitudinal_planner.py`: only the imports.
- **Panda firmware.** StarPilot's images do not contain the coffee-break change (`hyundai_daw.h`), so all 25 images and 17
  bootstubs were rebuilt (`DEV-93dd7ddd-Pf38f504f-DEBUG`, named after the first parent).
  - The build reproduces StarPilot's committed images from its own sources byte for byte, and this branch's H7 image too.
  - Compared with the firmware before the merge, only GM functions changed in the H7 image. The Sonata's safety code is the same.
  - The comma flashes it at the next start.

### After the update

Auto Tune stores the version of the steering code with its saved values, and this merge changes that version. Values saved
before the update may ask for a review before they are used again. This could not be checked from the logs. The live learners
(torque, steering ratio, wheel offset) are not affected.

### Checks

- **The car's own messages:** four recorded minutes of route 3d (7, 8, 118, 119) through card: CAN sent, CarState, car output,
  radar tracks and the StarPilot state are byte-identical before and after the merge (23,998 steps).
- **Stops:** the two recorded engaged standstills (routes 38 and 3d) replay identically with queue creep off.
- **Closed loop, 119 engaged minutes** (routes 3d, 42, 3a, 32 and part of 38), merge alone, before the correction on top: the
  request differs by more than 0.01 m/s^2 for 2.4 minutes in 26 stretches. The largest speed differences are 1.9 mph
  slower and 0.6 mph faster, the car is at most 4.5 m further back, and in the hardest braking of these stretches (-1.9 m/s^2)
  the request is 0.06 m/s^2 weaker. In every replay the first difference is in Converge To Set Speed's boost (e2478d4c).
- **Tests** (x86, pytest):
  - Hyundai car 11,015 passed; Hyundai and GM safety 3,216 passed; selfdrive car, controls, lateral, controllers and audio
    3,260 passed, with the 4 known LKAS-long-only failures.
  - Longitudinal 2,554 passed after `test_lead_release_at_fixed_cruise` was changed to StarPilot's slower recovery behind a
    slower lead.
  - FLM 4,355 passed.
  - UI 3,731 and Galaxy 1,830 passed, some of them only when run again alone. One Galaxy browser test runs into its time
    limit, as before the merge.
  - StarPilot tests without the Ford files 581 passed, 1 skipped.
  - On-device UI, selfdrived and pandad 567 passed, 6 failed (camera speed gates 2, mici projection 4); system 1,286 passed, 3
    failed (headunit 2, USB accessory 1, waiting-time limits). The same 9 fail without the merge.
  - Always-on lateral 15,145 passed; StarPilot car tests for Hyundai 136 passed.
  - Not run to the end: the StarPilot car tests of the other brands, Ford included.
- Prebuilt receipt and vendor layout checked on the commit.
- **Not checked:** nothing ran on a comma. The new `_ribbon.so`, `libparams_c.so` and `libcommon.a` are StarPilot's own arm64
  builds and were not rebuilt here.
## Dec 22 (evening): what was still open, every speed and road, and this car's steering against others

Asked for by the owner: fix what was open, let go of the gas for cars ahead instead of braking early, check every speed from 1 to 90
mph and every kind of road, and compare the steering with other owners' cars. Nothing here has been driven yet.

### Coast first behind slower cars (`starpilot/longitudinal/far_lead_approach.py`)

**Removed again on Dec 23, see "Gas and brake, one version" at the end.**

The owner's wish: let go of the gas for a slower car ahead and keep the brakes for when that is not enough. The Dec 21 version
only acted on far cars that closed slowly. It is replaced by one rule at every distance.

- **The rule.** While the planner (MPC) wants to brake for a lead, the request is held at no less than

      -max(min(coast(v), easy), need, 0.2)
      easy = 1.2 * closing^2 / (2 * room to the wanted gap)
      need = 1.2 * closing^2 / (2 * room to a gap of 0.65 * follow time + 4 m)

  so it is what this car does with both feet off the pedals (measured on the recordings: 0.35 m/s^2 up to 18 mph, 0.42 at 25, 0.53
  at 35, 0.60 from 45 mph on, plus or minus the slope), unless the gap would end below about two thirds of the wanted one. That
  smaller gap is never less than 0.65 s + 4 m, also with a shorter following time (Traffic, "Close lane-change gap").
- **It lets go at once** for a lead that brakes harder than 2 m/s^2, a plan that itself asks for more than 2, an urgent closing
  time (4 s), a collision warning, and a lead that is braking to a stop when stopping behind it needs more than 1.5-2.2 m/s^2. It
  fades out below 6 m/s, for slow or stopped leads and for a new radar track in its first second.
- **There is always room to stop.** Should the car ahead brake at 3.5 m/s^2 from now on, the hardest openpilot may, this car has
  to be able to stop behind it with one second of delay (full effect with 8 m to spare). The first version asked for this only
  behind a car that was already slowing. An independent check showed why that is not enough: a car that holds its speed gives no
  warning (table below). At highway speed the easing therefore ends well before the smaller gap is reached.
- Reacts in both directions with rate limits (1.5 m/s^3 into the ease, 3 out of it), so there is no step in the request.
- The turn-signal guard is gone: a lane change no longer switches it off.
- **Recorded traffic, closed loop, settings as driven** (3d 48 min, 38 33 min with openpilot above 18 mph):

| per 10 min | 3d before | 3d now | 38 before | 38 now |
| --- | --- | --- | --- | --- |
| Real brakings (more than coasting) | 5.79 | 4.34 | 4.83 | 3.92 |
| Seconds of real braking | 12.6 | 8.1 | 12.2 | 10.2 |
| ... for a car more than 60 m away | 3.64 | 2.46 | 0.87 | 0.06 |
| Peaks below -1 / -1.5 / -2 m/s^2 (whole drive) | 12/6/4 | 11/5/4 | 7/3/1 | 6/2/1 |
| Smallest time to collision | 7.5 s | 7.4 s | 4.9 s | 4.9 s |

- Routes 3a and 42 (4 and 5 min above 18 mph) the same way: brakings per 10 min 17.0 to 9.7 and 8.1 to 8.1, seconds of braking 45
  to 36 and 23 to 16. All four routes together, 91 min: 55 to 42 brakings, 132 to 96 s.
- In the city event of route 3d (52:46) the peak is -2.68 instead of -2.43, with the car ahead 26.0 instead of 29.9 m away
  (smallest gap 23.2 instead of 24.5 m).
- **A slower car that holds its speed for 3-9 s and then brakes at 3.5 m/s^2** (576 made-up approaches, 29-78 mph, closing at 7-20
  mph, radard's own lead filter), impacts:

| | plan without easing | before (Dec 21 rule) | first version | now | with 1.15 s | with 1.3 s |
| --- | --- | --- | --- | --- | --- | --- |
| Contacts | 16 | 33 | 108 | 28 | 24 | 18 |
| Sum of the impact speeds, mph | 98 | 260 | 1040 | 160 | 129 | 108 |
| Real brakings in the 91 recorded minutes | - | 55 | 38 | 42 | 46 | 50 |

  Relaxed: 2 contacts at 4 mph at most in all of them except the first version (21). In 7 of the 576 the car now touches at 1-5
  mph where it stopped with 0.3-1.9 m left before, all at 78 mph; in 12 it no longer touches.
- **From normal following** (35-85 mph, the car ahead slows by 0-1.2 m/s^2 for 3-4 s, then brakes to a stop, 252 cases):
  - at 3.5 m/s^2 the result is the same as before in every case: no contact on Relaxed, 4 of 42 on Standard and 7 of 42 on
    Aggressive, all from 65-85 mph;
  - at 5 m/s^2, more than openpilot may brake, most cases end in contact, before and now. Relaxed loses most: from 55 mph at up to
    11 mph where it was 0-6, from 65 at up to 19 where it was up to 16.

  The factory AEB is off with alpha long, so the driver has to brake there, as before.
- A car that leaves the lane no longer drops the easing in one frame. The plan holds its braking for a few frames then, and the
  request jumped from -0.94 to -1.32 m/s^2.

### Turn help keeps the wheel during a brake tap (`starpilot/lateral/sonata_turn_assist.py`, `controlsd.py`)

`ModelTurnAssist` (shared with the Ioniq 6, unchanged) drops a held turn in one 10 ms cycle when the brake or a stop refuses it,
and the motor then drove the wheel back: at route 42 28:09 from 95 to 47 degrees. The Sonata Hybrid now uses a subclass:

- While only the brake or a stop refuses the turn, the request is the least curvature the wheel has had since, for at most 3 m of
  travel (1.5 m for a wheel that a standstill or the driver left turned). Afterwards the turn comes back at 0.1 1/m per second.
- It needs a planned path that still turns to the signalled side (0.01 1/m). A straight path ends the turn, and it does not come
  back after the brake. This and the next rule come from an independent check.
- Hands that turn back a wheel left turned (50 units, a press is 150) end it too. At route 39 30:51 the motor now helps the driver
  unwind again. A held turn does not end that way, because hands also resist the motor in a wanted turn (route 42 28:09).
- Every other ending (signal off, 10 mph, hand-over to the model) fades with a 0.5 s time constant.
- A press of the wheel, a blind-spot warning, the opposite signal, steering off or a model that asks for the other way end it at
  once, as before.
- **Cost:** creeping with the brake held in a turn that the model wants and the driver does not keeps the wheel turned for up to 3
  m.
- Not driven. The replays use the recorded wheel, and the simulated low-speed wheel is rough (16 degrees rms). In that simulation
  a wheel that is still on its way in when the brake comes winds on for a few degrees, never past what the turn asked for.

Looked at and left alone: the push-back against the hand above 30 mph (54 of 384 units, openpilot's own controller 49, no integral
wind-up; yielding by half lets the car move 17 % further), and the saved Auto Tune map switching on and off in bends (at most 0.7
of 384 units, and there is no saved map now).

### Stop signs without a car ahead: no more pulses (`starpilot/longitudinal/enhanced_stop.py`)

The stop-sign request was worked out with the car's measured acceleration, which trails the request by about half a second, so the
request swung. For the Sonata Hybrid it now comes from speed and distance alone: `speed^2 / (2 * (distance - 0.1 s * speed))`
(`StopTune.sign_brake_lag_s`; every other car keeps the old way). The floor (2.6 m/s^2), the build-up (1.8 m/s^3) and the easing
at walking pace are unchanged. Red lights use other code and are not touched.

- Closed loop on the route 38 stop at 137:17: the request turns round 3 times instead of 11, hardest -1.23 instead of -1.37. The
  simulated car itself still changes direction 4 times, peak -1.15 instead of -1.18.
- Stop point: at most 2 cm later in the five recorded stops. In 75 made-up approaches 0.17 m earlier on average; a late, hard stop
  (1.7 m/s^2 needed) can end 0.3 m later, 0.6 m with quicker brakes and a noisy stop point.

### Hard braking for a radar echo below 9 mph: understood, left alone on purpose

Below 4 m/s openpilot takes the nearest radar return within 1 m of the path as a lead, whether or not the camera sees anything
there. At route 3a 29:41 that was metal in the road the car ahead had just driven over: -2.5 m/s^2 for nothing. In 93.6 min of
slow driving 19 such echoes lay on the line the car ahead had just driven; the car then drove over 18, and never reached the last.

- A limit of 2.0 m/s^2 for exactly these echoes takes the worst case from -2.51 to -1.95. If the thing were real and the driving
  model missed it, the car would hit it at up to 2 mph more (4.9 instead of 2.8, 6.4 instead of 5.0).
- A stricter limit that never made a made-up hit clearly worse left the worst case as it was.
- **Decided by the owner on Dec 23: it stays openpilot's own rule.** The capped version is not in this branch.

Also left alone: the last step at the end of the launch ramp (2 steps above 0.2 m/s^2 in 182 min; 16 tests pin today's behaviour),
and a lead that appears during a stop (once in five drives, no effect in the closed loop).

### SET keeps the speed you pressed it at (`cruise.py`, `dash_speed.py`)

Since Dec 21 the plan holds a dash speed, but SET still stored the true speed, so the car slowed 1 to 2 mph after every press. On
the Sonata Hybrid with openpilot longitudinal SET (also with the gas pressed) now stores the whole number on the dash.

- The learner starts from this car's measured line (dash = 1.0263 x true - 0.41 mph, eight drives) instead of from nothing, so the
  first drive neither misses the dash nor steps. Bands with 30 s of their own samples keep them.
- A missing or implausible dash speed stores exactly what was stored before. So do +, - and RESUME, stock cruise and every other
  car.
- The owner's 13 SET presses above 25 mph put through the code: the held speed changed by -1.78 / -1.23 / -0.41 mph (most / median
  / least) before, now by -0.61 / +0.15 / +0.94. What is left is the dash rounding to whole km/h and then to whole mph.

### Lane-change gap before the approach buffer (`lane_change_gap.py`, `lead_approach.py`)

With both settings on the buffer kept "Close lane-change gap" from ever closing behind a slower car. On the Sonata Hybrid a
signalled lane change now goes first: the buffer ramps back to the base, the gap closes from there, and the buffer waits until the
gap has been given back. A car in the blind spot, a lead braking at 0.8 m/s^2 or more, or a speed under the minimum leaves the
buffer in charge. On this car a lead that slows by 0.4 m/s^2 or more opens the gap again, for at least a second (`slowing_limit`):
without that, a car that slowed gently and then braked at 3.5 m/s^2 was hit at 13 mph from 65 mph with the gap closed, now 3.3 m
are left. Replay of route 3d with both on: the following time jumps by at most 0.2 s in a frame (0.75 before). With the signal on
the car brakes up to -0.6 m/s^2 for a car 10 mph slower, with the buffer alone -0.3. The owner has never had this setting on. It
also closes up when the driver signals for a turn.

### Next-lane rule removed, the part after a collision warning kept (`lead_transition.py`)

`merge_risk.py` held two things. What was left of `MergeRisk` after Dec 20 (less help while a next-lane car moves over) noticed 6
of 46 recorded cut-ins and changed none of them, so it is gone together with its radar subscription. No rule for next-lane cars is
left. `LeadTransition` lets the planner brake sooner for half a second after its own collision warning for a confirmed new lead.
It has nothing to do with the next lane, never acted in 64 engaged minutes of route 3d, and leaves up to 0.5 m more in a
near-crash cut-in, so it stays in its own file.

### Traffic Mode's help limited to 100 % (`plannerd.py`)

StarPilot ships it at 200 %. On this car that doubled the help in the frame Traffic came on (request 1.00 to 1.90 m/s^2 in a
climb), followed by a sag. The push is gone. The car still eases off afterwards because of Traffic's low ceiling. A higher
strength in the settings has no effect on this car. Traffic now pulls away like Relaxed: 0 to 45 mph on a free road in 24 s
instead of 19 (Aggressive 21, simulated).


### Quick recovery behind a car that pulls away: kept (`encouragement.py`)

StarPilot's e2478d4c14 gives the fast recovery to the set speed only on a clear road or behind a lead more than 5 mph faster. On
this car that also delayed the help behind a lead that was already leaving: route 3d 68:33, 5 mph under the set speed, lead 64 m
ahead and 4.6 mph faster, help 3 s later and the car up to 1.9 mph slower. Here the lead's opening speed now counts in full from 1
m/s (`SONATA_FULL_OPENING_SPEED`). Behind a car that does not pull away StarPilot's gentler recovery applies. Closed loop on the
four stretches where the merge alone was slowest (3d 68:33, 32 at 16 min, 38 at 69 min, up to 1.9 mph slower; and 3d 42-62): at
most 0.4 mph slower than before the merge, route 32 identical.

### Every speed and every road (simulation, 1-90 mph)

The owner asked for all speeds and all kinds of road. 4,208 made-up runs (straight, banked, rough road, gusts, gentle and sharp
bends, S-bends, ramps with changing speed, lane changes, engaging in a bend) with friction from 0.6 to 1.5 of the measured one,
and the bend, bank and speed of 811 minutes of this car's own drives, driven again. The simulated law equals the real Python code
in every step. Values: old tune / law pushed this morning / law now / openpilot's.

| On the car's own roads | mph | weave, cm | motor work | farthest from the line (95 %), cm |
| --- | --- | --- | --- | --- |
| Straight | 10-30 | 1.8-2.0 in all, openpilot 2.0-2.2 | equal | 14-20 |
| | 30-45 | 3.2 / 2.8 / 2.9 / 2.9 | 51 / 59 / 57 / 68 | 22 / 21 / 21 / 23 |
| | 45-60 | 4.2 / 3.5 / 3.7 / 3.6 | 46 / 60 / 54 / 66 | 22 / 21 / 21 / 21 |
| | 60-75 | 4.1 / 3.3 / 3.5 / 3.5 | 50 / 69 / 62 / 73 | 20 / 18 / 18 / 20 |
| | 75-90 | 3.9 / 3.4 / 3.5 / 3.5 | 61 / 87 / 79 / 95 | 19 / 17 / 17 / 19 |
| Banked | 45-75 | 4.2 / 3.8 / 3.9 / 3.8 | 54 / 66 / 60 / 72 | 22 / 21 / 21 / 21 |
| Gentle bend | 30-60 | 4.5 / 5.0 / 5.1 / 5.0 | 66 / 70 / 66 / 77 | 37 / 41 / 40 / 38 |
| Sharp curve | 45-60 | 7.1 / 8.9 / 8.9 / 7.7 | 70 / 76 / 73 / 82 | 63 / 70 / 67 / 62 |
| Ramp | 30-45 | 7.6 / 9.8 / 9.5 / 7.7 | 77 / 84 / 78 / 88 | 197 / 231 / 226 / 210 |

- **Three constants changed because of this check** (`sonata_shaping.py`): full friction help from an error of 0.3 instead of 0.2
  m/s^2 (StarPilot's own controller has 0.3, openpilot 0.2), gain 1.1 instead of 1.29 from 56 mph on, request smoothing 0.05
  instead of 0.075 s.
  - Why: with a steering that sticks 40 % less than today's, 14 % of the runs at 75-90 mph and 9 % at 30-45 mph kept shaking (old
    tune 0.5 and 5 %, openpilot 0 and 0.6 %). The owner may have the column repaired, so that has to work. Now it is 0 and 1 %. On
    made-up rough roads as many runs stay restless as with openpilot's law.
  - In the separate bench (80 mph, 40 % less friction, 20 % more torque) the extra steering delay at which a shake starts rises
    from 0.07-0.08 to 0.14-0.16 s (openpilot 0.07-0.13).
  - Farthest point past the new lane in the worst lane changes: 102 to 88 cm at 30-45 mph, 83 to 75 at 45-60 (old tune 60 and 54).
  - Price: 0.1-0.2 cm more weave on straights. Motor work 5-10 % lower. Stops of the wheel per curve unchanged (96 curves per
    speed).
- **With the real driving models** (Scarab and Impala v1.3 steering through recorded video), old tune / law pushed this morning /
  law now / openpilot's:
  - 15 stretches of recorded road, 27-80 mph: weave 9.5 / 7.2 / 7.4 / 7.7 cm, farthest from the line 43 / 39 / 40 / 39 cm, motor
    travel 0.23 / 0.25 / 0.23 / 0.50. Against the old tune the weave is 24 % lower (95 % range 14-33 %, lower on 14 of 15),
    against openpilot's law 3 % (0-7 %).
  - The wheel changes direction more often than with the old tune, in smaller moves: 20 times a minute (old 15, openpilot 18,
    recorded 14). Movements of the car at 0.2-0.5 Hz are 21 % larger than with the other two. Jerk is the same for all.
  - 20 bends: farthest from the line 67 / 74 / 73 / 74 cm, time with a wheel over the inner line 5.7 / 10.6 / 9.1 / 15.8 s in all.
  - The two bends that were worst with the big model (route 38 120:12, route 3d 47:12): 62 / 91 / 84 cm and 43 / 84 / 86 cm with
    Impala, 58 / 89 / 85 / 98 and 65 / 107 / 106 / 118 with Scarab.
- **Below 25 mph** the law is the old tune, so nothing changes there. Tight turns below 20 mph are limited by the motor: full
  torque holds about 200 degrees of wheel at 10 mph and 82 at 20 mph. In the recordings the motor was at its limit for 20 % of the
  hands-off time in turns below 10 mph.
- **Bends are still the weaker side.** In the simulation the car swings wider in sharp curves than with openpilot's law. The
  simulated driving model keeps to the outside there, while the real one cuts 14-43 cm to the inside, so the 3 % hold-back
  (`SONATA_BEND_EASE`) stays.
- **At friction 0.6 about half the runs at 10-30 mph keep rocking**, with the old tune as well (openpilot 7-11 %). The recordings
  with the old tune show nothing like it, so the simulated car is too lively there. Watch for it after a column repair.
- **Little or no recorded driving to compare with:** any bend at 75-90 mph, S-bends at 60-75, roundabouts, U-turns, ramps at
  45-60. Gusts and rough roads are made up. Lane changes below 20 mph and junction turns at 20-30 mph were not simulated.

### This car's steering against other Sonatas, and the tires

18 drives of this car (729 min, Nov 21 to Dec 20) against 16 other Sonata Hybrids (296 min) and 40 ordinary Sonatas of the same
generation (158 min) from `commaCarSegments`, all through the same scripts, then recomputed independently with a different way to
time the start of a movement. The numbers are the recomputed, more careful ones.

| Torque to start the wheel moving from rest, Nm | this car | other hybrids | ordinary Sonatas |
| --- | --- | --- | --- |
| Hands off, 20-45 mph | 1.28 | 0.87 | 0.84 |
| Hands off, 45-60 mph | 1.37 | 0.77 | 0.78 |
| Hands off, 60-92 mph | 1.51 | 0.69 | 0.73 |
| A person steering, 10-30 mph | 1.65 | 1.23 | 1.28 |
| A person steering, 30-45 mph | 1.79 | 1.30 | 1.19 |

- **The sticking is real and in the car.** At 45-92 mph this car is above all 33 others that could be measured, and it is there
  with openpilot off. Below about 20 mph, hands off, no difference can be shown. In other cars friction falls with speed, here
  not.
- **At rest the column locks.** The power steering's own 20 Hz pulses (not in openpilot's command) keep the wheel loose in most
  other cars. Here they do not move it: 4 against about 100 mNm per Nm.
- **By road:** clearest on straights and gentle bends, nearly gone in bends above 1.5 m/s^2. Nothing to compare for ramps,
  junction turns and hands-off lane changes.
- **It moves differently, not more.** Above 60 mph the wheel is motionless 75 % of the time (others 51 %) and then steps. The
  total wheel wander on straights is ordinary (47th percentile of 5,578 windows at 60-75 mph).
- **Not the tires (CrossClimate 2, stock size), as far as this can show.** Torque per m/s^2 (4.8-5.1 against 5.4-5.9 and about 5),
  understeer and turning delay are ordinary. Across the other cars stickiness goes with neither. A rolling tire can change the
  effort by an estimated 10-15 %, the extra friction is 50-110 %. The fitting date is unknown, so there is no before and after.
- **Also ruled out:** the motor (same torque for the same command), its software (five hybrids with the same version need
  0.63-0.91 Nm), mileage, and cool weather down to about 5 C. Frost is open.
- **openpilot's part:** this car's command was about three times calmer than the others', which makes the sticking show more. At
  equal roughness before the move the gap stays (60-92 mph: 1.47 against 0.73 Nm).
- **Separate from the sticking:** in the Dec 13-20 drives it needs +0.8 Nm to the left to go straight, more than any of 44 others,
  and the wheel sits about 3.5 degrees off center on every date. The left tires have read 1-3 psi higher than the right since Dec
  8-12.
- Forks do not differ in torque limits or base tune for this car (comma, StarPilot and this branch read; sunnypilot and FrogPilot
  as reported). They differ in the control law.
- Hyundai bulletin 20-ST-001H-2 (Sep 2020, lists the DN8 HEV) says to replace the column and housing for a binding or sticking
  feel without fault codes. It is a repair guide, not proof of a common fault.
- An earlier note in this file says the learned tire stiffness survives a restart. It does not: it starts at 1.0 on every drive.

### Checks of this round

- Two independent reviews of the finished change. Findings that changed the code: the room to stop behind a car that holds its
  speed (above) and the request that jumped when the car ahead left the lane. The others were wrong or missing descriptions. Other
  cars gave the same output as before in every comparison (cruise speed 160,000 frames on 10 car setups, dash speed 120,000
  samples, lane-change gap, encouragement, enhanced stop).
- Known and left: when the driving model itself gives a turn up in one frame, the 0.5 s fade turns the car 3-5 degrees further
  than before.
- Tests (x86, pytest), passed: longitudinal 2,561; FLM 4,364; steering, controls and conditional mode 2,123; car,
  controllers and selfdrived 1,532, with the 4 known LKAS-long-only failures, which the branch had before the merge too.
- Scripts and raw results are kept outside the branch.

## Dec 22 (night): StarPilot testing merged up to 6f4cc4df

41 commits, from 052f4a66 to 6f4cc4df (GitHub StarPilotHQ), in three merges, because eight and then seven of them arrived
during the tests. Most are for other cars: Jeep Cherokee, Volt and Bolt, EV6, EV9, Honda, VW, Tesla, Rivian, F-150 Lightning.

### What reaches the Sonata Hybrid

- **Steering, gas and brake: nothing changed.** See the replay under Checks.
- **Galaxy** has StarPilot's new settings layout, navigation and Home shortcuts. Sonata Controller, Fast Auto Tune and
  Highway Smoothing are still on the steering page. Long Auto Tune still opens from the button on the FLM page.
- **Bluetooth controller.** While a speed limit waits for a confirmation, plus and minus answer that question instead of
  changing the speed, like the wheel buttons. Accept and Reject Speed Limit can be put on buttons of their own.
- **Screen.** "Auto hide the widget bar" in Galaxy now also works for the big screen. Off keeps the bar open.
- **Updater.** The first check after a start waits up to 45 s until the clock is set.
- **Jetlink.** The drive's page in Galaxy names the Jetlink model that drove, for drives recorded from now on. modeld writes
  its hash into the log for that.
- **Galaxy's Advanced mark** is a small slider icon instead of "Adv".

### Conflicts

- `lead_takeoff.py`: this car's gentle launch and StarPilot's Odyssey pedal exception both apply, each to its own car.
- `navigation/intent.py`: this car's stop handling runs first, then StarPilot's Model Y departure check.
- `enhanced_stop.py`: this car's sign brake lag and the Lightning's braking onset are separate options.
- Galaxy (`app.js`, `flm.js`, `models.js`, three tests): StarPilot's new form, with Long Auto Tune, the notes in the accept
  dialog and the Jetlink stand-in notice kept in it.
- Not reported by git: both sides had added a description for Safe Mode, StarPilot's is kept. Long Auto Tune got its
  breadcrumb and the new page heading.
- `drive_analysis.py`: this branch's clock repair and StarPilot's Jetlink model names are both kept.
- Ford's `test_creep_compensation.py` is StarPilot's again. This branch had an edited copy that no longer fitted StarPilot's
  Ford controller and failed before this merge too.
- Not reported by git: Auto Tune's wheel review ends a model's identity when Jetlink takes over. StarPilot now logs that as
  `modeld.loaded_jetlink` instead of `modeld.identity-unavailable`, so the review knows the new name too.
- **Panda firmware.** All 25 images and 17 bootstubs were rebuilt from the merged sources, the last time for 6f4cc4df's Rivian
  rule (`DEV-1ff0cb74-Pf38f504f-DEBUG`).
  - The safety sources differ from StarPilot's in one file, `hyundai_daw.h` (coffee-break).
  - The build reproduces StarPilot's committed 25 main images and 17 bootstubs of 6f4cc4df byte for byte. The merged sources
    with StarPilot's `hyundai_daw.h` and version give the same images (checked on 22).
  - The same messages went through StarPilot's safety code and this one: 2.0 million from three recorded minutes of this car,
    a quarter million of them steering, gas and brake commands, many with changed values, and 4.5 million random ones in all
    car modes. No answer differs. With coffee-break messages (0x53E) mixed in, only answers to those differ.
  - The comma flashes it at the next start.

### After the update

Auto Tune's version of the steering code changes again, because StarPilot changed Hyundai files for the EV6. Values saved by
its automatic trials are not loaded after the update and need a new review. Accepted findings and manual sliders are not
tied to it.

### Checks

- **Replay of five recorded minutes** (route 23 minutes 11, 13 and 24 with a stop and a start each, route 43 minute 10,
  route 38 minute 60), recorded inputs, not a closed loop: CAN sent, CarState, radar and the steering and gas/brake commands
  are identical before and after the merge. The speed plan is identical in four. In the fifth its jerk differs by up to
  0.0009 m/s^3, and by 0.0006 between two runs of the same version. As a control, StarPilot 83470a63 without this branch
  gives other steering in all five.
- The first version of that replay was worthless: controlsd never engaged in it, because the replay clock refused every
  steering permission. Earlier controlsd comparisons made with the same script have that flaw.
- **Tests** (x86, pytest). Every failure was run again on StarPilot 83470a63 and on this branch before the merge, and fails
  there too.
  - Hyundai and Honda car and CAN tests 12,775 passed. Steering, controls, controllers, longitudinal and navigation 5,450
    passed.
  - All safety tests 8,685 passed, 1 failed: MISRA style in StarPilot's own `chrysler_cusw.h` and `gm_camera_acc_pedal.h`.
  - FLM 4,353 passed, 2 failed. Galaxy, favorites, Bluetooth and updater 2,012 passed, 1 failed. Galaxy's node tests 129
    passed, 2 failed. These need process rights, a browser driver or a 3D context that this PC does not give.
  - Always-on lateral 15,258 passed, pandad and paired panda 140 passed.
  - Car, selfdrived, speed limits and curve speed 2,246 passed. The 4 known LKAS-long-only tests fail, and 76 vision tests
    need OpenCV, which is not installed here.
  - UI 4,316 passed. 9 need a real window. One lane-change menu test fails when it runs after
    `test_runtime_navigation.py`: that test calls `install()` in `umbra/settings.py`, which replaces the menu's open function
    for the whole process. The same happens on StarPilot 6f4cc4df.
  - Models, Jetlink and StarPilot tests without the Ford files 1,152 passed. The tinygrad replay tests hang here
    because tinygrad picks this PC's graphics card under WSL. With `DEV=CPU` all 36 pass in 2 s.
  - CI tool tests 618 passed, 89 failed and 1 not loaded, the same ones as before the merge. Most need the release build of
    the safety code.
- **Tests of 6f4cc4df's merge.**
  - Other brands' car tests: GM 1,282 passed. Tesla and Rivian 4,751 passed, 3 failed. Chrysler, Ford, Toyota, Subaru, Volvo,
    VW, Mazda, Nissan and Leapmotor with the general car tests in opendbc 3,794 passed, 2 failed. StarPilot's own tests for
    Subaru, Mazda, Nissan, Chrysler, VW, Volvo and Leapmotor 1,338 passed.
  - StarPilot's own Toyota tests: 6,250 of 7,313 ran, none failed. The other 1,063 did not run, the time limit of 25 minutes
    for each third ended two of the three runs. Hyundai, Honda and Subaru again 12,250 passed.
  - Of those 5 failures, two are StarPilot's own and fail on 6f4cc4df as well (`test_fw_version_format`,
    `test_pedal_schema_evolution.py`). One was the Ford test above. Two Tesla VIN tests failed once in the 40 minute run and
    passed in every repeat, here and on 6f4cc4df; the cause is not known.
  - Galaxy, favorites, screen snapshot, wheel review, coffee-break and Rivian safety 2,318 passed, 1 failed. Models and
    Jetlink with `DEV=CPU` 639 passed. Galaxy's node tests 129 passed, 2 failed. The three failures are the ones from above.
- **Galaxy opened on this PC** with 177 recorded settings of route 43, before and after the merge: 265 setting rows, every
  value the same. 46 pages opened in a browser without a JavaScript error. About 20 settings are empty in the logs, and saving
  through a page was not tried.
- **Not checked:** nothing ran on a comma. The replay, the UI suite and the FLM suite ran on 39c908fb's merge, not again on
  6f4cc4df's, which changes no Hyundai steering, gas or brake file.

## Dec 22 (late evening): the saved Auto Tune map stays on in bends

None of this has been driven yet.

### The saved map (`flm/selected_effects.py`, `inhibited`)

- **What was wrong:** the controller dropped the saved map (26 values, 5-13 of 384 motor units in a bend) on every frame marked
  "limited". controlsd sets that mark when the request is more than 1 % of full torque away from the motor command of about two
  frames earlier. Measured on the three newest drives (182 min, hands off): 21 % of all frames were marked, 46-60 % in bends
  above 38 mph, while the motor was really held back on 6 %. The map went on and off up to 47 times a second in bends, and its
  own step raised the next mark. (The older note "at most 0.7 of 384 units, and there is no saved map now" was wrong for these
  drives.) The rule is StarPilot's (Nov 5) and the same for every car.
- **Now:** for the Sonata controller only, all values act on every frame. The driver's hand and steering off still drop the map.
  The mark itself, the integral that stands still on it, and the torque limits are as before. Auto Tune's parked replay and its
  trial check follow the same rule.
- **Simulated** (Scarab, 55 stretches x 2, against the law before): motor travel -14 %, weave unchanged (+0.3 %, -1.0..+1.7),
  jerk unchanged, bends 2.9 cm further inside (1.9..3.9). It removes the flicker; it is not a gain against weave.

### Auto Tune knows which law drove (`flm/sonata_law.py`)

- The controller revision in the log ends with a name for the Sonata's steering files (`lateral/sonata_*.py`). A drive made with
  other steering files stays in the list with its windows, but gives no suggestion, no vote and no automatic trial, and Galaxy
  says why. Every change to one of these files, even a comment, gives a new name, so "drives with findings" starts at 0 again.
- The accepted 26 values are not tied to the name and stay.

### Lane damping (`lateral/sonata_lane_damping.py`, `controlsd.py`)

Built in on Dec 22, switched on with the law of Dec 23: see "Dec 23: the steering law at speed" at the end.

### Below 10 mph: the motor command no longer swings by itself (`sonata_shaping.py`, `SONATA_PREDICTOR_WEIGHT`)

- **Measured** on the newest drives, hands off, 0-4 mph: the command ran up and down at 4.7 Hz (4.3-5.1) and was at its rate limit
  for 47-62 % of the time (StarPilot's controller 0-13 %). The law computed alone on the recorded signals does the same, so it is
  the law, not the road: the response predictor feeds the reported torque back into the command, 2 to 3 frames late and without
  the car in between, and the large gain at walking speed makes that loop unstable. In bends tighter than about 80 m it reaches
  up to about 6 mph.
- **Change:** predictor weight at 1 m/s (2 mph) .48 -> 0 and at 4.5 m/s (10 mph) .52 -> .25; the straight-road share at 4.5 m/s
  .199 -> .41, so on straights at 10 mph weight x share stays what it was. In bends at 10 mph the correction is half as strong.
  From 16 mph up nothing changes.
- A first version (only .48 -> .1) was not enough: with the wheel held it still swung in bends at 2 to 6 mph.
- **Simulated:** with the wheel held the command settles at every speed from 1 to 10 mph, straight and in a bend (new test,
  18 cases). On the recorded signals the 3-9 Hz part of the command falls from 12.7 to 1.1 units below 2 mph. Closed-loop replay
  at 1-7 mph: motor travel -62 %, place missed in 3 s -6 to -9 %. The price: the motor moves half to three quarters more at
  .5-1.2 Hz, because the swinging used to hold the wheel still. Not driven yet.

## Dec 23: with Automatic Turn Initiation on, you signal and the model decides when to turn

Not driven yet. The owner: "I want to be able signal and then the model picks up if it needs to turn based on the road view
and the speed I'm going", and on the switch: "I turned that off cause it was starting turns too early".

- **The switch: turn it back on once this build is on the comma** (Galaxy > Lane Change > Automatic Turn Initiation; it is off now
  and an update does not change it). Not before: older builds send the request with the blinker, which is why it was turned off. With
  it off no turn starts by itself, a navigation route starts none either, and the model still steers a turn it sees on its own.
  Turn Assist is a switch of its own (below 10 mph, steering only, no gas or brake); with this one off it waits until you start the turn.
- **What was wrong.** Below 20 mph the turn request went to the model the moment the blinker was on, whatever the road looked
  like. Replayed over eleven drives it went out for 86 of 86 turns, half of them more than 3 s before the wheel moved, and for 18
  of 18 signals after which nobody turned.
- **Now** `navigation/intent.py` and `lateral/signal_turn.py` are StarPilot's (fce7a8f833): the request goes out only while the
  model itself forecasts this turn (60 % or more, three horizons, .1 s), once per signal, never while the plan slows to a crawl
  or a car is in the blind spot. Below 20 mph the forecast decides alone; from 20 to 31 mph the car must also be braking (.5
  m/s^2 or more) with no hand on the wheel; above 31 mph nothing is sent.
- **One Sonata difference** in intent.py. This car drops lateral control at every stop. StarPilot's code waits for lateral
  control before it looks at the stop, so here the stop never ended for it and no turn after a red light or a stop line got a
  request (0 of 4 on the drives with the switch off, now 3 of 4). A crawl below 0.7 mph counts as a stop too: the car does not
  always set its standstill flag (route 42: the request was blocked for 11 s). A
  navigation route starts the signaled turn as in StarPilot (the owner wants it that way), also when the model does not forecast
  it: 20 of the 133 requests on these drives. Replayed, 125 turns: StarPilot's exact code 63 in time, 8 more than 4 s early, 24
  without any request; with the stop note 75, 12 and 11.
  A rule that held the start back below 5.6 mph while the driver's foot was on the brake was tried and taken out: 70 with and
  without it, and the owner wants turns to work as in StarPilot.
- **Turn Assist** (`sonata_turn_assist.py`, `model_turns`) waits for the same forecast. Before, a crawl under 2 mph with the
  blinker on was enough: replayed, it asked for up to .046 1/m for 5.6 s on route 3d although no turn followed. It stays decided
  through a stop in the middle of a turn and asks again after a stop on a straight wheel.
- **Removed:** the remembered corners, the queue rule and the left-only stop code (`navigation/turn_corners.py`). They held back
  a request that came too early; the forecast does that for both sides and for corners the car has never seen. The file
  `turns/corners.json` is no longer read or written.
- **The message "Turning Left/Right"** is unchanged: it follows the model's own state, which jumps to 1 on the model frame that
  gets the request, so it now shows when the turn starts instead of when the blinker does.
- **Replayed** with the switch on over 16 drives (r21-r45), 125 signalled turns with steering on, before -> now: request in time
  (6.5 s before to .5 s after the wheel moved) 94 -> 70, first request 4 s or more too early 41 -> 7. Left turns signalled below
  20 mph 31 -> 25 of 42, above 18 -> 18 of 20; right turns below 20 mph 23 -> 9 of 36, above 22 -> 18 of 27. Signals without a turn:
  below 20 mph 23 -> 2 of 23, above 0 of 157 both times. On most of these drives the old request had already raised the
  forecasts; with it taken out 61 of 113 turns are in time.
- **Expect** some turns to be the driver's: where the model forecasts nothing before the corner, the car goes straight on until the
  wheel is turned. Slow right turns are the weak spot. A lower bar (40 % below 15 mph) was tried in the closed loop, 105 turns:
  5 more started in time, but 8 more were cut too tight, so it stayed at 60 %.

## Dec 23: StarPilot testing merged up to 0bacf377

26 commits, from 6f4cc4df to 0bacf377 (GitHub StarPilotHQ, the same head on their GitLab). Most are for other cars: Honda,
Subaru and Tesla always-on lateral, Volt, Golf, Stinger, Santa Fe Hybrid, Odyssey. Not driven yet.

### What reaches the Sonata Hybrid

- **A signalled turn starts when the model forecasts it** (fce7a8f8). Already in, with this car's additions (section above).
- **The driver can tighten a signalled turn** (a6225786, `TorqueTurnAssist.driver_limit`): at 3.4 to 10 mph, while you press the
  wheel further into the turn than openpilot wants and speed up, it pushes back less. The Sonata controller already gave way
  below 20 mph, so little is left to do. Measured on the five newest drives (3.7 hours with steering on): it would have changed
  26 of 1,331,345 commands. StarPilot's controller gets it too, Stock does not. With hands off nothing changes.
- **Auto Tune** (8d29a595) gives no findings for a drive made with another steering setup than the parked car has now, and says
  so. It also reads up to eight drives once more when the stored car setup changes. Measured over 12 drives from r29 to r45:
  the setup changed three times, each time only in the list of firmware versions.
- **Models** (9f9c6128 and four more): a model can have a version for each driving personality, with a new setting
  (`ModelPersonalityInputs`, StarPilot's key). Models without it run as before, and modeld then reads no further messages.
- **Torque settings** (bfbb84d7): a value equal to the car's default within rounding counts as the default.
- The engine-stop steering fault (f4ca2cdf) acts only on the 2022 Stinger.

### Conflicts

- `flm/global_runtime.py`: Auto Tune's record of each frame keeps both new inputs, this car's reported motor torque and the
  Golf's `ch3_active`. Without the first one the replay of a Sonata drive is not the command the car got: that is why
  `test_sonata_recorded_predictor_replays_the_actual_command_and_center_trial` failed in a trial merge that took StarPilot's
  side of the file. It passes with both and fails again as soon as the line is taken out.
- `galaxy/flm_acceptance.py`: StarPilot's shared check decides whether a finding still fits the car and words the refusal. This
  branch's rules for findings without stored settings and for a trial that is still running stay.
- `navigation/intent.py`: one import line. The turn change after this merge makes it StarPilot's again.
- Not reported by git: StarPilot's early end for a drive with another setup stored its result past this branch's list of
  reviewed drives. It now goes the same way as every other result (new test).
- `prebuilt.json` is computed new. `libcommon.a`, `libparams_c.so`, `loggerd` and `bootlog` are StarPilot's builds: this branch had
  not changed them and has the same settings keys.
- **Panda firmware: untouched.** The 26 commits change nothing in `panda/` or `opendbc/safety`. Both folders are the ones of the
  Dec 22 rebuild (`DEV-1ff0cb74-Pf38f504f-DEBUG`), coffee-break filter included.

### Checks

- **Steering before and after the merge** (controlsd over recorded inputs, not a closed loop; eight minutes from routes 43, 42,
  3d, 38, 32, 23 and Nov 27, 44,997 steering commands, and four of them again with the saved Auto Tune map): Stock and the Sonata
  controller send the same commands bit for bit, StarPilot's controller other ones in 11 cycles. In three more minutes chosen
  because the driver limit acts there, StarPilot's controller differs in 596 of 14,501 cycles (up to .90 of full torque) and the
  Sonata controller in 32 (up to .25). In every one of these cycles the driver was pressing the wheel with the signal on. So
  comparisons with Stock and StarPilot made with hands off stay valid.
- **Tests** (x86, pytest). Every failure was run again on StarPilot 0bacf377 alone and on this branch before the merge: the same
  216 fail on all three.
  - Hyundai car and CAN 11,549 passed. Steering 1,555, controls 868, gas/brake and navigation 3,098 passed.
  - Toyota 7,629 passed, this time all of them. Other brands 12,484 passed, 2 failed (StarPilot's own, known). Always-on lateral
    16,872 passed.
  - Safety 8,683 passed, 2 failed: only when run after other tests, alone they pass. pandad and paired panda 140 passed.
  - FLM 4,339 passed, 42 failed: 40 because StarPilot changed modeld.py without renewing FLM's record of it, 2 need process
    rights. Galaxy 1,863 passed, 1 failed; its node tests 129 passed, 2 failed (browser driver, 3D context).
  - Models and StarPilot's general tests 3,751 passed. Car 634 passed, 4 failed (LKAS-long-only, known).
  - Modes, speed limits, curve speed, selfdrived, params, logger, Bluetooth 2,691 passed, 74 failed, 4 files not loaded (mostly
    OpenCV, which is not installed here). CI tools 566 passed, 89 failed, 1 file not loaded (as before).
  - UI, one process per file: 4,811 passed, 6 failed, 5 files crash without a window, on StarPilot alone too. Two of the 6 were
    this branch's: a test that still expected a plain list where the small screen gives a set since b1b71a43. Fixed.
  - One always-on lateral run ended with an abort inside `params_destroy`. The same group again, here and on StarPilot alone, ran
    through. The cause is not known.
- **Not checked:** nothing ran on a comma, no Galaxy page or screen was looked at.

## Dec 23: gas and brake, one version (early light braking, no more coasting first, the set speed on a climb)

The owner, after route 45: rather coast and brake slightly up to the stopped car than coast most of it and then brake hard close to it;
hold the set speed uphill without more boost. And never worse than StarPilot when a car suddenly appears. Simulated only, not driven yet.

### What it does now (Sonata Hybrid with radar and alpha longitudinal)

- **Begins early and lightly for a car that stops or is much slower (`early_lead_braking.py`, new).** The steady deceleration that would do
  is asked for at once: behind a braking car v^2 / (2 (gap - 6 m + its own way to a stop)), behind a slower one
  (difference of speed)^2 / (2 x room to the following gap), but
  the difference is closed in no less than 4 s. None below 0.3 m/s^2, all of it from 0.5, at most 1.5; builds at 0.7 m/s^3 from
  what the car does already, lets go at 1.5. Harder braking stays the plan's. Up to 49 mph, fading to none at 58, and none below 9 mph.
  While this car is less than 3 mph faster than the one ahead it only lets go of the gas. It never raises the request. When the
  camera match drops out it holds the braking it has, without building it up, for as long as a car had been seen before, at most
  .7 s after three distinct radar updates call for braking. Shorter calls earn up to 50 ms per observation.
  A one-cycle scheduling overlap can keep an established request active for one more planner tick while the packet is at most
  75 ms old. This can delay the start of the 700 ms hold by one tick. Reusing the packet cannot add another confirmation.
  A new drive clears the previous hold. A stronger braking request from the planner always takes priority at this step.
- **Keeps the set speed on a climb (`_keep_speed` in `encouragement.py`, new).** While the model forecasts no slowdown for 10 s and the road is
  open, the request is at least 0.6 x the speed missing, never above 0.3 m/s^2 in all, the MPC or the cruise plan. Boost settings unchanged.
- **A stop without a car ahead follows the plan** (`SonataStopEntry`, used by `longcontrol.py`). It still keeps the braking it began with,
  but a plan that asks for more now gets it. Before, the hold sat in the car controller, which does not see the plan.

### What is gone

- **Coasting first behind slower cars (`far_lead_approach.py`).** It saved taps, but the speed it keeps is speed at the contact when a car
  suddenly appears. Measured brakes (0.1 s dead, 3.5 m/s^3) and measured radar, 1500 made-up cases in which a car leaves the lane and shows
  a slower or standing one, hit faster than with StarPilot (by more than 0.5 mph) / new contacts:

  | with coasting first as on Dec 22 | best version: only from 56 mph, up to 11 mph slower cars, with "pay-back" braking | without |
  | --- | --- | --- |
  | 104 (up to 22 mph) / 18 | 62 (up to 9 mph) / 6 | 14 (up to 3 mph) / 2 |

  The "pay-back" (brake for a hard-braking car without waiting for the plan) made up for more than that when the car ahead itself brakes
  hard, but it only paid for the coasting. Kept ready at all times it would avoid about a third of the made-up contacts, but on the recorded
  drives (545 min above 10 mph) it would have asked for 1.8-3.5 m/s^2 ten times at 10-18 mph for standing things the owner just drove past.
- Three parts that never did anything that could be felt (191 recorded minutes, 64 stops): the split of the first step after the lash ramp,
  the bridge between the plan's stop and the hold, and the rolling lead buffer in `lead_approach.py`.

### Simulated against StarPilot and the version before

124 recorded approaches (difference to StarPilot, 95 % interval, only those past 1 m/s^2):

| | before | now |
| --- | --- | --- |
| hardest, 39 with gas and brake on | .06 harder (.02 to .12) | .06 softer (.01 to .13) |
| hardest, 74 driven by the owner | .02 harder (-.02 to .05) | .09 softer (.05 to .13) |
| -0.6 m/s^2 begins, driven by the owner | 5 m later (1 to 10) | 3.5 m earlier (1 to 6) |
| -0.6 m/s^2 begins, gas and brake on | 6 m later (1 to 12) | the same (-.6 to +2.4 m) |
| route 45 51:28, the red light | -1.81, StarPilot too | -1.26 at best: how the driving model reacts decides |
| route 45 52:31 | -1.65, StarPilot -1.34 | -1.30 |

Emergencies, contacts / sum of the impact speeds in mph:

| made-up cases | number | StarPilot | before | now |
| --- | --- | --- | --- | --- |
| slower car that then brakes | 576 | 20 / 154 | 31 / 257 | 20 / 142 |
| normal following, brakes at 2-6 m/s^2 | 768 | 297 / 7151 | 305 / 7352 | 287 / 6961 |
| slower car, 20-90 mph, brakes at 2-6 m/s^2 | 12240 | 3233 / 74370 | 3475 / 80055 | 3188 / 73718 |
| the same, noise on the radar | 3000 | 780 / 18292 | 838 / 19504 | 772 / 18150 |
| the same, radar match lost | 2000 | 554 / 12295 | 595 / 13116 | 549 / 12225 |
| another car cuts in on the approach | 1968 | 690 / 7146 | 735 / 7666 | 673 / 6995 |
| cuts in close | 1248 | 736 / 9121 | 737 / 9121 | 728 / 9047 |
| random mix, brakes as measured | 2400 | 696 / 15805 | 723 / 16452 | 687 / 15467 |

- In the first seven rows no contact is new and two end faster, by 1 mph at most. In the random mix 19 end faster (up to 5.8 mph, 3 new), 99
  slower. They come from driving nearer the set speed when the car appears, half of them from the help on climbs, not from a later reaction.
- **Price: more light brakings than before, about as many as StarPilot.** Newest three drives (75 min), per 10 min, StarPilot / before / now:
  brakings 5.3 / 3.7 / 5.5, not needed 3.9 / 2.5 / 4.5. Routes 38 and 32 (111 min): 2.1 / 2.0 / 2.0 and 1.1 / .8 / 1.1. Most of the extra ones are at
  40-55 mph (the same cars, begun earlier) and at 65 mph and more (16 instead of 7 not needed in 53 min; StarPilot 15).
- 561 ordinary stops on every personality: none harder than StarPilot by more than 0.2 m/s^2, gap when standing the same. Launches as before.
- Climbs, lowest below the set speed, before -> now: 4 % 1.0 -> .5 mph, 6 % 1.3 -> .8, 8 % 1.5 -> 1.1; about .3 mph more over it after the top.

## Dec 23: what this build does, put together (r8-next)

Turns, gas/brake and StarPilot 0bacf377 in one branch. Nothing of it has been driven. Details in the three sections above.

- **Turns.** Signal, and the model decides when to turn. Switch Automatic Turn Initiation on in Galaxy once this build runs on the comma, not
  before. A navigation route starts a signalled turn too, as in StarPilot. No corner is remembered.
- **Slower and stopping cars.** Light braking begins early; there is no coasting first any more. Off above 58 mph and below 9 mph.
- **Climbs.** The set speed is held on an open road, without more boost.
- **Creep.** The motor command no longer swings by itself below 10 mph (`SONATA_PREDICTOR_WEIGHT`).
- **Radar echo below 9 mph.** openpilot's own rule stays (the owner's decision).
- **Steering at speed.** The law of Dec 23, with the lane damping on: next section.

### Turns, gas and brake together

- **By the code.** Turn Assist only steers (below 10 mph) and has no part in gas or brake. A turn request waits while the plan or the model
  stops, and while the plan ends slower than the car is going. The early braking lowers the request after that decision is made, so it cannot
  start or stop a turn by itself. It can through the speed: from 20 to 31 mph a turn needs 0.5 m/s^2 of braking, which now comes a little
  earlier behind a car. The forecast of 60 % is still needed.
- **Replayed** (recorded speed, model and radar; the real TurnIntent, planner and controls with the switch on) over eight drives, r23, r26, r27,
  r29, r3d, r42, r44 and r45: every turn request at the same moment with the gas/brake change and without it (79 requests), none while standing
  or while a stop is asked for. Of 14 signalled stops with steering on, the request came after the stop in 7, as without the change. The steering commands of r23,
  r26, r27 and r29 are the same bit for bit.
- **Red light and a car ahead with the signal on:** 8 approaches with gas and brake on, all on older drives. Hardest request the same or up to
  0.07 softer in 7, 0.25 harder in one (route 29 15:04, 26 mph, a car 32 m ahead). Once (route 29 7:43) a car ahead turned off just before this
  car's turn began: 0.6 s of -0.27 m/s^2 where the plan already gave gas. Inside a turn there was no difference.

### Checks of the joined version

- **Same gas and brake as in the tests above:** 124 approaches and six drives (195,064 plans) bit for bit. All 236 recorded minutes of r42, r3d, r44
  and r45 through the real planner and controls, one feeding the other: 280,696 plans and 1.4 million control cycles, no crash, no invalid
  message, no gap above 71 ms, requests equal to the gas/brake version alone.
- **Trap:** `process_replay` gives the messages this PC's time of receipt. Every freshness test in the planner then fails, and early braking,
  the help on climbs and more never act. The replay must use the recorded clock.
- **Steering:** Stock, StarPilot's and the Sonata controller send the same as before the gas/brake change (eight minutes, four with the saved map).
- **Auto Tune sees the law the car runs:** inside the running controls its replay gave the exact command in every frame without a hand on the
  wheel, 11 recorded minutes. One gap, StarPilot's too: its record does not say when Turn Assist holds a turn. It refuses such stretches.
- **Tests** (x86): the same 216 fail as on StarPilot 0bacf377 alone, none is new. Hyundai 11,497 passed, steering 1,555, controls 868, gas/brake and
  navigation 3,073, Toyota 7,629, other brands 12,484, always-on lateral 16,812, safety 8,683, panda 140, FLM 4,339, Galaxy 1,863, models 3,751,
  UI 4,813.
- **Not checked:** nothing ran on a comma. The `card` process does not start in the replay; its CAN output was compared on three minutes only
  (the same). In the closed loop nobody has tried a signalled stop with gas and brake on.

## Dec 23: the steering law at speed (lane damping on)

Not driven yet. The goal is the owner's: the same as StarPilot's controller or better in everything. Below 18 mph nothing changes; the lane
damping comes in from 18 to 27 mph, the rest from 22 to 38 mph.

- **Damping of the side speed** (`sonata_lane_damping.py`). The driving model holds the car in its lane like a spring and the steering answers
  late, so the car swings slowly around its line. The law pushes against the sideways speed the car will have in 0.35 s (0.45 s from 50 to 65
  mph, 0.2 s below 29 mph): 0.7 m/s^2 per m/s (0.4 below 29 mph), at most 0.2 m/s^2. From about 50 mph on, 40 % of the sideways speed the model
  itself plans is left alone. The model's plan is also read 0.15 s later, for at most 0.1 m/s^2.
- **No pull to the lines, no memory of place.** Only the sideways speed counts. A car that drives straight beside the middle of its lane gets
  exactly nothing, and nothing about a place on the road is stored.
- **It is off** with a hand on the wheel, with the blinker until both lines of the new lane are clear, when a line is unclear or the lines
  diverge, in bends above 2 m/s^2 and when the model's picture is old.
- **Wheel damping** (`SONATA_WHEEL_DAMPING`). This wheel sticks, breaks loose and runs past its place; the way back was most of its small
  back-and-forth. A force against the wheel's own movement stops it sooner: at most 0.2 m/s^2, 25 of 384 motor units, less than the 30-36 this
  wheel needs to break loose. None with a hand on the wheel. It uses the movement of the last 0.05 s: with a 2 Hz filter instead, a loose
  steering kept swinging at 2 Hz in simulation.
- **Later friction help up to 65 mph** (`SONATA_ROAD_FRICTION_THRESHOLD`): the full help comes at an error of 0.45 m/s^2 from 38 to 50 mph and 0.4 at
  65 mph instead of 0.3, so small errors leave the wheel at rest: from 50 to 65 mph it turned back and forth more often than with
  StarPilot's controller. From 74 mph on it is 0.3 as before.
- **Also changed.** Proportional gain at 38 mph 1.3 instead of 1.6 (more let a loose steering swing by itself), the same as before from 56 mph.
  Jerk gain 0.1 instead of 0.15, no smoothing of the request. The follow help is 40 % at 38 mph and 80 % from 60 mph (was 50 and 100 %), comes after
  about half the movement and fades in 0.2 s instead of 2 s. The 3 % held back in bends begins at 0.6 m/s^2 and is complete at 1.2 (was 0.2 and
  0.6), so the car does not run wide where a bend begins and ends.
- **The price.** From 50 mph on the damping pushes a little into a bend that is building up: 0.11 of 1 m/s^2 when that takes 3 s, up to 0.19 in 1.5 s.
- **In the log** `controlsState.desiredCurvature` is the model's request with the lane damping in it. Auto Tune sees a new steering law, so its count
  of drives with findings starts again; the accepted values stay.

**Results, simulated, not driven.** 111 stretches of recorded roads that no version was tuned on, small driving model (Scarab), one run each:

| | StarPilot | openpilot (Stock) | law of Dec 22 | this law |
| --- | --- | --- | --- | --- |
| Weave, cm | 7.0 | 6.4 | 6.5 | 6.3 |
| Wheel changes direction, per minute, 50-65 mph | 16.0 | 18.7 | 19.0 | 15.8 |
| Car movement at 0.2-0.5 Hz, m/s^2 | 0.041 | 0.043 | 0.046 | 0.039 |
| Jerk, m/s^3 | 0.263 | 0.267 | 0.261 | 0.248 |
| Wheel speed at 0.5-3 Hz, deg/s | 0.96 | 1.02 | 0.98 | 0.88 |
| Bends: farthest to the inside, cm | 48 | 48 | 43 | 46 |
| Bends: farthest to the outside of the lane middle, cm | 5.9 | 6.4 | 7.2 | 8.6 |
| Lane changes: past the new place, cm (this law's 43 with a test bench error, see below) | 51 | 49 | 47 | 43 |

- **Against StarPilot, all runs** (Scarab twice, Impala once): weave -10.6 %, jerk -6.9 %, wheel speed -12.9 %, direction changes -3.2 %, no speed range from
  10 to 90 mph clearly worse, no run left the lane. One small loss: 2.8 cm farther to the outside in bends (1.1 to 4.6; the limit set before was 3).
- **Against openpilot** (the same runs): weave -2.9 % (about a tie), jerk -6.1 %, direction changes -13.7 %, wheel speed -14.5 %. Not better in every place: 2.2 cm farther
  to the outside in bends, and in slow bends (10-25 mph, 4 stretches) about 8 cm farther to the inside.
- **Other cars** (steering looser, tighter, with more play, more gain, more delay, slower, or a flickering angle sensor; other roads): no new shaking
  against StarPilot beyond the limit in any of the 11.

## Dec 23, evening: Codex's two fixes, checked

Codex (77bb1528, 12e01631) after d77b185a. Both are kept, the brake hold with one change.

- **Lane damping takes whole pictures only.** A picture with a missing number, a wrong shape or a failed model service is left out before it can
  change anything. After a lane change both new lines must be clear for 0.3 s in a row; before, they only had to be in sight that long and clear at the end.
  Recorded, 405 minutes of r42-r45, r3d, r38: outside lane changes the same bit for bit, except at the start of a replay (.003 m/s^2) and in the fade-out after a
  lane change (.05, .4 s). No normal picture is refused. 128 lane changes: the damping comes back .04 s later (median), more than .3 s later in 5, and not
  before the blinker is off in 4 more. Simulated, 11 lane changes twice: 41.1 cm past the new place, before 41.0, StarPilot 52.2.
- **Error in the test bench.** The simulation told the damping "a lane change is on" but never "the car is moving over", so it stayed off until the blinker
  was off. That is where the 43 cm in the table above comes from. With it corrected: 41. The other rows are not lane changes and do not change.
- **The brake hold counts the need, not the car.** Codex: steady following no longer earns the .7 s for a later echo of one frame. But the hold was then short too
  when the car ahead had only just begun to brake as the camera match dropped. Now three frames of need are enough for the full hold, and one frame without
  a need no longer wipes it. Made-up cases of that kind (240), contacts / summed mph: StarPilot 28 / 242, d77b185a 12 / 42, Codex 17 / 62, now 13 / 43.
  On 91 recorded approaches it makes no difference. The 27,956 emergencies of the sections above: Codex's version and this one touch as often as d77b185a in every
  set, and less often than StarPilot in total (5 of the 3,900 random ones are new against StarPilot, 21 gone). Cars that leave the lane (1,056): 82, StarPilot 182.

## Dec 24: a radar message that comes late no longer makes the early braking forget the car

- **What was wrong** (`early_lead_braking.py`, found in the check of Codex's 73a5e619, not fixed there). When the newest radar message was more than 1.5 planner
  steps old and the hold was used up, the law took the car ahead as gone: how long it had been watched went back to zero. If that car then braked
  and dropped out of the camera match, its braking was let go after a few frames instead of up to 0.7 s.
- **Now** only a new radar message without the car takes away what is known about it. A late message keeps the time and the count of confirmations as
  they are, adds nothing to them, and the hold is still spent in real time, so the brakes are not kept longer. After 0.25 s without a message there is
  no radar any more and everything is forgotten, as before.
- Seven new tests (ten cases). The old code fails five of the cases.

## Dec 24: losing the laptop no longer interrupts the steering

Drive of Dec 23 (route 46), the big model lost five times. Steering stayed switched on each time, but its input was empty.

- **What was wrong.** At a loss the small model took over with its memory wiped. Its first four answers (0.2 s) had no lanes, no car ahead and a
  straight path. On an exit ramp at 24 mph the request went from 1.7 to 0 m/s^2, the wheel let go of the bend and the driver had to grab it (323:46.8).
  Its path was also too short for about 1.2 s, which stop detection took for a stop: -1.4 m/s^2 at 70 mph on an empty road (210:25).
- **Bridge** (`jetlink/openpilot/joining.py`, `models/jetlink_bridge.py`). For those four frames the big model's last answer keeps driving while the
  small model looks at the road. The steering request moves along the big model's own plan, so a bend goes on building up or opening. On 12
  recorded minutes a request 0.2-0.5 s old was off by 0.06-0.13 m/s^2 in bends above 1 m/s^2, the empty one by 1.2-2.2. The fifth answer of the
  small model matched the big one's bend at once (1.69 against 1.70). A late answer that is published again is moved along the plan the same way.
- **Stops** (`conditional_mode/handover.py`). For 1.5 s after the change the length of the big model's path counts, less the distance driven. The replay
  of 210:24 shows 19 frames with a ceiling of 40-46 mph before and none now. A red light still counts at once: there the small model's own path also
  ends slow (26 % of the speed at 332:21, 73 % or more in all five losses), and then the shorter of the two paths is used.
- **Fewer losses.** Three of the five were one short stall of a healthy laptop: five late answers in a row were enough to drop it. Now ten. The answers
  used meanwhile are at most 0.2 s old; with no answer at all for 0.2 s the link counts as lost, as before.
- The driver still gets the notice that the big model is gone, 0.2 s later than before.
- Two rare holes closed (`joining.py`): a loss on the very first frame the big model drives no longer wipes the small model (it drove until then, so
  it goes on at once), and engaging during the hand-back is no longer taken for a failed big model, which would have ended the engagement.
- Tests: 33 new. The other two losses were the laptop itself stopping; that cannot be fixed on the comma.

## Dec 25: a busy comma can no longer switch everything off when the laptop is lost

Found in the check of the changes that came in on Dec 24 from another agent (d895448b), not on the road.

- **What was wrong.** That change ended the bridge above as soon as the big model's last answer was 0.5 s old. If the comma was held up for a moment
  just then, the small model's empty answers were published after all, and its motion estimate was marked as invalid. Replayed through the real
  programs on the recorded loss at 210:23: one such frame switches steering, gas and brake off for 0.05 s and four of them for 0.45 s, with
  "TAKE CONTROL IMMEDIATELY". None of the five recorded losses would have done it; with the timing recorded on this car it would be 0.03 to 1.4 % of losses.
- **Now** the bridge lasts four frames again, as built on Dec 24, however long they take. In recorded bends an answer 0.6 to 1.0 s old was off
  by 0.13 to 0.22 m/s^2, the empty one by 2.2.
- `joining.py`, `interface.py`, `status.py`, `modeld.py` and the note in `jetlink_bridge.py` are back to the version of Dec 24. The repaired model icon
  on the driving screen stays. New test: a hold-up of 0.3 s in each of the four frames (eight cases).

## Dec 25: StarPilot testing merged, and the changes of the night of Dec 24 to 25

**Merged: StarPilot testing `e9f9f05185`** (six commits). For this car:

- Faster Lead Takeoff also starts when a stopped car ahead pulls straight away over a longer distance. Read and replayed: this new rule never becomes
  active on the Sonata Hybrid, so nothing changes in how it starts off.
- Galaxy: the Driving page opens with its four parts closed, and two layout fixes for the sliders.
- The rest is for the Ioniq 6 and the EV6.

**Already on the branch, without a section until now: twelve commits from another agent** (`d895448b` to `d20b1c32`). Only the first two were on the
car for the drives of Dec 25. Everything else in this list has never been driven, only simulated or replayed.

- Steering: the friction part stays calmer around the middle also at road speed, the damping follows the real movement of the wheel, and the plan's
  small lead is held back near a lane line. Simulated on recorded road: the wheel is 7 % calmer, the car weaves 4.7 % more, so they
  are to be replaced with the next steering update. In a replay of the drives of Dec 25 they moved the car sideways by less than 1 cm.
- Steering, not driven: a damping that acts only right after the wheel has turned back.
- Gas: when the car goes from slowing to pulling, the pull builds up more slowly (0.31 to 0.34 instead of 0.48 m/s^2 in the test's first moment). Four tests in
  `test_sonata_ramp_release.py` still expect the old value and fail; they are to be settled together with the new gas package.
- Brakes, not driven: a quicker reaction to a car that has just come in and slows hard, and a gentle early slowing for a radar echo in the own lane
  that the camera supports. In 305 minutes of recorded driving the second one acted once, by 0.04 m/s^2.
- Display: a "Radar only" strip when only the radar sees something ahead. More fields in the log. Auto Tune: long drives and crowded lots.
- The hand-over from the laptop that came with them is taken back, see the section above.

**Checked on a computer, not on the road:** always-on lateral 16,790 tests in all 280 files, Auto Tune 4,402, models 760, gas and brake 2,810, lateral 2,149,
all passed. Car and controller tests: 60 failures and 3 in Galaxy, the same ones as without this update. In 20,000 made-up hand-overs with a busy comma
not one empty answer came through (before: 22,094). Price: after a hold-up of seconds the last answer of the big model can be that old, too; before
it was cut at 0.5 s and replaced by an empty one, which was worse.
