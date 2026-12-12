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
| 14 % output taper near center weakens centering | 4 % taper, light derivative damping (KD 0.02-0.04 at speed) |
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

## Dec 9 (later): Galaxy says why a suggestion disappeared (chat)

The owner saw a "Small corrections by speed" suggestion appear and then vanish after the routes were analyzed again,
with nothing saying why. The review now compares the newest suggestion each kept review showed for a setting with
what it shows now, and lists every one that is gone with the reason (`dropped_findings`, published as
"Suggestions no longer shown"; recomputed for each report, never stored in a checkpoint):

- saved: the saved value now equals the suggestion.
- setting_changed: the saved value changed since, so the suggestion no longer applies.
- refused: the newest drive with that setting did not support it (held-back sections, controller checks, or parts of
  the drive disagreeing). Older suggestions stay set aside until a newer drive supports it again.
- conflicting: the drives disagree (up and down counts; a change needs two thirds).
- whole_drive_did_not_confirm: it came from the intact sections of an unfinished recording, and the whole-drive review
  of that drive did not show it.
- no_longer_supported: none of the newest 16 kept reviews point to a change.

Galaxy shows the reason on the setting's own panel, on the speed-curve point, and in a "no longer shown" list on the
review. Findings held by the 25% limit keep their own card. A malformed section is left out on its own.

The Dec 9 starting-values file proposed five tuning areas. On chat, Auto Learn can adjust sixteen near-center
speed points and the four Sonata calibration settings for response delay, lane bias, and the highway midpoint
and blend width. Turn entry and curve exit use the existing left and right turn-in boost and unwind settings.
A calibration finding supported by multiple complete drives can start a trial after native replay checks on a
matching cohort from the current drive, even when that drive has no separate steering proposal.

## Dec 10: review of Codex's Sonata calibration (chat 8f38ff4af), five fixes

Codex added four learned Sonata values (steering-response delay, lane bias, highway centering midpoint and width).
The review found five problems; each now has a test in test_sonata_calibration_review.py that fails on 8f38ff4af.

1. The fit imported scipy, a developer extra the device does not have: the first Sonata parked analysis would raise
   ModuleNotFoundError, which nothing catches, and the Auto Tune daemon would stop. The two filters are now numpy.
2. Highway centering scales FF and then the whole output by one taper ratio, outside the route effects, so no 25%
   check saw it: at its limits FF rose 39% near 52 mph. The worst-case ratio squared over a speed/accel grid now
   multiplies the Sonata phase envelope (offered findings are capped to what fits; refusals say so in plain words).
3. Calibration ramps back in over 0.5 seconds. Actuator or curvature limits inhibit it immediately so recorded
   commands and candidate replay agree on the limited frame. Manual calibration can fade out during a steering press.
4. The neutral identity receipt pinned controlsd.py, controller_replay.py and route_recording.py, which are not part
   of the steering identity, so the next StarPilot merge touching them would change the Sonata identity. Only identity
   files are pinned now; the receipt's reviewed hashes were regenerated (zero calibration is unchanged).
5. Lane bias was fitted as 30 x the offset left over with the bias applied, so a working bias was voted down. A drive
   still off center on the bias's side no longer lowers it; it can still grow, or reverse if the offset reverses.

Saved profiles from before the highway envelope check remain readable and exportable. If a profile exceeds the
new envelope, only the midpoint and width are reduced for application. A pending trial with changed values
returns to its bounded prior. A later automatic save preserves the original history document.

Review of that change (Dec 10): Galaxy's diagnostics report read the preserved history strictly, so the very
document kept above made its saved-history section "unavailable". It now reads history the same way the store does.

## Dec 10: review of Codex's turn-speed and truncated-tail commits (b08e03456, 14377ab28, 382a11010), two fixes

1. A refused Sonata calibration or turn-point trial ended the overall-review search for that drive, so a
   lower-ranked agreed change that passes its own checks was never tried. The refusal stays in the report and the
   next agreed change is now tried (test_pooled_agreement).
2. The saved Auto Learn store grew from 32 KiB to 128 KiB with the 32 turn points, but Galaxy's tune backup stayed
   capped at 64 KiB in flm_backup.py, the server's upload limit and flm-backup.js. A store with several saved setups
   could not be backed up or restored. The cap is now the store size plus 64 KiB everywhere (test_flm_backup).

## Dec 11: Auto Tune review in Galaxy: findings you can accept, one learner per effect (chat)

1. The drive card had two buttons that both opened Your tune. It now has one, labelled for what is there
   ("View 3 findings", "View 3 findings and saved tune", "View saved tune"). A stale analysis heartbeat no longer
   relabels a review that still has acceptable findings as "Previously saved tune".
2. Turn entry by speed findings were refused with "would exceed the Sonata's 25% feedforward limit". The check tested
   each turn point against the worst case of every other term at every speed, including highway centering above
   50 mph that never acts at that point's speed. Each point is now also checked frame by frame at its own speeds with
   the shaping the controller actually applies there, so a full step fits where it is truly inside 25%; points where
   the other terms act are still limited (test_sonata_turn_envelope). The 25% is Auto Learn's own learning bound;
   the panda torque limits and STEER_MAX are unchanged.
3. "This setting changed since the finding. Review the current value." gave no way forward. Galaxy now asks the
   device to run every offered finding through the exact Accept checks without saving (POST
   /api/settings/flm-finding/check) and shows the reason in place of an Accept button that could only fail. The
   message gives both values in Galaxy's units, and says when the learned tune was saved under different car
   parameters (a software update can change them) and so is not in use (test_flm_finding_checks, test_flm.mjs).
4. One learner per effect on the Sonata. The by-speed turn entry, curve exit and center response points move the
   same feedforward the older single-value settings move at every speed (turn_in_boost, crawl boost, curvy trim and
   window, unwind_taper, curvy relief/extra and window, center_taper_max, highway_center_taper_max), so one drive's
   symptom pushed the same correction through both. On the Sonata a symptom now votes only the by-speed point;
   older reviews' findings for those settings are withdrawn as "replaced by the by-speed setting" in Galaxy, listed
   after the other reasons. Saved values stay in use unchanged, and other controllers keep every older tuner
   (test_sonata_speed_ownership). The ff_gain/turn-in pairing is unchanged: it holds turn entry steady when ff_gain
   changes. The full-surface learner (fullSurfaces) has no runtime reader, so it cannot overlap.

## Dec 11 (later): seven more Sonata tuners (chat)

Each is a new Galaxy slider group under Your tune and an Auto Learn coordinate. All are Sonata-only, start at zero, and
at zero run the original arithmetic: with every new value at zero, the live command, the replayed command and every PID
term are byte-identical to the previous chat build on four 7 s drives (roll, braking, lane change, press and release).
The panda torque limits and STEER_MAX are unchanged; the command is still clipped to steer max.

| Setting | What it changes | What Auto Learn measures (and what it leaves to other settings) |
| --- | --- | --- |
| Road tilt compensation (±25%) | Scales the existing road-roll feedforward | The share of the recorded road roll the integral still holds on straights. A constant offset is the regression intercept, not tilt |
| Lane change steering (±25%) | Feedforward while the model is changing lanes | The response ratio during recorded model lane changes. The Sonata event classifier excludes the maneuver and buffers 0.5 s before and 1.5 s after |
| Curve lead by speed, 20-80 mph (±50 ms) | Extra setpoint lead on curve entry and exit | A time shift of the response whose size is right (0.85-1.15). A size error stays with the turn entry/exit points; below the predictor's speeds the predictor delay owns timing |
| Curve exit integral release (±50%) | The 2 m/s³ integral release rate on curve exit | Exit overshoot the remaining integral explains. Feedforward overshoot stays with the curve exit points |
| Braking and acceleration effect (±10%/(m/s²), ±2.5 m/s²) | Scales feedforward with longitudinal acceleration | The slope of the steady-curve response ratio against acceleration. Its mean stays with the curve gain |
| Lane bias by speed, 25-80 mph (±10 cm) | Adds to the lane bias correction | The lane offset on straights, at the nearest speed point. It replaces the single lane bias in learning (saved value kept, as for the Dec 11 ownership change) |
| Integral gain by speed, 10-80 mph (±50%) | Scales the integral gain at each speed | A curve-hold error that decays slowly (more) or overshoots through zero once (less). A constant error stays with the curve gain |

A window whose turn symptom the lead or release fit explains no longer also votes the turn entry/exit points, and one
the integral fit explains no longer votes understeer/oversteer. Votes go through the same three-window agreement,
native replay check and next-drive rollback as the other Sonata calibration settings.

The device records longitudinal acceleration and model lane-change state in `sonata_inputs_v2`.
Older v1 recordings still replay. A signal at 20 mph or above in a v1 recording can exclude a possible maneuver.
Only v2 samples can train lane-change gain or acceleration coupling. Both fits use the same inputs as controller replay.

Tests: flm/tests/test_sonata_extension.py (29) and galaxy/tests/test_flm_sonata_extension.mjs fail on the previous build and
pass now.

## Dec 11 follow-up on curve hold, timing and oscillations

Galaxy adds 19 Sonata settings under Your tune. Each starts at zero. Older profiles retain their original field order,
saved values and format until a new setting is used. The extended recording uses `route-sonata-response-v1`.

* Left and right steady curves each have points at 1, 5, 10, 20, 35, 50, 65 and 90 mph. A point changes sustained
  feedforward by up to six percentage points. The effect fades out at low lateral demand and during entry and exit.
  At crawl speed, demand can be too small to activate the setting. The last point holds above 90 mph.
* A measured response delay can offset the existing predictor by up to 20 ms at 10, 15 and 20 mph. The combined
  delay adjustment stays within 50 ms. The offsets fade out on straight requests, at 8.5 mph and below, and before
  curve lead becomes active. A new global delay proposal needs agreement from crawl speeds and at least two higher
  bands. A local proposal takes precedence when both are available.
* Slow wander (0.09–0.45 Hz) and faster chatter (0.6–3.5 Hz) require corroborating signal frequencies. They guide
  the existing center settings. There is no separate frequency gain.

The 25% route feedforward and threshold checks remain in use. This percentage applies to those stages. Other
controller terms can also affect the final steering command.

The nominal closed-loop simulation repeatedly saturated the baseline at 1 and 5 mph. A timing change at 5 mph could
send the simulated command to the opposite limit. For that reason this version omits dedicated 1 and 5 mph delay
sliders. In the revised sweep, changing local delay left the simulated commands identical at 1, 5 and 8.5 mph.
The simulation uses an approximate steering model. The result does not establish on-road tracking performance.
