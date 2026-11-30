# squilliam2 `best`: Sonata Hybrid build on StarPilot `testing`

Install URL: `installer.comma.ai/squilliam2/best` (branch `best`, always rebuilt
on top of `StarPilotHQ/StarPilot:testing`; `.github/workflows/sonata-sync-testing.yaml`
merges upstream every 6 hours).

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
| On straights the request itself carries the 0.5-2 Hz jitter the wheel follows | Built-in near-center request low-pass (tau 0.12-0.18 s above 20 m/s), bypassed in curves, turn-in/unwind and real manoeuvres; use 0 % Highway Smoothing |
| 14 % output taper near center weakens centering | 4 % taper, light derivative damping (KD 0.02-0.04 at speed) |
| Model path sits 13-33 cm left of lane center (highway/city) | Smooth always-on lane centering (no step engagement, soft deadband, low-passed target, 0.35 m/s^3 correction jerk, model authority 0.3) |
| Manual tune values switched off learning | Learning stays on with manual values; manual factor/friction still win where set |

Simulation (pure-Python closed loop, highway): same stability and steady-state
tracking as StarPilot, 3-4x less >2 Hz torque and ~15 % less 0.5-2 Hz torque.

## Auto Learn (FLM)

* Detection thresholds lowered to catch the measured symptoms (curve error
  0.20 -> 0.12, turn-in 0.16 -> 0.11, unwind 0.14 -> 0.10 m/s^2, curve windows
  from 10 m/s and 0.30 m/s^2, highway wobble from 20 m/s / 5 cycles).
* **Fast Auto Tune** (default On; `echo 0 > /data/params/d/FastAutoTune` turns it off): up to 4 % per drive
  (was 1 %), 4x vote strength, two agreeing windows (was three). Off restores
  the original policy. All envelopes, sign checks, replay checks and rollback
  are unchanged.
* **Overall review**: suggestions pool every compatible reviewed drive (up to 8);
  a direction needs 2/3 of voting drives and uses their median step. Galaxy
  shows "Overall review of your last N drives".
* Long drives (up to 360 segments / 6 h) are reviewed whole instead of refused.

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
