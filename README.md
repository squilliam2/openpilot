# sim-lab

Closed-loop lateral simulator used to tune the Sonata controller on `best` (2022 Sonata Hybrid Limited).
It is not part of the car software and is never installed on the comma.

- `sim/`, `sim4/`, `sim5/`: simulator, road cases (1-90 mph, turns, curves, lane changes, roundabouts,
  hairpins, ramps, winding roads, crosswind, banked curves) and scoring against the StarPilot controller.
- `sysid/`: fitted steering-response numbers for this car (no raw drive logs).
- `openpilot/`: snapshot of the controller modules the simulator runs.
- `rounds/current.json`: the round to evaluate; results go to branch `sim-results`.
