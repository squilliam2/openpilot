"""The Sonata writer must check PID and torque settings on both sides of each update."""
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.flm import native_baseline as native
from openpilot.starpilot.flm import native_refinement_wire as wire
from openpilot.starpilot.flm.runtime_adapter_registry import BASELINE_MAX, baseline_values


def controller():
  pid = NS(neg_limit=-2., pos_limit=2., _k_p=[[0., 20.], [.3, .5]], _k_i=[[0.], [.1]])
  torque = NS(latAccelFactor=2., latAccelOffset=0., friction=native._f32(.1), steeringAngleDeadzoneDeg=native._f32(.05))
  return NS(pid=pid, torque_params=torque, steer_max=1., ff_factor=1.25, kf=.0123,
            lateral_accel_from_torque=lambda steer, tune: steer * tune.latAccelFactor)


@pytest.mark.parametrize("gain", [(), ("kf",), ("ff_factor",), ("ff_factor", "kf")])
def test_snapshot_layout(gain):
  c = controller()
  for name in gain:
    delattr(c, name)
  for _ in range(3):
    assert native._sonata_snapshot(c) == (baseline_values(c), native.static_values(c))
    c.pid._k_p[1][0] += .1
    c.pid._k_i[1][0] += .1
    c.torque_params.latAccelFactor += .01
    c.pid.neg_limit -= .05


def test_envelope_and_nonfinite():
  c = controller()
  c.pid._k_p[1].extend([.1] * (BASELINE_MAX - len(baseline_values(c))))
  assert native._sonata_snapshot(c) == (baseline_values(c), native.static_values(c))
  c.pid._k_p[1].append(.1)
  for read in (baseline_values, native._sonata_snapshot):
    with pytest.raises(ValueError):
      read(c)
  for value in (float("nan"), float("inf"), float("-inf")):
    c = controller()
    for target, name in ((c, 'steer_max'), (c, 'kf'), (c, 'ff_factor'), (c.pid, 'neg_limit'), (c.pid, 'pos_limit'),
                         *((c.torque_params, key) for key in vars(c.torque_params))):
      old = getattr(target, name)
      setattr(target, name, value)
      with pytest.raises(ValueError):
        native._sonata_snapshot(c)
      setattr(target, name, old)
    c.pid._k_i[1][0] = value
    with pytest.raises(ValueError):
      native._sonata_snapshot(c)


@pytest.mark.parametrize("mutation", [None, "kp", "ki", "points", "maximum", "deadzone", "kf", "ff", "wrong_factor", "wrong_limit"])
def test_writer_receipt(monkeypatch, mutation):
  c = controller()
  cp = NS(carFingerprint='HYUNDAI_SONATA_HYBRID', lateralTuning=NS(torque=NS(latAccelFactor=2., friction=.1)))
  before = c.native_learning_baseline = baseline_values(c)
  fixed = native.static_values(c)
  now = 100_000_000
  values = tuple(map(native._f32, (2.1, .01, .11)))
  monkeypatch.setattr(native, 'native_source', lambda *_: (now, values))
  calls = []

  def write():
    calls.append(1)
    c.torque_params.latAccelFactor, c.torque_params.latAccelOffset, c.torque_params.friction = values
    c.pid.pos_limit = c.lateral_accel_from_torque(c.steer_max, c.torque_params)
    c.pid.neg_limit = c.lateral_accel_from_torque(-c.steer_max, c.torque_params)
    if mutation == "wrong_limit":
      c.pid.neg_limit -= .1
    elif mutation == "kp":
      c.pid._k_p[1][0] += .01
    elif mutation == "ki":
      c.pid._k_i[1][0] += .01
    elif mutation == "points":
      c.pid._k_p[0][1] += 1.
    elif mutation == "maximum":
      c.steer_max -= .01
    elif mutation == "deadzone":
      c.torque_params.steeringAngleDeadzoneDeg += .01
    elif mutation == "kf":
      c.kf += .01
    elif mutation == "ff":
      c.ff_factor -= .01
    elif mutation == "wrong_factor":
      c.torque_params.latAccelFactor -= .01
      c.pid.pos_limit = c.lateral_accel_from_torque(c.steer_max, c.torque_params)
      c.pid.neg_limit = c.lateral_accel_from_torque(-c.steer_max, c.torque_params)

  assert native.apply_native_refinement(c, cp, None, now_ns=now, apply=write)
  assert calls == [1]
  if mutation is not None:
    assert not hasattr(c, 'native_learning_refinement')
    assert not hasattr(c, 'native_learning_provenance')
    return
  after = baseline_values(c)
  receipt = c.native_learning_refinement
  assert receipt == native.NativeRefinement(before, before, after, fixed, now, now, values)
  assert native.accepts_refinement(c, receipt, before=before, after=after, now_ns=now)
  proof = wire.decode(wire.encode(c.native_learning_provenance))
  assert proof == wire.NativeProof(now, now, False, .01, values, before[1:4], after[1:4])
  assert native.checkpoint_native_valid(c, cp, now_ns=now)
  c.pid._k_i[1][0] += .001
  assert not native.checkpoint_native_valid(c, cp, now_ns=now)
  assert not native.accepts_refinement(c, receipt, before=before, after=after, now_ns=now)


@pytest.mark.parametrize('failure', ['derivative', 'speed', 'redistribute', 'later', 'none'])
def test_selected_sonata_writer_cannot_certify_changes_missing_from_flat_baseline(monkeypatch, failure):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory

  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  c, _ = SelectedControllerFactory(cp, 'sonata').create()
  torque = cp.lateralTuning.torque
  target = (native._f32(torque.latAccelFactor * 1.01), 0., torque.friction)
  now = 1_000_000_000
  before = baseline_values(c)
  monkeypatch.setattr(native, 'native_source', lambda *_: (now, target))

  def write():
    c.update_torque_parameters(*target)
    if failure == 'derivative':
      c.pid._k_d[1][0] += .02
    if failure == 'speed':
      c.pid._k_d[0][1] += 1.
    if failure == 'redistribute':
      p, i = c.pid._k_p, c.pid._k_i
      flat = p[0] + p[1] + i[0] + i[1]
      n = len(p[0]) - 1
      split = n + len(flat) // 2
      c.pid._k_p = [flat[:n], flat[n:2 * n]]
      c.pid._k_i = [flat[2 * n:split], flat[split:]]

  assert native.apply_native_refinement(c, cp, None, now_ns=now, apply=write)
  receipt, after = c.native_learning_refinement, baseline_values(c)
  assert before != after
  assert (receipt is not None) == (failure in ('none', 'later'))
  if failure == 'later':
    c.pid._k_d[1][0] += .02
  assert native.accepts_refinement(c, receipt, before=before, after=after, now_ns=now) == (failure == 'none')
  assert native.checkpoint_native_valid(c, cp, now_ns=now) == (failure == 'none')


@pytest.mark.parametrize("host", [False, True])
def test_sonata_checkpoint_checks_old_values_outside_the_compact_wire(monkeypatch, host):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory, capture_snapshot, restore_snapshot, snapshot_from_values

  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  factory = SelectedControllerFactory(cp, 'sonata')
  c, vm = factory.create()
  probe, replay_vm = factory.create()
  t = cp.lateralTuning.torque
  target = (native._f32(t.latAccelFactor * 1.0001), native._f32(.0001), t.friction)
  now = 1_000_000_000
  monkeypatch.setattr(native, 'native_source', lambda *_: (now, target))
  assert native.apply_native_refinement(c, cp, None, now_ns=now, apply=lambda: c.update_torque_parameters(*target), host=host)
  state = capture_snapshot(c, vm)
  compact = wire.encode(c.native_learning_provenance)
  assert compact and native.checkpoint_native_valid(c, cp, now_ns=now)

  def review(changes):
    saved = dict(state.values)
    for i, value in changes.items():
      saved[f'controller.native_learning_provenance.{11 + i}'] = value
    restore_snapshot(probe, replay_vm, snapshot_from_values(saved.items()))
    assert baseline_values(probe) == baseline_values(c)
    return native.checkpoint_native_valid(probe, cp, now_ns=now)

  assert review({})
  before = c.native_learning_refinement.before
  for index in (0, *range(4, len(before))):
    assert not review({index: before[index] + .125})
    assert wire.encode(probe.native_learning_provenance) == compact
  # A previous torque outside the evidence envelope cannot be trusted just
  # because the current tune and the applied PID limits are consistent.
  factor = native._f32(.5 * before[1])
  assert not review({1: factor, 5: -factor, 6: factor})
  assert not review({2: native._f32(.51)})
  assert not review({3: native._f32(-.01)})
  assert not review({2: .0001})  # Not representable by a Float32 source.
  assert not review(dict(enumerate(c.native_learning_refinement.after)))


@pytest.mark.parametrize("factor, learned", [(.699, .701), (1.301, 1.299)])
def test_sonata_host_can_reenter_native_envelope_after_manual_removal(tmp_path, factor, learned):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory
  from openpilot.starpilot.lateral.torque_runtime import TorqueHost, TorqueSource, runtime_enabled

  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  c, _ = SelectedControllerFactory(cp, 'sonata').create()
  t = cp.lateralTuning.torque
  params = NS(get_param_path=lambda key: str(tmp_path / key))
  override = tmp_path / 'SteerLatAccel'
  override.write_text(str(factor * t.latAccelFactor))
  assert runtime_enabled(cp, params)
  host = TorqueHost(params, cp, allow_learning=True)

  class Source(dict):
    def all_checks(self, names):
      return all(name in self for name in names)
  source = Source()
  for i in range(100):
    tune = host.sample(source, now_ns=1_000_000_000 + i * 10_000_000, lat_active=True)
    assert tune.source == TorqueSource.USER
    host.apply(c, tune)
  assert not native.effective_native_valid(c, cp)
  assert not c.native_learning_provenance
  override.write_text(str(t.latAccelFactor))
  now = 2_000_000_000
  name = 'lateralTorqueParameters'
  source.logMonoTime = {name: now}
  source.recv_time = {name: 2.}
  source[name] = NS(version=1, valid=True, useParams=True, latAccelFactorFiltered=native._f32(learned * t.latAccelFactor),
                    latAccelOffsetFiltered=t.latAccelOffset, frictionCoefficientFiltered=t.friction)
  tune = host.sample(source, now_ns=now, lat_active=True)
  assert host.settings.user_factor is None and tune.source == TorqueSource.LEARNED
  assert native.apply_native_refinement(c, cp, source, now_ns=now, apply=lambda: host.apply(c, tune), host=True)
  assert native.effective_native_valid(c, cp)
  assert c.native_learning_provenance and native.checkpoint_native_valid(c, cp, now_ns=now)


def test_sonata_native_clock_matches_writer_on_reentry_and_host_ramp(monkeypatch):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory

  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  c, _ = SelectedControllerFactory(cp, 'sonata').create()
  t = cp.lateralTuning.torque
  target = (native._f32(t.latAccelFactor * 1.0001), native._f32(.0001), t.friction)
  partial = (target[0], native._f32(.00005), target[2])
  later = (native._f32(t.latAccelFactor * 1.0002), target[1], target[2])
  now = 1_000_000_000

  def write(stamp, when, requested, actual, host):
    monkeypatch.setattr(native, 'native_source', lambda *_: (stamp, requested))
    return native.apply_native_refinement(c, cp, None, now_ns=when, apply=lambda: c.update_torque_parameters(*actual), host=host)

  assert write(now - 1, now, target, partial, True)
  assert native.checkpoint_native_valid(c, cp, now_ns=now)
  first = c.native_learning_provenance
  assert write(now - 1, now + 10_000_003, target, target, True)
  second = c.native_learning_provenance
  assert first != second
  assert native.checkpoint_native_valid(c, cp, now_ns=now + 10_000_003, previous=first)
  assert not write(now - 1, now + 11_000_000, later, later, True)
  assert not write(now - 2, now + 12_000_000, target, target, True)
  # A no-op can update the tick without updating the receipt.
  assert write(now - 1, now + 14_000_000, target, target, True)
  assert c.native_learning_provenance == second
  after_gap = now + 8_123_456_789
  assert write(after_gap, after_gap, later, later, False)
  third = c.native_learning_provenance
  assert third[6] == (after_gap - now - 14_000_000) / 1e9
  assert native.checkpoint_native_valid(c, cp, now_ns=after_gap, previous=second)
  for value in (8e34, .01000000001, 10.0, 1e-10):
    c.native_learning_provenance = third[:6] + (value,) + third[7:]
    assert not native.checkpoint_native_valid(c, cp, now_ns=after_gap)

  # Test an otherwise valid next receipt with an impossible source or elapsed time.
  assert write(after_gap + 10_000_000, after_gap + 10_000_000, target, target, False)
  fourth = c.native_learning_provenance
  assert native.checkpoint_native_valid(c, cp, now_ns=after_gap + 10_000_000, previous=third)
  for forged in (fourth[:1] + native._words(after_gap) + fourth[3:],
                 fourth[:1] + native._words(after_gap - 1) + fourth[3:],
                 fourth[:6] + (.010000001,) + fourth[7:]):
    c.native_learning_provenance = forged
    assert native.checkpoint_native_valid(c, cp, now_ns=after_gap + 10_000_000)
    assert not native.checkpoint_native_valid(c, cp, now_ns=after_gap + 10_000_000, previous=third)


@pytest.mark.parametrize("ticks", (1, 9_999_999, 50_000_000, 1 << 52, (1 << 53) - 1, (1 << 55) + 7, (1 << 64) - 2))
def test_sonata_writer_clock_allows_representable_intervals(ticks):
  assert native._sonata_writer_clock(1, ticks + 1, ticks / 1e9, (), ())
  assert native._sonata_writer_clock(1, 1, .01, (), ())


@pytest.mark.parametrize("host", [False, True])
def test_sonata_original_live_receipt_cannot_rewind_past_previous_application(monkeypatch, host):
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.hyundai.values import CAR
  from openpilot.starpilot.flm.controller_replay import SelectedControllerFactory

  cp = interfaces[CAR.HYUNDAI_SONATA_HYBRID].get_non_essential_params(CAR.HYUNDAI_SONATA_HYBRID).as_reader()
  controller, _ = SelectedControllerFactory(cp, 'sonata').create()
  base = cp.lateralTuning.torque
  first = (native._f32(base.latAccelFactor + .0001), native._f32(.0001), base.friction)
  later = (native._f32(base.latAccelFactor + .0002), native._f32(.0002), base.friction)
  now = 2_000_000_000

  def issue(source, when, target):
    monkeypatch.setattr(native, 'native_source', lambda *_: (source, target))
    assert native.apply_native_refinement(controller, cp, None, now_ns=when, host=host,
                                          apply=lambda: controller.update_torque_parameters(*target))
    return controller.native_learning_provenance

  previous = issue(now - 60_000_000, now, first)
  end = now + 10_000_000
  live = issue(now + 5_000_000, end, later)
  assert live[6] == .01
  assert native.checkpoint_native_valid(controller, cp, now_ns=end, previous=previous, state_ns=end - 1)
  for seconds in (.010000001, .02, .05):
    controller.native_learning_provenance = live[:6] + (seconds,) + live[7:]
    assert not native.checkpoint_native_valid(controller, cp, now_ns=end, previous=previous, state_ns=end - 1)

  # In replay, carState can rewind a no-op tick. Its timestamp is also
  # the writer's application time. A first checkpoint has no prior clock.
  controller, _ = SelectedControllerFactory(cp, 'sonata').create()
  assert issue(now - 60_000_000, now, first) == previous
  assert issue(now - 60_000_000, now - 30_000_000, first) == previous
  replay = issue(now + 5_000_000, end, later)
  assert replay[6] == .04
  assert native.checkpoint_native_valid(controller, cp, now_ns=end, previous=previous, state_ns=end)
  assert native.checkpoint_native_valid(controller, cp, now_ns=end, previous=previous)
  assert native.checkpoint_native_valid(controller, cp, now_ns=end)
