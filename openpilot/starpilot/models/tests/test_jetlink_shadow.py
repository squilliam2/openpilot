"""A Jetlink link that comes back while openpilot is in control: the large model warms up beside the small one and
takes over only once their plans agree (jetlink's joining shadow, StarPilot's jetlink_shadow)."""
import logging
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from jetlink.client import LateReplies
from jetlink.comma import gadget
from jetlink.openpilot import joining
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.starpilot.models import jetlink_shadow

LOG = logging.getLogger("test_jetlink_shadow")


def plan(offset=0.0, yaw_rate=0.0, accel=0.0, speed=30.0):
  out = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), dtype=np.float32)
  out[0, :, Plan.VELOCITY.start] = speed
  out[0, :, Plan.POSITION.start + 1] = offset
  out[0, :, Plan.ORIENTATION_RATE.start + 2] = yaw_rate
  out[0, :, Plan.ACCELERATION.start] = accel
  return {"plan": out, "pose": np.array([[float(speed), 0., 0., 0., 0., 0.]]), "pose_stds": np.full((1, 6), .1)}


def desire(index=0):
  vec = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
  vec[index] = 1
  return {"desire_pulse": vec}


class TestHybridAgreement:
  @staticmethod
  def agreement(monkeypatch, fingerprint="HYUNDAI_SONATA_HYBRID", version="v12"):
    from opendbc.car.structs import car
    from openpilot.starpilot.aol.wire import encode_intent, IntentState
    from openpilot.starpilot.models.tests.jetlink_fixture import AXES_IDLE, rule
    from openpilot.starpilot.models.runner import CatalogModelState
    intent = encode_intent(IntentState("test", 1, 10, 20, 30, True, False, False, True, True))
    op = rule({"selfdriveState": SimpleNamespace(enabled=True, active=True)},
              {"aolIntentWire": intent, "aolAxisState": AXES_IDLE})
    cp = car.CarParams.new_message(carFingerprint=fingerprint).to_bytes()
    monkeypatch.setattr(op, "get", lambda key: cp if key == "CarParams" else None)
    check = op.engaged_swap()
    small = object.__new__(CatalogModelState)
    small.behavior_version, small.input_queues, small.npy = version, {}, {}
    op.small_reset(small)
    assert op.in_control()
    return check

  @staticmethod
  def inputs():
    return dict(desire(), action_t=np.array([.34, .525]), lateral_control_params=np.array([30., .265]), prev_action=np.zeros(2))

  @pytest.mark.parametrize("duration", [.06, .4])
  def test_early_turn_or_unwind_before_the_plan_average(self, monkeypatch, duration):
    t = jetlink_shadow.T_IDXS
    big = plan()
    p = big["plan"][0]
    p[:, Plan.ORIENTATION_RATE.start + 2] = (.56 / 30.) * (t <= duration)
    p[:, Plan.T_FROM_CURRENT_EULER.start + 2] = (.56 / 30.) * np.minimum(t, duration)
    p[:, Plan.VELOCITY.start + 1] = .56 * np.minimum(t, duration)
    p[:, Plan.POSITION.start + 1] = .56 * np.where(t <= duration, .5 * t**2, duration * (t - .5 * duration))
    inputs = self.inputs()
    assert self.agreement(monkeypatch, "HYUNDAI_SONATA")(plan(), big, inputs)
    check = self.agreement(monkeypatch)
    assert check(plan(), plan(), inputs)
    assert not check(plan(), big, inputs)
    assert not check(big, plan(), inputs)

  def test_initial_braking_and_stop_intent(self, monkeypatch):
    check = self.agreement(monkeypatch)
    big = plan()
    big["plan"][0, 0, Plan.ACCELERATION.start] = -3.
    assert jetlink_shadow.plans_agree(plan(), big, self.inputs())
    assert not check(plan(), big, self.inputs())
    near_stop = dict(self.inputs(), lateral_control_params=np.array([.21, .265]))
    assert not check(plan(speed=.32), plan(speed=.32), near_stop)

  @pytest.mark.parametrize("a0,agrees", [(-.2, True), (-1., False), (-2., False)])
  def test_the_raw_acceleration_not_its_smoothed_share(self, monkeypatch, a0, agrees):
    # the smoothed actions differ by 0.15 of this (LONG_SMOOTH_SECONDS): 2 m/s^2 of raw command apart reads as 0.31,
    # and the switch then moves the command the whole 2 m/s^2 within a second
    check = self.agreement(monkeypatch)
    big = plan()
    big["plan"][0, 0, Plan.ACCELERATION.start] = a0
    assert jetlink_shadow.plans_agree(plan(), big, self.inputs())
    assert check(plan(), big, self.inputs()) is agrees

  def test_disagreement_or_missing_final_evidence_restarts_the_streak(self, joined, monkeypatch):
    check = self.agreement(monkeypatch)
    big = FakeBig()
    state, _, _ = joined(big, in_control=True, agree=check, strained=lambda: None)
    # This test controls the disagreement streak. Wall-clock scheduler
    # stalls in the runner would independently reset it. Test those in
    # test_recheck_the_actual_promotion_frame with an explicit stall.
    monkeypatch.setattr(joining, "time", SimpleNamespace(monotonic=lambda: 100.))
    state._ask_in_control = check.adapter.in_control
    inputs = self.inputs()
    frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES - 1, inputs)
    big.answer = plan()
    big.answer["plan"][0, 0, Plan.ORIENTATION_RATE.start + 2] = .03
    assert frames(state, 1, inputs)[0]["who"] == "small"
    assert state._shadow_agreed == 0 and state._promote_why is None
    big.answer = plan()
    frames(state, joining.SHADOW_AGREE_FRAMES, inputs)
    assert state._promote_why is not None
    assert frames(state, 1, desire())[0]["who"] == "small"
    assert state._shadow_agreed == 0 and state._promote_why is None
    frames(state, joining.SHADOW_AGREE_FRAMES, inputs)
    assert frames(state, 1, inputs)[0]["who"] == "big"

  def warm_hybrid(self, joined, monkeypatch):
    check = self.agreement(monkeypatch)
    big = FakeBig()
    state, _, _ = joined(big, in_control=True, agree=check, strained=lambda: None)
    # Scheduler contention in the test runner is unrelated to the injected stall.
    monkeypatch.setattr(joining, "time", SimpleNamespace(monotonic=lambda: 100.))
    state._ask_in_control = check.adapter.in_control
    state._ahead = check.adapter.answer_ahead
    resets = []
    state._reset_small = lambda: resets.append(True)
    frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES, self.inputs())
    assert state._shadow is big and state._promote_why
    return state, big, resets

  @pytest.mark.parametrize("fault", ["late", "lat", "long", "cold", "nan", "missing", "sigma", "stalled", "empty"])
  def test_recheck_the_actual_promotion_frame(self, joined, monkeypatch, fault):
    state, big, resets = self.warm_hybrid(joined, monkeypatch)
    if fault == "late":
      big.held_at.add(big.ended + 1)
    elif fault == "lat":
      big.answer = plan(yaw_rate=.02)
    elif fault == "long":
      big.answer = plan(accel=-.8)
    elif fault == "cold":
      big.answer["pose"][0, 0] = .01
    elif fault == "nan":
      big.answer["pose_stds"][0, 0] = np.nan
    elif fault == "missing":
      del big.answer["pose"]
    elif fault == "sigma":
      big.answer["pose_stds"][0, 0] = 0.
    elif fault == "empty":
      big.end = lambda **kw: None
    else:
      end = big.end
      def stall(**kw):
        answer = end(**kw)
        state._frame_at -= .2
        return answer
      big.end = stall
    n = state._small.frames
    h = state.handovers
    result = frames(state, 1, self.inputs())[0]
    assert result["who"] == "small" and state._small.frames == n + 1
    assert not resets and state._active is state._small and state.handovers == h
    assert state._shadow is big and state._shadow_agreed == 0 and state._promote_why is None

  @pytest.mark.parametrize("fault", ["lost", "held", "pose", "strain", "none"])
  def test_one_frame_after_checked_promotion(self, joined, monkeypatch, fault):
    state, big, resets = self.warm_hybrid(joined, monkeypatch)
    n = state._small.frames
    assert frames(state, 1, self.inputs())[0]["who"] == "big"
    assert state._active is big and state._small.frames == n + 1
    assert not big.driven and not big.warming and state._answer is None
    if fault == "lost":
      def lost(*args):
        raise OSError("disconnect")
      big.run = lost
    elif fault == "held":
      big.held = True
    elif fault == "pose":
      big.answer["pose"][0, 0] = 0.
    elif fault == "strain":
      state.frame_drop_ratio = joining.DROP_LIMIT + .01
    output = frames(state, 1, self.inputs())[0]
    if fault == "none":
      assert output["who"] == "big" and state._answer is output
      # Beyond the last shared frame the local model must warm up normally.
      state.frame_drop_ratio = joining.DROP_LIMIT + .01
      assert frames(state, 1, self.inputs())[0]["who"] == "big"
      assert resets == [True] and state._bridge == joining.BRIDGE_FRAMES - 1
    else:
      assert output["who"] == "small" and state._small.frames == n + 2
      assert state._active is state._small and not resets and state._bridge is None

  def test_even_small_braking_difference_rechecked_at_takeover(self, joined, monkeypatch):
    state, big, resets = self.warm_hybrid(joined, monkeypatch)
    prev = dict(self.inputs(), prev_action=np.array([0., -.6]))
    big.answer = plan(accel=.1)
    big.answer["plan"][0, :, Plan.VELOCITY.start] += .1 * jetlink_shadow.T_IDXS
    assert state._agree(plan(), big.answer, prev)
    assert frames(state, 1, prev)[0]["who"] == "small"
    assert not resets and state._shadow is big and state._shadow_agreed == 0
    big.answer = plan(accel=-.1)
    big.answer["plan"][0, :, Plan.VELOCITY.start] -= .1 * jetlink_shadow.T_IDXS
    assert frames(state, joining.SHADOW_AGREE_FRAMES + 1, prev)[-1]["who"] == "big"

  def test_pose_gate_scope_and_bounds(self, monkeypatch):
    assert self.agreement(monkeypatch, "HYUNDAI_SONATA").handover_ready is None
    valid = self.agreement(monkeypatch).handover_ready
    for speed in (15., 30., 45.):
      assert valid(plan(speed=speed), self.inputs())
    for speed in (-30., 0., 14., 46., np.nan, np.inf):
      assert not valid(plan(speed=speed), self.inputs())
    assert valid(plan(speed=0.), dict(self.inputs(), lateral_control_params=np.array([0., .265])))
    assert not valid(plan(speed=30.), dict(self.inputs(), lateral_control_params=np.array([0., .265])))
    assert not valid(plan(), desire())
    assert not valid(None, self.inputs())
    for key in ("pose", "pose_stds"):
      for bad in ([], np.zeros((2, 6)), np.full((1, 6), "str"), np.full((1, 6), 1001.)):
        assert not valid(dict(plan(), **{key: bad}), self.inputs())

  def test_unsupported_or_missing_evidence(self, monkeypatch):
    assert self.agreement(monkeypatch, "") is None
    assert not self.agreement(monkeypatch, version="v9")(plan(), plan(), self.inputs())
    check = self.agreement(monkeypatch)
    for key in ("action_t", "prev_action", "lateral_control_params"):
      inputs = self.inputs()
      del inputs[key]
      assert not check(plan(), plan(), inputs)
      for bad in ([0.1], ["nan", "0"], [np.nan, 0.]):
        inputs[key] = bad
        assert not check(plan(), plan(), inputs)
    assert not check(plan(), plan(), dict(self.inputs(), action_t=np.array([-.1, .525])))
    assert not check(plan(), plan(), dict(self.inputs(), desire_pulse=desire(1)["desire_pulse"]))


class TestPlansAgree:
  def test_the_same_plan_agrees(self):
    assert jetlink_shadow.plans_agree(plan(), plan(), desire())

  @pytest.mark.parametrize("big", [plan(offset=0.5), plan(yaw_rate=0.01), plan(accel=0.6)])
  def test_a_different_path_or_speed_does_not(self, big):
    # 0.5 m apart, 0.3 m/s^2 of lateral acceleration at 30 m/s, 0.6 m/s^2 of acceleration
    assert not jetlink_shadow.plans_agree(plan(), big, desire())

  def test_small_differences_agree(self):
    assert jetlink_shadow.plans_agree(plan(), plan(offset=0.1, yaw_rate=0.004, accel=0.1), desire())

  @pytest.mark.parametrize("index", [1, 2, 3, 4, 5, 6])
  def test_never_during_a_turn_or_lane_change(self, index):
    assert not jetlink_shadow.plans_agree(plan(), plan(), desire(index))

  def test_plans_it_cannot_compare_never_agree(self):
    assert not jetlink_shadow.plans_agree({}, plan(), desire())
    assert not jetlink_shadow.plans_agree(plan(), {"plan": np.zeros((1, 10, 15))}, desire())
    broken = plan()
    broken["plan"][0, 3, 0] = np.nan
    assert not jetlink_shadow.plans_agree(plan(), broken, desire())

  def test_the_environment_can_turn_it_off(self, monkeypatch):
    assert jetlink_shadow.enabled()
    monkeypatch.setenv("JETLINK_ENGAGED_SWAP", "0")
    assert not jetlink_shadow.enabled()


class FakeSmall:
  def __init__(self):
    self.frames = 0
    self.lat_delay = 0.0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.frames += 1
    return {"who": "small", **plan()}


class FakeBig:
  """The parts of JetlinkModelState the joining state drives. `held_at`: shadow frames whose answer is late."""
  def __init__(self, answer=None, behind_at=None, fail_at=None, held_at=()):
    self.answer = answer if answer is not None else plan()
    self.behind_at, self.fail_at, self.held_at = behind_at, fail_at, set(held_at)
    self.holds_forgotten = 0
    self.client = SimpleNamespace(dead=False, leave=lambda *a, **k: None, close=lambda: None)
    self.spec = SimpleNamespace(sha256=None, checkpoint=None)
    self.trips = None
    self.lat_delay = 0.0
    self.chestnut = True
    self.held = False
    self.behind = None
    self.ahead_paused = False
    self.ended = 0
    self.shadow_ends = 0
    self.driven = 0
    self.closed = False

  def prepare(self, bufs, transforms, inputs):
    if self.fail_at is not None and self.ended + 1 >= self.fail_at:
      raise RuntimeError("link gone")

  def send(self, want_telemetry=False):
    pass

  def end(self, after_enqueue=None, shadow=False):
    self.ended += 1
    self.shadow_ends += shadow
    self.held = self.ended in self.held_at
    if self.behind_at is not None and self.ended >= self.behind_at:
      self.behind = "held frame 5 of the first 20"
    return {"who": "big", **self.answer}

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.driven += 1
    return {"who": "big", **self.answer}

  def stop_ahead(self, wait=True):
    pass

  def forget_holds(self):
    self.holds_forgotten += 1

  def close(self):
    self.closed = True


class Progress:
  def report(self, *args, **kwargs):
    pass

  def clear(self):
    pass


@pytest.fixture
def joined(tmp_path, monkeypatch):
  monkeypatch.setattr(gadget, "MODELD", tmp_path / "modeld.json")
  monkeypatch.setattr(gadget, "host_attached", lambda: True)
  monkeypatch.setattr(gadget, "cc_orientation", lambda: 1)
  states = []

  def make(big, in_control, agree=jetlink_shadow.plans_agree, strained=None):
    control = {"value": in_control}
    built = []

    def build(client, spec):
      built.append(big)
      return big

    state = joining.JoiningModelState(FakeSmall(), connect=lambda should_stop=None: (big.client, big.spec), build=build,
                                      progress=Progress(), log=LOG, in_control=lambda: control["value"], agree=agree,
                                      strained=strained)
    states.append(state)
    deadline = time.monotonic() + 5
    while state._joined is None:
      assert time.monotonic() < deadline, "the join never landed"
      time.sleep(0.01)
    return state, control, built

  yield make
  for state in states:
    state.close()


def frames(state, n, inputs=None):
  return [state.run({}, {}, desire() if inputs is None else inputs) for _ in range(n)]


def test_without_an_agreement_test_the_swap_waits_for_a_window(joined):
  big = FakeBig()
  state, control, built = joined(big, in_control=True, agree=None)
  outs = frames(state, 100)
  assert all(out["who"] == "small" for out in outs) and not built and state._shadow is None
  control["value"] = False
  assert frames(state, 1)[0]["who"] == "big"


def test_engaged_the_large_model_warms_up_and_takes_over_once_the_plans_agree(joined):
  big = FakeBig()
  state, control, _ = joined(big, in_control=True)
  warm = frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES)
  # the small model drives every frame of the warm-up, and the large one sees every one of them
  assert all(out["who"] == "small" for out in warm)
  assert big.shadow_ends == joining.SHADOW_MIN_FRAMES
  # the frame that earned the switch is the small model's, and modeld reads it as the small model's (action
  # function, modelV2.big): the large model drives from the next frame
  assert state._shadow is big and state._active is state._small and not state.chestnut
  assert state._promote_why is not None and big.ahead_paused is True
  assert frames(state, 1)[0]["who"] == "big" and big.driven == 1
  assert state._shadow is None and state._active is big and state.chestnut and big.ahead_paused is False
  # it starts its hand-back count afresh, and the runtime record says running from this frame, not joining
  assert big.holds_forgotten == 1 and state._output_at >= state._joined_at > 0


def test_late_replies_of_the_warm_up_are_not_counted_as_driving(joined):
  big = FakeBig()
  big.client.late_replies = LateReplies()
  big.client.late_replies.record(40_000, 1_000, 45_000)
  state, control, _ = joined(big, in_control=True)
  frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES + 1)
  assert state._active is big
  assert big.client.late_replies.count == 0


def test_a_late_answer_starts_the_agreement_run_again(joined):
  late = joining.SHADOW_MIN_FRAMES - 3
  big = FakeBig(held_at={late})
  state, control, _ = joined(big, in_control=True)
  frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES)
  assert state._promote_why is None and state._shadow_agreed == 3
  frames(state, joining.SHADOW_AGREE_FRAMES - 3)
  assert state._promote_why is not None
  assert frames(state, 1)[0]["who"] == "big"


def test_engaged_plans_that_do_not_agree_never_take_over(joined, monkeypatch):
  big = FakeBig(answer=plan(offset=1.0))
  state, control, _ = joined(big, in_control=True)
  outs = frames(state, joining.SMALL_WARMUP_FRAMES + 3 * joining.SHADOW_MIN_FRAMES)
  assert all(out["who"] == "small" for out in outs) and state._shadow is big
  # after SHADOW_MAX_S the link waits SHADOW_RETRY_S, or for a window
  monkeypatch.setattr(state, "_shadow_since", time.monotonic() - joining.SHADOW_MAX_S - 1)
  assert frames(state, 1)[0]["who"] == "small"
  assert state._shadow is None and state._active is state._small
  assert state._shadow_next > time.monotonic() + joining.SHADOW_RETRY_S - 2


def test_a_lane_change_holds_the_switch(joined):
  big = FakeBig()
  state, control, _ = joined(big, in_control=True)
  outs = frames(state, joining.SMALL_WARMUP_FRAMES + 2 * joining.SHADOW_MIN_FRAMES, inputs=desire(3))
  assert all(out["who"] == "small" for out in outs) and state._shadow is big
  frames(state, joining.SHADOW_AGREE_FRAMES + 1)
  assert state._active is big


def test_a_window_swaps_the_warming_model_in_at_once(joined):
  big = FakeBig(answer=plan(offset=1.0))
  state, control, _ = joined(big, in_control=True)
  frames(state, joining.SMALL_WARMUP_FRAMES + 5)
  assert state._shadow is big
  control["value"] = False
  assert frames(state, 1)[0]["who"] == "big"


def test_a_warming_model_that_falls_behind_is_let_go(joined):
  big = FakeBig(behind_at=8)
  state, control, _ = joined(big, in_control=True)
  outs = frames(state, joining.SMALL_WARMUP_FRAMES + 20)
  assert all(out["who"] == "small" for out in outs)
  assert state._shadow is None and state._active is state._small and state._lags == 1


def test_a_warming_model_whose_link_fails_is_let_go_and_the_frame_still_runs(joined):
  big = FakeBig(fail_at=5)
  state, control, _ = joined(big, in_control=True)
  outs = frames(state, joining.SMALL_WARMUP_FRAMES + 10)
  assert all(out["who"] == "small" for out in outs) and len(outs) == state._small.frames
  assert state._shadow is None and state._drops == 1


def test_close_lets_go_of_a_warming_model(joined):
  big = FakeBig(answer=plan(offset=1.0))
  state, control, _ = joined(big, in_control=True)
  frames(state, joining.SMALL_WARMUP_FRAMES + 2)
  assert state._shadow is big
  state.close()
  assert big.closed and state._shadow is None


def test_the_warp_guard_keeps_one_dispatch_at_a_time():
  # the early warp's thread holds the guard through its dispatch; the frame loop's warp waits for it
  from types import MethodType
  from openpilot.starpilot.models import runner
  calls = []
  small = SimpleNamespace(_mapped_camera_transforms=False, npy={"tfm": np.zeros((3, 3)), "big_tfm": np.zeros((3, 3))},
                          vision_input_names=("img", "big_img"), _blob_cache={("img", 1): "a", ("big_img", 2): "b"},
                          warp_input_keys=(), input_queues={}, warp_enqueue=lambda **kw: calls.append(kw) or "warped")
  small.warp_frames = MethodType(runner.CatalogModelState.warp_frames, small)
  done = threading.Event()
  with runner.WARP_GUARD:
    worker = threading.Thread(target=lambda: (small.warp_frames((1, 2), np.eye(3), np.eye(3)), done.set()))
    worker.start()
    assert not done.wait(0.1) and calls == []
  assert done.wait(2) and calls == [{"frame": "a", "big_frame": "b"}]
  worker.join(2)


def test_a_dropped_camera_frame_ends_the_warm_up_and_keeps_the_link(joined):
  big = FakeBig(answer=plan(offset=1.0))
  state, control, _ = joined(big, in_control=True)
  frames(state, joining.SMALL_WARMUP_FRAMES + 5)
  assert state._shadow is big
  state.frame_drop_ratio = 0.005   # one dropped frame, as modeld's filter has it
  outs = frames(state, 3)
  assert all(out["who"] == "small" for out in outs) and len(outs) == 3
  assert state._shadow is None and state._active is state._small and state._strains == 1
  # not a fault of the link or the host: no drop or lag counted, no backoff, and the next try waits SHADOW_RETRY_S
  assert state._drops == 0 and state._lags == 0
  assert joining.SHADOW_RETRY_S - 2 < state._shadow_next - time.monotonic() <= joining.SHADOW_RETRY_S


def test_a_strained_comma_never_starts_a_warm_up_and_a_window_still_switches(joined):
  big = FakeBig()
  state, control, built = joined(big, in_control=True, strained=lambda: "driver monitoring at 15.0 Hz")
  outs = frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES)
  assert all(out["who"] == "small" for out in outs) and not built and state._shadow is None
  control["value"] = False
  assert frames(state, 1)[0]["who"] == "big"


def test_strain_mid_warm_up_ends_it_and_tries_back_off_until_the_drive_waits_for_a_window(joined, monkeypatch):
  big = FakeBig(answer=plan(offset=1.0))
  strain = {"why": None}
  state, control, _ = joined(big, in_control=True, strained=lambda: strain["why"])
  waits = []
  for _ in range(joining.SHADOW_STRAINS):
    while state._shadow is None:
      monkeypatch.setattr(state, "_shadow_next", 0.0)
      with state._lock:
        state._joined = (big.client, big.spec)
      frames(state, 1)
    strain["why"] = "driver monitoring at 15.0 Hz"
    frames(state, 1)
    strain["why"] = None
    assert state._shadow is None
    waits.append(state._shadow_next - time.monotonic())
  # each try waits twice as long as the one before
  assert waits[1] > 1.8 * waits[0] and waits[2] > 1.8 * waits[1]
  assert state._strains == joining.SHADOW_STRAINS and state._drops == 0 and state._lags == 0
  # past SHADOW_STRAINS no warm-up starts this drive, however long it waits
  monkeypatch.setattr(state, "_shadow_next", 0.0)
  with state._lock:
    state._joined = (big.client, big.spec)
  frames(state, 5)
  assert state._shadow is None and state._active is state._small
  control["value"] = False
  assert frames(state, 1)[0]["who"] == "big"


class FakeDmMessages:
  """The driver monitoring socket: messages queue until a look reads them all out."""
  def __init__(self):
    self.pending = 0

  def __call__(self):
    count, self.pending = self.pending, 0
    return count


class TestDriverMonitoringRate:
  def run(self, dm_hz, seconds, look_hz=20.0, start=0.0, rate=None, dm=None, now=None, phase=0.0, jitter=0.0):
    """Looks once per modeld frame (look_hz) while the driver monitoring model publishes at dm_hz, its first message
    phase seconds after start and each one up to jitter seconds late."""
    dm = dm or FakeDmMessages()
    now = now if now is not None else {"t": start}
    rate = rate or jetlink_shadow.DriverMonitoringRate(read=dm, clock=lambda: now["t"])
    answers, k = [], 0
    for i in range(int(seconds * look_hz)):
      now["t"] = start + i / look_hz
      while dm_hz and start + phase + k / dm_hz + (jitter if k % 2 else 0.0) <= now["t"]:
        dm.pending += 1
        k += 1
      answers.append(rate())
    return answers, rate, dm, now

  def test_a_model_at_its_rate_lets_a_warm_up_run_once_counted(self):
    answers, *_ = self.run(20.0, 4.0)
    assert answers[0] == "measuring the driver monitoring rate"
    assert all(answer is None for answer in answers[int(2.1 * 20):])

  @pytest.mark.parametrize("dm_hz", [0.0, 10.0, 15.0, 17.0])
  def test_a_slow_or_missing_model_stops_it(self, dm_hz):
    answers, *_ = self.run(dm_hz, 4.0)
    assert all(answer for answer in answers)

  def test_a_gap_between_looks_starts_the_count_again(self):
    answers, rate, dm, now = self.run(20.0, 3.0)
    assert answers[-1] is None
    # a modeld stall of half a second: the messages in it were not seen one by one
    answers, *_ = self.run(20.0, 1.0, start=now["t"] + 0.5, rate=rate, dm=dm, now=now)
    assert answers[0] == "measuring the driver monitoring rate"
    # and the restarted count needs a full window before it lets a warm-up run again
    answers, *_ = self.run(20.0, 1.5, start=now["t"] + 0.05, rate=rate, dm=dm, now=now)
    assert answers[0] == "measuring the driver monitoring rate" and answers[-1] is None

  @pytest.mark.parametrize("jitter", [0.004, 0.012, 0.03])
  def test_messages_on_both_sides_of_a_look_are_all_counted(self, jitter):
    # 20 Hz whose messages land just before and just after modeld's frame: two between some looks, none between others
    # (a reader that keeps only the newest message counts this as 13-17 Hz)
    answers, *_ = self.run(20.0, 4.0, phase=0.05 - jitter / 2, jitter=jitter)
    assert all(answer is None for answer in answers[int(2.1 * 20):])

  @pytest.mark.parametrize("dm_hz", [15.0, 17.0])
  def test_bunched_messages_do_not_hide_a_slow_model(self, dm_hz):
    answers, *_ = self.run(dm_hz, 4.0, phase=0.02, jitter=0.03)
    assert all(answer for answer in answers)

  def test_the_real_socket_keeps_every_message(self):
    from openpilot.cereal import messaging
    from openpilot.common.prefix import OpenpilotPrefix
    with OpenpilotPrefix():
      pm = messaging.PubMaster([jetlink_shadow.DM_SERVICE])
      read = jetlink_shadow._dm_messages()
      for _ in range(3):
        pm.send(jetlink_shadow.DM_SERVICE, messaging.new_message(jetlink_shadow.DM_SERVICE))
      assert read() == 3
      assert read() == 0

  def test_off_with_the_environment(self, monkeypatch):
    assert isinstance(jetlink_shadow.strain_check(), jetlink_shadow.DriverMonitoringRate)
    monkeypatch.setenv("JETLINK_ENGAGED_SWAP", "0")
    assert jetlink_shadow.strain_check() is None


def test_invalid_car_control_never_allows_a_switch(joined):
  from openpilot.starpilot.models.tests.jetlink_fixture import rule
  op = rule()
  op._sm.valid['carControl'] = False
  assert op.in_control()
  state, _, _ = joined(FakeBig(), in_control=True, agree=jetlink_shadow.PlanAgreement(op), strained=lambda: None)
  state._ask_in_control = op.in_control
  out = frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES + 1)
  assert all(o['who'] == 'small' for o in out)


def test_camera_loss_at_handover(joined):
  state = warm(joined)
  state.frame_drop_ratio = 1.0
  assert frames(state, 1)[0]['who'] == 'small'


def warm(joined, **kwargs):
  state, _, _ = joined(FakeBig(), in_control=True, **kwargs)
  frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES)
  assert state._promote_why is not None
  return state


def test_lane_begins_on_handover_frame(joined):
  state = warm(joined)
  assert frames(state, 1, desire(3))[0]['who'] == 'small'


def test_monitoring_strain_on_handover_frame(joined):
  rate = [None]
  state = warm(joined, strained=lambda: rate[0])
  rate[0] = 'driver monitoring at 12 Hz'
  assert frames(state, 1)[0]['who'] == 'small'


def test_action_disagreement():
  a, b = plan(), plan()
  a['action'] = np.asarray([[0., 0.]])
  b['action'] = np.asarray([[1., -2.]])
  assert not jetlink_shadow.plans_agree(a, b, desire())


def test_nan_desire():
  invalid = desire(0)
  invalid['desire_pulse'][1] = np.nan
  assert not jetlink_shadow.plans_agree(plan(), plan(), invalid)


def test_incomplete_desire():
  assert not jetlink_shadow.plans_agree(plan(), plan(), {'desire_pulse': np.array([0., 1.])})


@pytest.mark.parametrize("key", ["action", "desired_curvature", "planplus"])
def test_unsupported_action_head_requires_disengagement(key):
  extra = dict(plan(), **{key: np.zeros((1, 2))})
  assert not jetlink_shadow.plans_agree(plan(), extra, desire())
  assert not jetlink_shadow.plans_agree(extra, plan(), desire())


def test_adapter_requires_valid_controls_across_handover(joined, monkeypatch):
  from openpilot.starpilot.models.tests.jetlink_fixture import rule, AXES_IDLE
  monkeypatch.setattr("openpilot.starpilot.aol.wire.decode_intent", lambda value: object())
  op = rule({"selfdriveState": SimpleNamespace(enabled=True, active=True)},
            {"aolIntentWire": b"live", "aolAxisState": AXES_IDLE})
  state = warm(joined, agree=jetlink_shadow.PlanAgreement(op))
  state._ask_in_control = op.in_control
  op._sm.valid["carControl"] = False
  assert frames(state, 1)[0]["who"] == "small"
  assert state._promote_why is None and state._shadow_agreed == 0
  op._sm.valid["carControl"] = True
  assert all(out["who"] == "small" for out in frames(state, joining.SHADOW_AGREE_FRAMES))
  assert frames(state, 1)[0]["who"] == "big"


@pytest.mark.parametrize("n", [0, 2])
def test_ambiguous_batch_size_does_not_agree(n):
  batch = {"plan": np.repeat(plan()["plan"], n, axis=0)}
  assert not jetlink_shadow.plans_agree(batch, plan(), desire())


def test_conflicting_maneuver_input_does_not_agree():
  ambiguous = {"desire": desire(3)["desire_pulse"], **desire(0)}
  assert not jetlink_shadow.plans_agree(plan(), plan(), ambiguous)


# Direct-action models (catalog v14-v16, the shipped default Scarab among them): their command is the action head, so
# the plans agreeing is not enough, and the command check reads each model's own action function

def action_inputs(index=0, speed=30.0):
  inputs = desire(index)
  inputs["action_t"] = np.array([0.25, 0.3], dtype=np.float32)
  inputs["lateral_control_params"] = np.array([speed, 0.2], dtype=np.float32)
  return inputs


def with_action(lateral=0.0, accel=0.0, speed=30.0):
  # an action head in v15/v16's and stock modeld's units: curvature * max(2.5, v)^2, then acceleration
  return {**plan(speed=speed), "action": np.array([[lateral, accel]], dtype=np.float32)}


def catalog_action(version):
  from openpilot.selfdrive.modeld.constants import LAT_SMOOTH_SECONDS
  from openpilot.selfdrive.modeld.modeld import LONG_SMOOTH_SECONDS
  from openpilot.starpilot.models.runner import action_from_outputs
  return lambda outputs, previous, lat_t, long_t, v_ego: action_from_outputs(
    outputs, version, previous, lat_t, long_t, v_ego, LAT_SMOOTH_SECONDS, LONG_SMOOTH_SECONDS)


def stock_action():
  from openpilot.selfdrive.modeld.modeld import get_action_from_model
  return get_action_from_model


def bound(small_action, big_action, adapter=None):
  agreement = jetlink_shadow.PlanAgreement(adapter)
  agreement.bind(SimpleNamespace(get_action_from_model=small_action), SimpleNamespace(get_action_from_model=big_action))
  return agreement


class TestCommands:
  def test_the_same_action_agrees(self):
    assert bound(catalog_action("v16"), stock_action())(with_action(0.3, 0.2), with_action(0.3, 0.2), action_inputs())

  @pytest.mark.parametrize("small,big", [((0.0, 0.0), (0.5, 0.0)), ((0.0, 0.0), (0.0, 0.6))])
  def test_actions_apart_do_not_agree_though_the_plans_do(self, small, big):
    # 0.5 m/s^2 of lateral acceleration apart, or 0.6 m/s^2 of acceleration: past the raw command, not its smoothed share
    assert not bound(catalog_action("v16"), stock_action())(with_action(*small), with_action(*big), action_inputs())

  def test_each_generation_reads_its_own_units(self):
    # v14's head is curvature * 100: the same numbers are a different command from v16's
    assert not bound(catalog_action("v14"), stock_action())(with_action(0.9), with_action(0.9), action_inputs())
    assert bound(catalog_action("v16"), stock_action())(with_action(0.9), with_action(0.9), action_inputs())

  def test_an_action_head_against_a_plan_only_model(self):
    # the big model commands from its plan (straight, steady), the small one from its head
    assert bound(catalog_action("v16"), stock_action())(with_action(0.05, 0.0), plan(), action_inputs())
    assert not bound(catalog_action("v16"), stock_action())(with_action(0.8, 0.0), plan(), action_inputs())

  def test_without_the_action_functions_it_waits_for_a_window(self):
    assert not jetlink_shadow.PlanAgreement()(with_action(), with_action(), action_inputs())
    assert not bound(None, stock_action())(with_action(), with_action(), action_inputs())

  @pytest.mark.parametrize("missing", ["action_t", "lateral_control_params"])
  def test_without_the_action_inputs_it_does_not_agree(self, missing):
    inputs = action_inputs()
    del inputs[missing]
    assert not bound(catalog_action("v16"), stock_action())(with_action(), with_action(), inputs)

  def test_a_failing_action_function_does_not_agree(self):
    def broken(*args):
      raise ValueError("non-finite catalog model action")
    assert not bound(broken, stock_action())(with_action(), with_action(), action_inputs())

  def test_a_lane_change_still_blocks(self):
    assert not bound(catalog_action("v16"), stock_action())(with_action(), with_action(), action_inputs(3))


class ActionSmall(FakeSmall):
  def __init__(self, action=(0.0, 0.0)):
    super().__init__()
    self.action = action
    self.get_action_from_model = catalog_action("v16")

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.frames += 1
    return {"who": "small", **with_action(*self.action)}


def test_direct_action_models_take_over_engaged_once_the_commands_agree(joined):
  big = FakeBig(answer=with_action(0.02, 0.05))
  big.get_action_from_model = stock_action()
  state, _, _ = joined(big, in_control=True, agree=jetlink_shadow.PlanAgreement())
  state._small = small = ActionSmall()
  state._active = small
  out = frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES + 1, action_inputs())
  assert out[-1]["who"] == "big" and state._active is big


def test_direct_action_models_whose_commands_differ_keep_the_small_model(joined):
  big = FakeBig(answer=with_action(0.0, 1.0))
  big.get_action_from_model = stock_action()
  state, _, _ = joined(big, in_control=True, agree=jetlink_shadow.PlanAgreement())
  state._small = small = ActionSmall()
  state._active = small
  out = frames(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES + 20, action_inputs())
  assert all(o["who"] == "small" for o in out) and state._shadow is big


def test_a_car_without_aol_can_still_switch_engaged(monkeypatch):
  from openpilot.starpilot.models.tests.jetlink_fixture import rule
  op = rule({"selfdriveState": SimpleNamespace(enabled=True, active=True)})
  op._aol_since = time.monotonic() - 5.
  assert op.in_control() and not any(op._aol.seen.values())
  assert jetlink_shadow.PlanAgreement(op)(plan(), plan(), desire())
  # within AOL's grace an intent not heard yet may be on its way
  op._aol_since = time.monotonic()
  assert not jetlink_shadow.PlanAgreement(op)(plan(), plan(), desire())


def test_an_aol_heard_and_then_lost_blocks_the_switch(monkeypatch):
  from openpilot.starpilot.models.tests.jetlink_fixture import rule, AXES_IDLE
  monkeypatch.setattr("openpilot.starpilot.aol.wire.decode_intent", lambda value: object())
  op = rule({"selfdriveState": SimpleNamespace(enabled=True, active=True)},
            {"aolIntentWire": b"live", "aolAxisState": AXES_IDLE})
  op._aol_since = time.monotonic() - 5.
  assert op.in_control()
  assert jetlink_shadow.PlanAgreement(op)(plan(), plan(), desire())
  op._aol.alive["aolIntentWire"] = False
  assert not jetlink_shadow.PlanAgreement(op)(plan(), plan(), desire())


def test_an_axis_state_without_an_intent_is_not_required_to_have_one(monkeypatch):
  # selfdrived publishes aolAxisState on cars whose axis policy needs an acknowledgement, with no AOL intent
  from openpilot.starpilot.models.tests.jetlink_fixture import rule, AXES_IDLE
  op = rule({"selfdriveState": SimpleNamespace(enabled=True, active=True)}, {"aolAxisState": AXES_IDLE})
  op._aol_since = time.monotonic() - 5.
  assert op.in_control()
  assert jetlink_shadow.PlanAgreement(op)(plan(), plan(), desire())
