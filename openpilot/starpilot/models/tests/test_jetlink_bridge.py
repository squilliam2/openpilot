"""The hand-back from the large model to the small one while openpilot steers (jetlink's joining bridge, StarPilot's
jetlink_bridge): the small model's first answers from an empty history never reach the controls."""
from types import SimpleNamespace

import numpy as np
import pytest

from jetlink.openpilot import joining, model_state, status
from jetlink.transport.base import LinkError
from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.starpilot.models.jetlink_bridge import MAX_AGE_S, answer_ahead
from openpilot.starpilot.models.tests.test_jetlink_shadow import FakeBig, FakeSmall, LOG, Progress, desire, plan

LAT_T = .34


def curve(lateral_accel, jerk=0., speed=30., action=True):
  """A plan through a bend whose lateral acceleration grows by `jerk`, with the request a direct-action model makes."""
  t = np.asarray(ModelConstants.T_IDXS)
  out = plan(speed=speed)
  p = out["plan"][0]
  p[:, Plan.ORIENTATION_RATE.start + 2] = (lateral_accel + jerk * t) / speed
  p[:, Plan.T_FROM_CURRENT_EULER.start + 2] = (lateral_accel * t + .5 * jerk * t**2) / speed
  if action:
    out["action"] = np.array([[lateral_accel + jerk * LAT_T, 0.]])
  return out


def act(outputs, prev_action, lat_action_t, long_action_t, v_ego):
  return log.ModelDataV2.Action(desiredCurvature=float(outputs["action"][0, 0]) / max(2.5, v_ego)**2, desiredAcceleration=-.5)


class DrivingBig(FakeBig):
  """The large model alone at the wheel: `lost_at` its link fails, `late` frames are held, each one frame older."""
  def __init__(self, answer, lost_at=None, late=0, behind=None):
    super().__init__(answer)
    self.lost_at, self.late, self.behind_after = lost_at, late, behind
    self.get_action_from_model = act
    self.answer_age = 0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.driven += 1
    if self.lost_at is not None and self.driven >= self.lost_at:
      raise LinkError("USB lost")
    self.held = self.answer_age > 0
    if self.behind_after is not None and self.driven >= self.behind_after:
      self.behind = "held 10 frames in a row"
    return {"who": "big", **self.answer}


@pytest.fixture
def clock(monkeypatch):
  now = {"t": 1000.}
  monkeypatch.setattr(joining, "time", SimpleNamespace(monotonic=lambda: now["t"], sleep=lambda s: None))
  return now


@pytest.fixture
def driving(clock, monkeypatch):
  """A large model that drives, without the join thread: this is the frame thread's part."""
  monkeypatch.setattr(joining.threading, "Thread", lambda *a, **k: SimpleNamespace(start=lambda: None))
  resets = []

  def make(big, ahead=answer_ahead):
    small = FakeSmall()
    small.get_action_from_model = "the small model's"
    small.chestnut = False
    state = joining.JoiningModelState(small, connect=None, build=None, reset_small=lambda: resets.append(small.frames),
                                      progress=Progress(), log=LOG, in_control=lambda: True, ahead=ahead)
    state._active = state._big = big
    return state, resets

  def frame(state):
    clock["t"] += joining.FRAME_S
    out = state.run({}, {}, desire())
    curvature = None
    if state.chestnut:
      curvature = state.get_action_from_model(out, None, LAT_T, .5, 30.).desiredCurvature * 30.**2
    return out["who"], state.chestnut, curvature

  make.frame = frame
  return make


@pytest.mark.parametrize("how", ["lost", "behind", "dropped"])
def test_the_car_keeps_steering_through_a_lost_link(driving, how):
  big = DrivingBig(curve(2., jerk=.4), lost_at=4 if how == "lost" else None, behind=3 if how == "behind" else None)
  state, resets = driving(big)
  driven = [driving.frame(state) for _ in range(3)]
  if how == "dropped":
    state.frame_drop_ratio = joining.DROP_LIMIT + .001
  handovers = state.handovers
  bridged = [driving.frame(state) for _ in range(joining.BRIDGE_FRAMES)]
  state.frame_drop_ratio = 0.
  # the small model fills its history, from a reset one, behind the large model's last answer
  assert [who for who, _, _ in driven + bridged] == ["big"] * (3 + joining.BRIDGE_FRAMES)
  assert all(is_big for _, is_big, _ in bridged) and state.big_model_state == "running"
  assert resets == [0] and state._small.frames == joining.BRIDGE_FRAMES
  # modeld forgives the frame of the loss, and the frame the driving model changes on
  assert state.handovers > handovers
  # the request goes on along the bend: 0.4 m/s^3 of it, a frame at a time
  for k, (_, _, lateral) in enumerate(bridged, 1):
    assert lateral == pytest.approx(2. + .4 * (LAT_T + k * joining.FRAME_S), abs=.03)
  before = state.handovers
  assert driving.frame(state)[:2] == ("small", False)
  assert state.handovers == before + 1 and state.get_action_from_model == "the small model's"
  assert state._bridge is None and state._answer is None and state.big_model_state != "running"
  assert driving.frame(state)[:2] == ("small", False) and state.handovers == before + 1


@pytest.mark.parametrize("stalled", range(joining.BRIDGE_FRAMES))
@pytest.mark.parametrize("held", [0, 4])
def test_a_busy_comma_never_exposes_the_empty_history(driving, clock, stalled, held):
  # The bridge is counted in frames, not in seconds: until the small model has seen four of them its answers have no lanes
  # and no speed. An old plan is off by a few tenths in a bend; an empty one lets go of the wheel, and marked invalid it
  # switches everything off.
  big = DrivingBig(curve(2.), lost_at=5 + held)
  state, _ = driving(big)
  for k in range(4 + held):
    big.answer_age = max(0, k - 3)
    driving.frame(state)
  for k in range(joining.BRIDGE_FRAMES):
    clock["t"] += .3 if k == stalled else 0.
    who, is_big, lateral = driving.frame(state)
    assert who == "big" and is_big and lateral == pytest.approx(2., abs=.05)
  assert driving.frame(state)[:2] == ("small", False) and state._small.frames == joining.BRIDGE_FRAMES + 1


def test_a_late_answer_is_read_further_along_its_plan(driving):
  big = DrivingBig(curve(1., jerk=.5))
  state, _ = driving(big)
  assert driving.frame(state)[2] == pytest.approx(1. + .5 * LAT_T, abs=1e-3)
  big.answer_age = 3
  assert driving.frame(state)[2] == pytest.approx(1. + .5 * (LAT_T + .15), abs=.03)


def test_a_model_that_never_answered_is_not_published(driving):
  state, resets = driving(DrivingBig(curve(2.), lost_at=1))
  assert driving.frame(state)[:2] == ("small", False) and state._bridge is None
  assert resets == []  # the small model drove until now: wiped, its next four answers would be empty


def test_engaging_during_the_hand_back_is_no_big_model_failure(driving, clock, monkeypatch):
  # selfdrived takes a change of model for a failed built-in one unless the record says that a laptop drives
  big = DrivingBig(curve(2.), lost_at=12)
  big.spec.sha256 = "ab" * 32
  state, _ = driving(big)
  for k in range(11):
    big.answer_age = max(0, k - 1)
    driving.frame(state)
  monkeypatch.setattr(status, "time", SimpleNamespace(monotonic=lambda: clock["t"]))
  monkeypatch.setattr(status.gadget, "owner_alive", lambda record: True)
  for _ in range(joining.BRIDGE_FRAMES):
    assert driving.frame(state)[1]
    record = state._runtime(1, {}, {}, False)
    monkeypatch.setattr(status.gadget, "read_record", lambda path, record=record: record)
    assert status.runtime().active


def test_only_a_fresh_confirmed_bridge_carries_a_warning_hint(driving, clock, monkeypatch):
  big = DrivingBig(curve(2.), lost_at=3)
  state, _ = driving(big)
  monkeypatch.setattr(status, "time", SimpleNamespace(monotonic=lambda: clock["t"]))
  monkeypatch.setattr(status.gadget, "owner_alive", lambda record: True)
  monkeypatch.setattr(status.gadget, "pid_alive", lambda pid: True)
  monkeypatch.setattr(status.gadget, "read_record", lambda path: record)
  driving.frame(state)
  big.answer_age = 1
  driving.frame(state)
  record = state._runtime(1, {}, {}, False)
  assert record["held"] and not getattr(status.runtime(), "switching", False)
  for index in range(joining.BRIDGE_FRAMES):
    assert driving.frame(state)[1]
    record = state._runtime(1, {}, {}, False)
    view = status.runtime()
    assert view.active and view.switching and len(view) == 4
    assert record["bridge_at"] == pytest.approx(clock["t"] - index * joining.FRAME_S)
  original = record.copy()
  for marker in (False, None, "old", float("nan"), float("inf"), -1., clock["t"] + .001, clock["t"] - .3):
    record["bridge_at"] = marker
    view = status.runtime()
    assert view.active and not getattr(view, "switching", False)
  for field, invalid in [('active', 'true'), ('stopping', True), ('state', 'joining'), ('last_output_at', clock['t'] + .01)]:
    record = {**original, field: invalid}
    assert not getattr(status.runtime(), 'switching', False)
  record = original
  assert not driving.frame(state)[1]
  record = state._runtime(1, {}, {}, False)
  assert not getattr(status.runtime(), "switching", False)
  clock["t"] += .1
  record = original
  assert not getattr(status.runtime(), "switching", False)


def test_without_the_forks_reading_the_small_model_drives_at_once(driving):
  state, resets = driving(DrivingBig(curve(2.), lost_at=2), ahead=None)
  assert driving.frame(state)[0] == "big"
  assert driving.frame(state)[:2] == ("small", False) and resets == [0]


def test_no_swap_starts_inside_a_bridge(driving):
  state, _ = driving(DrivingBig(curve(2.), lost_at=2))
  driving.frame(state)
  driving.frame(state)
  state._joined = (object(), object())
  state._small_frames = 1000
  state._maybe_swap = lambda inputs: pytest.fail("a swap inside the bridge")
  for _ in range(joining.BRIDGE_FRAMES - 1):
    assert driving.frame(state)[0] == "big"


def test_the_runtime_record_calls_the_bridge_running(driving):
  big = DrivingBig(curve(2.), lost_at=2)
  big.spec.sha256 = "ab" * 32
  state, _ = driving(big)
  driving.frame(state)
  driving.frame(state)
  record = state._runtime(1, {}, {}, False)
  assert record["state"] == "running" and record["active"] and record["sha256"] == big.spec.sha256
  assert state.client is None


class TestAnswerAhead:
  @staticmethod
  def lateral(outputs, age, speed=30.):
    base = act(outputs, None, LAT_T, .5, speed)
    return answer_ahead(base, outputs, age, LAT_T, speed).desiredCurvature * speed**2

  def test_a_steady_bend_and_a_straight_stay(self):
    for lateral in (0., 2., -2.):
      assert self.lateral(curve(lateral), .3) == pytest.approx(lateral, abs=1e-3)

  def test_an_unwinding_bend_is_followed(self):
    assert self.lateral(curve(2., jerk=-1.), .3) == pytest.approx(2. - (LAT_T + .3), abs=.1)

  def test_a_wild_plan_moves_the_request_by_no_more_than_the_jerk_limit(self):
    assert self.lateral(curve(0., jerk=40.), .2) - self.lateral(curve(0., jerk=40.), 0.) == pytest.approx(.6, abs=1e-3)

  def test_the_age_is_bounded(self):
    out = curve(0., jerk=1.)
    assert self.lateral(out, 5.) == self.lateral(out, MAX_AGE_S)

  @pytest.mark.parametrize("age,speed", [(0., 30.), (-1., 30.), (np.nan, 30.), (.2, 3.), (.2, np.nan)])
  def test_the_action_itself_when_there_is_nothing_to_add(self, age, speed):
    out = curve(1., jerk=1.)
    action = act(out, None, LAT_T, .5, 30.)
    assert answer_ahead(action, out, age, LAT_T, speed) is action

  def test_a_broken_plan_adds_nothing(self):
    out = curve(1.)
    out["plan"][0, :, Plan.ORIENTATION_RATE.start + 2] = np.nan
    action = act(out, None, LAT_T, .5, 30.)
    assert answer_ahead(action, out, .2, LAT_T, 30.) is action
    assert answer_ahead(action, {"action": out["action"]}, .2, LAT_T, 30.) is action


def test_the_age_of_a_held_answer():
  state = object.__new__(model_state.JetlinkModelState)
  state.client, state._frame_id, state.held = SimpleNamespace(last_reply_frame=117), 120, True
  assert state.answer_age == 3
  state.held = False
  assert state.answer_age == 0
  state.held, state.client.last_reply_frame = True, None
  assert state.answer_age == 0


def test_one_stall_of_the_laptop_does_not_cost_the_large_model():
  # 31 ms a frame wins back 19 ms: a stall of 150 ms is over after nine late answers
  state = object.__new__(model_state.JetlinkModelState)
  state.trips, state._frame_id = model_state.Trips(), 1000
  state._holds, state._holds_in_a_row = model_state.deque(), 0
  assert [state._note_hold(True) for _ in range(9)] == [None] * 9
  assert "10 frames in a row" in state._note_hold(True)


@pytest.mark.parametrize("speed, lateral, holds", [(10.66, 1.70, 4), (10.66, -1.70, 4), (29.55, .02, 4), (31.52, .16, 5)])
@pytest.mark.parametrize("failure", ["send", "behind"])
def test_settled_hybrid_loss_keeps_the_bend_until_the_first_warm_camera_frame(clock, monkeypatch, speed, lateral, holds, failure):
  """The remote model has driven alone. During the first four local inferences
  a reset history reports nearly zero camera motion, even on a bend."""
  from openpilot.selfdrive.modeld.modeld import get_action_from_model
  from openpilot.starpilot.models.jetlink_shadow import PlanAgreement

  monkeypatch.setattr(joining.threading, "Thread", lambda *a, **k: SimpleNamespace(start=lambda: None))
  answer = curve(lateral, speed=speed)
  answer["action"][0, 1] = -.6
  big = DrivingBig(answer)
  big.get_action_from_model = get_action_from_model
  big.client.last_reply_frame = 30
  big.client.waiting_for = lambda: .15
  big.client.drain = lambda: 0

  class Local(FakeSmall):
    chestnut = False

    def run(self, bufs, transforms, inputs, after_enqueue=None):
      self.frames += 1
      cold = self.frames <= 4
      out = curve(0. if cold else lateral, speed=speed)
      out["pose"][0, 0] = .005 if cold else speed
      out["action"][0, 1] = 0. if cold else -.6
      return dict(out, who="local", index=self.frames)

  small = Local()
  small.get_action_from_model = get_action_from_model
  resets = []
  state = joining.JoiningModelState(small, None, None, reset_small=lambda: resets.append(small.frames),
                                    progress=Progress(), log=LOG, in_control=lambda: True, ahead=answer_ahead,
                                    agree=PlanAgreement(check_actions=True), strained=lambda: None)
  state._active = state._big = big
  previous = log.ModelDataV2.Action(desiredCurvature=lateral / speed**2, desiredAcceleration=-.6)
  inputs = dict(desire(), prev_action=[lateral, -.6], lateral_control_params=[speed, .265], action_t=[LAT_T, .525])

  def tick():
    nonlocal previous
    clock["t"] += joining.FRAME_S
    out = state.run({}, {}, inputs)
    previous = state.get_action_from_model(out, previous, LAT_T, .525, speed)
    assert previous.desiredCurvature * speed**2 == pytest.approx(lateral, abs=.001)
    assert previous.desiredAcceleration == pytest.approx(-.6, abs=.001)
    assert out["pose"][0, 0] == pytest.approx(speed)
    return out

  for _ in range(30):
    assert tick()["who"] == "big"
  if failure == "behind":
    big.behind_after = big.driven + holds
  for k in range(1, holds + 1):
    big.answer_age = k
    assert tick()["who"] == "big"
  assert small.frames == 0 and not resets
  if failure == "send":
    big.lost_at = big.driven + 1
  timestamp = state._answer_at
  for k in range(1, 5):
    assert tick()["who"] == "big"
    assert small.frames == k and state._answer_at == timestamp and state.client is None
  assert resets == [0]
  current = tick()
  assert current["who"] == "local" and current["index"] == 5
  assert state._active is small and state._answer is None and state._bridge is None


def test_a_fresh_fourth_reply_after_three_holds_does_not_trigger_a_hybrid_bridge(driving):
  from openpilot.starpilot.models.jetlink_shadow import PlanAgreement

  big = DrivingBig(curve(1.7))
  big.client.last_reply_frame = 30
  big.client.waiting_for = lambda: .15
  big.client.drain = lambda: 0
  resets = []
  small = FakeSmall()
  state = joining.JoiningModelState(small, None, None, reset_small=lambda: resets.append(small.frames),
                                    progress=Progress(), log=LOG, in_control=lambda: True, ahead=answer_ahead,
                                    agree=PlanAgreement(check_actions=True), strained=lambda: None)
  state._active = state._big = big
  for age in (0, 1, 2, 3):
    big.answer_age = age
    assert driving.frame(state)[0] == "big"
  # A reply arriving inside the next normal wait is still in time for
  # this camera tick. Counting misses alone would switch sources here.
  big.answer_age = 0
  big.answer = curve(1.55)
  who, _, lateral = driving.frame(state)
  assert who == "big" and lateral == pytest.approx(1.55)
  assert state._answer_at == state._frame_at and state._big is big
  assert not resets and not small.frames and state._bridge is None


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("failure", ["held", "lost", "behind", "dropped"])
def test_repeated_jetlink_answers_cannot_confirm_a_sonata_turn(driving, side, failure):
  from openpilot.starpilot.lateral.signal_turn import SignalTurnEvidence
  from openpilot.starpilot.lateral.tests.test_signal_turn import OFFSET, frame
  from openpilot.starpilot.models.jetlink_adapter import fresh_maneuver_answer

  big = DrivingBig(curve(1.6), lost_at=2 if failure == "lost" else None, behind=2 if failure == "behind" else None)
  state, _ = driving(big)
  forecast = SignalTurnEvidence()

  def sample(tick, fresh):
    _, remote, lateral = driving.frame(state)
    if remote:
      assert lateral == pytest.approx(1.6)
    sm, now, published = frame(tick, side)
    published.frameId = tick + 1
    valid = fresh_maneuver_answer(state, state)
    assert valid is fresh
    return forecast.observe(sm, published, model_ns=now, now_ns=now, now_boot_ns=now + OFFSET, valid=valid, enabled=True)

  assert not sample(0, True)
  stale = joining.BRIDGE_FRAMES + int(failure == "behind")
  for tick in range(1, stale + 1):
    if failure == "held":
      big.answer_age = tick
    if failure == "dropped":
      state.frame_drop_ratio = joining.DROP_LIMIT + .001
    assert not sample(tick, False)
    assert not forecast.ready and not forecast.opening and not forecast.bend_frames
  state.frame_drop_ratio = 0.
  big.answer_age = 0
  assert [sample(tick, True) for tick in range(stale + 1, stale + 4)] == [False, False, True]


def test_maneuver_freshness_distinguishes_local_shadow_and_unavailable_remote_status():
  from openpilot.starpilot.models.jetlink_adapter import fresh_maneuver_answer

  state = SimpleNamespace(chestnut=False)
  assert fresh_maneuver_answer(state, state)
  state.chestnut = True
  assert fresh_maneuver_answer(state, None)
  assert not fresh_maneuver_answer(state, state)
  state.client, state.behind, state.held, state.answer_age = object(), None, True, 0
  assert not fresh_maneuver_answer(state, state)
  state.held, state.answer_age = False, 1
  assert not fresh_maneuver_answer(state, state)
  state.answer_age = 0
  assert fresh_maneuver_answer(state, state)
