"""The hand-back from the large model to the small one while openpilot steers (jetlink's joining bridge, StarPilot's
jetlink_bridge): only a fresh answer can cover the small model's cold start."""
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


def test_a_late_answer_is_read_further_along_its_plan(driving):
  big = DrivingBig(curve(1., jerk=.5))
  state, _ = driving(big)
  assert driving.frame(state)[2] == pytest.approx(1. + .5 * LAT_T, abs=1e-3)
  for _ in range(2):
    driving.frame(state)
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
    big.answer_age = max(0, k - 6)  # four frames held before loss on the recorded right turn
    driving.frame(state)
  monkeypatch.setattr(status, "time", SimpleNamespace(monotonic=lambda: clock["t"]))
  monkeypatch.setattr(status.gadget, "owner_alive", lambda record: True)
  source, receipt = state._answer_at, state._output_at
  for _ in range(joining.BRIDGE_FRAMES):
    assert driving.frame(state)[1]
    assert state._answer_at == source and state._output_at == receipt
    record = state._runtime(1, {}, {}, False)
    monkeypatch.setattr(status.gadget, "read_record", lambda path, record=record: record)
    assert status.runtime().active


def test_source_and_publication_are_distinct_during_a_turn(driving, clock, monkeypatch):
  # The last fresh pose preceded the hand-back by 261 ms. The first four
  # small poses read 0.004-0.005 m/s at 10.66 m/s, then the fifth read 11.72.
  speed = 10.66
  big = DrivingBig(dict(curve(.01496 * speed**2, speed=speed), pose_x=10.219), lost_at=6)
  state, _ = driving(big)
  small_run = state._small.run

  def small(*args):
    result = small_run(*args)
    result['pose_x'] = .005 if state._small.frames <= 4 else 11.72
    return result

  monkeypatch.setattr(state._small, 'run', small)
  start = clock['t']
  for k, ms in enumerate((0, 64, 114, 163, 213, 261, 303, 352, 401, 451)):
    clock['t'] = start + .001 * ms
    big.answer_age = k
    out = state.run({}, {}, desire())
    if k < 9:
      assert out['pose_x'] == 10.219 and state._answer_at == start
      action = state.get_action_from_model(out, None, LAT_T, .5, speed)
      assert action.desiredCurvature == pytest.approx(.01496, abs=.0001)
    else:
      assert out['pose_x'] == 11.72 and not state.chestnut
    assert not state.cold_pose


def test_previously_held_frames_spend_the_bridge_budget(driving, clock):
  assert joining.BRIDGE_MAX_SOURCE_S == MAX_AGE_S
  big = DrivingBig(curve(1.), lost_at=12)
  state, _ = driving(big)
  for k in range(11):
    big.answer_age = max(0, k - 1)
    assert driving.frame(state)[0] == 'big'
  # Nine holds left at most a frame, not another four publications.
  clock['t'] = state._answer_at + MAX_AGE_S
  assert state.run({}, {}, desire())['who'] == 'big'
  clock['t'] += .0001
  assert state.run({}, {}, desire())['who'] == 'small'
  assert state._bridge is None and state._answer is None and state.cold_pose
  assert not state._runtime(1, {}, {}, False)['active']
  for _ in range(2):
    assert driving.frame(state)[0] == 'small' and state.cold_pose
  assert driving.frame(state)[0] == 'small' and not state.cold_pose


@pytest.mark.parametrize("failure", ["lost", "held", "warmup", "clock_reversed"])
def test_scheduling_gap_cannot_renew_a_previous_answer(driving, clock, monkeypatch, failure):
  big = DrivingBig(curve(1.), lost_at=2 if failure != 'held' else None)
  state, resets = driving(big)
  driving.frame(state)
  receipt = state._output_at
  small_run = state._small.run

  def small(*args):
    if failure == 'warmup':
      clock['t'] += .1
    return small_run(*args)

  monkeypatch.setattr(state._small, 'run', small)
  clock['t'] += {'warmup': .4, 'clock_reversed': -.2}.get(failure, .5)
  big.answer_age = 1
  assert driving.frame(state)[:2] == ('small', False)
  assert resets == [0] and state._small.frames == 1 and state._output_at == receipt
  assert state.cold_pose and state._bridge is None


def test_cannot_borrow_a_timestamp_from_before_joining(driving):
  big = DrivingBig(curve(1.))
  state, resets = driving(big)
  big.answer_age = 1
  assert driving.frame(state)[:2] == ('small', False)
  assert not state.cold_pose and not resets


def test_promotion_does_not_renew_the_last_shadow_receipt(driving, clock):
  big = DrivingBig(curve(1.))
  state, _ = driving(big)
  state._big, state._active = None, state._small
  state._start_shadow(big)
  state._shadow_output_at = receipt = clock['t']
  state._starts.append(receipt)
  clock['t'] += MAX_AGE_S
  state._promote("nothing is in control")
  assert state._output_at == receipt
  big.answer_age = 1
  assert driving.frame(state)[:2] == ('small', False)
  assert not state._starts and not state.cold_pose


def test_stalled_bridge_status_expires_at_the_source_deadline(driving, clock, monkeypatch):
  state, _ = driving(DrivingBig(curve(1.), lost_at=2))
  monkeypatch.setattr(status, 'time', SimpleNamespace(monotonic=lambda: clock['t']))
  monkeypatch.setattr(status.gadget, 'owner_alive', lambda record: True)
  monkeypatch.setattr(status.gadget, 'pid_alive', lambda pid: True)
  driving.frame(state)
  driving.frame(state)
  record = state._runtime(1, {}, {}, False)
  monkeypatch.setattr(status.gadget, 'read_record', lambda path: record)
  assert status.runtime().active
  clock['t'] = state._answer_at + MAX_AGE_S + .001
  assert not status.runtime().active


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
