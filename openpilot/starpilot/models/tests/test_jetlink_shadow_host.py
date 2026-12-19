"""The warm-up (jetlink's joining shadow) over the real JetlinkModelState and a simulated host on a virtual clock.

The host answers frames in order: a frame's answer is ready at max(arrival, host free) + its service time (the first
after the session's reset: `first_ms`), plus `back_ms` to come back. The comma side moves the clock by the warp, the
send and the small model's run, and frame k's camera tick is k * 50 ms.
"""
from __future__ import annotations

import logging
import time
from types import SimpleNamespace

import numpy as np
import pytest

from jetlink.comma import gadget
from jetlink.openpilot import joining, model_state
from jetlink.transport.base import LinkError
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.starpilot.models import jetlink_shadow

LOG = logging.getLogger("test_jetlink_shadow_host")
PLAN_N = ModelConstants.IDX_N * ModelConstants.PLAN_WIDTH


class Clock:
  now = 0.0

  def perf_counter(self):
    return self.now

  def monotonic(self):
    return self.now


CLOCK = Clock()


def plan(offset=0.0):
  out = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), dtype=np.float32)
  out[0, :, Plan.VELOCITY.start] = 30.0
  out[0, :, Plan.POSITION.start + 1] = offset
  return out


class Parser:
  def parse_outputs(self, outs):
    return {"plan": outs["plan"].reshape(1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH).copy()}


class Warp:
  output = np.zeros(16, dtype=np.uint8)

  def start(self, *args):
    CLOCK.now += 0.0016

  def wait(self):
    pass

  def close(self):
    pass


class Host:
  """The host as the comma's client sees it."""
  def __init__(self, first_ms, service_ms=35.0, back_ms=3.0, send_ms=1.1):
    self.first_ms, self.service_ms, self.back_ms, self.send_ms = first_ms, service_ms, back_ms, send_ms
    self.free_at, self.seq, self.first = 0.0, 0, True
    self.in_flight = []   # (seq, sent at, ready at)
    self.most_in_flight_before_an_answer = 0
    self.last_output, self.last_state, self.last_timings = None, None, (0, 0, 0)
    self.t = SimpleNamespace(datagrams=False, last_send={}, last_receive={}, send_totals={}, net_drops=lambda: None)
    self.frames_lost, self.dead, self.nonce, self.deadline = 0, False, "sim", 0.2

  def waiting_for(self):
    return CLOCK.now - self.in_flight[0][1] if self.in_flight else 0.0

  def drain(self):
    answered = 0
    while self.in_flight and self.in_flight[0][2] <= CLOCK.now:
      self.in_flight.pop(0)
      self.last_output = plan().reshape(-1)
      answered += 1
    return answered

  def infer_begin(self, warped, packed, frame_id, reset=False, want_state=False, skip_if_busy=False, preloaded=False):
    if self.waiting_for() > self.deadline:
      self.dead = True
      raise LinkError("no answer")
    CLOCK.now += self.send_ms / 1e3
    start = max(CLOCK.now, self.free_at)
    self.free_at = start + (self.first_ms if self.first else self.service_ms) / 1e3
    self.first = False
    self.seq += 1
    self.in_flight.append((self.seq, CLOCK.now, self.free_at + self.back_ms / 1e3))
    if self.last_output is None:
      self.most_in_flight_before_an_answer = max(self.most_in_flight_before_an_answer, len(self.in_flight))
    return self.seq

  def infer_end(self, seq, hold=None):
    ready = next(r for s, _, r in self.in_flight if s == seq)
    if hold is not None and ready > CLOCK.now + max(hold, 0.0):
      CLOCK.now += max(hold, 0.0)
      self.drain()
      return None
    CLOCK.now = max(CLOCK.now, ready)
    while self.in_flight and self.in_flight[0][0] <= seq:
      self.in_flight.pop(0)
    self.last_output = plan().reshape(-1)
    return self.last_output

  def leave(self, *a, **k):
    pass

  def close(self):
    self.dead = True


def spec():
  n = ModelConstants.DESIRE_LEN
  layout = {"desire": (slice(0, n), (n,)), "traffic_convention": (slice(n, n + 2), (2,)),
            "action_t": (slice(n + 2, n + 4), (2,))}
  return SimpleNamespace(input_shapes={}, output_slices={"plan": slice(0, PLAN_N)}, frame_skip=1, packed_nelem=n + 4,
                         packed_layout=layout, extra_inputs=(), input_values={}, sha256=None, checkpoint=None,
                         model_hw=(128, 256))


FACE = SimpleNamespace(constants=None, lat_smooth_seconds=0.0, long_smooth_seconds=0.0, get_action_from_model=None,
                       desire_len=ModelConstants.DESIRE_LEN, parser=Parser)


class Small:
  lat_delay = 0.0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    CLOCK.now += 0.030
    return {"who": "small", "plan": plan()}


class Progress:
  def report(self, *a, **k):
    pass

  def clear(self):
    pass


BUFS = {"img": SimpleNamespace(data=bytearray(16)), "big_img": SimpleNamespace(data=bytearray(16))}
TRANSFORMS = {"img": np.eye(3, dtype=np.float32), "big_img": np.eye(3, dtype=np.float32)}
INPUTS = {"desire_pulse": np.eye(ModelConstants.DESIRE_LEN, dtype=np.float32)[0],
          "traffic_convention": np.array([1, 0], dtype=np.float32), "action_t": np.array([0.3, 0.3], dtype=np.float32)}


@pytest.fixture
def make(tmp_path, monkeypatch):
  monkeypatch.setattr(gadget, "MODELD", tmp_path / "modeld.json")
  monkeypatch.setattr(gadget, "host_attached", lambda: True)
  monkeypatch.setattr(gadget, "cc_orientation", lambda: 1)
  monkeypatch.setattr(model_state, "time", CLOCK)
  CLOCK.now = 0.0
  states = []

  def make_state(host):
    built = []

    def build(client, sp):
      built.append(model_state.JetlinkModelState(client, sp, Warp(), face=FACE, log=LOG, event=lambda *a, **k: None))
      return built[-1]

    state = joining.JoiningModelState(Small(), connect=lambda should_stop=None: (host, spec()), build=build,
                                      progress=Progress(), log=LOG, in_control=lambda: True,
                                      agree=jetlink_shadow.plans_agree)
    states.append(state)
    deadline = time.monotonic() + 5
    while state._joined is None:
      assert time.monotonic() < deadline
      time.sleep(0.005)
    return state, built

  yield make_state
  for state in states:
    state.close()


def drive(state, frames):
  """Camera frames every 50 ms; how many found the comma still busy with the frame before (a dropped camera frame)."""
  dropped = 0
  for k in range(frames):
    dropped += CLOCK.now > k * 0.05 + 1e-9
    CLOCK.now = max(CLOCK.now, k * 0.05)
    state.run(BUFS, TRANSFORMS, INPUTS)
  return dropped


@pytest.mark.parametrize("first_ms", [40, 100, 160])
def test_a_slow_first_answer_does_not_end_the_warm_up(make, first_ms):
  # a host at 35 ms a frame (the owner's laptop: 31-33) whose first frame after the session's reset takes first_ms (a
  # Mac's CoreML warm-up: ~100 ms). Frames sent behind a slow first one used to queue at the host, and the first
  # held after the settling frames read as behind: every warm-up ended at frame 4 once the first took 80-100 ms
  host = Host(first_ms=first_ms)
  state, built = make(host)
  dropped = drive(state, joining.SMALL_WARMUP_FRAMES + joining.SHADOW_MIN_FRAMES + 20)
  assert state._active is built[0] and state._lags == 0 and state._drops == 0
  assert host.most_in_flight_before_an_answer == 1
  assert dropped == 0


def test_a_host_that_never_answers_still_loses_the_link(make):
  host = Host(first_ms=10_000)
  state, built = make(host)
  drive(state, joining.SMALL_WARMUP_FRAMES + 20)
  assert state._shadow is None and state._active is not built[0] and state._drops == 1
