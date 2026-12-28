"""Bounded measurements for the existing post-publication overrun report."""
from collections.abc import Callable
import time

PHASES = ('authority_and_preferences', 'longitudinal', 'lateral_planning', 'learning', 'lateral_controller_and_finish')

PUBLISH_PHASES = ('prepare', 'controls_state_send', 'car_control_send', 'optional_feedback', 'feedback_send_and_diagnostic')


class ControlCycleTiming:
  def __init__(self, *, wall_clock: Callable[[], int] = time.perf_counter_ns,
               cpu_clock: Callable[[], int] = time.thread_time_ns, phases: tuple[str, ...] = PHASES):
    self.phases = phases
    self.wall_clock, self.cpu_clock = wall_clock, cpu_clock
    self.wall = [0] * len(self.phases)
    self.cpu = [0] * len(self.phases)
    self.count = 0
    self.last_wall = self.last_cpu = 0
    self.overflow = False

  def start(self) -> None:
    self.count = 0
    self.overflow = False
    self.last_wall, self.last_cpu = self.wall_clock(), self.cpu_clock()

  def mark(self) -> None:
    if self.count >= len(self.phases):
      self.overflow = True
      return
    wall, cpu = self.wall_clock(), self.cpu_clock()
    self.wall[self.count], self.cpu[self.count] = wall - self.last_wall, cpu - self.last_cpu
    self.last_wall, self.last_cpu = wall, cpu
    self.count += 1

  def snapshot(self) -> dict[str, dict[str, float]]:
    return {name: {'wall_ms': self.wall[i] / 1e6, 'cpu_ms': self.cpu[i] / 1e6}
            for i, name in enumerate(self.phases[:self.count])}

  @property
  def complete(self) -> bool:
    return self.count == len(self.phases) and not self.overflow


class SonataCyclePressure:
  """Report persistent slow cadence from existing timings after publication. No extra clock reads or vehicle data."""
  WINDOW = 210
  SLOW_NS = 10_500_000
  CAP_NS = 20_000_000
  REPORT_INTERVAL_NS = 30_000_000_000

  def __init__(self) -> None:
    self.last = self.next_report = 0
    self._reset()

  def _reset(self, armed: bool = False) -> None:
    self.armed = armed
    self.cycles = self.span = self.clipped = self.slow = self.peak = 0
    if not armed:
      return
    self.samples = self.wall = self.cpu = self.update = self.precontrol_cpu = 0
    self.phase_wall = [0] * (len(PHASES) + len(PUBLISH_PHASES))
    self.phase_cpu = [0] * (len(PHASES) + len(PUBLISH_PHASES))

  def observe(self, started: int, cpu_started: int, updated: int, published: int, control: ControlCycleTiming,
              publish: ControlCycleTiming, report: Callable) -> None:
    previous, self.last = self.last, published
    if not previous or published <= previous:
      self.next_report = 0
      self._reset()
      return
    if published < self.next_report:
      return
    interval = published - previous
    if interval > 50_000_000 or published - started > 50_000_000:
      # Isolated stalls and long pauses are outside this detector. The overrun report remains independent.
      self._reset()
      return
    self.cycles += 1
    self.span += interval
    self.clipped += interval if interval < self.CAP_NS else self.CAP_NS
    self.slow += interval > self.SLOW_NS
    if interval > self.peak:
      self.peak = interval
    if self.armed and control.complete and publish.complete:
      self.samples += 1
      self.wall += published - started
      self.cpu += publish.last_cpu - cpu_started
      self.update += updated - started
      self.precontrol_cpu += control.last_cpu - sum(control.cpu) - cpu_started
      for i in range(len(PHASES)):
        self.phase_wall[i] += control.wall[i]
        self.phase_cpu[i] += control.cpu[i]
      for i in range(len(PUBLISH_PHASES)):
        self.phase_wall[i + len(PHASES)] += publish.wall[i]
        self.phase_cpu[i + len(PHASES)] += publish.cpu[i]
    if self.cycles < self.WINDOW:
      return
    # Require two consecutive slow windows. Only measure phases in the second,
    # avoiding sampling aliasing and minimizing work at normal cadence.
    slow = self.clipped > self.SLOW_NS * self.WINDOW and self.slow >= self.WINDOW // 4
    if slow and self.armed:
      self.next_report = published + self.REPORT_INTERVAL_NS
      # CPU ends at the last existing publish mark. It excludes this report and loop bookkeeping.
      scale = 1e-6 / self.samples if self.samples else 0.
      means = {'wall_ms': self.wall, 'cpu_to_final_mark_ms': self.cpu, 'update_wall_ms': self.update,
               'precontrol_cpu_ms': self.precontrol_cpu} if self.samples else {}
      phases = {name: {'wall_ms': round(self.phase_wall[i] * scale, 3), 'cpu_ms': round(self.phase_cpu[i] * scale, 3)}
                for i, name in enumerate(PHASES + PUBLISH_PHASES)} if self.samples else {}
      report('controls_cycle_pressure', cycles=self.cycles, samples=self.samples, slow=self.slow,
             interval_ms=round(self.span / self.cycles / 1e6, 3), peak_ms=round(self.peak / 1e6, 3),
             means={key: round(value * scale, 3) for key, value in means.items()}, phase_means=phases)
      slow = False
    self._reset(slow)
