"""Sonata Hybrid: make the MDPS register openpilot's >90 degree reset pulse.

Above 90 degrees the MDPS faults (CF_Mdps_ToiFlt) once the steering request has been held for about a second. The
shared fault avoidance (MAX_ANGLE_FRAMES) resets that timer every 0.91 s by sending two LKAS11 frames without the
request bit; the MDPS acknowledges a pulse it registers by dropping CF_Mdps_ToiActive and raising CF_Mdps_FailStat for
about two frames. A pulse it does not register leaves its timer running, and it faults about a second after its last
reset, before the next pulse can be sent (panda allows one every 89 frames and 810 ms).

The owner's saved drives (1,532 pulses on every branch driven, route 13 segment 4 included) show what decides it:
the gap between the pulse's second frame and the frame after it, as sendcan published them. With 9 ms or more the
MDPS never missed one (1,026 pulses; 273 of them at 12 ms or more, all acknowledged; the only 2 faults there came on
a drive where openpilot ran slow and the pulses were 0.98 s apart, after the timer had run out). At 7-9 ms it missed
13 of 481, and each miss was followed by a fault. The misses came in spells (Dom Nov 15-18: 5 of 73 short gaps;
best, chat and besttest Dec 1-5: 7 of 170; none of 215 on Dom Nov 8-14 and StarPilot testing Nov 22-29), but even
inside those spells a gap of 9 ms or more never missed (0 of 532). So the frame after a pulse is held until 12.5 ms
after card publishes the pulse's second frame. Only the publish timing changes: every byte, the panda's rules and the
pulse schedule stay as they were.
"""
import time

RESUME_GAP_NS = 12_500_000


class ResetPulsePacing:
  def __init__(self, clock_ns=time.monotonic_ns, sleep=time.sleep):
    self.clock_ns, self.sleep = clock_ns, sleep
    self.last_pulse_sent_ns: int | None = None

  def before_publish(self, pulse: bool, resume: bool) -> None:
    """Allow the EPS to sample the pulse before publishing the first restored request."""
    if self.last_pulse_sent_ns is not None and not pulse and resume:
      wait = self.last_pulse_sent_ns + RESUME_GAP_NS - self.clock_ns()
      if wait > 0:
        self.sleep(min(wait, RESUME_GAP_NS) / 1e9)

  def after_publish(self, pulse: bool) -> None:
    self.last_pulse_sent_ns = self.clock_ns() if pulse else None
