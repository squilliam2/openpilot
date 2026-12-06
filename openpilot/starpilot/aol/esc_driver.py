"""Sonata Hybrid (owner's car): the car's ABS/stability-control flag while the driver is already braking or steering.

Dec 5, route 00000011 segment 15: braking from 30 to 16 mph while turning the wheel to 127 degrees during a lane
change, the car set TCS11 ABS_ACT for 0.5 s. Always On Lateral paused steering, which is right, but also showed
TAKE CONTROL IMMEDIATELY although the driver already had control. As with door-open pauses (d84abc611), steering
still pauses; only the takeover alert is left out. With nobody braking or steering, the alert is unchanged, and an
ordinary engagement (stock cruise on) keeps its alert too.
"""

SONATA_HYBRID = 'HYUNDAI_SONATA_HYBRID'
ALERT_TYPE = 'espActive/softDisable'


def quiet_esc(CP, CS) -> bool:
  return (str(getattr(CP, 'carFingerprint', '')) == SONATA_HYBRID and bool(getattr(CS, 'espActive', False)) and
          bool(getattr(CS, 'brakePressed', False) or getattr(CS, 'steeringPressed', False)))
