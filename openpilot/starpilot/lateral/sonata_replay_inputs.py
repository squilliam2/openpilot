"""Original Sonata external inputs needed by its replayed torque policy."""
import base64
import binascii
import math
import struct

# v2 (Dec 11) adds the longitudinal acceleration and the model's lane-change state, used by the acceleration
# coupling and lane-change gain. A v1 recording replays as zero acceleration outside a lane change.
FIELDS = ('sonata_inputs_v1', 'sonata_inputs_v2')
FIELD = FIELDS[-1]
MAX_ACCEL = 10.0


def pack(driver, torque, center, turning, left, right, a_ego=None, lane_change=None):
  torque = torque if torque is not None and -1.0 <= torque <= 1.0 else 2.0
  center = 2.0 if center is None else center
  if a_ego is None and lane_change is None:
    return base64.b64encode(struct.pack('!dddB', driver, torque, center, turning | (left << 1) | (right << 2))).decode('ascii')
  a_ego = float(a_ego) if a_ego is not None and math.isfinite(a_ego) else 0.0
  a_ego = max(-MAX_ACCEL, min(MAX_ACCEL, a_ego))
  flags = turning | (left << 1) | (right << 2) | (bool(lane_change) << 3)
  return base64.b64encode(struct.pack('!ddddB', driver, torque, center, a_ego, flags)).decode('ascii')


def unpack_all(value):
  """(driver, torque, center, turning, left, right, a_ego, lane_change) from either version."""
  if type(value) is not str or len(value) not in (36, 44):
    raise ValueError('Sonata original input size')
  try:
    raw = base64.b64decode(value, validate=True)
    if len(value) == 36:
      driver, torque, center, flags = struct.unpack('!dddB', raw)
      a_ego, limit = 0.0, 8
    else:
      driver, torque, center, a_ego, flags = struct.unpack('!ddddB', raw)
      limit = 16
  except (ValueError, struct.error, binascii.Error) as error:
    raise ValueError('Sonata original input bytes') from error
  if (not 0 <= flags < limit or not math.isfinite(driver) or not (torque == 2.0 or -1.0 <= torque <= 1.0)
      or not (center == 2.0 or -.60 <= center <= .60) or not (math.isfinite(a_ego) and abs(a_ego) <= MAX_ACCEL)):
    raise ValueError('Sonata original input bounds')
  return (driver, None if torque == 2.0 else torque, None if center == 2.0 else center, bool(flags & 1), bool(flags & 2),
          bool(flags & 4), a_ego, bool(flags & 8))


def unpack(value):
  return unpack_all(value)[:6]


def recorded(values):
  """The recorded Sonata input text of one replay frame (a dict), or None."""
  for name in FIELDS:
    if name in values:
      return values[name]
  return None


# A v1 signal can exclude a possible maneuver, but cannot prove a model lane change.
LANE_CHANGE_MIN_SPEED = 20 * 0.44704


def align_original_inputs(events, permitted, *, extended=False):
  """Join only a unique controlsState inside its actual publication bracket.

  Extended matches carry roll, the maneuver exclusion flag and the v2 acceleration.
  None for acceleration means both v2 channels are absent."""
  from bisect import bisect_left, bisect_right
  stamps = sorted(int(e.logMonoTime) for e in events if e.which() == 'controlsState')
  matches = {}
  duplicates = set()
  for i, event in enumerate(events):
    if i % 128 == 0 and not permitted():
      raise ValueError('Parked Sonata evidence analysis cancelled')
    if not event.valid or event.which() != 'starpilotLateralState':
      continue
    evidence = event.starpilotLateralState.learningEvidence
    if (evidence.version != 1 or evidence.controllerMode != 'sonata' or not evidence.valid
        or not evidence.active or evidence.override or evidence.fault or evidence.saturated):
      continue
    begin, end = int(evidence.controlMonoTime), int(event.logMonoTime)
    if not 0 < begin <= end <= begin + 30_000_000:
      continue
    start, stop = bisect_left(stamps, begin), bisect_right(stamps, end)
    if stop != start + 1:
      continue
    stamp = stamps[start]
    if stamp in matches or stamp in duplicates:
      matches.pop(stamp, None)
      duplicates.add(stamp)
      continue
    numbers = {}
    for field in evidence.replayInputs:
      if extended and field.name in ('roll', 'vEgo') and field.which() == 'number':
        numbers[str(field.name)] = float(field.number)
      if field.name in FIELDS and field.which() == 'text':
        try:
          raw = str(field.text)
          if len(raw) != (44 if field.name == FIELD else 36) or stamp in matches:
            matches.pop(stamp, None)
            break
          _, torque, center, _, left, right, accel, lane_change = unpack_all(raw)
        except ValueError:
          break
        matches[stamp] = 2.0 if center is None else center, 2.0 if torque is None else torque
        if extended:
          numbers['_lane_change'] = lane_change if field.name == FIELD else (left or right)
          numbers['_accel'] = accel if field.name == FIELD else None
          matches[stamp] = matches[stamp] + (numbers,)
        if not extended:
          break
    if extended and stamp in matches:
      center, torque, numbers = matches[stamp]
      roll = numbers.get('roll', 2.0)
      roll = roll if math.isfinite(roll) and abs(roll) < 1.0 else 2.0
      lane_change = bool(numbers['_lane_change']) and (numbers['_accel'] is not None or numbers.get('vEgo', 0.0) >= LANE_CHANGE_MIN_SPEED)
      matches[stamp] = center, torque, roll, lane_change, numbers['_accel']
  return matches
