"""Original Sonata external inputs needed by its replayed torque policy."""
import base64
import binascii
import math
import struct


def pack(driver, torque, center, turning, left, right):
  torque = torque if torque is not None and -1.0 <= torque <= 1.0 else 2.0
  return base64.b64encode(struct.pack('!dddB', driver, torque, 2.0 if center is None else center, turning | (left << 1) | (right << 2))).decode('ascii')


def unpack(value):
  if type(value) is not str or len(value) != 36:
    raise ValueError('Sonata original input size')
  try:
    driver, torque, center, flags = struct.unpack('!dddB', base64.b64decode(value, validate=True))
  except (ValueError, struct.error, binascii.Error) as error:
    raise ValueError('Sonata original input bytes') from error
  if not 0 <= flags < 8 or not math.isfinite(driver) or not (torque == 2.0 or -1.0 <= torque <= 1.0) or not (center == 2.0 or -.60 <= center <= .60):
    raise ValueError('Sonata original input bounds')
  return driver, None if torque == 2.0 else torque, None if center == 2.0 else center, bool(flags & 1), bool(flags & 2), bool(flags & 4)


def align_original_inputs(events, permitted):
  """Join only a unique controlsState inside its actual publication bracket."""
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
    for field in evidence.replayInputs:
      if field.name == 'sonata_inputs_v1' and field.which() == 'text':
        try:
          _, torque, center, _, _, _ = unpack(str(field.text))
        except ValueError:
          break
        matches[stamp] = 2.0 if center is None else center, 2.0 if torque is None else torque
        break
  return matches
