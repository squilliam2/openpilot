"""Keep the Sonata Hybrid's Auto Tune identity stable across ECU discovery order changes."""

from opendbc.car.hyundai.values import CAR


def retain_firmware_order(cp, previous, preferences):
  """Order newly discovered records like the last verified publication, only for an exact permutation.

  The full, order-sensitive CarParams digest is already stored in tune, trial and source receipts.
  Stabilize the live publication once so these exact checks still work, including offline replay.
  Never substitute cached firmware, change the digest algorithm or rewrite a recorded drive.
  """
  if (cp.carFingerprint != CAR.HYUNDAI_SONATA_HYBRID or previous.carFingerprint != cp.carFingerprint
      or not preferences.controller_enabled or not 2 <= len(cp.carFw) <= 64 or len(cp.carFw) != len(previous.carFw)):
    return

  from openpilot.starpilot.lateral.controller_selection import ControllerMode, selection_from_bytes

  selected = selection_from_bytes(cp, preferences.controller_selection)
  if selected.source == 'invalid' or selected.mode != ControllerMode.SONATA:
    return

  fresh, saved = cp.to_dict(), previous.to_dict()
  records, reference = fresh.pop('carFw'), saved.pop('carFw')
  if fresh != saved or records == reference:
    return

  # Compare every field and consume duplicates exactly once. Work on detached records because
  # replacing a Cap'n Proto list can invalidate readers into that same list.
  ordered = []
  for item in reference:
    if item not in records:
      return
    ordered.append(records.pop(records.index(item)))
  cp.carFw = ordered
