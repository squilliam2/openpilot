"""Declared selected-steering closure, not the platform discovery/fitter tree.

CP, the actual selected types, baseline and persistent settings remain separate
scope fields. Brand-local sources are deliberately conservative: an encoder or
vehicle-interface change requires review even if a particular branch was idle.
"""
from pathlib import Path
import hashlib
import json

REVISION = 'selected-steering-compatibility-v1'
FLM = (
  'steering_compatibility', 'vehicle_identity', 'identity_transition', 'runtime_adapter_registry', 'canonical_surface_adapter', 'offroad_surface',
  'offroad_runtime', 'offroad_store', 'torque_stages', 'pid_stages', 'selected_effects', 'manual_coordinates',
  'live', 'torque_surface', 'global_runtime', 'adaptive_profile', 'torque_adapter', 'learning_wire', 'native_refinement_wire',
)
COMMON = ('constants', 'filter_simple', 'pid', 'realtime')


def source_paths(root, controller_file, brand_file):
  root = Path(root)
  brand = Path(brand_file).parent
  controller = Path(controller_file).parent
  paths = {Path(controller_file), Path(brand_file), root / 'openpilot/starpilot/flm/identity_transition.json'}
  paths.update(root / 'openpilot/starpilot/flm' / (name + '.py') for name in FLM)
  paths.update(root / 'openpilot/common' / (name + '.py') for name in COMMON)
  paths.update(p for p in controller.glob('*.py') if p.name.startswith(('latcontrol', 'vehicle_model', 'drive_helpers')))
  paths.update((root / 'openpilot/starpilot/lateral').glob('*.py'))
  paths.update(brand.glob('*.py'))
  paths.update((brand.parent / name) for name in ('__init__.py', 'interfaces.py', 'lateral.py', 'structs.py', 'vehicle_model.py'))
  paths.update((brand.parent / 'common').glob('*.py'))
  dbc = root / 'opendbc_repo/opendbc/dbc'
  paths.update((dbc / 'generator' / brand.name).rglob('*.dbc'))
  paths.update(p for p in dbc.glob(brand.name + '*.dbc') if not p.is_symlink())
  safety = root / 'opendbc_repo/opendbc/safety'
  paths.update(safety.glob('*.h'))
  paths.update((safety / 'modes').glob(brand.name + '*.h'))
  # Source data used by conversion/policy code, never other brands' discovery.
  paths.update(p for directory in (brand, root / 'openpilot/starpilot/lateral')
               for suffix in ('*.json', '*.toml') for p in directory.glob(suffix))
  return tuple(sorted(paths))


def revision(root, controller_file, brand_file, names, native):
  root = Path(root).resolve()
  paths = source_paths(root, controller_file, brand_file)
  if not 10 <= len(paths) <= 512:
    raise ValueError('Selected steering source closure bound')
  result = hashlib.sha256(repr((REVISION, names, native)).encode())
  for path in paths:
    if path.is_symlink() or not path.is_file() or not 0 <= path.stat().st_size <= 2 * 1024 * 1024:
      raise ValueError('Selected steering source unavailable: ' + str(path.relative_to(root)))
    result.update(str(path.relative_to(root)).encode())
    result.update(hashlib.sha256(path.read_bytes()).digest())
  return REVISION + ':' + result.hexdigest()


# The neutral calibration offsets exactly reproduce the previous published
# Sonata map. Any other selected-steering source keeps its normal hashing.
SONATA_NEUTRAL_PARENT = '81a8614288af1daecf85e91642776f408a06ef69'
SONATA_REPLACED = frozenset('openpilot/starpilot/flm/' + name + '.py' for name in (
  'global_runtime', 'manual_coordinates', 'native_refinement_wire', 'offroad_store',
  'offroad_surface', 'runtime_adapter_registry', 'selected_effects', 'steering_compatibility',
)) | frozenset('openpilot/starpilot/lateral/' + name + '.py' for name in (
  'sonata_policy', 'sonata_shaping', 'generic_torque_policy', 'palisade_policy',
))
SONATA_NEW = frozenset(('openpilot/starpilot/lateral/sonata_replay_inputs.py', 'openpilot/starpilot/lateral/sonata_lane_witness.py'))
# Only files that are part of the steering identity. Pinning others (controlsd.py, replay, recording) let a routine
# StarPilot merge that never touched steering change the Sonata identity and send the learned tune back to review.
SONATA_REVIEWED = SONATA_REPLACED | SONATA_NEW


def sonata_neutral_revision(root, controller_file, brand_file, names, native):
  """Retain the published baseline identity only for the audited source transition."""
  root = Path(root).resolve()
  receipt = root / 'openpilot/starpilot/flm/sonata_neutral_transition.json'
  try:
    if receipt.is_symlink() or not receipt.is_file() or receipt.stat().st_size > 8192:
      return None
    document = json.loads(receipt.read_bytes())
    if set(document) != {'parent', 'before', 'reviewed'} or document['parent'] != SONATA_NEUTRAL_PARENT:
      return None
    before, reviewed = document['before'], document['reviewed']
    if type(before) is not dict or type(reviewed) is not dict or set(before) != SONATA_REPLACED or set(reviewed) != SONATA_REVIEWED:
      return None
    if any(type(value) is not str or len(value) != 64 or value.strip('0123456789abcdef')
           for value in (*before.values(), *reviewed.values())):
      return None
    paths = source_paths(root, controller_file, brand_file)
    relatives = {str(path.relative_to(root)) for path in paths}
    if not 10 <= len(paths) <= 512 or not SONATA_REPLACED | SONATA_NEW <= relatives:
      return None
    for name, expected in reviewed.items():
      path = root / name
      if path.is_symlink() or not path.is_file() or path.stat().st_size > 2 * 1024 * 1024 or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        return None
    result = hashlib.sha256(repr((REVISION, names, native)).encode())
    for path in paths:
      name = str(path.relative_to(root))
      if name in SONATA_NEW:
        continue
      if path.is_symlink() or not path.is_file() or path.stat().st_size > 2 * 1024 * 1024:
        return None
      result.update(name.encode())
      result.update(bytes.fromhex(before[name]) if name in before else hashlib.sha256(path.read_bytes()).digest())
    return REVISION + ':' + result.hexdigest()
  except (OSError, AttributeError, KeyError, TypeError, ValueError):
    return None
