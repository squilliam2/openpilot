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


# The GM Card short-circuit changed source bytes without changing steering.
# Recognize only the reviewed source pair and the exact compatibility shim.
_PRIOR = {
  'steering_compatibility': '1312c2d93bc9d407268b596f428cfa0c8ff449f22d4e4da9b3b2e21a969bf594',
  'runtime_adapter_registry': '83e2acd4fae8a0f8c15ebe423bc531724c82b0f86aeb8036e202b1e95b2eaf6e',
  'offroad_runtime': '038dde24a37d896e46078e0180e2e88ad6a1f87fe32009cf4dbe9a9d2cce36fc',
  'manual_coordinates': 'e1f1e8e1aa89e37c56ec1397c3c14b445c5e83be64806acd310cec8bf951692c',
}
_GM_VALUES = 'opendbc_repo/opendbc/car/gm/values.py'
_GM_BEFORE = 'af55d929d70f7cfb1059fd73a7bfeabd75c88ccd8c588b55e7e9db0e8723f1d4'
_GM_AFTER = '417e0bc333affe4d3fb1dcbd8b0dc0d30570802912e0698cbaa8d66be96352cc'

# Only this reviewed SCC12 hold correction changes longitudinal output without
# changing steering. Keep hashing every Hyundai source, including future edits.
_HYUNDAI_CONTROLLER = 'opendbc_repo/opendbc/car/hyundai/carcontroller.py'
_HYUNDAI_BEFORE_HOLD = '3cc1f31ea9dd8cd0159408a040fefe61d538199e1d420d4fd0487fb9c5cfeaa7'
_HYUNDAI_AFTER_HOLD = 'f78d3e80a881fea40c3b2783de508cfc73cc7a2f0602b57ec59709f93640d7ea'


# Only this exact source set has been reviewed against the classic-CAN
# Sonata Hybrid torque controller. The changed branches select the EV6,
# Ioniq 5, Sorento, Carnival HEV and blended Palisade. Keep every other mode distinct.
# The controller entry also accounts for the SCC12 hold change above.
# The next upstream revision changes Carnival HDA2 startup, adds firmware for
# other fingerprints and skips a gas-pedal fallback on fuel cell cars. The
# hybrid uses its own gas signal. Keep lane and signal logic independently hashed.
_SONATA_UNRELATED = {
  'openpilot/starpilot/lateral/hkg_vehicle_policy.py': (
    '438207005658a1a193d787c57fa111dae0540e5c4c5288056ce0099d1ebfaf56',
    '5bafef3e99731e5a42a014a78cd3b038f7e17d13611a5ff430f0d540a91dbd94',
  ),
  'opendbc_repo/opendbc/car/hyundai/canfd_lfa_status.py': (
    '4913bf1a3f7a1dfbf6c30a11944292353ac4088739d925a85c72d989573fe85c',
    '87ebf5dcb81320d8a25398d22da534831ec00a4cc1dcfaa1b0bfa223b5775093',
  ),
  'opendbc_repo/opendbc/car/hyundai/carcontroller.py': (
    'cb0fcaacb6dde58f39bb7aa994a27f1b61d9e6525b0348d3a54e293fe0e5c096',
    'f78d3e80a881fea40c3b2783de508cfc73cc7a2f0602b57ec59709f93640d7ea',
  ),
  'opendbc_repo/opendbc/car/hyundai/carstate.py': (
    '486ceaa169e76dfad7d96b93e2e8d0e3b03fdc2876ff8d25e36bc1dcacff2668',
    'a2c57d26418714b2ae5b9e5e979810312e95b31cfb95b7991500990892b42f5f',
  ),
  'opendbc_repo/opendbc/car/hyundai/fingerprints.py': (
    '3db99c9fb467b4d832ef0d27ac3ed65ee7486e2ef87d2bb17e781c4ee16576b1',
    '1bcac322526e72254726e1607af6438c6bd2291ede16f7b4c1cedf3e665e0235',
  ),
  'opendbc_repo/opendbc/car/hyundai/interface.py': (
    '1c898a95499b292dd8cf8228879ff7b7a4e57d59ed2c3fe96b830c921d9906b6',
    'd7abec159b986e796d4f50447c8e2e0530e961adf6c644b063f53c4b5dd75caa',
  ),
  'opendbc_repo/opendbc/car/hyundai/values.py': (
    '4ff76bc0ec3077653799cb4d2e89a88eb989aa18e276ec236927cba0124e4f13',
    '64fd779b3a939237627819752e451fb8c30573748f8f49b9fe3743847d8dbfa2',
  ),
  'opendbc_repo/opendbc/car/hyundai/generic_hda2_startup.py': (
    '388e4725dba51e0e46f6eb09bc2a6e69bc141768e0089dc0d15b6b55052a22a5',
    '36f0a60855d0f5fdc3c1df9dd8675346284a67e65a91c4c6a20633beba9e0129',
  ),
  'opendbc_repo/opendbc/safety/modes/hyundai.h': (
    '6ec995b94bfa7e1d391c57d71ca9284a96d117700ea2f808eb6ba657cd6fd9e1',
    'b60224a06eb2c3f6e77817f4cc9f6ff977a4c8ee951a2cdf560b70025c9ea23b',
  ),
  'opendbc_repo/opendbc/safety/modes/hyundai_canfd.h': (
    'bde45f0213460a2ec5c0e0935b582bdb329544224b57bf7b7beae09cf0043e65',
    '071f146c263590baf71b2b141a5665d42d18f4af2e1b8f133db429ff09de700e',
  ),
}


# Only the dedicated Sonata controller uses this entry-yield change. Other
# selections keep their prior key for this exact pair. Any Sonata selection
# also carries the actual law suffix, including outside classic CAN.
_SONATA_POLICY = 'openpilot/starpilot/lateral/sonata_policy.py'
_SONATA_BEFORE_ENTRY = 'daebb0bbe88bde747c3a9fe98dd54cfaabd2aad2f6fb1330cd82094871f996b1'
_SONATA_AFTER_ENTRY = '232e076f8d1159c1d0439997ad4a392b9ed8714b050a6d81ebc91a707312403e'


def _reviewed(root, hashes):
  receipt = root / 'openpilot/starpilot/flm/gm_profile_transition.json'
  try:
    if receipt.is_symlink() or not 0 < receipt.stat().st_size <= 1024 or not receipt.is_file():
      return False
    expected = {name: hashes[f'openpilot/starpilot/flm/{name}.py'] for name in _PRIOR}
    return receipt.read_bytes() == (json.dumps(expected, indent=2) + '\n').encode()
  except OSError:
    return False


def revision(root, controller_file, brand_file, names, native, *, optimized_gm=False, classic_sonata=False):
  root = Path(root).resolve()
  paths = source_paths(root, controller_file, brand_file)
  if not 10 <= len(paths) <= 512:
    raise ValueError('Selected steering source closure bound')
  hashes = {}
  for path in paths:
    if path.is_symlink() or not path.is_file() or not 0 <= path.stat().st_size <= 2 * 1024 * 1024:
      raise ValueError('Selected steering source unavailable: ' + str(path.relative_to(root)))
    hashes[str(path.relative_to(root))] = hashlib.sha256(path.read_bytes()).hexdigest()
  if _reviewed(root, hashes):
    for name, prior in _PRIOR.items():
      hashes[f'openpilot/starpilot/flm/{name}.py'] = prior
    if not optimized_gm and hashes.get(_GM_VALUES) == _GM_AFTER:
      hashes[_GM_VALUES] = _GM_BEFORE
    if classic_sonata and all(hashes.get(path) == after for path, (_, after) in _SONATA_UNRELATED.items()):
      for path, (before, _) in _SONATA_UNRELATED.items():
        hashes[path] = before
    elif hashes.get(_HYUNDAI_CONTROLLER) == _HYUNDAI_AFTER_HOLD:
      hashes[_HYUNDAI_CONTROLLER] = _HYUNDAI_BEFORE_HOLD
    if not classic_sonata and hashes.get(_SONATA_POLICY) == _SONATA_AFTER_ENTRY:
      # Compare after the reviewed SCC12 normalization above. An unreviewed
      # Hyundai source set must still fall back to the ordinary, unaliased key.
      reviewed_hyundai = all(hashes.get(path) == (_HYUNDAI_BEFORE_HOLD if path == _HYUNDAI_CONTROLLER else after)
                             for path, (_, after) in _SONATA_UNRELATED.items())
      if reviewed_hyundai or (_HYUNDAI_CONTROLLER not in hashes and Path(brand_file).parent.name != 'hyundai'):
        hashes[_SONATA_POLICY] = _SONATA_BEFORE_ENTRY
  result = hashlib.sha256(repr((REVISION, names, native)).encode())
  for name, digest in hashes.items():
    result.update(name.encode())
    result.update(bytes.fromhex(digest))
  return REVISION + ':' + result.hexdigest()
