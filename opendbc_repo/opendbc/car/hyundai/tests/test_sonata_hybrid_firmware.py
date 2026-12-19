"""Cover the Hybrid's manufacturer-specific firmware matching path."""
from itertools import product

from opendbc.car.fw_versions import FW_QUERY_CONFIGS, VERSIONS, build_fw_dict, match_fw_to_car
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams


def test_sonata_hybrid_firmware_combinations():
  platform = CAR.HYUNDAI_SONATA_HYBRID
  catalog = VERSIONS['hyundai']
  ecus = catalog[platform]
  matcher = FW_QUERY_CONFIGS['hyundai'].match_fw_to_car_fuzzy
  assert matcher is not None
  # The generic fuzzy path excludes all three of these ECUs.
  required = {CarParams.Ecu.fwdCamera, CarParams.Ecu.fwdRadar, CarParams.Ecu.eps}
  assert {ecu for ecu, _, _ in ecus} == required
  assert all(ecus.values())
  for combination in product(*ecus.values()):
    fw = [CarParams.CarFw(ecu=ecu, address=addr, subAddress=sub or 0, brand='hyundai', fwVersion=version)
          for (ecu, addr, sub), version in zip(ecus, combination, strict=True)]
    exact, matches = match_fw_to_car(fw, '', log=False)
    assert exact and matches == {platform}
    live = build_fw_dict(fw)
    assert matcher(live, '', catalog) == {platform}
    for _, addr, sub in ecus:
      partial = live.copy()
      del partial[addr, sub]
      assert platform not in matcher(partial, '', catalog)
