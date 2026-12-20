import random

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, radar_interface
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.sonata_packer import SonataHybridPacker
from opendbc.car.hyundai.tests.test_dom_radar_complete_paths import bank, factory
from opendbc.car.hyundai.values import CAR, DBC


def hybrid_params():
  cp = factory('HYUNDAI_SONATA_HYBRID', 1, 0x500, 32, 8, False)
  cp.openpilotLongitudinalControl = True
  cp.pcmCruise = False
  cp.deprecated.enableBsm = True
  return cp


def test_sonata_hybrid_long_matches_full_parser(monkeypatch):
  cp = hybrid_params()
  ci = CarInterface(cp)
  parser = carstate.CANParser

  def unfiltered(*args, **kwargs):
    kwargs.pop('signals', None)
    return parser(*args, **kwargs)

  with monkeypatch.context() as patch:
    patch.setattr(carstate, 'CANParser', unfiltered)
    reference = CarInterface(cp)

  packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])
  reference.CC.packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])
  assert isinstance(ci.CC.packer, SonataHybridPacker)
  ci.update([])
  reference.update([])
  pt = ci.can_parsers[Bus.pt]
  full = reference.can_parsers[Bus.pt]
  assert 'ACC_REQ' in pt.vl['TCS13']
  assert len(pt.vl['TCS13']) < len(full.vl['TCS13'])
  cc = structs.CarControl().as_reader()
  seen = set()
  for tick in range(90):
    now = 1_000_000_000 + tick * 10_000_000
    signals = {
      'TCS13': {'ACC_REQ': tick % 2, 'DriverOverride': 2 if tick % 3 else 0, 'ACCEnable': int(tick == 9)},
      'E_EMS11': {'CR_Vcu_AccPedDep_Pos': tick % 4},
      'MDPS12': {'CF_Mdps_ToiFlt': int(tick == 12), 'CR_Mdps_StrColTq': tick},
      'LCA11': {'CF_Lca_IndLeft': tick % 2},
      'CLU11': {'CF_Clu_CruiseSwState': 4 if tick == 20 else 0, 'CF_Clu_SPEED_UNIT': tick // 50},
      'SAS11': {'SAS_Angle': tick - 45},
      'TCS11': {'ABS_ACT': int(tick == 8)},
    }
    frames = [packer.make_can_msg(s.name, 0, signals.get(s.name, {})) for s in list(full.message_states.values())]
    frames.append(packer.make_can_msg('LKAS11', 2, {'CF_Lkas_MsgCount': tick % 16}))
    if tick == 20:
      frames.append(packer.make_can_msg('CLU11', 0, {'CF_Clu_CruiseSwState': 0}))
    if 30 <= tick < 65:
      frames = [(a, data, 1 if a == 0x394 else bus) for a, data, bus in frames]
    sample = [(now, frames)]
    state = ci.update(sample)
    assert state.to_bytes() == reference.update(sample).to_bytes()
    seen.add((state.cruiseState.enabled, state.brakePressed))
    assert ci.CS.clu11 == reference.CS.clu11 and ci.CS.lkas11 == reference.CS.lkas11
    out, sends = ci.apply(cc, now)
    other, expected = reference.apply(cc, now)
    assert sends == expected and out.to_dict() == other.to_dict()
    for addr, msg in pt.message_states.items():
      original = full.message_states[addr]
      assert list(msg.timestamps) == list(original.timestamps)
      assert (msg.counter, msg.counter_fail) == (original.counter, original.counter_fail)
      for sig in msg.signals:
        assert pt.ts_nanos[addr][sig.name] == full.ts_nanos[addr][sig.name]
        assert pt.vl_all[addr][sig.name] == full.vl_all[addr][sig.name]
  assert len(seen) == 4


def test_sonata_hybrid_radar_matches_history_enabled(monkeypatch):
  cp = hybrid_params()
  ri = radar_interface.RadarInterface(cp)
  parser = radar_interface.CANParser

  def with_history(*args, **kwargs):
    return parser(*args, **{**kwargs, 'store_history': True})

  with monkeypatch.context() as patch:
    patch.setattr(radar_interface, 'CANParser', with_history)
    reference = radar_interface.RadarInterface(cp)
  assert not ri.rcp._store_history
  for tick in range(32):
    now = 1_000_000_000 + tick * 50_000_000
    frames = bank(ri.rcp.dbc_name, 1, 0x500, 32, active=tick % 3 != 1, counter=tick)
    if tick % 5 == 1:
      frames = frames[:-1]
    elif tick % 5 == 2:
      frames = [(a, d, 0) for a, d, _ in frames]
    elif tick % 5 == 3:
      frames = frames + bank(ri.rcp.dbc_name, 1, 0x500, 32, active=False, counter=tick)
    sample = [(now, frames)]
    assert repr(ri.update(sample)) == repr(reference.update(sample))
    assert ri.rcp.vl == reference.rcp.vl
    assert ri.rcp.ts_nanos == reference.rcp.ts_nanos
    for addr, msg in ri.rcp.message_states.items():
      assert list(msg.timestamps) == list(reference.rcp.message_states[addr].timestamps)


@pytest.mark.parametrize('candidate,pcm,longitudinal', [
  (CAR.HYUNDAI_SONATA_HYBRID, True, True),
  (CAR.HYUNDAI_SONATA_HYBRID, False, False),
  (CAR.HYUNDAI_SONATA, False, True),
])
def test_projection_excludes_inconsistent_modes_and_other_cars(candidate, pcm, longitudinal):
  cp = CarInterface.get_non_essential_params(candidate)
  cp.pcmCruise, cp.openpilotLongitudinalControl = pcm, longitudinal
  ci = CarInterface(cp)
  assert not isinstance(ci.CC.packer, SonataHybridPacker)
  parser = ci.can_parsers[Bus.pt]
  assert len(parser.vl['TCS13']) == len(parser.dbc.name_to_msg['TCS13'].sigs)


@pytest.mark.parametrize('name', ['LKAS11', 'SCC11', 'SCC12', 'SCC14', 'FCA11', 'LFAHDA_MFC', 'SCC13', 'CLU11'])
def test_fixed_layout_matches_packer(name):
  dbc = DBC[CAR.HYUNDAI_SONATA_HYBRID][Bus.pt]
  reference = CANPacker(dbc)
  fast = SonataHybridPacker(dbc)
  msg = reference.dbc.name_to_msg[name]
  assert (msg.address in fast._layouts) == (name not in ('SCC13', 'CLU11'))
  rng = random.Random(18)
  for sig in msg.sigs.values():
    width = 1 << sig.size
    # Walk the representable codes, signed boundaries, wraparound and half steps.
    for code in range(min(width, 4096)):
      values = {sig.name: code * sig.factor + sig.offset}
      assert fast.pack(msg.address, values) == reference.pack(msg.address, values)
    for code in (-width, -width / 2, -1.51, -1.5, -0.5, 0.49, 0.5, width / 2, width - 1, width):
      values = {sig.name: code * sig.factor + sig.offset}
      assert fast.pack(msg.address, values) == reference.pack(msg.address, values)
  for _ in range(128):
    values = {s.name: rng.uniform(-2 ** s.size, 2 ** s.size) * s.factor + s.offset
              for s in msg.sigs.values() if rng.randrange(3)}
    assert fast.make_can_msg(name, 0, values) == reference.make_can_msg(name, 0, values)
  assert fast.counters == reference.counters
