import pytest

from opendbc.car import CanData, gen_empty_fingerprint, structs
from opendbc.car.hyundai.daw import DawSource
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_ioniq6_stock_parser import params as ioniq6_params
from opendbc.car.hyundai.values import CAR

BASE = 1_000_000_000


def params(canfd):
  return ioniq6_params(True)[0] if canfd else CarInterface.get_params(
    CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], False, False, False)


def source(canfd, status):
  data = bytearray.fromhex('1234567898f8') if not canfd else bytearray(range(16))
  if canfd:
    data[7] = (data[7] & ~0x38) | (status << 3)
    data[:2] = hkg_can_fd_checksum(0x11A, None, data).to_bytes(2, 'little')
  else:
    data[5] = (data[5] & ~7) | status
  return bytes(data)


@pytest.mark.parametrize('status', range(8))
def test_exact_current_advisory_only_transform(status):
  canfd = False
  owner = DawSource(params(canfd))
  data = source(canfd, status)
  assert not owner.command(BASE)
  owner.update([(BASE, [CanData(owner.address, data, owner.source_bus)])])
  command, = owner.command(BASE)
  expected = bytearray(data)
  if canfd:
    if status == 1:
      expected[7] &= ~0x38
    expected[:2] = hkg_can_fd_checksum(owner.address, None, expected).to_bytes(2, 'little')
  else:
    if 1 <= status <= 3:
      expected[5] &= ~7
    expected[5] &= ~0x10  # the rest-recommendation request is never copied
  assert command == CanData(owner.address, bytes(expected), owner.target_bus)
  assert owner.data == data
  assert owner.command(BASE + 100_000_000)
  assert not owner.command(BASE + 100_000_001)


@pytest.mark.parametrize('canfd,fault', [(canfd, fault) for canfd in (False, True)
  for fault in ('future', 'old', 'reversed', 'length', 'returned', 'wrong_bus', 'wrong_address', 'crc')
  if canfd or fault != 'crc'])
def test_bad_or_missing_sources_cannot_create_replacements(canfd, fault):
  owner = DawSource(params(canfd))
  data = source(canfd, 1)
  stamp, bus, addr = BASE, owner.source_bus, owner.address
  if fault == 'length':
    data = data[:-1]
  elif fault == 'returned':
    bus += 128
  elif fault == 'wrong_bus':
    bus = 0 if canfd else 1
  elif fault == 'wrong_address':
    addr += 1
  elif fault == 'crc':
    data = bytes([data[0] ^ 1]) + data[1:]
  elif fault == 'reversed':
    owner.update([(BASE + 1, [CanData(addr, data, bus)])])
  owner.update([(stamp, [CanData(addr, data, bus)])])
  now = BASE - 1 if fault == 'future' else BASE + 100_000_001 if fault == 'old' else BASE
  assert not owner.command(now)


def test_actual_parser_and_controller_keep_optional_message_out_of_driving_health():
  cp = params(False)
  before = cp.to_dict()
  first, second = CarInterface(cp.as_reader().as_builder()), CarInterface(cp.as_reader().as_builder())
  data = bytes.fromhex('000000000883')
  plain = first.update([(BASE, [])])
  observed = second.update([(BASE, [CanData(0x53E, data, 2)])])
  assert observed.to_dict() == plain.to_dict()
  control = structs.CarControl()
  baseline = first.apply(control.as_reader(), BASE)[1]
  actual = second.apply(control.as_reader(), BASE)[1]
  assert [frame for frame in actual if frame[0] != 0x53E] == baseline
  assert [frame for frame in actual if frame[0] == 0x53E] == [CanData(0x53E, bytes.fromhex('000000000880'), 0)]
  assert cp.to_dict() == before


@pytest.mark.parametrize('alpha', [False, True])
@pytest.mark.parametrize('status', ['83', '82', '81'])
def test_sonata_hybrid_hides_the_first_frame_of_an_advisory(alpha, status):
  # Routes 00000021/22: the camera sends 000000000885 at 10 Hz, then raises status 1-3. Panda forwards
  # before openpilot sees the new frame, so it can hide it only by matching a host copy from the last 100 ms.
  from opendbc.safety.tests.libsafety import libsafety_py

  cp = CarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], alpha, False, False)
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(cp.safetyConfigs[-1].safetyModel.raw, cp.safetyConfigs[-1].safetyParam) == 0
  safety.init_tests()
  ci = CarInterface(cp)
  control = structs.CarControl().as_reader()
  for tick in range(100):
    now = BASE + tick * 10_000_000
    safety.set_timer(tick * 10_000)
    frames = []
    if tick % 10 == 0:
      quiet = libsafety_py.make_CANPacket(0x53E, 2, bytes.fromhex('000000000885'))
      assert safety.safety_fwd_packet_hook(quiet) == 0
      safety.safety_rx_hook(quiet)
      frames = [CanData(0x53E, bytes.fromhex('000000000885'), 2)]
    ci.update([(now, frames)])
    for address, data, bus in ci.apply(control, now)[1]:
      if address == 0x53E:
        assert safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data))
  safety.set_timer(100 * 10_000)
  advisory = libsafety_py.make_CANPacket(0x53E, 2, bytes.fromhex('0000000008' + status))
  assert safety.safety_fwd_packet_hook(advisory) == -1
  # Only the status-1..3 advisory is hidden; the normal status keeps passing through.
  assert safety.safety_fwd_packet_hook(libsafety_py.make_CANPacket(0x53E, 2, bytes.fromhex('000000000885'))) == 0


def test_unrelated_canfd_profiles_do_not_emit_new_frames():
  cp = CarInterface.get_params(CAR.KIA_EV6, gen_empty_fingerprint(), [], False, False, False)
  owner = DawSource(cp)
  assert not owner.enabled
  owner.update([(BASE, [CanData(0x11A, source(True, 1), 1)])])
  assert not owner.command(BASE)


@pytest.mark.parametrize('word', (0, 1, 9, 0x15, 0x5491, 0x5495))
def test_unsupported_ioniq6_native_profiles_cannot_emit_advisories(word):
  cp = params(True)
  cp.safetyConfigs[-1].safetyParam = word
  owner = DawSource(cp)
  assert not owner.enabled
  owner.update([(BASE, [CanData(0x11A, source(True, 1), owner.source_bus)])])
  assert not owner.command(BASE)


@pytest.mark.parametrize('word', (0x11, 0x91, 0x811, 0x891, 0x8015, 0x8095, 0x8815, 0x8895))
@pytest.mark.parametrize('status', range(8))
def test_live_same_bus_canfd_source_is_never_retransmitted(word, status):
  cp = params(True)
  cp.safetyConfigs[-1].safetyParam = word
  owner = DawSource(cp)
  assert owner.enabled and owner.source_bus == owner.target_bus
  for tick in range(20):
    stamp = BASE + tick * 10_000_000
    data = bytearray(source(True, status))
    data[2] = tick
    data[:2] = hkg_can_fd_checksum(owner.address, None, data).to_bytes(2, 'little')
    owner.update([(stamp, [CanData(owner.address, bytes(data), owner.source_bus)])])
    assert owner.data == bytes(data)
    assert owner.command(stamp) == []
    assert owner.command(stamp + 5_000_000) == []


@pytest.mark.parametrize('alternate', (False, True))
def test_actual_ioniq6_controller_keeps_live_source_off_sendcan(alternate):
  cp, _ = ioniq6_params(alternate)
  before = cp.to_dict()
  first, second = CarInterface(cp.as_reader().as_builder()), CarInterface(cp.as_reader().as_builder())
  data = source(True, 1)
  plain = first.update([(BASE, [])])
  observed = second.update([(BASE, [CanData(0x11A, data, 1)])])
  assert observed.to_dict() == plain.to_dict()
  control = structs.CarControl()
  baseline = first.apply(control.as_reader(), BASE)[1]
  actual = second.apply(control.as_reader(), BASE)[1]
  assert actual == baseline
  assert all(frame[0] != 0x11A for frame in actual)
  assert cp.to_dict() == before


@pytest.mark.parametrize('camera,cluster', [
  ('000000000885', '000000000885'), ('000000000884', '000000000884'), ('000000000883', '000000000880'),
  ('000000000882', '000000000880'), ('000000000881', '000000000880'), ('000000000891', '000000000880'),
  ('000000000894', '000000000884'), ('000000000895', '000000000885'), ('020000000993', '020000000980')])
def test_classic_rest_request_is_never_copied(camera, cluster):
  # Route 00000032 (2022 Sonata Hybrid), 508.2-528.2 s: the camera raised byte 5 bit 4 (0x881 -> 0x891) for 20 s while
  # the attention level was 1, and the cluster showed "Consider taking a break" from the host copy 0x890.
  owner = DawSource(params(False))
  owner.update([(BASE, [CanData(0x53E, bytes.fromhex(camera), 2)])])
  assert owner.command(BASE) == [CanData(0x53E, bytes.fromhex(cluster), 0)]


@pytest.mark.parametrize('alpha', [False, True])
@pytest.mark.parametrize('levels', [(1, 1), (4, 4), (5, 5), (1, 2)])
def test_sonata_hybrid_rest_request_never_reaches_the_cluster(alpha, levels):
  # Replays the route 00000032 shape through the real controller and Panda safety: 10 Hz camera frames, 100 Hz host
  # loop, 1 s at level 5 (as after ignition), 1 s quiet at the drowsy level, 20 s rest request, 2 s quiet. Every
  # frame the cluster can receive on bus 0 (forwarded camera frames and accepted host copies) must be free of the
  # rest request and of levels 1-3.
  from opendbc.safety.tests.libsafety import libsafety_py

  cp = CarInterface.get_params(CAR.HYUNDAI_SONATA_HYBRID, gen_empty_fingerprint(), [], alpha, False, False)
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(cp.safetyConfigs[-1].safetyModel.raw, cp.safetyConfigs[-1].safetyParam) == 0
  safety.init_tests()
  ci = CarInterface(cp)
  control = structs.CarControl().as_reader()
  cluster, rejected = [], 0
  for tick in range(2400):
    now = BASE + tick * 10_000_000
    safety.set_timer(tick * 10_000)
    frames = []
    if tick % 10 == 0:
      level, rest = (5, 0) if tick < 100 else (levels[1], 0x10) if 200 <= tick < 2200 else (levels[0], 0)
      data = bytes.fromhex('0000000008') + bytes([0x80 | rest | level])
      camera = libsafety_py.make_CANPacket(0x53E, 2, data)
      if safety.safety_fwd_packet_hook(camera) == 0:
        cluster.append(data)
      safety.safety_rx_hook(camera)
      frames = [CanData(0x53E, data, 2)]
    ci.update([(now, frames)])
    for address, data, bus in ci.apply(control, now)[1]:
      if address == 0x53E:
        if safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data)):
          cluster.append(data)
        else:
          rejected += 1
  assert rejected == 0
  assert len(cluster) > 2000
  assert all(not frame[5] & 0x10 and not 1 <= frame[5] & 7 <= 3 for frame in cluster)
