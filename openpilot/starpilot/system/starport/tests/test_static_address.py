from openpilot.starpilot.system.starport import network
from openpilot.starpilot.system.starport.bootstrap import WifiCredentials
from openpilot.starpilot.system.starport.network import NetworkLease, static_address
from openpilot.starpilot.system.tests.fake_networkd import FakeNetworkd


def test_static_address_sits_beside_the_dongle():
  assert static_address("10.42.1.1") == "10.42.1.77"
  assert static_address("192.168.180.77") == "192.168.180.78"
  assert static_address("8.8.8.8") == "" and static_address("nonsense") == ""


def test_static_ip_switches_the_join_to_a_manual_address(monkeypatch):
  monkeypatch.setattr(network, "radio", lambda interface: {})
  monkeypatch.setattr(network, "interface_networks", dict)
  credentials = WifiCredentials("dongle", "12345678", "", 2, 0)
  client = FakeNetworkd()
  lease = NetworkLease(lambda *args, **kwargs: None, "aa0", dedicated=True, client=client)
  client.car_ip = "10.42.1.90"
  assert lease.acquire(credentials, endpoint_ip=lambda: "10.42.1.1") == client.car_ip
  client.car_ip = "10.42.1.77"
  assert lease.acquire(credentials, endpoint_ip=lambda: "10.42.1.1", static_first=True) == client.car_ip
  assert [call[5] for call in client.calls if call[0] == "car_join"] == ["", "10.42.1.77"]
