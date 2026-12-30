"""Jetlink connection choices do not change the local model catalog."""
from types import SimpleNamespace
import io
import json
import tempfile
from pathlib import Path
from unittest import mock
import unittest

from jetlink.openpilot import Status
from openpilot.starpilot.models.catalog import CATALOG_PATH
from openpilot.starpilot.models.jetlink_settings import JetlinkSettings
from openpilot.starpilot.models.manager import ModelError, ModelManager, preferences

ONNX = "d" * 64


class MemoryParams:
  def __init__(self):
    self.values: dict[str, object] = {"JetlinkMode": 0, "JetlinkChargePhone": False}

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return self.values.get(key) is True

  def put(self, key, value, *, block):
    assert block
    self.values[key] = value

  put_bool = put

  def remove(self, key):
    self.values.pop(key, None)


class TestJetlinkSettings(unittest.TestCase):
  def setUp(self):
    self.params = MemoryParams()
    self.chestnut = False
    self.device = "tizi"
    self.status = Status(enabled=True, mode="usb", transport="USB", present=True, port=None, ready=True, reason=None,
                         progress={"stage": "ready"}, model="remote", default_model="remote")
    self.owner = JetlinkSettings(params=self.params, device_type=lambda: self.device,
                                chestnut=lambda: self.chestnut, link=lambda: SimpleNamespace(status=lambda: self.status))

  def test_prepared_is_not_execution(self):
    self.owner.configure({"mode": "usb"})
    view = self.owner.snapshot()
    self.assertEqual(view["state"], "prepared")
    self.assertTrue(view["prepared"])
    self.assertFalse(view["active"])
    self.assertIsNone(view["activeArtifactSha256"])
    prepared = self.status
    self.status = prepared._replace(running="running", active=True, running_sha256="b" * 64, running_checkpoint="ckpt")
    view = self.owner.snapshot()
    self.assertEqual((view["state"], view["runtimeState"], view["active"]), ("active", "running", True))
    self.assertEqual((view["activeArtifactSha256"], view["activeCheckpoint"]), ("b" * 64, "ckpt"))
    # jetlink's phases, in Galaxy's words where they differ
    for running, state in (("ready", "waiting for disengagement"), ("retrying", "fallback / reconnecting")):
      self.status = prepared._replace(running=running)
      self.assertEqual(self.owner.snapshot()["state"], state)
    self.status = prepared._replace(ready=False, progress={"stage": "download", "msg": "Downloading"})
    self.assertEqual((self.owner.snapshot()["state"], self.owner.snapshot()["progress"]), ("preparing", "Downloading"))
    self.status = prepared._replace(reason="no gadget")
    self.assertEqual((self.owner.snapshot()["state"], self.owner.snapshot()["reason"]), ("unavailable", "no gadget"))

  def test_the_commas_own_download_is_the_progress(self):
    self.owner.configure({"mode": "usb"})
    waiting = self.status._replace(ready=False, progress={"stage": "waiting", "frac": 0., "msg": "the comma downloads it", "code": "waiting_for_host"})
    fetch = {"state": "downloading", "pid": 1, "oid": ONNX, "name": "remote", "got": 100 << 20, "total": 400 << 20, "speed": 5e6}
    self.status = waiting._replace(fetch=fetch)
    view = self.owner.snapshot()
    self.assertEqual(view["progress"], "downloading 100 of 400 MB")
    self.assertEqual(view["progressDetail"], {"code": "downloading", "frac": .25, "msg": view["progress"], "args": {"got_mb": 100, "total_mb": 400}})
    for state, code in (("verifying", "downloading"), ("retrying", "download_stalled"), ("offline", "offline"),
                        ("failed", "download_failed"), ("new state", "download_failed")):
      self.status = waiting._replace(fetch={**fetch, "state": state})
      self.assertEqual(self.owner.snapshot()["progressDetail"]["code"], code)
    # what the link does with the model comes first
    building = {"stage": "build", "frac": .4, "msg": "about 2 min left", "code": "build"}
    self.status = waiting._replace(progress=building, fetch=fetch)
    self.assertEqual(self.owner.snapshot()["progress"], "about 2 min left")
    self.status = waiting
    self.assertEqual(self.owner.snapshot()["progress"], "the comma downloads it")

  def test_wifi_shows_and_is_never_offered(self):
    # set over SSH only: Galaxy reads it, and may turn it off
    self.params.values["JetlinkMode"] = 3
    self.status = self.status._replace(mode="wifi", present=False, running="running", active=True)
    view = self.owner.snapshot()
    self.assertEqual((view["mode"], view["state"], view["active"]), ("wifi", "active", True))
    self.assertTrue(self.owner.chooses_big(view))
    with self.assertRaisesRegex(ValueError, "Choose Off, USB, or iPhone"):
      self.owner.configure({"mode": "wifi"})
    self.owner.configure({"mode": "off"})
    self.assertEqual(self.params.values["JetlinkMode"], 0)

  def test_exact_choices_and_conflicts(self):
    for payload in ({"mode": 1}, {"mode": "other"}, {"chargePhone": 1}, {"unknown": True}):
      with self.assertRaises(ValueError):
        self.owner.configure(payload)
    self.chestnut = True
    with self.assertRaisesRegex(ValueError, "Chestnut"):
      self.owner.configure({"mode": "usb"})
    self.owner.configure({"mode": "off"})
    self.chestnut = False
    self.device = "pc"
    with self.assertRaisesRegex(ValueError, "requires a comma"):
      self.owner.configure({"mode": "ios"})
    self.owner.configure({"mode": "off"})
    self.device = "mici"
    self.owner.configure({"mode": "ios", "chargePhone": True})
    self.assertEqual(self.params.values, {"JetlinkMode": 2, "JetlinkChargePhone": True})

  def test_manager_parked_guard_and_catalog_preserved(self):
    with tempfile.TemporaryDirectory() as tmp:
      parked = [True]
      manager = ModelManager(root=Path(tmp), parked=lambda: parked[0], gpu_present=lambda: False, jetlink=self.owner)
      before = preferences(Path(tmp))
      manager.action("jetlink", {"mode": "usb"})
      self.assertEqual(preferences(Path(tmp)), before)
      parked[0] = False
      with self.assertRaisesRegex(ValueError, "vehicle off"):
        manager.action("jetlink", {"mode": "off"})
      self.assertEqual(self.params.values["JetlinkMode"], 1)

  def manager_with_onnx(self, tmp):
    """A catalog whose Lebowski names the ONNX it was built from and whose TT Driving does not, as the downloaded
    manifest does for the newer models."""
    catalog = json.loads(CATALOG_PATH.read_text())
    catalog["models"] = [{**m, "source_sha256": {"lebowski3_driving_supercombo.onnx": ONNX}} if m["id"] == "lebowski3" else m
                         for m in catalog["models"] if m["id"] in ("lebowski3", "tt-driving")]
    (Path(tmp) / "catalog.json").write_text(json.dumps(catalog))
    return ModelManager(root=Path(tmp), parked=lambda: True, gpu_present=lambda: False, jetlink=self.owner)

  def manager_with_index(self, tmp):
    """A Jetlink index with a model listed from a guessed match, which Galaxy lists without the guessed commit."""
    root, guessed, extra = Path(tmp), "1" * 64, "2" * 64
    (root / "jetlink").mkdir()
    (root / "jetlink" / "index.json").write_text(json.dumps({
      "onnx": {ONNX: {"size": 100}, guessed: {"size": 300}, extra: {"size": 400}},
      "refs": {"a" * 40: {"method": "weights", "oid": ONNX}, "f" * 40: {"method": "message", "ambiguous": True, "oid": guessed}},
      "models": [{"name": "Lebowski Model (July 01, 2026)", "oid": ONNX, "ref": "a" * 40, "size": 100, "build_time": "2026-07-01T00:00:00Z"},
                 {"name": "Guessed Model", "oid": guessed, "ref": "f" * 40, "size": 300},
                 {"name": "Extra Model", "oid": extra, "ref": "9" * 40, "size": 400}]}))
    (root / "jetlink" / f"{ONNX[:16]}.onnx").write_bytes(b"x" * 100)
    return ModelManager(root=root, parked=lambda: True, gpu_present=lambda: False, jetlink=self.owner)

  def test_jetson_list_is_jetlinks_own(self):
    with tempfile.TemporaryDirectory() as tmp:
      manager = self.manager_with_index(tmp)
      self.owner.configure({"mode": "usb"})
      self.params.values["JetlinkSpec"] = {"sha256": "2" * 64, "ready": True}
      view = manager.snapshot()
      self.assertTrue(view["jetlinkBig"])
      self.assertEqual(view["bigTarget"], "jetlink")
      jetson = {m["value"]: m for m in view["jetsonModels"]}
      self.assertEqual(list(jetson), ["jetlink:" + ONNX[:16], "jetlink:" + "1" * 16, "jetlink:" + "2" * 16])
      lebowski = jetson["jetlink:" + ONNX[:16]]
      self.assertEqual((lebowski["label"], lebowski["selectable"], lebowski["chestnut"]), ("Lebowski", True, False))
      self.assertEqual(lebowski["jetson"], {"sha256": ONNX, "size": 100, "where": "comma"})
      self.assertEqual(jetson["jetlink:" + "2" * 16]["jetson"]["where"], "jetson")
      self.assertEqual(jetson["jetlink:" + "1" * 16]["jetson"]["where"], "download")
      # catalog rows are Chestnut's: under Jetlink none is picked for the Jetson
      self.assertFalse(any(m["selectable"] for m in view["models"] if m["requiresGpu"]))
      self.assertFalse(any("jetson" in m for m in view["models"]))
      self.assertEqual((view["activeBigModel"], view["bigNoneLabel"]), ("", "Jetlink app's choice"))
      # no download: Jetlink's host fetches the ONNX itself
      manager.action("active", {"profile": "big", "model": "jetlink:" + ONNX[:16]})
      self.assertEqual(self.params.values["JetlinkModel"], {"sha256": ONNX, "displayName": "Lebowski", "ref": "a" * 40})
      self.assertEqual(manager.snapshot()["activeBigModel"], "jetlink:" + ONNX[:16])
      self.assertEqual(preferences(Path(tmp))["big"], "")
      with self.assertRaisesRegex(ModelError, "choose one under Jetson"):
        manager.action("active", {"profile": "big", "model": "lebowski3"})
      # a newer choice made in the Jetlink app, which jetlink writes back: shown as the app's when not listed
      self.params.values["JetlinkModel"] = {"sha256": "c" * 64, "ref": "b" * 40, "displayName": "Cinque Terre V3 Model"}
      view = manager.snapshot()
      self.assertEqual((view["activeBigModel"], view["bigNoneLabel"]), ("", "Cinque Terre V3 Model · from the Jetlink app"))
      # none leaves it to the Jetlink app
      manager.action("active", {"profile": "big", "model": ""})
      self.assertNotIn("JetlinkModel", self.params.values)

      self.owner.configure({"mode": "off"})
      view = manager.snapshot()
      self.assertEqual(view["bigTarget"], "none")
      self.assertFalse(any(m["selectable"] for m in view["jetsonModels"]))
      with self.assertRaisesRegex(ModelError, "does not match"):
        manager.action("active", {"profile": "big", "model": "jetlink:" + ONNX[:16]})

  def test_jetson_models_can_be_favorites(self):
    with tempfile.TemporaryDirectory() as tmp:
      manager = self.manager_with_index(tmp)
      lebowski = "jetlink:" + ONNX[:16]
      manager.action("preferences", {"userFavorites": [lebowski]})
      view = manager.snapshot()
      self.assertEqual(view["userFavorites"], [lebowski])
      self.assertTrue(next(m for m in view["jetsonModels"] if m["value"] == lebowski)["userFavorite"])
      # the randomizer's exclusions stay the catalog's
      with self.assertRaises(ModelError):
        manager.action("preferences", {"blacklistedModels": [lebowski]})

  def test_without_an_index_the_jetson_list_is_empty(self):
    with tempfile.TemporaryDirectory() as tmp:
      manager = ModelManager(root=Path(tmp), parked=lambda: True, gpu_present=lambda: False, jetlink=self.owner)
      self.owner.configure({"mode": "usb"})
      self.assertEqual(manager.snapshot()["jetsonModels"], [])

  def test_without_jetlink_active_big_is_chestnuts(self):
    with tempfile.TemporaryDirectory() as tmp:
      manager = self.manager_with_onnx(tmp)
      view = manager.snapshot()
      self.assertFalse(view["jetlinkBig"])
      self.assertFalse(next(m for m in view["models"] if m["value"] == "lebowski3")["selectable"])
      with self.assertRaisesRegex(ModelError, "Download and verify"):
        manager.action("active", {"profile": "big", "model": "lebowski3"})
      self.owner.configure({"mode": "usb"})
      self.chestnut = True
      self.assertFalse(manager.snapshot()["jetlinkBig"])
      with self.assertRaisesRegex(ModelError, "Download and verify"):
        manager.action("active", {"profile": "big", "model": "lebowski3"})
      self.assertNotIn("JetlinkModel", self.params.values)

  def test_refresh_initializes_jetlink_owner_before_checking_chooses_big(self):
    from jetlink.registry.index import INDEX_URL
    from openpilot.starpilot.models.catalog import MANIFEST_VERSION
    index_body = json.dumps({
      "schema": 1,
      "onnx": {ONNX: {"size": 100}},
      "refs": {"a" * 40: {"method": "weights", "oid": ONNX, "size": 100}},
      "models": [{"name": "Fairy Tale Model v1.1 (November 20, 2026)", "oid": ONNX, "ref": "a" * 40, "size": 100}],
    }).encode()
    catalog_body = json.dumps({**json.loads(CATALOG_PATH.read_text()), "manifest_version": MANIFEST_VERSION}).encode()

    requested = []
    def opener(url, timeout=0):
      requested.append(url)
      return io.BytesIO(index_body if url == INDEX_URL else catalog_body)

    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      manager = ModelManager(root=root, parked=lambda: True, gpu_present=lambda: False, opener=opener)
      with mock.patch("openpilot.starpilot.models.jetlink_settings.JetlinkSettings", return_value=self.owner):
        manager._refresh()
        self.assertNotIn(INDEX_URL, requested)
        self.assertFalse((root / "jetlink" / "index.json").exists())

        self.owner.configure({"mode": "usb"})
        manager.jetlink = None
        manager._refresh()
        self.assertIn(INDEX_URL, requested)
        self.assertTrue((root / "jetlink" / "index.json").exists())
        self.assertEqual([m["sha256"] for m in manager.jetlink_catalog.models()], [ONNX])

  def test_failed_index_refresh_keeps_the_list_and_still_updates_the_catalog(self):
    from http.client import IncompleteRead
    from jetlink.registry.index import INDEX_URL
    from openpilot.starpilot.models.catalog import MANIFEST_VERSION
    from openpilot.starpilot.models.jetlink_catalog import MAX_INDEX
    index = {"schema": 1, "models": [{"name": "Fairy Tale Model v1.1", "oid": ONNX, "ref": "a" * 40, "size": 100}]}
    good = json.dumps(index).encode()
    catalog_body = json.dumps({**json.loads(CATALOG_PATH.read_text()), "manifest_version": MANIFEST_VERSION}).encode()
    served: list[bytes | Exception] = [good]

    def opener(url, timeout=0):
      body = served[0] if url == INDEX_URL else catalog_body
      if isinstance(body, Exception):
        raise body
      return io.BytesIO(body)

    self.owner.configure({"mode": "usb"})
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      manager = ModelManager(root=root, parked=lambda: True, gpu_present=lambda: False, opener=opener, jetlink=self.owner)
      manager._refresh()
      path = root / "jetlink" / "index.json"
      saved = path.stat().st_mtime_ns
      oversized = json.dumps({**index, "pad": "x" * MAX_INDEX}).encode()
      malformed = [json.dumps({**index, "default": value}).encode() for value in ([], {})]
      malformed.append(json.dumps({**index, "refs": {"a" * 40: {"oid": ONNX, "size": 100, "inputs": {"v": 10**500}}}}).encode())
      for name in (None, "  "):
        malformed.append(json.dumps({**index, "models": [{**index["models"][0], "name": name}]}).encode())
      # A valid registry row can be hidden by a different first row in Galaxy.
      valid = index["models"][0]
      fake = {"oid": ONNX, "name": "incomplete"}
      for models in ([{**valid, "name": " "}, fake], [fake, {**valid, "name": None}],
                     [{**valid, "size": 10**500}], [{**valid, "size": 101, "ref": "?"}, valid]):
        malformed.append(json.dumps({**index, "models": models}).encode())
      malformed.extend([json.dumps({**index, "onnx": {ONNX: {"size": 99}}}).encode(), b"[" * 2000 + b"]" * 2000])
      for body in (good, OSError("offline"), IncompleteRead(b""), b"{", b'{"schema": 9}', oversized, *malformed):
        with self.subTest(body=repr(body)[:40]):
          served[0] = body
          (root / "catalog.json").unlink()
          manager._refresh()
          self.assertEqual(path.stat().st_mtime_ns, saved)
          self.assertEqual([m["sha256"] for m in manager.jetlink_catalog.models()], [ONNX])
          self.assertTrue((root / "catalog.json").is_file())

  def test_index_read_is_bounded_and_handles_short_reads(self):
    from openpilot.starpilot.models.jetlink_catalog import MAX_INDEX
    index = {"schema": 1, "models": [{"name": "test", "oid": ONNX, "ref": "a" * 40, "size": 100}]}
    good = json.dumps(index).encode()
    replacement = good.replace(ONNX.encode(), b"e" * 64)

    class Stream(io.BytesIO):
      def __init__(self, data, chunk, length=None):
        super().__init__(data)
        self.chunk, self.length, self.total = chunk, length, 0

      def read(self, size=-1):
        if size <= 0 or size > MAX_INDEX + 1 - self.total:
          raise AssertionError("Jetlink refresh must bound each read against the remaining input budget")
        data = super().read(min(size, self.chunk))
        self.total += len(data)
        return data

    self.owner.configure({"mode": "usb"})
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      path = root / "jetlink" / "index.json"
      stream = Stream(good, 7, len(good))
      manager = ModelManager(root=root, parked=lambda: True, gpu_present=lambda: False,
                             opener=lambda *a, **kw: stream, jetlink=self.owner)
      manager._refresh_jetlink()
      self.assertEqual(json.loads(path.read_bytes()), index)
      self.assertTrue(stream.closed)
      saved = path.stat().st_mtime_ns
      for stream in (Stream(replacement, 11, len(replacement) + 5),
                     Stream(replacement.ljust(MAX_INDEX + 10), 65536),
                     Stream(replacement.ljust(MAX_INDEX + 10), 65536, MAX_INDEX + 10)):
        manager._refresh_jetlink()
        self.assertEqual(path.stat().st_mtime_ns, saved)
        self.assertTrue(stream.closed)
        self.assertLessEqual(stream.total, MAX_INDEX + 1)
      mixed = {**index, "models": [{"ref": "malformed"}, *json.loads(replacement)["models"]]}
      stream = Stream(json.dumps(mixed).encode(), 4)
      manager._refresh_jetlink()
      self.assertEqual(json.loads(path.read_bytes()), mixed)
      stream = Stream(replacement.ljust(MAX_INDEX), 65536, MAX_INDEX)
      manager._refresh_jetlink()
      self.assertEqual(json.loads(path.read_bytes()), json.loads(replacement))
      self.assertTrue(stream.closed)


class TestJetsonVersions(unittest.TestCase):
  def test_version_by_onnx_then_name(self):
    from openpilot.starpilot.models.jetlink_catalog import catalog_versions, name_key
    entries = {"tt": {"name": "Train Track 👀📡", "version": "v16", "uses_external_gpu": True, "source_sha256": {"tt.onnx": "3" * 64}},
               "ft": {"name": "Fairy Tale V1.1", "version": "v16", "uses_external_gpu": True},
               "small": {"name": "Impala", "version": "v9"},
               "a": {"name": "Twin", "version": "v15", "uses_external_gpu": True}, "b": {"name": "Twin", "version": "v16", "uses_external_gpu": True}}
    by_sha, by_name = catalog_versions(entries)
    self.assertEqual(by_sha, {"3" * 64: "v16"})
    self.assertEqual(name_key("Fairy Tale Model v1.1"), name_key("Fairy Tale V1.1"))
    self.assertEqual(by_name.get(name_key("Fairy Tale Model v1.1")), "v16")
    self.assertNotIn("impala", by_name)
    self.assertIsNone(by_name["twin"])


IMPALA_12, IMPALA_13 = "1" * 64, "2" * 64


def write_index(root: Path, *extra):
  """jetlink's copy of its model index on the comma (Models.index_path), as the index publishes it."""
  models = [{"ref": "a" * 40, "oid": IMPALA_13, "size": 900, "name": "Impala Model v1.3 (December 17, 2026)", "short_name": "IMV1.3",
             "folder": "2026 Deep RL Models", "build_time": "2026-12-17T19:59:35Z"},
            {"ref": "b" * 40, "oid": IMPALA_12, "size": 800, "name": "Impala Model v1.1 (December 14, 2026)", "short_name": "IMV1.1",
             "folder": "2026 Deep RL Models", "build_time": "2026-12-15T02:48:58Z"}, *extra]
  (root / "jetlink").mkdir(parents=True, exist_ok=True)
  (root / "jetlink" / "index.json").write_text(json.dumps({"schema": 1, "models": models}))


class TestJetlinkIndexModels(unittest.TestCase):
  """besttest's Dec 18 model switching on upstream's Jetson list: Impala's versions from Jetlink's own index, picked and
  switched without deleting anything, and only the model the host built counts as built there."""
  def setUp(self):
    self.params = MemoryParams()
    self.status = Status(enabled=True, mode="usb", transport="USB", present=True, port=None, ready=True, reason=None,
                         progress={"stage": "ready"}, model="remote", default_model="remote")
    self.owner = JetlinkSettings(params=self.params, device_type=lambda: "mici", chestnut=lambda: False,
                                 link=lambda: SimpleNamespace(status=lambda: self.status))
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.root = Path(self.tmp.name)
    self.manager = ModelManager(root=self.root, parked=lambda: True, gpu_present=lambda: False, jetlink=self.owner)

  def jetson(self):
    return {m["value"]: m for m in self.manager.snapshot()["jetsonModels"]}

  def test_index_models_switch_without_deleting(self):
    write_index(self.root)
    self.owner.configure({"mode": "usb"})
    # the host built Impala v1.1 last; the comma holds Impala v1.3's ONNX
    self.params.values["JetlinkSpec"] = {"sha256": IMPALA_12, "ready": True}
    onnx = self.root / "jetlink" / f"{IMPALA_13[:16]}.onnx"
    onnx.write_bytes(b"x" * 900)
    rows = self.jetson()
    v13, v11 = "jetlink:" + IMPALA_13[:16], "jetlink:" + IMPALA_12[:16]
    self.assertEqual(list(rows), [v13, v11])
    self.assertEqual((rows[v13]["label"], rows[v11]["label"]), ("Impala v1.3", "Impala v1.1"))
    self.assertEqual((rows[v13]["jetson"]["where"], rows[v11]["jetson"]["where"]), ("comma", "jetson"))
    self.assertTrue(all(r["selectable"] and not r["installed"] and not r["deletable"] for r in rows.values()))
    for mid, sha, name, ref in ((v13, IMPALA_13, "Impala v1.3", "a" * 40), (v11, IMPALA_12, "Impala v1.1", "b" * 40),
                                (v13, IMPALA_13, "Impala v1.3", "a" * 40)):
      self.manager.action("active", {"profile": "big", "model": mid})
      self.assertEqual(self.params.values["JetlinkModel"], {"sha256": sha, "displayName": name, "ref": ref})
      self.assertEqual(self.manager.snapshot()["activeBigModel"], mid)
    # switching deleted nothing on the comma, and Chestnut's own choice is untouched
    self.assertEqual(onnx.stat().st_size, 900)
    self.assertEqual(preferences(self.root)["big"], "")
    # a choice from the Jetlink app that its index lists shows as that row
    self.params.values["JetlinkModel"] = {"sha256": IMPALA_12, "ref": "b" * 40, "displayName": "Impala 1.2"}
    self.assertEqual(self.manager.snapshot()["activeBigModel"], v11)
    with self.assertRaisesRegex(ModelError, "does not match"):
      self.manager.action("active", {"profile": "big", "model": "jetlink:" + "9" * 16})
    with self.assertRaisesRegex(ModelError, "does not match"):
      self.manager.action("active", {"profile": "small", "model": v13})

  def test_only_the_built_model_counts_as_built(self):
    """The false "prepared": jetlink keeps the spec of the model it built last with ready False once that engine is
    known missing (SpecRecord.clear_ready), and a new pick is not built until the host says so."""
    write_index(self.root)
    self.owner.configure({"mode": "usb"})
    v13, v11 = "jetlink:" + IMPALA_13[:16], "jetlink:" + IMPALA_12[:16]
    self.manager.action("active", {"profile": "big", "model": v13})
    for spec in ({"sha256": IMPALA_13, "ready": False}, {"sha256": IMPALA_13}, {"sha256": IMPALA_13[:16], "ready": True}, "x", None):
      self.params.values["JetlinkSpec"] = spec
      self.assertIsNone(self.owner.built_sha256())
      self.assertEqual(self.jetson()[v13]["jetson"]["where"], "download", spec)
    self.params.values["JetlinkSpec"] = {"sha256": IMPALA_13, "ready": True}
    self.assertEqual(self.owner.built_sha256(), IMPALA_13)
    rows = self.jetson()
    self.assertEqual((rows[v13]["jetson"]["where"], rows[v11]["jetson"]["where"]), ("jetson", "download"))

  def test_a_guessed_listing_is_picked_by_its_onnx(self):
    """Jetlink's index lists Impala v1.3 (1c0b59d6) from a guessed commit (refs[ref].ambiguous, December 2026): it is
    still the owner's model, picked by its ONNX without the guess."""
    write_index(self.root)
    index = json.loads((self.root / "jetlink" / "index.json").read_text())
    index["refs"] = {"a" * 40: {"ambiguous": True, "method": "message", "oid": IMPALA_13, "size": 900}}
    (self.root / "jetlink" / "index.json").write_text(json.dumps(index))
    self.owner.configure({"mode": "usb"})
    v13 = "jetlink:" + IMPALA_13[:16]
    self.assertIn(v13, self.jetson())
    self.manager.action("active", {"profile": "big", "model": v13})
    self.assertEqual(self.params.values["JetlinkModel"], {"sha256": IMPALA_13, "displayName": "Impala v1.3"})
    # the Jetlink app's own pick of it, by the guessed commit, shows as that row
    self.params.values["JetlinkModel"] = {"sha256": IMPALA_13, "ref": "a" * 40, "displayName": "Impala 1.2"}
    self.assertEqual(self.manager.snapshot()["activeBigModel"], v13)

  def test_a_guessed_listing_keeps_a_commit_matched_by_its_weights(self):
    """Jetlink's index also resolves Impala v1.3's ONNX from a commit it matched by the weights (d26b88a9, the ref the
    Jetlink app wrote for the owner's pick on routes 32 and 38): the pick names that commit, never the guessed one."""
    write_index(self.root)
    index = json.loads((self.root / "jetlink" / "index.json").read_text())
    index["refs"] = {"a" * 40: {"ambiguous": True, "method": "message", "oid": IMPALA_13, "size": 900},
                     "c" * 40: {"method": "weights", "oid": IMPALA_13, "size": 900},
                     "e" * 40: {"method": "weights", "oid": IMPALA_12, "size": 800}}
    (self.root / "jetlink" / "index.json").write_text(json.dumps(index))
    self.owner.configure({"mode": "usb"})
    v13 = "jetlink:" + IMPALA_13[:16]
    self.manager.action("active", {"profile": "big", "model": v13})
    self.assertEqual(self.params.values["JetlinkModel"], {"sha256": IMPALA_13, "displayName": "Impala v1.3", "ref": "c" * 40})

  def test_an_index_that_does_not_parse_lists_nothing(self):
    self.owner.configure({"mode": "usb"})
    (self.root / "jetlink").mkdir()
    for bad in ("{not json", "[]", json.dumps({"models": "x"})):
      (self.root / "jetlink" / "index.json").write_text(bad)
      self.assertEqual(self.manager.snapshot()["jetsonModels"], [])

  def test_the_index_refreshes_with_the_catalog_while_jetlink_picks(self):
    write_index(self.root)
    served, asked = {"schema": 1, "models": [{"ref": "c" * 40, "oid": "3" * 64, "size": 700, "name": "Impala Model v1.4 (December 20, 2026)"}]}, []

    def opener(url, timeout):
      asked.append(url)
      return io.BytesIO(json.dumps(served).encode())

    self.manager.opener = opener
    self.manager._refresh_jetlink()
    self.assertEqual(asked, [])   # Jetlink off: its list is not fetched
    self.owner.configure({"mode": "usb"})
    self.manager._refresh_jetlink()
    self.assertEqual(len(asked), 1)
    self.assertEqual(list(self.jetson()), ["jetlink:" + "3" * 16])
    # an index jetlink cannot use is not kept: the comma's copy stays as it was
    served = {"schema": 2, "models": []}
    self.manager._refresh_jetlink()
    self.assertEqual(list(self.jetson()), ["jetlink:" + "3" * 16])

    def offline(url, timeout):
      raise OSError("offline")
    self.manager.opener = offline
    self.manager._refresh_jetlink()
    self.assertEqual(list(self.jetson()), ["jetlink:" + "3" * 16])

  def test_a_new_pick_is_not_called_prepared_while_the_old_one_drives(self):
    self.owner.configure({"mode": "usb"})
    self.status = self.status._replace(ready=False, standin="Impala v1.1", model="Impala v1.3")
    view = self.owner.snapshot()
    self.assertEqual((view["state"], view["prepared"], view["standin"]), ("pick not prepared yet", False, "Impala v1.1"))
    self.status = self.status._replace(ready=True, standin=None)
    view = self.owner.snapshot()
    self.assertEqual((view["state"], view["prepared"], view["standin"]), ("prepared", True, None))
