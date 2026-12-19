"""Jetlink connection choices do not change the local model catalog."""
from types import SimpleNamespace
import json
import tempfile
from pathlib import Path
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

  def test_active_big_is_jetlinks_choice_by_its_onnx(self):
    with tempfile.TemporaryDirectory() as tmp:
      manager = self.manager_with_onnx(tmp)
      self.owner.configure({"mode": "usb"})
      view = manager.snapshot()
      self.assertTrue(view["jetlinkBig"])
      # neither is downloaded: the one whose ONNX the catalog names is selectable
      ready = {m["value"]: m["selectable"] for m in view["models"] if m["requiresGpu"]}
      self.assertEqual((ready["lebowski3"], ready["tt-driving"]), (True, False))
      self.assertEqual((view["activeBigModel"], view["bigNoneLabel"]), ("", "Jetlink app's choice"))
      # no download: Jetlink's host fetches the ONNX itself
      manager.action("active", {"profile": "big", "model": "lebowski3"})
      label = next(m["label"] for m in view["models"] if m["value"] == "lebowski3")
      self.assertEqual(self.params.values["JetlinkModel"], {"sha256": ONNX, "displayName": label})
      self.assertEqual(manager.snapshot()["activeBigModel"], "lebowski3")
      # Chestnut's own choice is not Jetlink's
      self.assertEqual(preferences(Path(tmp))["big"], "")
      with self.assertRaisesRegex(ModelError, "names no ONNX"):
        manager.action("active", {"profile": "big", "model": "tt-driving"})
      # a newer choice made in the Jetlink app, which jetlink writes back: shown as the app's when not listed
      self.params.values["JetlinkModel"] = {"sha256": "c" * 64, "ref": "b" * 40, "displayName": "Cinque Terre V3 Model"}
      view = manager.snapshot()
      self.assertEqual((view["activeBigModel"], view["bigNoneLabel"]), ("", "Cinque Terre V3 Model · from the Jetlink app"))
      # none leaves it to the Jetlink app
      manager.action("active", {"profile": "big", "model": ""})
      self.assertNotIn("JetlinkModel", self.params.values)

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


IMPALA_12, IMPALA_13 = "1" * 64, "2" * 64


def write_index(model_dir: Path, *extra):
  """jetlink's copy of its model index on the comma, as its Models keeps it."""
  models = [{"ref": "a" * 40, "oid": IMPALA_13, "size": 900, "name": "Impala v1.3 (December 1, 2026)", "short_name": "Impala v1.3",
             "folder": "Impala", "build_time": "2026-12-01T00:00:00Z"},
            {"ref": "b" * 40, "oid": IMPALA_12, "size": 800, "name": "Impala v1.2 (November 1, 2026)", "short_name": "Impala v1.2",
             "folder": "Impala", "build_time": "2026-11-01T00:00:00Z"}, *extra]
  model_dir.mkdir(parents=True, exist_ok=True)
  (model_dir / "index.json").write_text(json.dumps({"schema": 1, "models": models}))


class TestJetlinkIndexModels(TestJetlinkSettings):
  """Models a Jetlink host runs that StarPilot's catalog does not list, picked and switched without deleting."""
  def setUp(self):
    super().setUp()
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.model_dir = Path(self.tmp.name) / "jetlink"
    self.owner = JetlinkSettings(params=self.params, device_type=lambda: self.device, chestnut=lambda: self.chestnut,
                                 link=lambda: SimpleNamespace(status=lambda: self.status), model_dir=self.model_dir)

  def test_index_models_switch_without_deleting(self):
    with tempfile.TemporaryDirectory() as tmp:
      # Lebowski is in both lists: shown once, as StarPilot's
      write_index(self.model_dir, {"ref": "c" * 40, "oid": ONNX, "size": 700, "name": "Lebowski", "folder": "Other"})
      manager = self.manager_with_onnx(tmp)
      self.owner.configure({"mode": "usb"})
      # the host built Impala 1.2 last; the comma holds Impala 1.3's ONNX
      self.params.values["JetlinkSpec"] = {"sha256": IMPALA_12, "ready": True}
      (self.model_dir / f"{IMPALA_13[:16]}.onnx").write_bytes(b"x" * 900)
      view = manager.snapshot()
      rows = {m["value"]: m for m in view["models"] if m["requiresGpu"]}
      self.assertEqual([v for v in rows if v.startswith("jetlink:")], ["jetlink:" + IMPALA_13, "jetlink:" + IMPALA_12])
      self.assertEqual(rows["jetlink:" + IMPALA_13]["label"], "Impala v1.3")
      self.assertEqual(rows["jetlink:" + IMPALA_12]["jetlinkState"], "prepared")
      self.assertEqual(rows["jetlink:" + IMPALA_13]["jetlinkState"], "on comma")
      self.assertEqual(rows["lebowski3"]["jetlinkState"], "")
      self.assertTrue(all(rows["jetlink:" + s]["selectable"] and not rows["jetlink:" + s]["installed"] for s in (IMPALA_12, IMPALA_13)))

      for sha, name in ((IMPALA_13, "Impala v1.3 (December 1, 2026)"), (IMPALA_12, "Impala v1.2 (November 1, 2026)"),
                        (IMPALA_13, "Impala v1.3 (December 1, 2026)")):
        manager.action("active", {"profile": "big", "model": "jetlink:" + sha})
        self.assertEqual(self.params.values["JetlinkModel"], {"sha256": sha, "displayName": name})
        self.assertEqual(manager.snapshot()["activeBigModel"], "jetlink:" + sha)
      # a choice from the Jetlink app that its index lists shows as that row
      self.params.values["JetlinkModel"] = {"sha256": IMPALA_12, "ref": "b" * 40, "displayName": "Impala v1.2"}
      self.assertEqual(manager.snapshot()["activeBigModel"], "jetlink:" + IMPALA_12)
      with self.assertRaisesRegex(ModelError, "does not list"):
        manager.action("active", {"profile": "big", "model": "jetlink:" + "9" * 64})
      with self.assertRaisesRegex(ModelError, "does not list"):
        manager.action("active", {"profile": "small", "model": "jetlink:" + IMPALA_13})

  def test_index_rows_only_while_jetlink_picks(self):
    with tempfile.TemporaryDirectory() as tmp:
      write_index(self.model_dir)
      manager = self.manager_with_onnx(tmp)
      self.assertFalse(any(m["value"].startswith("jetlink:") for m in manager.snapshot()["models"]))
      with self.assertRaisesRegex(ModelError, "does not list"):
        manager.action("active", {"profile": "big", "model": "jetlink:" + IMPALA_13})
      self.owner.configure({"mode": "usb"})
      (self.model_dir / "index.json").write_text("{not json")
      self.assertFalse(any(m["value"].startswith("jetlink:") for m in manager.snapshot()["models"]))

  def test_a_new_pick_is_not_called_prepared_while_the_old_one_drives(self):
    self.owner.configure({"mode": "usb"})
    self.status = self.status._replace(ready=False, standin="Impala v1.2", model="Impala v1.3")
    view = self.owner.snapshot()
    self.assertEqual((view["state"], view["prepared"], view["pickReady"], view["standin"]),
                     ("pick not prepared yet", False, False, "Impala v1.2"))
    self.status = self.status._replace(ready=True, standin=None)
    view = self.owner.snapshot()
    self.assertEqual((view["state"], view["pickReady"], view["standin"]), ("prepared", True, None))
