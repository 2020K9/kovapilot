"""KOVA kova_modelname_1202: driving model display names (vehicle/model_names.py, gateway/vehicle_info.py, telemetry).

janpoo6427 2026-12-02 09:38 (#kovapilot-core): "이렇게 하고 link에 보내는 데이터에도 모델이름을 같이 보내주자".
A name comes only from model_names.json by the sha256 modeld recorded after the load (big: the pkl itself, local: the onnx
its build record names); otherwise displayName null and nameStatus unknown. Nothing is hashed per request.
KOVA: 모델 이름은 해시로만(이름표), 못 찾으면 unknown, 요청마다 다시 해싱 안 함."""
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.gateway import vehicle_info as vehicle_info_module
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.gateway.vehicle_info import DrivingModelName, driving_model_summary, running_models, vehicle_info
from openpilot.kovapilot.tests.test_gateway_road_geometry import _model
from openpilot.kovapilot.tests.test_vehicle_info import (BIG_FULL, Clock, LOCAL_FULL, MODELD_PID, ONNX_BYTES, ONNX_FULL,
                                                         TEST_NAMES, _after, _alive, _car, _model_files, _modeld)
from openpilot.kovapilot.vehicle import model_names
from openpilot.kovapilot.vehicle.model_names import (EGPU_RELEASE, LOCAL_BUILD, build_record_path, load_table, lookup,
                                                     parse_table, read_build_source)
from openpilot.kovapilot.vehicle.model_provenance import BIG, LOCAL, PARAM, ModelProvenance, file_sha256

MODELS_DIR = Path(__file__).resolve().parents[2] / "selfdrive" / "modeld" / "models"
_HASH_IN_TEST_LIMIT = 100 * 1024 * 1024


def _lfs_pointer(path: Path) -> dict | None:
  if path.stat().st_size > 1024:
    return None
  text = path.read_text(errors="replace")
  if not text.startswith("version https://git-lfs.github.com/spec/v1"):
    return None
  fields = dict(line.split(" ", 1) for line in text.splitlines() if " " in line)
  return {"oid": fields.get("oid"), "size": int(fields.get("size", "-1"))}


# --- the bundled name table -------------------------------------------------------------------------------------
def test_bundled_table_names_the_model_files_in_this_checkout():
  """Every model file of this checkout is in the table with the sha256 its commit put in (LFS oid), so a model update
  without a table update fails here instead of showing no name on the car."""
  document = json.loads(model_names.TABLE_PATH.read_text())
  table = parse_table(document)
  assert len(table) == len(document["models"]) == 2
  by_file = {entry["file"]: entry for entry in table.values()}
  assert set(by_file) == {"driving_supercombo.onnx", "big_driving_tinygrad.pkl"}
  assert by_file["driving_supercombo.onnx"]["source"] == LOCAL_BUILD
  assert by_file["big_driving_tinygrad.pkl"]["source"] == EGPU_RELEASE
  for name, entry in by_file.items():
    path = MODELS_DIR / name
    assert path.is_file(), name
    pointer = _lfs_pointer(path)
    if pointer is not None:
      assert pointer == {"oid": f"sha256:{entry['sha256']}", "size": entry["size"]}, name
    else:
      assert path.stat().st_size == entry["size"], name
      if entry["size"] <= _HASH_IN_TEST_LIMIT:
        assert model_names.file_sha256(path) == (entry["sha256"], entry["size"]), name
    assert entry["evidence"]["lfsOid"] == f"sha256:{entry['sha256']}"
    assert entry["evidence"]["url"].endswith(entry["evidence"]["commit"])


def test_broken_or_doubled_table_entries_name_nothing():
  good = {"displayName": "A", "source": EGPU_RELEASE, "file": "big_driving_tinygrad.pkl", "sha256": BIG_FULL, "size": 1,
          "evidence": {"kind": "k", "repository": "r", "commit": "c", "title": "t", "url": "u"}}
  assert lookup(EGPU_RELEASE, BIG_FULL, parse_table({"version": 1, "models": [good]}))["displayName"] == "A"
  for broken in ({**good, "displayName": " "}, {**good, "sha256": BIG_FULL[:12]}, {**good, "file": "other.pkl"},
                 {**good, "source": "guess"}, {**good, "evidence": None}, {**good, "size": 0}):
    assert parse_table({"version": 1, "models": [broken]}) == {}
  # the same sha256 twice: neither name is trusted
  assert parse_table({"version": 1, "models": [good, {**good, "displayName": "B"}]}) == {}
  assert parse_table({"version": 2, "models": [good]}) == {} and parse_table(None) == {}
  # only a whole sha256 of the right source kind is looked up
  table = parse_table({"version": 1, "models": [good]})
  assert lookup(LOCAL_BUILD, BIG_FULL, table) is None and lookup(EGPU_RELEASE, BIG_FULL[:12], table) is None
  assert lookup(EGPU_RELEASE, None, table) is None


def test_missing_table_file_names_nothing(tmp_path):
  assert load_table(tmp_path / "missing.json") == {}
  (tmp_path / "broken.json").write_text("{")
  assert load_table(tmp_path / "broken.json") == {}


# --- build record -----------------------------------------------------------------------------------------------
def test_build_record_ties_the_built_pkl_to_its_onnx(tmp_path):
  local, _ = _model_files(tmp_path)
  record = json.loads(build_record_path(local).read_text())
  assert build_record_path(local).name == "driving_tinygrad.pkl.kova_build.json"
  # kova_modelsel_impl_1202: record 2 adds the tool and the build time (test_model_names_v2.py)
  built_at = record.pop("builtAt")
  assert record == {"version": 2, "source": {"file": "driving_supercombo.onnx", "sha256": ONNX_FULL, "size": len(ONNX_BYTES)},
                    "output": {"file": "driving_tinygrad.pkl", "sha256": LOCAL_FULL, "size": local.stat().st_size},
                    "tool": {"name": "tinygrad", "commit": None}}
  assert set(built_at) == {"unixMs", "unixSynced", "monotonicMs", "bootId"}
  assert read_build_source(local, LOCAL_FULL) == ONNX_FULL
  # a pkl rebuilt from another onnx (or changed by hand) is not the one the record names
  assert read_build_source(local, hashlib.sha256(b"another build").hexdigest()) is None
  assert read_build_source(local, LOCAL_FULL[:12]) is None and read_build_source(local, None) is None


def test_build_record_missing_or_broken_gives_no_source(tmp_path):
  local, _ = _model_files(tmp_path, build_record=False)
  assert read_build_source(local, LOCAL_FULL) is None
  path = build_record_path(local)
  for text in ("{", "[]", json.dumps({"version": 2}), json.dumps({"version": 1, "source": {}, "output": {}}), "x" * 5000):
    path.write_text(text)
    assert read_build_source(local, LOCAL_FULL) is None, text[:20]


def test_build_record_cli_writes_atomically(tmp_path):
  local, _ = _model_files(tmp_path, build_record=False)
  onnx = tmp_path / "driving_supercombo.onnx"
  onnx.write_bytes(ONNX_BYTES)
  out = tmp_path / "out.json"
  assert model_names.main(["build-record", str(onnx), str(local), str(out)]) == 0
  assert json.loads(out.read_text())["source"]["sha256"] == ONNX_FULL
  assert sorted(p.name for p in tmp_path.iterdir()) == ["big_driving_tinygrad.pkl", "driving_supercombo.onnx",
                                                         "driving_tinygrad.pkl", "out.json"]
  assert model_names.main(["nope"]) == 2
  # a failure never fails the build and leaves no record behind
  out.write_text("stale")
  assert model_names.main(["build-record", str(tmp_path / "missing.onnx"), str(local), str(out)]) == 0
  assert not out.exists()


# --- modeld record ----------------------------------------------------------------------------------------------
def test_modeld_records_full_sha_and_local_source_once_per_load(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  record = params.values[PARAM]
  assert record["big"]["sha256Full"] == BIG_FULL and record["big"]["sourceSha256"] is None
  assert record["local"]["sha256Full"] == LOCAL_FULL and record["local"]["sourceSha256"] == ONNX_FULL
  assert record["local"]["sha256"] == LOCAL_FULL[:12]


def test_local_without_build_record_has_no_source(tmp_path):
  params = _car()
  local, _ = _model_files(tmp_path, build_record=False)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=Clock(), hash_in_thread=False, start_time=_alive)
  prov.big_unavailable("not_built")
  prov.begin_load(LOCAL, local)
  prov.loaded(LOCAL, local)
  prov.run(LOCAL)
  prov.start_hashes()
  assert params.values[PARAM]["local"]["sha256Full"] == LOCAL_FULL
  assert params.values[PARAM]["local"]["sourceSha256"] is None
  t = _after(params)
  models = running_models(params, (t, False), offroad=False, now_ns=t + 1, start_time=_alive, names=TEST_NAMES)
  assert models["local"]["nameStatus"] == "unknown" and models["local"]["displayName"] is None
  assert models["local"]["provenance"] == {"file": "driving_tinygrad.pkl", "sha256": LOCAL_FULL, "source": LOCAL_BUILD,
                                           "sourceFile": "driving_supercombo.onnx", "sourceSha256": None, "modelId": None,
                                           "evidence": None}


# --- names in the vehicle info ----------------------------------------------------------------------------------
def test_names_verified_by_sha256(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  models = running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive, names=TEST_NAMES)
  assert models["displayName"] == "KOVA test big model" and models["nameStatus"] == "verified"
  assert models["big"]["provenance"] == {"file": "big_driving_tinygrad.pkl", "sha256": BIG_FULL, "source": EGPU_RELEASE,
                                         "sourceFile": None, "sourceSha256": None, "modelId": "test-big/1",
                                         "evidence": TEST_NAMES[(EGPU_RELEASE, BIG_FULL)]["evidence"]}
  # the local model is loaded too (not running): named by its onnx
  assert models["local"]["displayName"] == "KOVA test local model" and models["local"]["nameStatus"] == "verified"
  assert models["local"]["provenance"]["sourceSha256"] == ONNX_FULL


def test_mapping_failure_is_unknown_with_provenance(tmp_path):
  """Not in the table: no name, but the file and sha256 modeld loaded are still shown."""
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  for names in ({}, parse_table({"version": 1, "models": []})):
    models = running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive, names=names)
    assert models["running"] == "big" and models["displayName"] is None and models["nameStatus"] == "unknown"
    for slot in (LOCAL, BIG):
      assert models[slot]["displayName"] is None and models[slot]["nameStatus"] == "unknown"
      assert models[slot]["provenance"]["evidence"] is None and models[slot]["provenance"]["modelId"] is None
    assert models["big"]["provenance"]["sha256"] == BIG_FULL
  # the bundled table does not know the test files either
  models = running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive)
  assert models["nameStatus"] == "unknown" and models["big"]["provenance"]["sha256"] == BIG_FULL


def test_name_never_from_file_name_or_without_runtime_evidence(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  # modelV2.big disagrees / modeld restarted / offroad: no name although the table knows the sha256
  for model_v2, start_time, offroad in (((t, False), _alive, False), ((t, True), lambda pid: None, False),
                                        ((t, True), _alive, True)):
    models = running_models(params, model_v2, offroad=offroad, now_ns=t + 1, start_time=start_time, names=TEST_NAMES)
    assert models["displayName"] is None and models["nameStatus"] == "unknown"
    assert all(models[slot]["provenance"] is None and models[slot]["nameStatus"] == "unknown" for slot in (LOCAL, BIG))


def test_old_record_without_full_sha_keeps_old_fields_and_no_name(tmp_path):
  """A record of an older modeld (before kova_modelname_1202) still gives the old name field, displayName unknown."""
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  for slot in (LOCAL, BIG):
    del params.values[PARAM][slot]["sha256Full"], params.values[PARAM][slot]["sourceSha256"]
  t = _after(params)
  models = running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive, names=TEST_NAMES)
  assert models["big"]["name"].startswith("big_driving_tinygrad.pkl@") and models["big"]["provenance"] is None
  assert models["nameStatus"] == "unknown"


@pytest.mark.parametrize("change", [
  lambda r: r["big"].update(sha256Full="0" * 64),                 # does not match the 12-character sha256
  lambda r: r["big"].update(sha256Full="XYZ"),
  lambda r: r["big"].update(sourceSha256=ONNX_FULL),               # only a local pkl has a source onnx
  lambda r: r["local"].update(sha256Full=None),                    # a source without the pkl's own sha256
])
def test_inconsistent_new_fields_reject_the_record(tmp_path, change):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  change(params.values[PARAM])
  t = _after(params)
  models = running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive, names=TEST_NAMES)
  assert models["running"] == "unknown" and models["nameStatus"] == "unknown"


# --- no hashing per request -------------------------------------------------------------------------------------
def test_requests_never_hash_or_read_model_files(tmp_path, monkeypatch):
  params = _car()
  hashed = []

  def counting_hasher(path, identity):
    hashed.append(Path(path).name)
    return file_sha256(path, identity)

  local, big = _model_files(tmp_path)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=Clock(), hasher=counting_hasher, hash_in_thread=False, start_time=_alive)
  prov.begin_load(BIG, big)
  prov.loaded(BIG, big)
  prov.begin_load(LOCAL, local)
  prov.loaded(LOCAL, local)
  prov.run(BIG)
  prov.start_hashes()
  assert sorted(hashed) == ["big_driving_tinygrad.pkl", "driving_tinygrad.pkl"]  # once per load
  # the model files and the build record are gone and hashing fails: requests still answer from the record
  for path in tmp_path.iterdir():
    path.unlink()

  def no_hash(*args, **kwargs):
    raise AssertionError("hashed during a request")

  monkeypatch.setattr(hashlib, "sha256", no_hash)
  monkeypatch.setattr(model_names, "file_sha256", no_hash)
  monkeypatch.setattr(model_names, "read_build_source", no_hash)
  t = _after(params)
  bodies = [vehicle_info(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive, names=TEST_NAMES)
            for _ in range(5)]
  assert all(body == bodies[0] for body in bodies)
  assert bodies[0]["models"]["displayName"] == "KOVA test big model"
  assert bodies[0]["models"]["local"]["displayName"] == "KOVA test local model"
  assert len(hashed) == 2


def test_bundled_table_is_read_once(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  load_table.cache_clear()
  for _ in range(3):
    running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive)
  assert load_table.cache_info().misses == 1 and load_table.cache_info().hits >= 2


# --- telemetry: the same name in the frames sent to KovaLink -----------------------------------------------------
class CountingParams:
  def __init__(self, params):
    self.params = params
    self.gets = 0

  def get(self, key, *args, **kwargs):
    self.gets += 1
    return self.params.get(key, *args, **kwargs)


def test_driving_model_name_is_cached_for_a_second(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  now = [t + 1]
  counting = CountingParams(params)
  name = DrivingModelName(counting, lambda: (t, True), lambda: False, clock=lambda: now[0], start_time=_alive,
                          names=TEST_NAMES)
  expected = {"running": "big", "displayName": "KOVA test big model", "nameStatus": "verified"}
  assert name() == expected and counting.gets == 1
  now[0] += 500_000_000
  assert name() == expected and counting.gets == 1        # within a second: no new read
  now[0] += 500_000_000
  # a second after the first read it is worked out again (the modelV2 at t is then over 1 s old)
  assert name() == {"running": "unknown", "displayName": None, "nameStatus": "unknown"}
  assert counting.gets == 2


def test_driving_model_name_unknown_and_never_raises(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)

  def broken():
    raise RuntimeError("no SubMaster")

  unknown = {"running": "unknown", "displayName": None, "nameStatus": "unknown"}
  assert DrivingModelName(params, broken, lambda: False, clock=lambda: t + 1, start_time=_alive, names=TEST_NAMES)() == unknown
  assert DrivingModelName(params, lambda: (t, True), lambda: False, clock=lambda: t + 1, start_time=_alive, names={})() == {
    "running": "big", "displayName": None, "nameStatus": "unknown"}
  assert DrivingModelName(params, lambda: (t, True), lambda: True, clock=lambda: t + 1, start_time=_alive, names=TEST_NAMES)() == {
    "running": "none", "displayName": None, "nameStatus": "unknown"}
  assert DrivingModelName(params, lambda: (t, True), lambda: False, clock=broken, names=TEST_NAMES)() == unknown
  assert driving_model_summary(None) == unknown
  assert driving_model_summary({"running": "big", "displayName": None, "nameStatus": "verified"}) == unknown


def _scene(driving_model):
  class Sample(dict):
    valid = {"carState": True, "selfdriveState": True, "modelV2": True}
    alive = valid
    logMonoTime = {"carState": 1_000_000_000, "selfdriveState": 1_000_000_000, "modelV2": 1_000_000_000}

  car = SimpleNamespace(vEgo=20., steeringAngleDeg=0., vCruise=100., vCruiseCluster=100., gearShifter="drive", leftBlinker=False,
                        rightBlinker=False, brakePressed=False, leftBlindspot=False, rightBlindspot=False)
  return road_scene(Sample(carState=car, selfdriveState=SimpleNamespace(enabled=True), modelV2=_model()), 1_000_000_001,
                    driving_model=driving_model)


def test_telemetry_frame_carries_the_driving_model_name():
  value = {"running": "big", "displayName": "KOVA test big model", "nameStatus": "verified"}
  scene = _scene(lambda: dict(value))
  assert scene["drivingModel"] == value
  # the earlier frame fields stay as they were
  assert scene["schemaVersion"] == 2 and scene["speedMps"] == 20. and scene["modelFrameId"] == 77
  assert "drivingModel" not in _scene(None)

  def broken():
    raise RuntimeError("broken")

  without = _scene(broken)
  assert "drivingModel" not in without and without["speedMps"] == 20.


def test_vehicle_info_module_reuses_one_lookup():
  # the Gateway and the telemetry use the same lookup and source kinds
  assert vehicle_info_module.MODEL_SOURCES == {LOCAL: LOCAL_BUILD, BIG: EGPU_RELEASE}
