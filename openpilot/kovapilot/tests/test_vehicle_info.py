"""KOVA kova_vehinfo_1201: GET /v1/vehicle-info and the modeld model record (gateway/vehicle_info.py,
vehicle/model_provenance.py).

janpoo6427 2026-12-01 09:24 (#kovalink, contract 09:25/09:31): the link reads the recognized vehicle, its supported
features and which driving model (local/big) runs. A model name needs three pieces of evidence: the modeld pid alive with
the same start time, a modelV2 within 1 s sent after the load, and modelV2.big matching the record.
KOVA: 차량 정보 API. 모델 이름은 pid·시작 시각·modelV2(1초 안, 로드 뒤, big 일치) 셋 다 맞을 때만."""
import asyncio
import hashlib
import json
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.kova_params import KovaParamsStore, kova_params_settings, load_bundled_catalog
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY
from openpilot.kovapilot.gateway.vehicle_info import running_models, selected_vehicle, vehicle_info
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend
from openpilot.kovapilot.tests.test_native_longitudinal_ioniq9 import _ioniq9_car_params
from openpilot.kovapilot.vehicle.model_names import parse_table, write_build_record
from openpilot.kovapilot.vehicle.model_provenance import (BIG, LOCAL, PARAM, ModelProvenance, file_sha256_prefix,
                                                          process_start_time)

FIXTURES = Path(__file__).with_name("fixtures")
LOCAL_BYTES = b"kova local driving model (test)\n"
BIG_BYTES = b"kova big driving model (test)\n"
ONNX_BYTES = b"kova local driving onnx (test)\n"
MODELD_PID, MODELD_START = 4321, 987_654
LOCAL_FULL = hashlib.sha256(LOCAL_BYTES).hexdigest()
BIG_FULL = hashlib.sha256(BIG_BYTES).hexdigest()
ONNX_FULL = hashlib.sha256(ONNX_BYTES).hexdigest()
LOCAL_SHA = LOCAL_FULL[:12]
BIG_SHA = BIG_FULL[:12]
TEST_EVIDENCE = {"kind": "test", "repository": "kovapilot/tests", "commit": "0" * 40, "title": "test model",
                 "url": "https://example.invalid/test-model"}
# a name table for the test files above (the bundled model_names.json names the real models)
TEST_NAMES = parse_table({"version": 1, "models": [
  {"displayName": "KOVA test local model", "modelId": "test-local/1", "source": "local-build", "file": "driving_supercombo.onnx",
   "sha256": ONNX_FULL, "size": len(ONNX_BYTES), "evidence": TEST_EVIDENCE},
  {"displayName": "KOVA test big model", "modelId": "test-big/1", "source": "egpu-release", "file": "big_driving_tinygrad.pkl",
   "sha256": BIG_FULL, "size": len(BIG_BYTES), "evidence": TEST_EVIDENCE}]})
NEW_SLOT_KEYS = ("displayName", "nameStatus", "provenance")


def _core(models):
  """The models block as before kova_modelname_1202 (those fields keep their meaning)."""
  core = {key: value for key, value in models.items() if key not in ("displayName", "nameStatus")}
  for slot in (LOCAL, BIG):
    core[slot] = {key: value for key, value in models[slot].items() if key not in NEW_SLOT_KEYS}
  return core


class FakeParams:
  """Params with the JSON round trip of the real key type."""

  def __init__(self, values=None):
    self.values = dict(values or {})
    self.puts = 0

  def get(self, key, *args, **kwargs):
    return deepcopy(self.values.get(key))

  def get_bool(self, key, *args, **kwargs):
    return bool(self.values.get(key, False))

  def put(self, key, value, block=False):
    self.puts += 1
    self.values[key] = json.loads(json.dumps(value)) if key == PARAM else value

  def put_bool(self, key, value, block=False):
    self.values[key] = bool(value)

  def remove(self, key):
    self.values.pop(key, None)


class Clock:
  def __init__(self, start=50_000_000_000):
    self.now = start

  def __call__(self):
    self.now += 1_000_000
    return self.now


def _alive(pid):
  return MODELD_START if pid == MODELD_PID else None


def _model_files(tmp_path, build_record=True):
  local, big = tmp_path / "driving_tinygrad.pkl", tmp_path / "big_driving_tinygrad.pkl"
  local.write_bytes(LOCAL_BYTES)
  big.write_bytes(BIG_BYTES)
  if build_record:
    # what the build writes next to the pkl it compiled (selfdrive/modeld/SConscript)
    onnx = tmp_path / "driving_supercombo.onnx"
    onnx.write_bytes(ONNX_BYTES)
    write_build_record(onnx, local)
  return local, big


def _modeld(params, tmp_path, scenario, clock):
  """The modeld.py main() event order for each start (selfdrive/modeld/modeld.py)."""
  local, big = _model_files(tmp_path)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=clock, hash_in_thread=False, start_time=_alive)
  if scenario == "local_only":
    prov.big_unavailable("not_built")
  else:
    prov.begin_load(BIG, big)
    if scenario == "big_failed":
      prov.failed(BIG)
    else:
      prov.loaded(BIG, big)
  prov.begin_load(LOCAL, local)
  prov.loaded(LOCAL, local)
  prov.run(LOCAL if scenario in ("local_only", "big_failed") else BIG)
  prov.start_hashes()
  return prov


def _car(params=None, *, current=True):
  values = {"CarParams" if current else "CarParamsPersistent": _ioniq9_car_params(False)}
  values.update(params or {})
  return FakeParams(values)


def _response(params, model_v2, *, offroad, now_ns, start_time=_alive, names=TEST_NAMES):
  """The real HTTP response of the Gateway app for these inputs."""
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: offroad,
                   vehicle_info=lambda: vehicle_info(params, model_v2, offroad=offroad, now_ns=now_ns, start_time=start_time,
                                                     names=names))

  async def get():
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/vehicle-info")
      assert response.status == 200
      assert response.headers["Cache-Control"] == "no-store"
      return await response.json()

  return asyncio.run(get())


def _fixture(name):
  return json.loads((FIXTURES / name).read_text())


def _after(params, ns=10_000_000):
  record = params.values[PARAM]
  return record["runningSince"] + ns


# --- fixtures: the three response shapes handed to the KovaLink app -------------------------------------------
def test_fixture_big_running(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  body = _response(params, (t, True), offroad=False, now_ns=t + 200_000_000)
  assert body == _fixture("vehicle_info_big_running.json")
  assert body["models"]["big"]["name"] == f"big_driving_tinygrad.pkl@{BIG_SHA}"
  assert _core(body["models"])["local"] == {"name": f"driving_tinygrad.pkl@{LOCAL_SHA}", "state": "loaded"}
  assert body["models"]["displayName"] == body["models"]["big"]["displayName"] == "KOVA test big model"
  assert body["models"]["nameStatus"] == "verified"


def test_fixture_big_failed_then_local_running(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big_failed", Clock())
  t = _after(params)
  body = _response(params, (t, False), offroad=False, now_ns=t + 50_000_000)
  assert body == _fixture("vehicle_info_big_failed_local_running.json")
  assert _core(body["models"])["big"] == {"name": None, "state": "failed"}
  assert body["models"]["displayName"] == "KOVA test local model" and body["models"]["nameStatus"] == "verified"


def test_fixture_offroad(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  # modeld (only onroad) and its last modelV2 are not evidence offroad
  body = _response(params, (t, True), offroad=True, now_ns=t + 100_000_000)
  assert body == _fixture("vehicle_info_offroad.json")
  assert _core(body["models"]) == {"running": "none", "modelV2Fresh": False,
                                   "local": {"name": None, "state": "not_loaded"}, "big": {"name": None, "state": "not_loaded"}}
  assert body["models"]["displayName"] is None and body["models"]["nameStatus"] == "unknown"


def test_fixtures_match_the_contract_shape():
  for name in ("vehicle_info_big_running.json", "vehicle_info_big_failed_local_running.json", "vehicle_info_offroad.json"):
    body = _fixture(name)
    assert set(body) == {"schemaVersion", "selectedVehicleName", "vehicleSource", "supportedFeatures", "models"}
    assert body["schemaVersion"] == 1
    assert body["vehicleSource"] in ("auto_fingerprint", "last_route", "unknown")
    # kova_modelname_1202 adds displayName/nameStatus beside the earlier fields
    assert set(body["models"]) == {"running", "modelV2Fresh", "local", "big", "displayName", "nameStatus"}
    for slot in ("local", "big"):
      model = body["models"][slot]
      assert set(model) == {"name", "state", "displayName", "nameStatus", "provenance"}
      assert model["nameStatus"] in ("verified", "unknown")
      assert (model["displayName"] is not None) == (model["nameStatus"] == "verified")
      if model["provenance"] is not None:
        assert set(model["provenance"]) == {"file", "sha256", "source", "sourceFile", "sourceSha256", "modelId", "evidence"}
    for feature in body["supportedFeatures"]:
      # kova_settingsfix_1204 adds guide (how to show it or why this car cannot, null when nothing hides it)
      assert set(feature) == {"id", "name", "state", "reason", "guide"}
      assert feature["state"] in ("supported", "unsupported", "unknown")


# --- running model ----------------------------------------------------------------------------------------------
def test_local_only_runs_and_big_not_built(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "local_only", Clock())
  t = _after(params)
  models = running_models(params, (t, False), offroad=False, now_ns=t + 1, start_time=_alive)
  assert _core(models) == {"running": "local", "modelV2Fresh": True,
                           "local": {"name": f"driving_tinygrad.pkl@{LOCAL_SHA}", "state": "running"},
                           "big": {"name": None, "state": "not_built"}}


def test_big_fails_while_running_then_local(tmp_path):
  params = _car()
  prov = _modeld(params, tmp_path, "big", Clock())
  prov.failed(BIG)
  prov.run(LOCAL)
  record = params.values[PARAM]
  assert record["running"] == "local" and record["big"]["state"] == "failed" and record["big"]["sha256"] is None
  # the last big frame before the fall back is not evidence for the local model
  stale = record["runningSince"] - 1
  assert running_models(params, (stale, True), offroad=False, now_ns=stale + 10, start_time=_alive)["running"] == "unknown"
  t = record["runningSince"] + 1
  models = running_models(params, (t, False), offroad=False, now_ns=t + 1, start_time=_alive)
  assert models["running"] == "local"
  assert _core(models)["local"] == {"name": f"driving_tinygrad.pkl@{LOCAL_SHA}", "state": "running"}
  assert _core(models)["big"] == {"name": None, "state": "failed"}


def test_modeld_restart_changes_pid_or_start_time_so_no_name(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  for start_time in (lambda pid: None, lambda pid: MODELD_START + 1):
    models = running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=start_time)
    assert _core(models) == {"running": "unknown", "modelV2Fresh": True,
                             "local": {"name": None, "state": "unknown"}, "big": {"name": None, "state": "unknown"}}


def test_model_v2_before_load_or_stale_or_big_mismatch_gives_no_name(tmp_path):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  record = params.values[PARAM]
  before = record["big"]["loadedAt"] - 1
  for model_v2, now in (((before, True), before + 1),                       # sent before the load
                        ((record["runningSince"], True), record["runningSince"] + 1),  # not after running started
                        ((_after(params), False), _after(params) + 1),       # modelV2.big disagrees
                        ((_after(params), True), _after(params) + 1_000_000_001),  # older than 1 s
                        (None, _after(params))):                             # no modelV2 at all
    models = running_models(params, model_v2, offroad=False, now_ns=now, start_time=_alive)
    assert models["running"] == "unknown", model_v2
    assert models["local"]["name"] is None and models["big"]["name"] is None
  assert running_models(params, None, offroad=False, now_ns=1, start_time=_alive)["modelV2Fresh"] is False


def test_loading_big_model_shows_loading_without_names(tmp_path):
  params = _car()
  local, big = _model_files(tmp_path)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=Clock(), hash_in_thread=False, start_time=_alive)
  prov.begin_load(BIG, big)
  models = running_models(params, None, offroad=False, now_ns=prov.clock(), start_time=_alive)
  assert _core(models) == {"running": "unknown", "modelV2Fresh": False,
                           "local": {"name": None, "state": "unknown"}, "big": {"name": None, "state": "loading"}}


@pytest.mark.parametrize("broken", [None, "not json", [], {"version": 2}, {"version": 1, "pid": "4321"}])
def test_broken_or_missing_record_gives_unknown(tmp_path, broken):
  params = _car()
  _modeld(params, tmp_path, "big", Clock())
  t = _after(params)
  record = deepcopy(params.values[PARAM])
  params.values[PARAM] = broken
  assert _core(running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive)) == {
    "running": "unknown", "modelV2Fresh": True, "local": {"name": None, "state": "unknown"}, "big": {"name": None, "state": "unknown"}}
  # a record that claims two running models or a wrong file or hash is rejected too
  for change in (lambda r: r["local"].update(state="running"), lambda r: r["big"].update(file="other.pkl"),
                 lambda r: r["big"].update(sha256="XYZ"), lambda r: r.update(running="chestnut")):
    bad = deepcopy(record)
    change(bad)
    params.values[PARAM] = bad
    assert running_models(params, (t, True), offroad=False, now_ns=t + 1, start_time=_alive)["running"] == "unknown"


def test_no_hash_means_running_without_name(tmp_path):
  params = _car()
  _model_files(tmp_path)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=Clock(), start_hash=lambda *a: None, start_time=_alive)
  prov.begin_load(LOCAL, tmp_path / "driving_tinygrad.pkl")
  prov.loaded(LOCAL, tmp_path / "driving_tinygrad.pkl")
  prov.big_unavailable("not_detected")
  prov.run(LOCAL)
  prov.start_hashes()
  t = _after(params)
  models = running_models(params, (t, False), offroad=False, now_ns=t + 1, start_time=_alive)
  assert models["running"] == "local" and _core(models)["local"] == {"name": None, "state": "running"}
  assert _core(models)["big"] == {"name": None, "state": "not_detected"}
  assert models["local"]["nameStatus"] == "unknown" and models["local"]["provenance"] is None


# --- vehicle name and features ----------------------------------------------------------------------------------
def test_vehicle_from_this_drive_last_route_or_none():
  assert selected_vehicle(_car())[:2] == ("HYUNDAI_IONIQ_9", "auto_fingerprint")
  assert selected_vehicle(_car(current=False))[:2] == ("HYUNDAI_IONIQ_9", "last_route")
  assert selected_vehicle(FakeParams())[:2] == (None, "unknown")
  # broken CarParams falls back to the last route; both broken is unknown
  assert selected_vehicle(_car({"CarParams": b"\x00broken"}, current=False))[:2] == ("HYUNDAI_IONIQ_9", "last_route")
  assert selected_vehicle(FakeParams({"CarParams": b"\x00broken", "CarParamsPersistent": b"junk"}))[:2] == (None, "unknown")


def test_no_car_params_features_unknown_and_models_unknown_onroad():
  body = vehicle_info(FakeParams(), None, offroad=False, now_ns=1, start_time=_alive)
  assert body["selectedVehicleName"] is None and body["vehicleSource"] == "unknown"
  states = {f["id"]: f["state"] for f in body["supportedFeatures"]}
  # kova_settingsfix_1204: the lane camera needs the blind-spot monitor (the lane change itself is shown on every car)
  assert states["steering.lane_change_one_touch_hold"] == "unknown" and states[NATIVE_KEY] == "unknown"  # kova_frontcell_1209
  # settings that need nothing from the car stay supported
  assert states["display.onroad_brightness_mode"] == "supported"
  assert body["models"]["running"] == "unknown" and body["models"]["modelV2Fresh"] is False


def test_last_route_car_gives_features(tmp_path):
  body = vehicle_info(_car(current=False), None, offroad=True, now_ns=1, start_time=_alive)
  assert body["vehicleSource"] == "last_route"
  assert {f["id"]: f["state"] for f in body["supportedFeatures"]}["steering.always_on"] == "supported"


def test_feature_names_are_kova_params_titles_or_null():
  # kova_settingsfix_1204: the KovaParams settings of the definition in its order, then openpilot longitudinal (no name, as
  # before); automatic updates is in the definition but no vehicle feature
  catalog = load_bundled_catalog()
  stored = kova_params_settings(catalog)
  titles = {s["key"]: s["title"]["ko"] for s in stored}
  body = vehicle_info(_car(), None, offroad=True, now_ns=1, start_time=_alive)
  ids = [f["id"] for f in body["supportedFeatures"]]
  assert len(ids) == len(set(ids)) == len(titles) + 1
  assert ids == [s["key"] for s in stored] + [NATIVE_KEY]  # catalog order
  for feature in body["supportedFeatures"]:
    assert feature["name"] == titles.get(feature["id"])
  assert next(f for f in body["supportedFeatures"] if f["id"] == NATIVE_KEY)["name"] is None


def test_unsupported_feature_has_reason():
  # a car without the Hyundai lateral and blind-spot ports: unsupported, with the dependency titles as the reason
  from opendbc.car.toyota.interface import CarInterface
  toyota = CarInterface.get_non_essential_params("TOYOTA_COROLLA_TSS2").to_bytes()
  body = vehicle_info(FakeParams({"CarParams": toyota}), None, offroad=True, now_ns=1, start_time=_alive)
  assert body["selectedVehicleName"] == "TOYOTA_COROLLA_TSS2"
  features = {f["id"]: f for f in body["supportedFeatures"]}
  # kova_settingsfix_1204 (decision 3 A): the lane change works without a blind-spot monitor (off, nudge); only its
  # 'Automatic' needs one, which the guide says. The lane camera needs it as a whole.
  # kova_frontcell_1209: the lane camera feature (retired) is gone; the one-touch hold keeps the same unsupported row below
  assert features["steering.lane_change_mode"] == {
    "id": "steering.lane_change_mode", "name": "차선 변경", "state": "supported", "reason": None,
    "guide": {"ko": "'차선 변경'의 '자동': 이 차는 지원 안 함(후측방 경고(BSM) 없음)",
              "en": "'Automatic' of 'Lane change': not supported on this car (no blind-spot monitor)"}}
  assert features["steering.always_on"]["state"] == "unsupported"
  assert all((f["reason"] is None) == (f["state"] == "supported") for f in features.values())


def test_unrecognized_car_has_no_name():
  from opendbc.car.car_helpers import get_demo_car_params
  mock = get_demo_car_params().to_bytes()
  params = FakeParams({"CarParams": mock, "CarParamsPersistent": _ioniq9_car_params(False)})
  # this drive's car was not recognized: the last route's IONIQ 9 is not shown as this car
  assert selected_vehicle(params)[:2] == (None, "unknown")


def test_no_provider_is_503_and_auth_like_other_reads():
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: True)

  async def get():
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/vehicle-info")
      assert response.status == 503
      # same local-client guard as /v1/kova-params
      response = await client.get("/v1/vehicle-info", headers={"Origin": "http://evil"})
      assert response.status == 403
      response = await client.get("/v1/kova-params", headers={"Origin": "http://evil"})
      assert response.status == 403

  asyncio.run(get())


# --- modeld record ----------------------------------------------------------------------------------------------
def test_record_fields_and_new_generation_per_start(tmp_path):
  params = _car()
  first = _modeld(params, tmp_path, "big", Clock())
  record = params.values[PARAM]
  assert record["version"] == 1 and record["pid"] == MODELD_PID and record["pidStartTime"] == MODELD_START
  assert record["generation"] == first.generation
  assert record["running"] == "big" and record["big"]["state"] == "running" and record["local"]["state"] == "loaded"
  assert record["big"]["sha256"] == BIG_SHA and record["local"]["sha256"] == LOCAL_SHA
  assert record["big"]["loadedAt"] < record["local"]["loadedAt"] < record["runningSince"]
  second = _modeld(params, tmp_path, "big", Clock())
  assert second.generation != first.generation and params.values[PARAM]["generation"] == second.generation


def test_file_changed_after_load_gets_no_hash(tmp_path):
  params = _car()
  local, _ = _model_files(tmp_path)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=Clock(), hash_in_thread=False, start_time=_alive)
  prov.begin_load(LOCAL, local)
  prov.loaded(LOCAL, local)
  local.write_bytes(b"an updated model with another size\n")
  prov.run(LOCAL)
  prov.start_hashes()
  assert params.values[PARAM]["local"]["sha256"] is None
  assert file_sha256_prefix(tmp_path / "missing.pkl", None) is None


def test_hash_thread_fills_the_hash(tmp_path):
  params = _car()
  local, _ = _model_files(tmp_path)
  prov = ModelProvenance(params, pid=MODELD_PID, clock=Clock(), start_time=_alive)
  prov.begin_load(LOCAL, local)
  prov.loaded(LOCAL, local)
  prov.run(LOCAL)
  prov.start_hashes()
  for _ in range(200):
    if params.values[PARAM]["local"]["sha256"] is not None:
      break
    asyncio.run(asyncio.sleep(0.01))
  assert params.values[PARAM]["local"]["sha256"] == LOCAL_SHA


def test_param_write_failure_never_raises(tmp_path):
  class Broken(FakeParams):
    def put(self, key, value, block=False):
      raise RuntimeError("disk full")

  local, big = _model_files(tmp_path)
  logged = []
  prov = ModelProvenance(Broken(), pid=MODELD_PID, clock=Clock(), hash_in_thread=False, start_time=_alive, log=logged.append)
  prov.begin_load(BIG, big)
  prov.loaded(BIG, big)
  prov.failed(BIG)
  prov.begin_load(LOCAL, local)
  prov.loaded(LOCAL, local)
  prov.run(LOCAL)
  prov.start_hashes()
  assert logged == ["model provenance write failed"]  # logged once, not every write
  assert prov.record()["running"] == "local"


def test_process_start_time_reads_this_process():
  import os
  assert isinstance(process_start_time(os.getpid()), int)
  assert process_start_time(2 ** 31 - 1) is None


def test_param_key_is_registered_as_json_cleared_on_manager_start():
  from openpilot.common.params import ParamKeyType, Params, params_get_key_type
  params = Params()
  key = params.check_key(PARAM)
  assert params_get_key_type(params.p, key) == ParamKeyType.JSON
  header = (Path(__file__).parents[2] / "common" / "params_keys.h").read_text()
  assert '{"KovaModelProvenance", {CLEAR_ON_MANAGER_START, JSON}},' in header


# --- modeld.py itself, with the camera, models and messaging replaced -------------------------------------------
class _Stop(BaseException):
  pass


def _run_modeld(monkeypatch, tmp_path, *, chestnut, big_loads=True, big_fails_running=False):
  import openpilot.selfdrive.modeld.modeld as modeld

  local, big = _model_files(tmp_path)
  records = []

  class Recorder(FakeParams):
    def put(self, key, value, block=False):
      super().put(key, value, block)
      if key == PARAM:
        records.append(deepcopy(self.values[PARAM]))

  params = Recorder()

  class RecordingParams:
    def __init__(self, *a, **k):
      pass

    def __getattr__(self, name):
      return getattr(params, name)

  class Vipc:
    frames = 0

    def __init__(self, *a, **k):
      self.width, self.height, self.buffer_len = 1928, 1208, 1
      self.frame_id, self.timestamp_sof, self.timestamp_eof = 0, 0, 0

    @staticmethod
    def available_streams(*a, **k):
      return {modeld.VisionStreamType.VISION_STREAM_NARROW_ROAD}

    def connect(self, *a):
      return True

    def recv(self):
      Vipc.frames += 1
      if Vipc.frames > 2:
        raise _Stop
      self.frame_id, self.timestamp_sof, self.timestamp_eof = Vipc.frames, Vipc.frames * 10 ** 9, Vipc.frames * 10 ** 9
      return SimpleNamespace(data=b"")

  class Model:
    def __init__(self, w, h, is_big):
      if is_big and not big_loads:
        raise RuntimeError("no chestnut")
      self.chestnut = is_big
      self.vision_input_names = ("img", "big_img")

    def warmup(self):
      pass

    def run(self, *a, **k):
      if self.chestnut and big_fails_running:
        raise RuntimeError("chestnut failed")
      raise _Stop  # the model computation itself is not part of this test

  class Anything(SimpleNamespace):
    def __getattr__(self, name):
      return 0

  class Sub:
    def __init__(self, *a, **k):
      self.updated = {"extrinsicsCalibration": False}
      self.seen = {}

    def update(self, *a):
      pass

    def __getitem__(self, key):
      return Anything()

  paths = {True: big, False: local}
  monkeypatch.setattr(modeld, "Params", RecordingParams)
  monkeypatch.setattr(modeld, "VisionIpcClient", Vipc)
  monkeypatch.setattr(modeld, "ModelState", Model)
  monkeypatch.setattr(modeld, "PubMaster", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "SubMaster", Sub)
  monkeypatch.setattr(modeld, "ChestnutGpuState", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "config_realtime_process", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "chestnut_compiled", lambda: chestnut)
  monkeypatch.setattr(modeld, "chestnut_present", lambda: chestnut)
  monkeypatch.setattr(modeld, "cable_connected", lambda: False)
  monkeypatch.setattr(modeld, "usb_host_connected", lambda: False)
  monkeypatch.setattr(modeld, "wait_for_chestnut", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "modeld_pkl_path", lambda is_big: paths[is_big])
  for name in ("DesireHelper", "AutoLaneChange", "NavBlinker"):
    monkeypatch.setattr(modeld, name, lambda *a, **k: SimpleNamespace(desire=0))
  monkeypatch.setattr("openpilot.kovapilot.vehicle.model_provenance.ModelProvenance._hash_in_thread",
                      ModelProvenance._hash_now)
  if chestnut:
    import sys
    import types
    monkeypatch.setitem(sys.modules, "tinygrad.runtime.ops_amd", types.SimpleNamespace(AMDDevice=SimpleNamespace()))
  with pytest.raises(_Stop):
    modeld.main(demo=True)
  return params, records


def test_modeld_records_local_only(monkeypatch, tmp_path):
  params, records = _run_modeld(monkeypatch, tmp_path, chestnut=False)
  record = params.values[PARAM]
  assert record["running"] == "local" and record["local"]["sha256"] == LOCAL_SHA
  assert record["big"] == {"file": None, "sha256": None, "sha256Full": None, "sourceSha256": None, "state": "not_built",
                           "loadedAt": None}
  # kova_modelname_1202: the whole sha256 and the onnx from the build record next to the pkl
  assert record["local"]["sha256Full"] == LOCAL_FULL and record["local"]["sourceSha256"] == ONNX_FULL
  import os
  assert record["pid"] == os.getpid() and record["pidStartTime"] == process_start_time(os.getpid())


def test_modeld_records_big_running_and_runtime_fallback(monkeypatch, tmp_path):
  params, records = _run_modeld(monkeypatch, tmp_path, chestnut=True)
  assert [r["big"]["state"] for r in records][:1] == ["loading"]
  record = params.values[PARAM]
  assert record["running"] == "big" and record["big"]["sha256"] == BIG_SHA and record["local"]["state"] == "loaded"
  assert record["big"]["sha256Full"] == BIG_FULL and record["big"]["sourceSha256"] is None
  assert params.values.get("ChestnutActive") is True

  params, records = _run_modeld(monkeypatch, tmp_path, chestnut=True, big_fails_running=True)
  record = params.values[PARAM]
  assert record["running"] == "local" and record["big"]["state"] == "failed" and record["local"]["state"] == "running"
  assert params.values.get("ChestnutActive") is False


def test_modeld_records_big_load_failure(monkeypatch, tmp_path):
  params, _ = _run_modeld(monkeypatch, tmp_path, chestnut=True, big_loads=False)
  record = params.values[PARAM]
  assert record["running"] == "local" and record["big"]["state"] == "failed" and record["big"]["sha256"] is None
  assert params.values.get("ChestnutRetry") is True and params.values.get("OnroadCycleRequested") is True
