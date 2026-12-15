"""GET /v1/vehicle-info: the recognized vehicle, its supported KovaParams features and the driving model that runs.

KOVA kova_vehinfo_1201 (janpoo6427 2026-12-01 09:24, contract #kovalink 09:25/09:31). Read only.
KOVA: 차량 정보 읽기(차량명·지원 기능·지금 도는 모델). 증거가 하나라도 모자라면 이름 null·상태 unknown.

Model evidence: a name is filled only when
  1. the modeld pid in KovaModelProvenance is alive with the same /proc start time,
  2. modelV2 arrived within 1 s and was sent after that model was loaded and started running, and
  3. modelV2.big matches the model the record says runs.
A model file on disk or ChestnutActive alone is never runtime evidence.

KOVA kova_modelname_1202 (janpoo6427 2026-12-02 09:38): each model also gets displayName (or null), nameStatus
(verified/unknown) and provenance (file, sha256, source, evidence). The name comes only from the sha256 modeld recorded
after the load (vehicle/model_names.py): the big pkl by its own sha256, the local pkl by the onnx sha256 its build
record names. Nothing is hashed per request. The same running-model name goes to the telemetry frames (drivingModel).
KOVA: 모델 표시 이름은 modeld가 로드 때 잰 sha256으로 이름표에서만 찾음(요청마다 다시 해싱 안 함). 못 찾으면 unknown.
"""
from __future__ import annotations

import re
import time
from collections.abc import Callable
from typing import Any

from openpilot.kovapilot.vehicle.model_names import EGPU_RELEASE, LOCAL_BUILD, SOURCE_FILES, is_sha256, lookup
from openpilot.kovapilot.vehicle.model_provenance import (BIG, LOCAL, PARAM as PROVENANCE_PARAM, RECORD_VERSION, SHA_PREFIX_LENGTH,
                                                          SLOTS, STATES, process_start_time)

SCHEMA_VERSION = 1
MODEL_V2_FRESH_NS = 1_000_000_000
MODEL_FILES = {LOCAL: "driving_tinygrad.pkl", BIG: "big_driving_tinygrad.pkl"}
MODEL_SOURCES = {LOCAL: LOCAL_BUILD, BIG: EGPU_RELEASE}
VERIFIED, UNKNOWN = "verified", "unknown"
DRIVING_MODEL_INTERVAL_NS = 1_000_000_000
_SHA = re.compile(rf"[0-9a-f]{{{SHA_PREFIX_LENGTH}}}")
# fingerprinting found no supported car (opendbc car_helpers)
_NOT_A_VEHICLE = ("", "MOCK")


class _ChosenCarParams:
  """Params whose "CarParams" is the CarParams chosen for the vehicle info (this drive or the last route)."""

  def __init__(self, params, car_params: bytes | None):
    self.params = params
    self.car_params = car_params

  def get(self, key, *args, **kwargs):
    if key == "CarParams":
      return self.car_params
    return self.params.get(key, *args, **kwargs)

  def get_bool(self, key, *args, **kwargs):
    return self.params.get_bool(key, *args, **kwargs)


def _parse_car_params(raw):
  from capnp import KjException
  from opendbc.car.structs import car

  if not isinstance(raw, bytes | bytearray) or not raw:
    return None
  try:
    with car.CarParams.from_bytes(bytes(raw)) as cp:
      return str(cp.carFingerprint)
  except (ValueError, KjException, TypeError):
    return None


def selected_vehicle(params) -> tuple[str | None, str, bytes | None]:
  """(carFingerprint or None, vehicleSource, the CarParams bytes the features use)."""
  for key, source in (("CarParams", "auto_fingerprint"), ("CarParamsPersistent", "last_route")):
    try:
      raw = params.get(key)
    except Exception:
      raw = None
    fingerprint = _parse_car_params(raw)
    if fingerprint is None:
      continue
    if fingerprint in _NOT_A_VEHICLE:
      # the car of this drive was not recognized: an older route's car is not this one
      return None, "unknown", bytes(raw) if source == "auto_fingerprint" else None
    return fingerprint, source, bytes(raw)
  return None, "unknown", None


def _title(item: dict, locale: str) -> str | None:
  title = item.get("title")
  if isinstance(title, dict):
    text = title.get(locale)
    if isinstance(text, str) and text:
      return text
    text = next((value for value in title.values() if isinstance(value, str) and value), None)
    return text
  return title if isinstance(title, str) and title else None


def _feature(item: dict, judgement: dict, conditions: dict[str, str], locale: str) -> dict[str, Any]:
  """One feature: state and reason from the car conditions only, as before (a dependency on another setting is a
  preference, not vehicle support), and guide (kova_settingsfix_1204): the same judgement as the setting in
  /v1/kova-params (setting_conditions.evaluate), how to show it or why this car cannot, null when nothing hides it."""
  from openpilot.kovapilot.config.setting_conditions import dependency_state

  unsupported, unknown = [], []
  for dependency in item.get("dependencies", ()):
    if dependency.get("condition") is None:
      continue
    state = dependency_state(dependency, {}, conditions)
    label = _title(dependency, locale) or dependency["condition"]
    if state == "unsupported":
      unsupported.append(label)
    elif state == "unknown":
      unknown.append(label)
  if unsupported:
    state, reason = "unsupported", "이 차에 없음: " + ", ".join(unsupported)
  elif unknown:
    state, reason = "unknown", "확인 안 됨: " + ", ".join(unknown)
  else:
    state, reason = "supported", None
  guide = judgement["guide"]
  if guide is None and judgement["hiddenOptions"]:
    # shown, with values this car or the other settings hide (the lane change 'Automatic' without a blind-spot monitor)
    guide = {lang: " / ".join(option["guide"][lang] for option in judgement["hiddenOptions"]) for lang in ("ko", "en")}
  return {"id": item["key"], "name": _title(item, locale), "state": state, "reason": reason, "guide": guide}


def _saved_values(params, catalog: dict) -> dict[str, Any]:
  """The saved KovaParams values for the guide text (the defaults when they cannot be read); never raises."""
  from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend

  try:
    return KovaParamsStore(ParamsKovaParamsBackend(params), catalog).values()
  except Exception:
    return {setting["key"]: setting["defaultValue"] for setting in catalog["settings"]}


def supported_features(params, car_params: bytes | None, catalog: dict | None = None) -> list[dict[str, Any]]:
  from openpilot.kovapilot.config.kova_params import kova_params_settings, load_bundled_catalog
  from openpilot.kovapilot.config.setting_conditions import evaluate
  from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, vehicle_capability, vehicle_dependency_conditions

  catalog = load_bundled_catalog() if catalog is None else catalog
  locale = catalog.get("defaultLocale", "ko")
  chosen = _ChosenCarParams(params, car_params)
  try:
    conditions = vehicle_dependency_conditions(chosen)
  except Exception:
    conditions = {}
  judged = evaluate(catalog["settings"], _saved_values(params, catalog), conditions, catalog.get("conditions"))
  # the KovaParams settings in catalog order, then openpilot longitudinal as before (automatic updates is no vehicle feature)
  features = [_feature(item, judged[item["key"]], conditions, locale) for item in kova_params_settings(catalog)]
  try:
    supported, _ = vehicle_capability(chosen)
  except Exception:
    supported = None
  # no name as before (the Gateway adds the setting to /v1/kova-params from its definition)
  native: dict[str, Any] = {"id": NATIVE_KEY, "name": None}
  if supported is None:
    native.update(state="unknown", reason="확인 안 됨: 차량 정보 없음", guide=None)
  elif supported:
    native.update(state="supported", reason=None, guide=None)
  else:
    native.update(state="unsupported", reason="이 차 또는 배포판에서 지원 안 함",
                  guide={"ko": "'openpilot 종방향 제어': 이 차는 지원 안 함(이 차 또는 배포판)",
                         "en": "'openpilot longitudinal control': not supported on this car (this car or release)"})
  return [*features, native]


def _valid_record(record) -> bool:
  if not isinstance(record, dict) or record.get("version") != RECORD_VERSION:
    return False
  if type(record.get("pid")) is not int or record["pid"] <= 0 or type(record.get("pidStartTime")) is not int:
    return False
  if not isinstance(record.get("generation"), str) or not record["generation"]:
    return False
  if record.get("running") not in (*SLOTS, None):
    return False
  if record.get("running") is not None and type(record.get("runningSince")) is not int:
    return False
  for slot in SLOTS:
    model = record.get(slot)
    if not isinstance(model, dict) or model.get("state") not in STATES[slot]:
      return False
    if model.get("file") not in (None, MODEL_FILES[slot]):
      return False
    if model.get("sha256") is not None and (not isinstance(model["sha256"], str) or not _SHA.fullmatch(model["sha256"])):
      return False
    if model.get("loadedAt") is not None and type(model["loadedAt"]) is not int:
      return False
    # kova_modelname_1202 fields (absent in records of an older modeld: no display name then)
    for key in ("sha256Full", "sourceSha256"):
      if model.get(key) is not None and not is_sha256(model[key]):
        return False
    if model.get("sha256Full") is not None and model["sha256Full"][:SHA_PREFIX_LENGTH] != model.get("sha256"):
      return False
    if model.get("sourceSha256") is not None and (slot != LOCAL or model.get("sha256Full") is None):
      return False
  running = record.get("running")
  if running is not None and record[running]["state"] != "running":
    return False
  if any(record[slot]["state"] == "running" and running != slot for slot in SLOTS):
    return False
  return True


def _no_name() -> dict:
  return {"displayName": None, "nameStatus": UNKNOWN, "provenance": None}


def _unknown_models(running: str, fresh: bool, big_state: str = "unknown", local_state: str = "unknown") -> dict:
  return {"running": running, "modelV2Fresh": fresh,
          "local": {"name": None, "state": local_state, **_no_name()}, "big": {"name": None, "state": big_state, **_no_name()},
          "displayName": None, "nameStatus": UNKNOWN}


def _named(slot: str, model: dict, names: dict | None) -> dict:
  """displayName, nameStatus and provenance of a model modeld loaded and hashed (no file is read here)."""
  full = model.get("sha256Full")
  if full is None:
    return _no_name()
  source = MODEL_SOURCES[slot]
  source_sha = model.get("sourceSha256") if slot == LOCAL else None
  entry = lookup(source, source_sha if slot == LOCAL else full, names)
  provenance = {"file": model["file"], "sha256": full, "source": source,
                "sourceFile": SOURCE_FILES[LOCAL_BUILD] if slot == LOCAL else None, "sourceSha256": source_sha,
                "modelId": entry.get("modelId") if entry else None, "evidence": dict(entry["evidence"]) if entry else None}
  if entry is None:
    return {"displayName": None, "nameStatus": UNKNOWN, "provenance": provenance}
  return {"displayName": entry["displayName"], "nameStatus": VERIFIED, "provenance": provenance}


def running_models(params, model_v2: tuple[int, bool] | None, *, offroad: bool, now_ns: int,
                   start_time: Callable[[int], int | None] = process_start_time, names: dict | None = None) -> dict[str, Any]:
  """models block. model_v2 = (logMonoTime, big) of the last modelV2 received, or None. names: the name table
  (model_names.parse_table), the bundled model_names.json when None."""
  if offroad:
    # modeld runs only onroad
    return _unknown_models("none", False, "not_loaded", "not_loaded")
  fresh = model_v2 is not None and 0 <= now_ns - model_v2[0] <= MODEL_V2_FRESH_NS
  try:
    record = params.get(PROVENANCE_PARAM)
  except Exception:
    record = None
  if not _valid_record(record):
    return _unknown_models("unknown", fresh)
  # 1. the same modeld process that wrote the record
  if start_time(record["pid"]) != record["pidStartTime"]:
    return _unknown_models("unknown", fresh)
  running = record["running"]
  evidence = False
  if fresh and running is not None:
    log_time, big = model_v2
    loaded_at = record[running]["loadedAt"]
    # 2. modelV2 sent after that model was loaded and started running, 3. modelV2.big agrees
    evidence = (loaded_at is not None and log_time > max(loaded_at, record["runningSince"]) and
                bool(big) == (running == BIG))
  if not evidence:
    # a loading big model shows as loading; nothing else is claimed without modelV2 evidence
    big_state = "loading" if record[BIG]["state"] == "loading" else "unknown"
    return _unknown_models("unknown", fresh, big_state)

  def slot(name: str) -> dict:
    model = record[name]
    state = model["state"]
    has_name = state in ("running", "loaded") and model["file"] is not None and model["sha256"] is not None
    return {"name": f"{model['file']}@{model['sha256']}" if has_name else None, "state": state,
            **(_named(name, model, names) if has_name else _no_name())}

  models = {"running": running, "modelV2Fresh": True, "local": slot(LOCAL), "big": slot(BIG)}
  models.update(displayName=models[running]["displayName"], nameStatus=models[running]["nameStatus"])
  return models


def driving_model_summary(models: dict | None) -> dict[str, Any]:
  """The running model as the telemetry frames carry it: {running, displayName, nameStatus}."""
  try:
    running = models["running"]
    display_name, status = models["displayName"], models["nameStatus"]
    if running not in (*SLOTS, "none", "unknown") or status not in (VERIFIED, UNKNOWN):
      raise ValueError(running)
    if status == VERIFIED and not isinstance(display_name, str):
      raise ValueError(display_name)
  except (KeyError, TypeError, ValueError):
    running, display_name, status = "unknown", None, UNKNOWN
  return {"running": running, "displayName": display_name if status == VERIFIED else None, "nameStatus": status}


class DrivingModelName:
  """Running model name for the telemetry frames (up to 20 Hz, several clients): worked out at most once a second
  from the same evidence as /v1/vehicle-info, never raises. Reads only the modeld record, never a model file."""

  def __init__(self, params, model_v2: Callable[[], tuple[int, bool] | None], offroad: Callable[[], bool], *,
               clock: Callable[[], int] = time.monotonic_ns, start_time: Callable[[int], int | None] = process_start_time,
               names: dict | None = None, interval_ns: int = DRIVING_MODEL_INTERVAL_NS):
    self.params = params
    self.model_v2 = model_v2
    self.offroad = offroad
    self.clock = clock
    self.start_time = start_time
    self.names = names
    self.interval_ns = interval_ns
    self._at: int | None = None
    self._value: dict[str, Any] | None = None

  def __call__(self) -> dict[str, Any]:
    try:
      now = int(self.clock())
    except Exception:
      return driving_model_summary(None)
    if self._value is not None and self._at is not None and 0 <= now - self._at < self.interval_ns:
      return dict(self._value)
    try:
      models = running_models(self.params, self.model_v2(), offroad=self.offroad(), now_ns=now,
                              start_time=self.start_time, names=self.names)
    except Exception:
      models = None
    self._at, self._value = now, driving_model_summary(models)
    return dict(self._value)


def vehicle_info(params, model_v2: tuple[int, bool] | None, *, offroad: bool, now_ns: int,
                 start_time: Callable[[int], int | None] = process_start_time, catalog: dict | None = None,
                 names: dict | None = None) -> dict[str, Any]:
  name, source, car_params = selected_vehicle(params)
  return {
    "schemaVersion": SCHEMA_VERSION,
    "selectedVehicleName": name,
    "vehicleSource": source,
    "supportedFeatures": supported_features(params, car_params, catalog),
    "models": running_models(params, model_v2, offroad=offroad, now_ns=now_ns, start_time=start_time, names=names),
  }
