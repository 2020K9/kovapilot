"""Tests that keep the settings structure (kova_settingsfix_1204, RESULT settingsmap 6-5 T1-T10).

janpoo 2026-12-04 11:15: the settings must not be duplicated, overlap or be reflected wrongly; 13:47: KovaLink does not judge,
it draws what the comma decides. kova_params.json is the one definition, config/setting_conditions.py the one judgement.
"""
import re
from collections import defaultdict
from copy import deepcopy
from pathlib import Path

import pytest

from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, OFF_NONE, RENAMED_KEYS, RETIRED_KEYS, KovaParamsStore,
                                                   KovaParamsValidationError, kova_params_settings, load_bundled_catalog,
                                                   validate_catalog)

REPO = Path(__file__).parents[3]
CATALOG = load_bundled_catalog()
SETTINGS = CATALOG["settings"]
BY_KEY = {setting["key"]: setting for setting in SETTINGS}
KEYS = list(BY_KEY)
CONDITION_IDS = {condition["id"] for condition in CATALOG["conditions"]}
SETTING_TEXT = re.compile(r"""["'](steering|engagement|navigation|display|cruise|power|software)\.([a-z_]+)["']""")
# where a key is written in quotes outside the definition and the tests on 12/04 (constants of the reading code): frozen, a
# new place fails - take the constant of an existing module instead
KEY_TEXT = {
  "steering.always_on": {"openpilot/kovapilot/gateway/apply_states.py", "openpilot/kovapilot/vehicle/always_lateral.py"},
  # kova_paramstree2_1208: steering.stock_hda_sync and steering.stock_hda_road_override retired (always on, no setting)
  "steering.stock_hands_off_clear": {"openpilot/kovapilot/gateway/apply_states.py", "openpilot/kovapilot/vehicle/stock_hda_road.py"},
  # kova_paramstree2_1208 (B): steering.stock_lfa_green (kova_lfagreen3_1208) retired too (always on, no setting)
  "steering.lane_centering": {"openpilot/kovapilot/lateral/lane_centering.py"},
  "steering.lane_centering_low": {"openpilot/kovapilot/lateral/lane_centering.py"},
  "steering.lane_change_mode": {"openpilot/kovapilot/config/kova_params.py", "openpilot/kovapilot/gateway/navigation_status.py",
                                "openpilot/kovapilot/lateral/auto_lane_change.py"},
  "steering.lane_change_one_touch_hold": {"openpilot/kovapilot/lateral/auto_lane_change.py"},
  # kova_adrvhold2_1209: the two labs switches (their modules and the gateway session key)
  "steering.lane_change_one_touch_tap_off": {"openpilot/kovapilot/lateral/auto_lane_change.py"},
  "steering.auto_blinker": {"openpilot/kovapilot/config/kova_params.py", "openpilot/kovapilot/gateway/apply_states.py",
                            "openpilot/kovapilot/navigation/nav_blinker.py"},
  "engagement.auto_cruise": {"openpilot/kovapilot/config/kova_params.py", "openpilot/kovapilot/gateway/apply_states.py"},
  # kova_ldwvib_1209: the lane departure vibration (its module and the gateway session key)
  "engagement.lane_departure_haptic": {"openpilot/kovapilot/gateway/apply_states.py",
                                       "openpilot/kovapilot/lateral/lane_departure_haptic.py"},
  "navigation.speed_camera_profile": {"openpilot/kovapilot/config/kova_params.py", "openpilot/kovapilot/navigation/camera_profile.py"},
  "navigation.mobile_camera_slowdown": {"openpilot/kovapilot/config/kova_params.py"},  # KOVA kova_mobilecam_1215: the new key
  "navigation.road_speed_limit_lower": {"openpilot/kovapilot/config/kova_params.py"},  # KOVA kova_limitlower_1208: the new key
  "navigation.road_speed_limit_profile": {"openpilot/kovapilot/config/kova_params.py"},
  "navigation.speed_bump_profile": {"openpilot/kovapilot/config/kova_params.py"},
  "display.onroad_screen_mode": {"openpilot/kovapilot/display/screen_mode.py"},
  "display.onroad_brightness_mode": {"openpilot/kovapilot/config/kova_params.py"},
  "display.onroad_brightness_fixed": {"openpilot/kovapilot/display/brightness.py"},
  "cruise.accelerator_sync": {"openpilot/kovapilot/config/kova_params.py"},
  "cruise.curve_slowdown": {"openpilot/kovapilot/config/kova_params.py"},
  "cruise.nav_turn_slowdown": {"openpilot/kovapilot/config/kova_params.py"},
  "cruise.lane_change_speed": {"openpilot/kovapilot/longitudinal/lane_change_speed.py"},
  "cruise.accelerator_sync_stock_shadow": {"openpilot/kovapilot/config/kova_params.py"},
  # kova_paramstree_1208: the labs switch (its constant LABS_ENABLED_KEY)
  "labs.enabled": {"openpilot/kovapilot/config/kova_params.py"},
  "labs.small_model_first": {"openpilot/kovapilot/models/small_first.py"},  # KOVA kova_smallfirst_1217: the new key (its constant)
  "power.auto_power_off_minutes": {"openpilot/kovapilot/config/power_off_settings.py"},
  "cruise.openpilot_longitudinal": {"openpilot/kovapilot/gateway/native_longitudinal.py"},
  "software.auto_update": {"openpilot/kovapilot/gateway/auto_update.py"},
}


def _sources():
  """The python of the car and the gateway (tests left out)."""
  for base in (REPO / "openpilot/kovapilot", REPO / "openpilot/selfdrive", REPO / "openpilot/system", REPO / "tools/kovapilot"):
    for path in sorted(base.rglob("*.py")):
      if "tests" not in path.parts and "__pycache__" not in path.parts:
        yield path, path.read_text(encoding="utf-8", errors="ignore")


class Backend:
  def __init__(self, values=None, broken=False):
    self.value = None if values is None else {"schemaVersion": 1, "revision": 1, "values": dict(values)}
    self.broken = broken

  def get(self, key):
    if self.broken:
      return {"schemaVersion": 999}
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    self.value = deepcopy(value)


class FakeParams(Backend):
  """Params with the saved KovaParams only (the readers of the car code take it like the real Params)."""

  def get(self, key, *args, **kwargs):
    return super().get(key) if key == KOVA_PARAMS_KEY else None

  def get_bool(self, key, *args, **kwargs):
    return False


# ---- T1 one key once ---------------------------------------------------------------------------------------------
def test_t1_keys_are_unique_and_written_only_where_they_were():
  # kova_lfagreen3_1208: + steering.stock_lfa_green; kova_paramstree2_1208: - the stock MAIN/LFA sync, HDA road class and LFA green
  # kova_ldwvib_1209: + engagement.lane_departure_haptic (25); kova_frontcell_1209: - steering.lane_camera_nav_edge (24)
  # kova_adrvhold2_1209: + steering.lane_change_one_touch_tap_off and steering.driver_blinker_adrv_hold (26)
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): - steering.driver_blinker_adrv_hold (25)
  # KOVA kova_mobilecam_1215: + navigation.mobile_camera_slowdown (26)
  # KOVA kova_smallfirst_1217: + labs.small_model_first (27)
  assert len(KEYS) == len(set(KEYS)) == 27
  assert not set(KEYS) & RETIRED_KEYS and not set(KEYS) & set(RENAMED_KEYS)
  found = defaultdict(set)
  for path, text in _sources():
    for key in KEYS:
      if f'"{key}"' in text or f"'{key}'" in text:
        found[key].add(str(path.relative_to(REPO)))
  extra = {key: sorted(paths - KEY_TEXT.get(key, set())) for key, paths in found.items() if paths - KEY_TEXT.get(key, set())}
  assert not extra, f"write a key once (import the constant of its module), not again in {extra}"


# ---- T2 no code reads a key the definition does not have; readers read it -----------------------------------------
def test_t2_code_names_only_defined_keys_and_every_reader_reads_its_setting():
  named = {}
  constants = defaultdict(set)
  for path, text in _sources():
    for match in SETTING_TEXT.finditer(text):
      named.setdefault(f"{match[1]}.{match[2]}", str(path.relative_to(REPO)))
    for name, value in re.findall(r"^([A-Z_]+) = [\"']([a-z_]+\.[a-z_]+)[\"']", text, re.MULTILINE):
      constants[value].add(name)
  unknown = {name: path for name, path in named.items() if name not in BY_KEY and name not in RETIRED_KEYS}
  assert not unknown, f"code names settings the definition does not have: {unknown}"
  for setting in SETTINGS:
    wanted = {setting["key"], *constants[setting["key"]]}
    if "storage" in setting:
      wanted.add(setting["storage"]["param"])
    for module in setting["readers"]:
      path = REPO / (module.replace(".", "/") + ".py")
      assert path.is_file(), (setting["key"], module)
      text = path.read_text(encoding="utf-8")
      assert any(word in text for word in wanted), (setting["key"], module)


# ---- T3 what the app can save the car takes; a read failure gives errorValue ----------------------------------------
def _readers():
  from openpilot.kovapilot.bridges import camera_runtime
  from openpilot.kovapilot.bridges.road_limit_sync import read_road_limit_sync
  from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise
  from openpilot.kovapilot.config.cruise_sync_settings import read_cruise_sync_settings, read_labs_enabled
  from openpilot.kovapilot.config.curve_slowdown_settings import read_curve_slowdown
  from openpilot.kovapilot.config.power_off_settings import stored_auto_power_off_minutes
  from openpilot.kovapilot.display.brightness import load_display_brightness
  from openpilot.kovapilot.display.screen_mode import load_screen_mode
  from openpilot.kovapilot.lateral.auto_lane_change import read_lane_change_mode
  from openpilot.kovapilot.lateral.auto_lane_change import read_one_touch_hold
  from openpilot.kovapilot.lateral.lane_centering import read_setting as read_lane_centering
  from openpilot.kovapilot.lateral.lane_centering import read_low_setting as read_lane_centering_low
  from openpilot.kovapilot.longitudinal.lane_change_speed import read_lane_change_speed
  from openpilot.kovapilot.navigation.nav_blinker import read_auto_blinker
  from openpilot.kovapilot.lateral.auto_lane_change import read_one_touch_tap_off  # kova_adrvhold2_1209
  from openpilot.kovapilot.vehicle.always_lateral import read_always_on_steering
  from openpilot.kovapilot.vehicle.stock_hda_road import read_stock_hands_off_clear
  from openpilot.kovapilot.lateral.lane_departure_haptic import read_lane_departure_haptic  # kova_ldwvib_1209
  from openpilot.kovapilot.navigation.navcamd import read_mobile_camera  # kova_mobilecam_1215
  from openpilot.kovapilot.models.small_first import read_small_model_first  # KOVA kova_smallfirst_1217

  def store(params):
    from openpilot.kovapilot.config.kova_params import ParamsKovaParamsBackend
    return KovaParamsStore(ParamsKovaParamsBackend(params))

  def stored(reader):
    def read(params):
      try:
        backend = store(params)
      except Exception:
        return None
      return reader(backend)
    return read

  def power(params):
    minutes = stored_auto_power_off_minutes(params)
    return 1440 if minutes is None else minutes  # power_monitoring MAX_TIME_OFFROAD_S without a valid value

  return {
    "steering.always_on": stored(read_always_on_steering),
    "steering.stock_hands_off_clear": stored(read_stock_hands_off_clear),
    "engagement.lane_departure_haptic": stored(read_lane_departure_haptic),  # kova_ldwvib_1209
    "steering.lane_centering": read_lane_centering,
    "steering.lane_centering_low": read_lane_centering_low,
    "steering.lane_change_mode": read_lane_change_mode,
    "steering.lane_change_one_touch_hold": read_one_touch_hold,
    "steering.lane_change_one_touch_tap_off": read_one_touch_tap_off,  # kova_adrvhold2_1209
    "steering.auto_blinker": read_auto_blinker,
    "engagement.auto_cruise": read_auto_cruise,
    "navigation.speed_camera_profile": lambda p: camera_runtime.read_profile(p, "navigation.speed_camera_profile"),
    "navigation.speed_bump_profile": lambda p: camera_runtime.read_profile(p, "navigation.speed_bump_profile"),
    "navigation.mobile_camera_slowdown": read_mobile_camera,  # kova_mobilecam_1215
    "labs.small_model_first": read_small_model_first,  # KOVA kova_smallfirst_1217: the new key
    "navigation.road_speed_limit_lower": stored(read_road_limit_sync),  # KOVA kova_limitlower_1208: the new key
    "display.onroad_screen_mode": load_screen_mode,
    "display.onroad_brightness_mode": lambda p: load_display_brightness(p).mode,
    "display.onroad_brightness_fixed": lambda p: load_display_brightness(p).fixed,
    "cruise.accelerator_sync": stored(lambda s: read_cruise_sync_settings(s)[0]),
    "cruise.accelerator_sync_stock_shadow": stored(lambda s: read_cruise_sync_settings(s)[1]),
    "labs.enabled": stored(read_labs_enabled),
    "cruise.curve_slowdown": lambda p: read_curve_slowdown(p, "cruise.curve_slowdown"),
    "cruise.nav_turn_slowdown": lambda p: read_curve_slowdown(p, "cruise.nav_turn_slowdown"),
    "cruise.lane_change_speed": read_lane_change_speed,
    "power.auto_power_off_minutes": power,
  }


def _values_of(setting):
  if setting.get("options"):
    return list(setting["options"])
  return list(range(setting["minimum"], setting["maximum"] + 1, setting.get("step", 1)))


def _as_number(value):
  return int(value) if type(value) is bool else value


def test_t3_every_value_the_app_saves_reaches_the_car_and_a_broken_store_gives_error_value(monkeypatch):
  from openpilot.kovapilot.config import kova_params_cache
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  readers = _readers()
  assert set(readers) == {setting["key"] for setting in kova_params_settings(CATALOG)}
  for key, read in readers.items():
    setting = BY_KEY[key]
    for value in _values_of(setting):
      kova_params_cache._shared = None
      # kova_paramstree_1208: the stock ACC sync diagnostics runs under the labs switch - saved with it on
      saved = {key: value, "labs.enabled": 1} if key == "cruise.accelerator_sync_stock_shadow" else {key: value}
      got = _as_number(read(FakeParams(saved)))
      assert got == value, (key, value, got)
    kova_params_cache._shared = None
    broken = _as_number(read(FakeParams(broken=True)))
    assert broken == setting.get("errorValue", setting["defaultValue"]), (key, broken)


# ---- T4 conditions point at things that exist, no loops, a parent just before -------------------------------------
def test_t4_conditions_name_existing_things_and_parents_come_just_before():
  for setting in SETTINGS:
    rules = list(setting.get("dependencies", ()))
    rules += [d for rule in (setting.get("optionRequires") or {}).values() for d in rule["requires"]]
    for dependency in rules:
      if "condition" in dependency:
        assert dependency["condition"] in CONDITION_IDS, setting["key"]
        assert dependency.get("setting", "cruise.openpilot_longitudinal") in BY_KEY
      else:
        assert dependency["setting"] in BY_KEY and dependency["setting"] != setting["key"]
    parent = sc.parent_of(setting)
    if parent is not None:
      siblings = sorted((s for s in SETTINGS if s["groupId"] == setting["groupId"]), key=lambda s: s["order"])
      keys = [s["key"] for s in siblings]
      assert keys.index(parent) < keys.index(setting["key"]), (setting["key"], parent)
      between = keys[keys.index(parent) + 1:keys.index(setting["key"])]
      assert all(sc.parent_of(BY_KEY[k]) == parent for k in between), (setting["key"], between)
  loop = deepcopy(CATALOG)
  # kova_paramstree_1208: the road speed limit profile is retired - the loop through another parent and its child
  parent = next(s for s in loop["settings"] if s["key"] == "steering.lane_change_mode")
  parent.setdefault("dependencies", []).append({"setting": "cruise.lane_change_speed", "equals": 1, "title": {"ko": "x", "en": "x"}})
  with pytest.raises(KovaParamsValidationError, match="loop"):
    validate_catalog(loop)
  missing = deepcopy(CATALOG)
  missing["settings"][0]["dependencies"][0]["condition"] = "noSuchCondition"
  with pytest.raises(KovaParamsValidationError, match="unknown condition"):
    validate_catalog(missing)


# ---- T5 the off value of every setting is 'off' in KovaLink; no two rows share a title ----------------------------
def test_t5_every_setting_off_is_off_and_status_titles_are_unique():
  from openpilot.kovapilot.gateway import runtime_states
  titles = [setting["statusTitle"]["ko"] for setting in SETTINGS]
  assert len(titles) == len(set(titles)), titles
  for setting in SETTINGS:
    row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
           "dependencies": [{**d, "state": "met"} for d in setting.get("dependencies", ())]}
    if setting["offValue"] == OFF_NONE:
      assert all(runtime_states.row_state({**row, "value": v, "appliedValue": v}) == "active" for v in _values_of(setting))
      continue
    assert runtime_states.row_state({**row, "value": setting["offValue"], "appliedValue": setting["offValue"]}) == "off", setting["key"]
    for value in _values_of(setting):
      if value != setting["offValue"]:
        assert runtime_states.row_state({**row, "value": value, "appliedValue": value}) == "active", (setting["key"], value)
    rows = [{**row, "value": setting["offValue"]}]
    runtime_states.add_runtime_states(rows)
    assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]
  assert not hasattr(runtime_states, "TITLES") and not hasattr(runtime_states, "OFF_VALUES")


# ---- T6 conditions not met <=> hidden, guide in order, a car that cannot says why ---------------------------------
def _all_met():
  return dict.fromkeys(CONDITION_IDS, sc.MET)


def test_t6_hidden_exactly_when_a_condition_does_not_hold():
  # kova_paramstree2_1208: the stock MAIN/LFA sync value (it showed the stock HDA on all roads) is retired with both
  # KOVA kova_limitlower_1208: the road speed limit sync is a new key, on = 1 (the old 2)
  values = {s["key"]: s["defaultValue"] for s in SETTINGS} | {"navigation.road_speed_limit_lower": 1,
                                                              "steering.lane_change_mode": 2,
                                                              # kova_paramstree_1208: the parent of the one-touch hold, the labs switch
                                                              "steering.auto_blinker": 2, "labs.enabled": 1,
                                                              # kova_adrvhold2_1209: the parent value of the labs one-touch switch
                                                              "steering.lane_change_one_touch_hold": 1}
  shown = sc.evaluate(SETTINGS, values, _all_met(), CATALOG["conditions"])
  assert {key for key, item in shown.items() if item["visibility"] != sc.SHOWN} == set()
  for setting in SETTINGS:
    for dependency in setting.get("dependencies", ()):
      if "condition" not in dependency:
        continue
      for state, visibility in ((sc.UNMET, sc.CONDITION_HIDDEN), (sc.PENDING_RESTART, sc.CONDITION_HIDDEN),
                                (sc.UNSUPPORTED, sc.UNSUPPORTED), (sc.UNKNOWN, sc.SHOWN)):
        item = sc.evaluate(SETTINGS, values, {**_all_met(), dependency["condition"]: state}, CATALOG["conditions"])[setting["key"]]
        assert item["visibility"] == visibility, (setting["key"], dependency["condition"], state)
        assert (item["guide"] is None) == (visibility == sc.SHOWN)
        assert "hidden" not in (item["visibility"],)  # KovaLink 1.0.37 never draws visibility 'hidden'
        if visibility == sc.UNSUPPORTED:
          assert "이 차는 지원 안 함" in item["guide"]["ko"] and "not supported on this car" in item["guide"]["en"]
  # the guide lists only what does not hold, in definition order, the same step once
  # (kova_paramstree_1208: the road speed limit profile is retired - the same shape, a longitudinal condition and a setting value)
  item = sc.evaluate(SETTINGS, {**values, "steering.lane_change_mode": 0},
                     {**_all_met(), sc.LONGITUDINAL: sc.UNMET, "openpilotCruiseSpeedOwner": sc.UNMET},
                     CATALOG["conditions"])["cruise.lane_change_speed"]
  assert [d.get("condition") or d["setting"] for d in item["hiddenBy"]] == [sc.LONGITUDINAL, "steering.lane_change_mode"]
  assert item["guide"]["ko"] == ("'차선 변경 속도 맞추기' 설정이 보이려면: ① 'openpilot 종방향 제어'를 켜고(P에서 정차) 다시 시동하기 " +
                                 "② '차선 변경' 설정을 '조향 개입 시'·'자동' 값 중 하나로 하기")
  assert item["parent"] == "steering.lane_change_mode"
  sync = sc.evaluate(SETTINGS, values, {**_all_met(), sc.LONGITUDINAL: sc.UNMET, "openpilotCruiseSpeedOwner": sc.UNMET},
                     CATALOG["conditions"])["navigation.road_speed_limit_lower"]
  assert sync["guide"]["ko"].count("다시 시동하기") == 1  # the two longitudinal conditions say the same: once
  # the longitudinal switch lists what it brings (decision 1 A: they stay in their own place)
  longitudinal = shown["cruise.openpilot_longitudinal"]
  brings = [s["key"] for s in SETTINGS if any(d.get("condition") == sc.LONGITUDINAL for d in s.get("dependencies", ()))]
  # kova_paramstree_1208: the road speed limit profile retired; kova_paramstree2_1208: the stock MAIN/LFA sync and HDA road class
  # KOVA kova_mobilecam_1215: + the mobile camera slowdown (8)
  assert longitudinal["dependents"] == brings and len(brings) == 8
  assert all(shown[key]["parent"] is None for key in brings if not any("condition" not in d for d in BY_KEY[key]["dependencies"]))


# ---- T7 hidden = off on the car -----------------------------------------------------------------------------------
def test_t7_a_hidden_setting_runs_its_off_value_and_a_hidden_value_its_fallback():
  values = {s["key"]: (s["options"][-1] if s.get("options") else s["defaultValue"]) for s in SETTINGS}
  for setting in SETTINGS:
    for dependency in setting.get("dependencies", ()):
      conditions = _all_met()
      if "condition" in dependency:
        conditions[dependency["condition"]] = sc.UNMET
        trial = values
      else:
        options = BY_KEY[dependency["setting"]]["options"]
        wanted = dependency["in"] if "in" in dependency else [dependency["equals"]]
        trial = {**values, dependency["setting"]: next(o for o in options if o not in wanted)}
      effective = sc.effective_values(CATALOG, trial, conditions)
      assert effective[setting["key"]] == setting["offValue"], (setting["key"], dependency)
  lane = sc.effective_values(CATALOG, {**values, "steering.lane_change_mode": 2}, {**_all_met(), "blindSpotMonitor": sc.UNSUPPORTED})
  assert lane["steering.lane_change_mode"] == 1 and lane["steering.lane_change_one_touch_hold"] == 0  # kova_frontcell_1209
  blinker = sc.effective_values(CATALOG, {**values, "steering.lane_change_mode": 0, "steering.auto_blinker": 2}, _all_met())
  assert blinker["steering.auto_blinker"] == 1
  # the car code gives the same for the ones it judges itself: no automatic lane change without the blind-spot monitor
  from opendbc.car.structs import car
  from openpilot.kovapilot.lateral.auto_lane_change import AutoLaneChange
  alc = AutoLaneChange(car.CarParams.new_message(brand="toyota"), mode=2)
  assert not alc.enabled  # mode 2 runs as the nudge (1) there
  # stock HDA on all roads with the sync on: the road class flag is the same whatever the setting (card.py)
  from openpilot.kovapilot.tests.test_stock_hda_road_setting import _cp
  from openpilot.kovapilot.vehicle.stock_hda_road import apply_stock_hda_road, keep_camera_hda_road
  from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync
  flags = []
  for road in (False, True):
    cp = _cp()
    apply_stock_hda_sync(cp, True)
    apply_stock_hda_road(cp, road or keep_camera_hda_road(cp))
    flags.append(int(cp.alternativeExperience))
  assert flags[0] == flags[1]


# ---- T8 the vehicle features screen and the settings say the same --------------------------------------------------
def test_t8_vehicle_features_and_settings_take_the_same_judgement():
  import asyncio
  from aiohttp.test_utils import TestClient, TestServer
  from openpilot.kovapilot.gateway.app import create_app
  from openpilot.kovapilot.gateway.native_longitudinal import vehicle_dependency_conditions
  from openpilot.kovapilot.gateway.vehicle_info import supported_features
  from openpilot.kovapilot.tests.test_gateway_apply_states import VehicleParams, car_params
  from openpilot.kovapilot.tests.test_native_longitudinal_ioniq9 import _ioniq9_car_params
  from opendbc.car.toyota.interface import CarInterface

  cars = {"canfd": car_params(long=True), "stock": car_params(long=False), "no spas": car_params(spas=False, long=True),
          "ioniq9": _ioniq9_car_params(False), "ioniq9 long": _ioniq9_car_params(True),
          "toyota": CarInterface.get_non_essential_params("TOYOTA_COROLLA_TSS2").to_bytes(), "unknown": None}
  for name, raw in cars.items():
    vehicle = VehicleParams(raw)
    app = create_app(KovaParamsStore(Backend({})), lambda: True, car_params=lambda raw=raw: raw,
                     dependency_conditions=lambda vehicle=vehicle: vehicle_dependency_conditions(vehicle))

    async def get(app=app):
      async with TestClient(TestServer(app)) as client:
        return {s["key"]: s for s in (await (await client.get("/v1/kova-params")).json())["settings"]}

    settings = asyncio.run(get())
    features = {f["id"]: f for f in supported_features(VehicleParams(raw), raw)}
    for key, feature in features.items():
      if key not in settings or key in ("cruise.curve_slowdown", "cruise.nav_turn_slowdown"):
        continue  # the curve slowdowns: plannerd reports what it supports, the vehicle info cannot know that
      setting = settings[key]
      assert (feature["state"] == "unsupported") == (setting["visibility"] == "unsupported"), (name, key)
      if setting["visibility"] == "unsupported":
        assert feature["guide"] == setting["guide"], (name, key)
      assert setting["visibility"] in ("shown", "conditionHidden", "unsupported") and "hidden" not in setting
      if setting.get("applyStatus") == "unsupported":
        assert setting["visibility"] == "unsupported", (name, key)


# ---- T9 the written description matches the definition -------------------------------------------------------------
def test_t9_kova_params_md_has_every_setting_and_no_retired_key_as_current():
  text = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8")
  for setting in SETTINGS:
    assert f"`{setting['key']}`" in text, setting["key"]
  for old in RETIRED_KEYS:
    lines = text.splitlines()
    for i, line in enumerate(lines):
      if f"`{old}`" in line:
        near = (lines[i - 1] if i else "") + line
        assert any(word in near for word in ("retire", "rename", "replace", "remove", "old", "former", "carried over",
                                             "옛", "내린")), line
  lane = BY_KEY["steering.lane_change_mode"]
  # the blind-spot clear time the description shows is the code's (2.0 s with and without radar)
  # kova_bsmlcfix_1204 3 A (janpoo 2026-12-04 20:48): BLINDSPOT_CLEAR_TIME 3.0 s (the description and the code)
  assert "blind-spot monitor on that side has been clear for 3 s" in lane["description"]["en"]
  assert "후측방 경고(BSM)가 3초 동안 없고" in lane["description"]["ko"]
  assert "clear for 1 s" not in lane["description"]["en"] and "1초(레이더" not in lane["description"]["ko"]
  from openpilot.kovapilot.lateral.auto_lane_change import BLINDSPOT_CLEAR_TIME, BLINDSPOT_CLEAR_TIME_NO_RADAR
  assert BLINDSPOT_CLEAR_TIME == BLINDSPOT_CLEAR_TIME_NO_RADAR == 3.0


# ---- T10 a renamed key moves its saved value ------------------------------------------------------------------------
@pytest.mark.parametrize("old,target", list(RENAMED_KEYS.items()))
def test_t10_renamed_keys_move_their_values(old, target):
  new, mapping = target
  assert new in BY_KEY and old not in BY_KEY and old in RETIRED_KEYS
  for value, moved in mapping.items():
    store = KovaParamsStore(Backend({old: value}))
    assert store.values()[new] == moved
