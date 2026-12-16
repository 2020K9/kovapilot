"""KovaLink's '선택값: … · <text>' for every setting, from the gateway document (kova_settingsapply_1203 D: janpoo 2026-12-03
22:11, 22:27 "tell supported from unsupported, then on/off and the chosen value; no CPU for states", 22:36 the automatic
cruise the same way)."""
import asyncio
import inspect
from copy import deepcopy

from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsStore, kova_params_settings, load_bundled_catalog
from openpilot.kovapilot.gateway import runtime_states
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.native_longitudinal import NativeLongitudinal, vehicle_capability, vehicle_dependency_conditions
from openpilot.kovapilot.tests.kovalink_text import NOT_CONFIRMED, RUNNING, link_activity, link_badge, setting_is_running
from openpilot.kovapilot.tests.test_gateway_apply_states import VehicleParams, car_params

BLINKER = "steering.auto_blinker"
ALWAYS_ON = "steering.always_on"
AUTO_CRUISE = "engagement.auto_cruise"
NEXT_START = "저장됨 · 다음 시동부터 적용"


class MemoryBackend:
  def __init__(self, values=None):
    self.value = {"schemaVersion": 1, "revision": 1, "values": dict(values or {})}

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    self.value = deepcopy(value)


class _Params(VehicleParams):
  def put_bool(self, key, value, block=False):
    self.values[key] = value


def document(*, onroad=True, raw=None, values=None, longitudinal_saved=False):
  vehicle = _Params(raw)
  vehicle.values["AlphaLongitudinalEnabled"] = longitudinal_saved
  app = create_app(KovaParamsStore(MemoryBackend(values)), lambda: not onroad, parked_provider=lambda: False,
                   car_params=lambda: vehicle.values["CarParams"],
                   dependency_conditions=lambda: vehicle_dependency_conditions(vehicle),
                   native_longitudinal=NativeLongitudinal(vehicle, lambda: vehicle_capability(vehicle), lambda: False))

  async def get():
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/kova-params")
      assert response.status == 200
      return {item["key"]: item for item in (await response.json())["settings"]}

  return asyncio.run(get())


def texts(items) -> dict[str, str]:
  return {key: link_activity(item) for key, item in items.items()}


def test_one_titled_row_for_every_setting():
  items = document(raw=car_params(long=True, pedal_resume=True, blinker_flag=True, always_on=True))
  # kova_settingsfix_1204: the KovaParams settings and openpilot longitudinal (this app has no automatic update switch)
  catalog = {setting["key"] for setting in kova_params_settings(load_bundled_catalog())} | {"cruise.openpilot_longitudinal"}
  assert catalog <= set(items)
  for key, item in items.items():
    rows = item["runtimeStates"]
    assert len(rows) == 1 and rows[0]["title"]["ko"] and rows[0]["title"]["en"], key
  # the automatic cruise too: one row, no live steering and cruise rows (janpoo 22:36)
  assert items[AUTO_CRUISE]["runtimeStates"][0]["title"] == {"ko": "자동 크루즈", "en": "Automatic cruise"}


def test_supported_on_and_applied_is_running():
  items = document(raw=car_params(long=True, pedal_resume=True, blinker_flag=True, always_on=True),
                   values={ALWAYS_ON: 1, BLINKER: 2, AUTO_CRUISE: 1, "steering.lane_centering": 1})
  for key in (ALWAYS_ON, BLINKER, AUTO_CRUISE, "steering.lane_centering", "display.onroad_screen_mode"):
    assert items[key]["runtimeStates"][0]["state"] == "active", key
    assert setting_is_running(items[key]) and link_activity(items[key]) == RUNNING, key


def test_off_is_off():
  items = document(raw=car_params(long=True, pedal_resume=False, blinker_flag=False),
                   values={ALWAYS_ON: 0, BLINKER: 0, AUTO_CRUISE: 0, "steering.lane_centering": 0, "power.auto_power_off_minutes": 0})
  for key in (ALWAYS_ON, BLINKER, AUTO_CRUISE, "steering.lane_centering", "power.auto_power_off_minutes"):
    assert link_activity(items[key]) == "꺼짐", key
  # a dependency this car does not have wins over off (the lane camera needs the blind spot monitor; kova_settingsfix_1204:
  # the lane change itself is shown on every car and only its 'Automatic' needs it)
  assert items["steering.lane_change_one_touch_hold"]["dependencies"][0]["state"] == "unsupported"  # kova_frontcell_1209
  assert link_activity(items["steering.lane_change_one_touch_hold"]) == "미지원"  # kova_frontcell_1209: BSM first, as the camera
  assert [option["value"] for option in items["steering.lane_change_mode"]["hiddenOptions"]] == [2]


def test_next_start_is_waiting_with_the_badge():
  items = document(raw=car_params(long=True, pedal_resume=False, blinker_flag=False, always_on=False),
                   values={ALWAYS_ON: 1, BLINKER: 2, AUTO_CRUISE: 1})
  for key in (ALWAYS_ON, BLINKER, AUTO_CRUISE):
    assert items[key]["applyState"] == "pendingRestart", key
    assert link_activity(items[key]) == "대기" and link_badge(items[key]) == NEXT_START, key


def test_unsupported_on_this_car():
  # no SPAS turn signal on this car, no stock cruise speed owner with openpilot longitudinal
  items = document(raw=car_params(spas=False, long=True), values={BLINKER: 2, "cruise.accelerator_sync_stock_shadow": 1})
  assert link_activity(items[BLINKER]) == "미지원"
  assert link_activity(items["cruise.accelerator_sync_stock_shadow"]) == "미지원"
  # a session flag this car cannot take (kova_dmfix_1208: the automatic turn signal, no SPAS on the test car): unsupported, not '작동 중'
  assert items[BLINKER]["applyStatus"] == "unsupported"
  assert link_activity(items[BLINKER]) == "미지원"


def test_offroad_is_waiting_for_the_start():
  items = document(onroad=False, raw=car_params(long=True, pedal_resume=True, blinker_flag=True, always_on=True),
                   values={ALWAYS_ON: 1, BLINKER: 2, AUTO_CRUISE: 1})
  for key in (ALWAYS_ON, BLINKER, AUTO_CRUISE):
    assert items[key]["applyState"] == "awaitingStart" and link_activity(items[key]) == "대기", key


def test_no_setting_shows_not_confirmed():
  # every case the gateway can be in: onroad, offroad, nothing known yet, all off, all on, for the next start
  # (kova_settingsfix_1204: the KovaParams values only, the settings with a storage of their own are not in the store)
  every_on = {setting["key"]: (setting["options"][-1] if setting.get("options") else setting["defaultValue"])
              for setting in kova_params_settings(load_bundled_catalog())}
  every_off = {setting["key"]: (setting["options"][0] if setting.get("options") else setting["defaultValue"])
               for setting in kova_params_settings(load_bundled_catalog())}
  cars = {
    "all flags": car_params(long=True, pedal_resume=True, blinker_flag=True, always_on=True),
    "no flags": car_params(long=True),
    "stock longitudinal": car_params(long=False),
    "no turn signal output": car_params(spas=False, long=True),
    "unknown": None,
  }
  counted = 0
  for name, raw in cars.items():
    for onroad in (True, False):
      for values in (every_on, every_off, {}):
        for longitudinal_saved in (False, True):
          items = document(onroad=onroad, raw=raw, values=values, longitudinal_saved=longitudinal_saved)
          shown = texts(items)
          counted += len(shown)
          assert NOT_CONFIRMED not in shown.values(), (name, onroad, {k: v for k, v in shown.items() if v == NOT_CONFIRMED})
          # 'active' only where KovaLink shows 작동 중
          for key, item in items.items():
            assert (item["runtimeStates"][0]["state"] == "active") == setting_is_running(item), (name, key)
  assert counted >= 5 * 2 * 3 * 2 * 20


def test_nothing_new_is_read_for_the_display(monkeypatch):
  # no new subscription (telemetry.py SubMaster list as before) and no automatic cruise status file read
  from openpilot.kovapilot.config import auto_engage_settings
  from openpilot.kovapilot.gateway import telemetry

  source = inspect.getsource(telemetry.CerealTelemetry.__init__)
  services = '"carState", "carControl", "selfdriveState", "modelV2", "managerState", "kovaNavigation",'
  assert f"SubMaster([{services}" in source and '"radarTracks", "radarState",' in source
  # kova_up10_1215 5부 B: + our three messages sent with selfdriveState, modelV2 and longitudinalPlan (their fields were in them)
  assert '"kovaSelfdriveState", "kovaModelMeta", "kovaLongitudinalPlan"])' in source
  assert source.count('"') == 2 * 12  # the twelve services above and no more

  def forbidden(*args, **kwargs):
    raise AssertionError("read for the display")

  monkeypatch.setattr(auto_engage_settings, "read_auto_engage_status", forbidden)
  monkeypatch.setattr(auto_engage_settings, "applied_auto_engage", forbidden)
  items = document(raw=car_params(long=True, pedal_resume=True), values={AUTO_CRUISE: 1})
  assert items[AUTO_CRUISE]["applyState"] == "applied"
  assert "applied_auto_engage_provider" not in inspect.signature(create_app).parameters


def test_row_rule_in_order():
  base = {"key": "steering.lane_centering", "type": "enum", "control": "switch", "options": [0, 1], "value": 1,
          "availability": "available", "dependencies": []}
  assert runtime_states.row_state(base) == "active"
  assert runtime_states.row_state({**base, "availability": "unsupported"}) == "unsupported"
  assert runtime_states.row_state({**base, "value": 0}) == "off"
  assert runtime_states.row_state({**base, "applyState": "applying"}) == "waiting"
  dependency = {"condition": "x", "title": {"ko": "x", "en": "x"}}
  assert runtime_states.row_state({**base, "dependencies": [{**dependency, "state": "unmet"}]}) == "waiting"
  assert runtime_states.row_state({**base, "dependencies": [{**dependency, "state": "unsupported"}]}) == "unsupported"
  assert runtime_states.row_state({**base, "dependencies": [{**dependency, "state": "met"}]}) == "active"
  # pendingConsumer of the catalog, confirmed by the planner (applyStatus available): available
  curve = {**base, "key": "cruise.curve_slowdown", "availability": "pendingConsumer", "applyStatus": "available",
           "applyState": "applied", "appliedValue": 1}
  runtime_states.add_runtime_states([curve])
  assert curve["availability"] == "available" and curve["runtimeStates"][0]["state"] == "active"
