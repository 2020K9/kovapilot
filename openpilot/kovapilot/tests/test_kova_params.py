from copy import deepcopy

import pytest

from openpilot.kovapilot.config import cruise_sync_settings
from openpilot.kovapilot.config.kova_params import (
  AUTO_CRUISE_KEY,
  BRIGHTNESS_MODE_KEY,
  CRUISE_SYNC_KEY,
  CRUISE_SYNC_SHADOW_KEY,
  CURVE_SLOWDOWN_KEY,
  KOVA_PARAMS_KEY,
  KovaParamsApplyPolicyError,
  KovaParamsRevisionConflict,
  KovaParamsStore,
  KovaParamsValidationError,
  kova_params_settings,
  load_bundled_catalog,
)


class MemoryBackend:
  def __init__(self, value=None):
    self.value = deepcopy(value)
    self.put_calls = []

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY
    self.value = deepcopy(value)
    self.put_calls.append((key, deepcopy(value), block))


def test_bundled_catalog_defines_safe_always_steering_sample():
  catalog = load_bundled_catalog()
  setting = next(item for item in catalog["settings"] if item["key"] == "steering.always_on")

  assert catalog["defaultLocale"] == "ko"
  assert set(catalog["locales"]) == {"ko", "en"}
  assert setting["title"] == {"ko": "항시 조향", "en": "Always-on steering"}
  assert setting["defaultValue"] == 0
  assert setting["risk"] == "control"
  assert setting["applyPolicy"] == "restart"
  assert setting["savePolicy"] == "anytime"
  assert setting["availability"] == "available"


def test_document_merges_defaults_without_writing_storage():
  backend = MemoryBackend()
  document = KovaParamsStore(backend).document()

  assert document["revision"] == 0
  assert document["settings"][0]["value"] == 0
  assert document["settings"][0]["applyStatus"] == "available"
  assert backend.put_calls == []


def test_storage_initialization_saves_legacy_values_as_numbers_once():
  legacy = {
    "steering.always_on": True,
    CRUISE_SYNC_KEY: False,
    CRUISE_SYNC_SHADOW_KEY: True,
    CURVE_SLOWDOWN_KEY: True,
    BRIGHTNESS_MODE_KEY: "auto_dark",
    "navigation.speed_camera_profile": 2,
    "display.onroad_brightness_fixed": 75,
  }
  backend = MemoryBackend({"schemaVersion": 1, "revision": 4, "values": legacy})
  store = KovaParamsStore(backend)

  with pytest.raises(KovaParamsValidationError):
    store.values()
  assert backend.put_calls == []

  store.initialize_storage()
  values = {
    "steering.always_on": 1, CRUISE_SYNC_KEY: 0, CRUISE_SYNC_SHADOW_KEY: 1, CURVE_SLOWDOWN_KEY: 1,
    AUTO_CRUISE_KEY: 0, "steering.lane_change_mode": 1,  # kova_paramstree2_1208: the stock MAIN/LFA sync and HDA road class retired
    "steering.stock_hands_off_clear": 1, "steering.lane_centering": 0, "steering.auto_blinker": 0,
    BRIGHTNESS_MODE_KEY: 1, "navigation.speed_camera_profile": 2, "display.onroad_brightness_fixed": 75,
    "power.auto_power_off_minutes": 1440, "display.onroad_screen_mode": 0,
    # New keys: the speed bump profile starts from the saved camera profile it used to follow.
    "navigation.speed_bump_profile": 2, "cruise.nav_turn_slowdown": 0, "cruise.lane_change_speed": 1,
    "navigation.road_speed_limit_lower": 0,  # kova_limitsync_1203, default off
    # kova_frontcell_1209: steering.lane_camera_nav_edge (kova_laneguardfix_1203) retired (the lane line camera removed)
    "steering.lane_centering_low": 1,  # kova_lclowflag_1205: new key, default 1 (on)
    "steering.lane_change_one_touch_hold": 0,  # kova_lcfix_1206: new key, default 0 (off)
    # kova_paramstree_1208: the road speed limit profile retired (not kept), the labs switch new (default 0)
    # kova_paramstree2_1208 (B): steering.stock_lfa_green (kova_lfagreen3_1208) retired (always on, no setting)
    "labs.enabled": 0,
    "engagement.lane_departure_haptic": 0,  # kova_ldwvib_1209: new key, default 0 (off)
    "steering.lane_change_one_touch_tap_off": 0,  # kova_adrvhold2_1209: new key, default 0 (off)
    "navigation.mobile_camera_slowdown": 0,  # kova_mobilecam_1215: new key, default 0 (off)
    "labs.small_model_first": 0,  # KOVA kova_smallfirst_1217: new key, default 0 (off)
  }
  assert backend.value == {"schemaVersion": 1, "revision": 4, "values": values}
  assert all(type(value) is int for value in backend.value["values"].values())
  assert store.values() == values
  store.initialize_storage()
  assert len(backend.put_calls) == 1
  assert backend.put_calls[0][2] is True

  saved = store.update("display.onroad_brightness_fixed", 80, 4, is_offroad=False)
  assert saved["revision"] == 5
  assert all(type(setting["defaultValue"]) is int and type(setting["value"]) is int for setting in saved["settings"])
  assert backend.value["values"] == values | {"display.onroad_brightness_fixed": 80}
  assert all(type(value) is int for value in backend.value["values"].values())


def test_storage_initialization_saves_numeric_defaults_for_a_fresh_install():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.initialize_storage()
  assert backend.value == {"schemaVersion": 1, "revision": 0, "values": store.values()}
  assert all(type(value) is int for value in backend.value["values"].values())


def test_applied_cruise_report_matches_only_the_running_card(tmp_path, monkeypatch):
  monkeypatch.setattr(cruise_sync_settings, "_applied_path", lambda: tmp_path / "cruise.json")
  monkeypatch.setattr(cruise_sync_settings.os, "getpid", lambda: 1234)
  assert cruise_sync_settings.applied_cruise_sync(1234) is None
  cruise_sync_settings.publish_applied_cruise_sync(False)
  assert cruise_sync_settings.applied_cruise_sync(None) is None
  assert cruise_sync_settings.applied_cruise_sync(1235) is None
  value = cruise_sync_settings.applied_cruise_sync(1234)
  assert type(value) is int and value == 0
  monkeypatch.setattr(cruise_sync_settings.os, "getpid", lambda: 1235)
  cruise_sync_settings.publish_applied_cruise_sync(True)
  assert cruise_sync_settings.applied_cruise_sync(1234) is None
  value = cruise_sync_settings.applied_cruise_sync(1235)
  assert type(value) is int and value == 1


def test_offroad_update_is_revisioned_and_persisted_synchronously():
  backend = MemoryBackend()
  document = KovaParamsStore(backend).update("steering.always_on", 1, 0, is_offroad=True)

  assert document["revision"] == 1
  assert document["settings"][0]["value"] == 1
  assert document["settings"][0]["applyStatus"] == "available"
  assert backend.value == {
    "schemaVersion": 1,
    "revision": 1,
    "values": {
      "steering.always_on": 1, "display.onroad_brightness_mode": 0, "display.onroad_brightness_fixed": 100,
      "display.onroad_screen_mode": 0,
      "navigation.speed_camera_profile": 0,
      CRUISE_SYNC_KEY: 0, CRUISE_SYNC_SHADOW_KEY: 0,
      CURVE_SLOWDOWN_KEY: 0,
      AUTO_CRUISE_KEY: 0, "steering.lane_change_mode": 1,  # kova_paramstree2_1208: the stock MAIN/LFA sync and HDA road class retired
    "steering.stock_hands_off_clear": 1, "steering.lane_centering": 0, "steering.auto_blinker": 0,
      "power.auto_power_off_minutes": 1440,
      "navigation.speed_bump_profile": 0, "cruise.nav_turn_slowdown": 0, "cruise.lane_change_speed": 1,
      "navigation.road_speed_limit_lower": 0,
      # kova_frontcell_1209: steering.lane_camera_nav_edge (kova_laneguardfix_1203) retired (the lane line camera removed)
      "steering.lane_centering_low": 1,  # kova_lclowflag_1205: new key, default 1 (on)
      "steering.lane_change_one_touch_hold": 0,  # kova_lcfix_1206: new key, default 0 (off)
      "labs.enabled": 0,  # kova_paramstree_1208: new key, default 0 (off); the road speed limit profile retired
      "engagement.lane_departure_haptic": 0,  # kova_ldwvib_1209: new key, default 0 (off)
      "steering.lane_change_one_touch_tap_off": 0,  # kova_adrvhold2_1209: new key, default 0 (off)
      "navigation.mobile_camera_slowdown": 0,  # kova_mobilecam_1215: new key, default 0 (off)
      "labs.small_model_first": 0,  # KOVA kova_smallfirst_1217: new key, default 0 (off)
      # kova_paramstree2_1208 (B): steering.stock_lfa_green (kova_lfagreen3_1208) retired (always on, no setting)
    },
  }
  assert backend.put_calls[0][2] is True


def test_onroad_update_is_rejected_without_write():
  backend = MemoryBackend()
  catalog = load_bundled_catalog()
  sample = next(s for s in catalog["settings"] if s["key"] == "steering.always_on")
  sample.pop("savePolicy")
  sample["applyPolicy"] = "offroad"

  with pytest.raises(KovaParamsApplyPolicyError, match="offroad"):
    KovaParamsStore(backend, catalog).update("steering.always_on", 1, 0, is_offroad=False)

  assert backend.put_calls == []


def test_stale_revision_is_rejected_without_second_write():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.update("steering.always_on", 1, 0, is_offroad=True)

  with pytest.raises(KovaParamsRevisionConflict, match="current 1"):
    store.update("steering.always_on", 0, 0, is_offroad=True)

  assert len(backend.put_calls) == 1


@pytest.mark.parametrize("value", [True, 2, 1.0, "true", None, {}])
def test_wrong_value_type_is_rejected(value):
  with pytest.raises(KovaParamsValidationError, match="expected enum"):
    KovaParamsStore(MemoryBackend()).update("steering.always_on", value, 0, is_offroad=True)


def test_unknown_setting_is_rejected():
  with pytest.raises(KovaParamsValidationError, match="unknown setting"):
    KovaParamsStore(MemoryBackend()).update("steering.unknown", True, 0, is_offroad=True)


def test_corrupt_stored_state_fails_closed_without_overwrite():
  backend = MemoryBackend({"schemaVersion": 1, "revision": 0, "values": {"removed.setting": True}})

  with pytest.raises(KovaParamsValidationError, match="invalid revision or value set"):
    KovaParamsStore(backend).document()

  with pytest.raises(KovaParamsValidationError, match="invalid revision or value set"):
    KovaParamsStore(backend).initialize_storage()

  assert backend.put_calls == []


def test_new_catalog_setting_uses_default_without_eager_storage_write():
  backend = MemoryBackend({"schemaVersion": 1, "revision": 4, "values": {}})

  document = KovaParamsStore(backend).document()

  assert document["revision"] == 4
  assert document["settings"][0]["value"] == 0
  assert backend.put_calls == []


@pytest.mark.parametrize("old,new", [(0, 1), (1, 2), (False, 1), (True, 2), (None, 1)])
def test_lane_change_setting_moves_to_three_modes(old, new):
  # steering.auto_lane_change 0 (nudge) / 1 (automatic) became steering.lane_change_mode 1 / 2; no saved value: 1
  saved = {} if old is None else {"steering.auto_lane_change": old}
  backend = MemoryBackend({"schemaVersion": 1, "revision": 3, "values": saved})
  store = KovaParamsStore(backend)
  assert store.values()["steering.lane_change_mode"] == new
  store.initialize_storage()
  assert backend.value["revision"] == 3 and backend.value["values"]["steering.lane_change_mode"] == new
  assert "steering.auto_lane_change" not in backend.value["values"]
  store.update("steering.lane_change_mode", 0, 3, is_offroad=True)
  assert KovaParamsStore(backend).values()["steering.lane_change_mode"] == 0


def test_saved_lane_change_mode_wins_over_the_old_key():
  backend = MemoryBackend({"schemaVersion": 1, "revision": 1,
                           "values": {"steering.auto_lane_change": 1, "steering.lane_change_mode": 0}})
  assert KovaParamsStore(backend).values()["steering.lane_change_mode"] == 0


# janpoo 11/30 07:05 "기존 값은 없애야되", "kova params에 불필요한 값이 쌓이길 원하지 않아": the old automatic engagement value is
# dropped, not moved to engagement.auto_cruise (set it again), and the stored KovaParams keeps only the catalog keys.
@pytest.mark.parametrize("old", [0, 1, False, True])
def test_old_auto_engage_is_dropped_not_moved(old):
  backend = MemoryBackend({"schemaVersion": 1, "revision": 31, "values": {"engagement.auto_engage": old}})
  store = KovaParamsStore(backend)
  assert store.values()[AUTO_CRUISE_KEY] == 0
  store.initialize_storage()
  assert backend.value["revision"] == 31
  assert "engagement.auto_engage" not in backend.value["values"]
  assert backend.value["values"][AUTO_CRUISE_KEY] == 0


def test_saved_auto_cruise_stays_and_old_key_is_dropped():
  backend = MemoryBackend({"schemaVersion": 1, "revision": 32,
                           "values": {"engagement.auto_engage": 0, AUTO_CRUISE_KEY: 1}})
  store = KovaParamsStore(backend)
  store.initialize_storage()
  assert backend.value["values"][AUTO_CRUISE_KEY] == 1
  assert "engagement.auto_engage" not in backend.value["values"]


def test_stored_values_keep_only_catalog_keys():
  # every retired key is dropped on the first start, nothing else is added, and a second start writes nothing
  # (kova_settingsfix_1204: the KovaParams values are the settings without a storage of their own)
  catalog_keys = {setting["key"] for setting in kova_params_settings(load_bundled_catalog())}
  retired = {"cruise.lead_restart_response": 3, "engagement.auto_engage": 1, "steering.auto_lane_change": 1}
  backend = MemoryBackend({"schemaVersion": 1, "revision": 31, "values": retired})
  KovaParamsStore(backend).initialize_storage()
  assert set(backend.value["values"]) == catalog_keys
  writes = len(backend.put_calls)
  KovaParamsStore(backend).initialize_storage()
  assert len(backend.put_calls) == writes
  assert set(backend.value["values"]) == catalog_keys


@pytest.mark.parametrize("old_value", [0, 1])
def test_removed_trailer_toggle_does_not_invalidate_saved_settings(old_value):
  backend = MemoryBackend({"schemaVersion": 1, "revision": 4, "values": {
    "steering.trailer_mode": old_value, "steering.lane_change_mode": 2,
  }})
  store = KovaParamsStore(backend)
  assert "steering.trailer_mode" not in store.values()
  store.initialize_storage()
  assert "steering.trailer_mode" not in backend.value["values"]
  assert backend.value["values"]["steering.lane_change_mode"] == 2
  assert backend.value["revision"] == 4


def test_janpoo_comma_settings_need_no_write():
  # janpoo comma /data/params/d/KovaParams read 2026-11-30 07:09 (revision 31, the 18 catalog keys, no old key)
  values = {"steering.always_on": 1, "steering.stock_hda_sync": 1, "steering.stock_hda_road_override": 0,
            "steering.stock_hands_off_clear": 1, "steering.lane_change_mode": 2, "navigation.speed_camera_profile": 1,
            "navigation.road_speed_limit_profile": 0, "navigation.speed_bump_profile": 1, "steering.auto_blinker": 0,
            "display.onroad_brightness_mode": 0, "display.onroad_brightness_fixed": 95, "cruise.accelerator_sync": 1,
            "cruise.curve_slowdown": 1, "cruise.nav_turn_slowdown": 0, "cruise.accelerator_sync_stock_shadow": 1,
            "power.auto_power_off_minutes": 1440, "engagement.auto_cruise": 0, "cruise.lane_change_speed": 1}
  # kova_lanemode2_1202 added steering.lane_centering, kova_clockimpl_1203 display.onroad_screen_mode, kova_limitsync_1203
  # navigation.road_speed_limit_sync (kova_limitlower_1208: now navigation.road_speed_limit_lower), kova_laneguardfix_1203
  # steering.lane_camera_nav_edge (all default 0): that comma's
  # store gets these keys once, nothing else
  # kova_lclowflag_1205 added steering.lane_centering_low (default 1), kova_lcfix_1206 steering.lane_change_one_touch_hold (0)
  # kova_paramstree_1208 added labs.enabled (0) and retired navigation.road_speed_limit_profile: the saved 0 is dropped in the
  # same one write
  new_keys = {"steering.lane_centering", "display.onroad_screen_mode", "navigation.road_speed_limit_lower",
              "steering.lane_centering_low", "steering.lane_change_one_touch_hold",  # kova_frontcell_1209: - lane camera
              "labs.enabled",  # kova_paramstree2_1208 (B): steering.stock_lfa_green (kova_lfagreen3_1208) retired
              "engagement.lane_departure_haptic",  # kova_ldwvib_1209: new key (0)
              "steering.lane_change_one_touch_tap_off",  # kova_adrvhold2_1209: new key (0); KOVA kova_adrvonly2_1210 '가': - 0x1EA switch
              "navigation.mobile_camera_slowdown",  # KOVA kova_mobilecam_1215: new key (0)
              "labs.small_model_first"}  # KOVA kova_smallfirst_1217: new key (0)
  # kova_paramstree2_1208: the stock MAIN/LFA sync and HDA road class retired too (always on): their saved values go in that write
  retired = {"navigation.road_speed_limit_profile", "steering.stock_hda_sync", "steering.stock_hda_road_override"}
  assert set(values) - retired | new_keys == {setting["key"] for setting in kova_params_settings(load_bundled_catalog())}
  backend = MemoryBackend({"schemaVersion": 1, "revision": 31, "values": dict(values)})
  KovaParamsStore(backend).initialize_storage()
  assert len(backend.put_calls) == 1
  kept = {key: value for key, value in values.items() if key not in retired}
  assert backend.value["values"] == {**kept, "steering.lane_centering": 0, "display.onroad_screen_mode": 0,
                                    "navigation.road_speed_limit_lower": 0,  # kova_frontcell_1209: - lane camera
                                    "steering.lane_centering_low": 1, "steering.lane_change_one_touch_hold": 0,
                                    "labs.enabled": 0,
                                    "engagement.lane_departure_haptic": 0,  # kova_ldwvib_1209: new key (0)
                                    "steering.lane_change_one_touch_tap_off": 0,  # kova_adrvhold2_1209: new key (0); KOVA kova_adrvonly2_1210 '가'
                                    "navigation.mobile_camera_slowdown": 0,  # KOVA kova_mobilecam_1215: new key (0)
                                    "labs.small_model_first": 0}  # KOVA kova_smallfirst_1217: new key (0)
  writes = len(backend.put_calls)
  KovaParamsStore(backend).initialize_storage()
  assert len(backend.put_calls) == writes
