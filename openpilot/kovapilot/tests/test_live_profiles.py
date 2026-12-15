"""Navigation profiles applied while driving (kova_settingsapply_1203 B, janpoo 2026-12-03 21:50)."""
import json
import time

from openpilot.common.params import Params
from openpilot.kovapilot.bridges import camera_runtime
from openpilot.kovapilot.bridges.camera_runtime import (BUMP_KIND, CAMERA_KIND, ROAD_LIMIT_KIND, LiveProfiles, profile_switches,
                                                      read_profiles)
from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend


def _store(tmp_path):
  params = Params(tmp_path.as_posix())
  store = KovaParamsStore(ParamsKovaParamsBackend(params))
  store.initialize_storage()
  return params, store


def _save(store, key, value):
  store.update(key, value, store.document()["revision"], is_offroad=False)


def test_profiles_read_again_only_when_the_saved_settings_changed(tmp_path, monkeypatch):
  params, store = _store(tmp_path)
  live = LiveProfiles(params, read_profiles(params), poll_ns=0)
  assert live.poll(1) is None and live.reads == 0  # unchanged: one stat, no read
  time.sleep(0.01)
  # kova_paramstree_1208: the road speed limit profile is retired - the sync 2 turns the road limit kind on, at the standard
  # level (2칸) the balanced profile 2 (no selfdriveState here)
  _save(store, "navigation.road_speed_limit_lower", 1)  # KOVA kova_limitlower_1208: the new key, on (the old 2)
  changed = live.poll(2)
  assert changed == {CAMERA_KIND: 0, BUMP_KIND: 0, ROAD_LIMIT_KIND: 2} and live.reads == 1
  assert live.poll(3) is None and live.reads == 1
  # another saved setting: read again, the profiles are the same
  time.sleep(0.01)
  _save(store, "display.onroad_screen_mode", 1)
  assert live.poll(4) is None and live.reads == 2


def test_poll_interval(tmp_path):
  params, store = _store(tmp_path)
  live = LiveProfiles(params, read_profiles(params))
  assert live.poll(0) is None
  time.sleep(0.01)
  _save(store, "navigation.speed_camera_profile", 1)
  assert live.poll(500_000_000) is None  # within the second
  assert live.poll(1_000_000_000) == {CAMERA_KIND: 1, BUMP_KIND: 0, ROAD_LIMIT_KIND: 0}


def test_a_kind_slowing_the_car_keeps_its_profile_until_the_point_is_finished():
  pending = {CAMERA_KIND: 3, ROAD_LIMIT_KIND: 0, BUMP_KIND: 2}
  caps = {CAMERA_KIND: 16.7, ROAD_LIMIT_KIND: None, BUMP_KIND: None}
  assert profile_switches(pending, caps) == {ROAD_LIMIT_KIND: 0, BUMP_KIND: 2}
  assert profile_switches({CAMERA_KIND: 3}, {CAMERA_KIND: None}) == {CAMERA_KIND: 3}


def test_catalog_says_the_profiles_apply_while_driving():
  catalog = json.loads(camera_runtime.__file__ and open(camera_runtime.__file__.replace("bridges/camera_runtime.py",
                                                                                   "config/kova_params.json")).read())
  for setting in catalog["settings"]:
    if setting["key"] in ("navigation.speed_camera_profile", "navigation.road_speed_limit_profile", "navigation.speed_bump_profile"):
      assert setting["applyPolicy"] == "immediate"
      assert "주행 중에도 바로 적용" in setting["description"]["ko"]
