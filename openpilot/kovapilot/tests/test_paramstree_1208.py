"""kova_paramstree_1208 (janpoo 2026-12-08 12:48:24 decisions 1 A, 2 A, 4 A, 5 A, 3 and 6, 13:01:07, 13:33:17 3-2 A, 3-3 A, 6-1 no
answer A, 13:43:51 'the LFA work first, no conflict'): the settings tree (driving assistance, steering, cruise, display, power,
software, labs; no navigation group), the road speed limit sync 2 following the driving personality (the road speed limit
profile retired) and the labs switch over the stock ACC sync diagnostics.
The stock MAIN/LFA sync, the stock HDA on all roads, the hands-off warning removal and their two car conditions were byte for
byte the definition of f562984aa (canonical JSON below) while the LFA work went on; kova_paramstree2_1208 (janpoo 12/08 13:33:17,
15:46:24) retired the first two and their condition (always on) and put the hands-off warning removal last (140), otherwise the same.
KOVA: 설정 나무·도로 제한 '올리고 내리기' = 주행 성향 칸(1칸 근접·2칸 균형·3·4칸 여유)·실험실 스위치. LFA 세 설정·차 조건 둘은 바탕과 같음.
"""
from copy import deepcopy
import hashlib
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.addon import plannerd as kova_plannerd  # kova_up10_1215 3부: plannerd's KOVA body moved there
import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.bridges import camera_runtime
from openpilot.kovapilot.bridges.camera_runtime import (BUMP_KIND, CAMERA_EVENT_SERVICE, CAMERA_KIND, ROAD_LIMIT_KIND, ROAD_LIMIT_SOURCE,
                                                      CameraRuntime, profile_switches, read_profiles, road_limit_switch)
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.cruise_sync_settings import read_cruise_sync_settings, read_labs_enabled
from openpilot.kovapilot.config.kova_params import (CRUISE_SYNC_KEY, CRUISE_SYNC_SHADOW_KEY, KOVA_PARAMS_KEY, LABS_ENABLED_KEY,
                                                   RETIRED_KEYS, ROAD_LIMIT_PROFILE_KEY, ROAD_LIMIT_SYNC_KEY, ROAD_LIMIT_SYNC_OLD_KEY, KovaParamsStore,
                                                   load_bundled_catalog)
from openpilot.kovapilot.config.personality_weights import ROAD_LIMIT_PROFILE, road_limit_profile
from openpilot.kovapilot.gateway import runtime_states
from openpilot.kovapilot.navigation import navcamd
from openpilot.kovapilot.navigation.camera_profile import RECOVERY_ACCEL_MPS2, STOCK_NAVI_DECEL_MPS2
from openpilot.kovapilot.navigation.road_limit import ROAD_LIMIT_KEY, RoadLimitTracker
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from tools.kovapilot import kova_params_import as imp

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)  # 1칸 2칸 3칸 4칸
CATALOG = load_bundled_catalog()
BY_KEY = {setting["key"]: setting for setting in CATALOG["settings"]}
SEC = 1_000_000_000

# ---- ① the tree --------------------------------------------------------------------------------------------------
GROUPS = [("engagement", 50, "주행 보조"), ("steering", 100, "조향"), ("cruise", 150, "크루즈"), ("display", 200, "화면"),
          ("power", 400, "전원"), ("software", 500, "소프트웨어"), ("labs", 900, "실험실")]
BUNDLES = {"navigation.speed_limits": ("cruise", 120, "내비 속도 제한"), "cruise.curve_slowdowns": ("cruise", 150, "커브 감속")}
# (key, order, bundleId, parent) of every group in order
TREE = {
  "engagement": [("cruise.openpilot_longitudinal", 100, None, None), ("steering.always_on", 110, None, None),
                 ("engagement.auto_cruise", 120, None, None),
                 ("engagement.lane_departure_haptic", 130, None, None)],  # kova_ldwvib_1209: new setting
  "steering": [("steering.lane_centering", 100, None, None), ("steering.lane_centering_low", 101, None, None),
               ("steering.lane_change_mode", 110, None, None),
               # kova_frontcell_1209: - ("steering.lane_camera_nav_edge", 111, ...) retired (the lane line camera removed)
               ("cruise.lane_change_speed", 112, None, "steering.lane_change_mode"),
               # KOVA kova_lcsub_1210: the one-touch hold under the lane change 2 right after the speed matching (was 121 under the turn signal)
               ("steering.lane_change_one_touch_hold", 113, None, "steering.lane_change_mode"), ("steering.auto_blinker", 120, None, None),
               ("steering.stock_hands_off_clear", 140, None, None)],  # kova_paramstree2_1208: last (the tree 140)
  "cruise": [("cruise.accelerator_sync", 100, None, None),
             ("navigation.speed_camera_profile", 120, "navigation.speed_limits", None),
             # KOVA kova_mobilecam_1215 (janpoo 12/15 09:31:09): the new switch right under the camera profile, the two after it one on
             ("navigation.mobile_camera_slowdown", 121, "navigation.speed_limits", None),
             ("navigation.road_speed_limit_lower", 122, "navigation.speed_limits", None),  # KOVA kova_limitlower_1208: the new key
             ("navigation.speed_bump_profile", 123, "navigation.speed_limits", None),
             ("cruise.curve_slowdown", 150, "cruise.curve_slowdowns", None), ("cruise.nav_turn_slowdown", 152, "cruise.curve_slowdowns", None)],
  "display": [("display.onroad_screen_mode", 90, None, None), ("display.onroad_brightness_mode", 100, None, None),
              ("display.onroad_brightness_fixed", 110, None, None)],
  "power": [("power.auto_power_off_minutes", 100, None, None)],
  "software": [("software.auto_update", 100, None, None)],
  "labs": [("labs.enabled", 100, None, None), ("cruise.accelerator_sync_stock_shadow", 101, None, "labs.enabled"),
           ("steering.lane_change_one_touch_tap_off", 102, None, "labs.enabled"),  # kova_adrvhold2_1209: new setting
           ("labs.small_model_first", 103, None, "labs.enabled")],  # KOVA kova_smallfirst_1217: new setting
}
# f562984aa kova_params.json, sha256 of json.dumps(definition, sort_keys=True, ensure_ascii=False, separators=(",", ":"))
# KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 글 1582694898291703839 'kovaweb A'): the hands-off warning removal
# now says when it takes effect (be60b9b96 [전달 ①]: applyTiming "reboot", janpoo 12/16 09:06 '재부팅 후 적용 즈시적용만 구분'):
# 70f7141ae490fa8b47ddab8ace82e8ed761892d2e82a2bc593a013cf5f5ed8ef -> dadd536ae9390f9cca867345ab57dfc7d2a1896519d1d1cafd93bd59ed61a042.
# Without that field it is the f562984aa hash byte for byte (worker 12/17 00:4x, move/out/pin_new.json).
# KOVA: 적용 시점 칸(be60b9b96)이 더해져 새 해시, 그 칸 빼면 f562984aa 해시 그대로.
LFA_SHA256 = {
  "steering.stock_hda_sync": "a450fe18e6195a39ba4be0b11efe6db4668e893b65c3060ac051ab7bac647f53",
  "steering.stock_hda_road_override": "3c1d861429eb4989a32d4db971e9458368ca7f826c969758c196060494e23f13",
  "steering.stock_hands_off_clear": "dadd536ae9390f9cca867345ab57dfc7d2a1896519d1d1cafd93bd59ed61a042",
  "stockHdaSyncCapable": "1c49da604e7d6b9e0276b5f9a9bbc2d2ad56309dc75c6046c1151388288979be",
  "handsOffClearCapable": "8ddbd4d9ffbeb16889658fa0632045229a078711712db9740884a240a1da25cf",
}


def _sha(obj) -> str:
  return hashlib.sha256(json.dumps(obj, sort_keys=True, ensure_ascii=False, separators=(",", ":")).encode()).hexdigest()


def test_1_the_tree_and_the_lfa_settings_as_they_were():
  groups = sorted(CATALOG["groups"], key=lambda group: group["order"])
  assert [(g["id"], g["order"], g["title"]["ko"]) for g in groups] == GROUPS
  assert "navigation" not in {g["id"] for g in groups}
  assert {b["id"]: (b["groupId"], b["order"], b["title"]["ko"]) for b in CATALOG["bundles"]} == BUNDLES
  for group, rows in TREE.items():
    got = sorted((s for s in CATALOG["settings"] if s["groupId"] == group), key=lambda s: s["order"])
    assert [(s["key"], s["order"], s.get("bundleId"), sc.parent_of(s)) for s in got] == rows, group
  # kova_paramstree2_1208: 27 with the LFA work (dc467b891 + steering.stock_lfa_green), 24 without the stock MAIN/LFA sync, HDA
  # road class and LFA green (retired, B). KOVA: LFA 일 새 설정 하나 더해 27, 맞추기·일반도로·LFA 켜기 은퇴로 24.
  # kova_ldwvib_1209: + engagement.lane_departure_haptic (25). KOVA kova_ldwvib_1209: 차선 이탈 진동 새 설정 하나 더해 25.
  # kova_frontcell_1209: - steering.lane_camera_nav_edge (24). KOVA kova_frontcell_1209: 차선 카메라 설정 은퇴로 24.
  # kova_adrvhold2_1209: + the two labs switches (26). KOVA kova_adrvhold2_1209: 실험실 스위치 둘 더해 26.
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): - the labs 0x1EA switch (25)
  # KOVA kova_mobilecam_1215: + navigation.mobile_camera_slowdown (26). KOVA: 이동식 카메라 감속 새 설정 하나 더해 26.
  # KOVA kova_smallfirst_1217: + labs.small_model_first (27). KOVA: 작은 모델 먼저 새 설정 하나 더해 27.
  assert sum(len(rows) for rows in TREE.values()) == len(CATALOG["settings"]) == 27
  # the new parents: the lane change speed under the lane change 1 or 2 (its conditions as before), the one-touch hold under the
  # automatic turn signal 2 (no value condition any more), the diagnostics under the labs switch (then its two conditions)
  speed = BY_KEY["cruise.lane_change_speed"]["dependencies"]
  assert [d.get("condition") for d in speed if "condition" in d] == ["openpilotLongitudinalApplied", "radarTracks"]
  assert [(d["setting"], d["in"]) for d in speed if "condition" not in d] == [("steering.lane_change_mode", [1, 2])]
  hold = BY_KEY["steering.lane_change_one_touch_hold"]
  assert "optionRequires" not in hold
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in hold["dependencies"]] == [
    "blindSpotMonitor", ("steering.lane_change_mode", 2), ("steering.auto_blinker", 2), "blinkerOutput", "adrvBlinkerHold"]  # KOVA kova_lcsub_1210
  shadow = BY_KEY[CRUISE_SYNC_SHADOW_KEY]["dependencies"]
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in shadow] == [
    (LABS_ENABLED_KEY, 1), "stockCruiseSpeedOwner", "acceleratorDisengagementOff"]
  labs = BY_KEY[LABS_ENABLED_KEY]
  assert (labs["control"], labs["options"], labs["defaultValue"], labs["offValue"], labs["statusTitle"]["ko"]) == ("switch", [0, 1], 0, 0, "실험실")
  assert ROAD_LIMIT_PROFILE_KEY not in BY_KEY and ROAD_LIMIT_PROFILE_KEY in RETIRED_KEYS
  # kova_paramstree2_1208: the stock MAIN/LFA sync, the stock HDA on all roads and stockHdaSyncCapable are retired (always on);
  # the hands-off warning removal and handsOffClearCapable are as f562984aa but for the place (107 -> 140)
  conditions = {condition["id"]: condition for condition in CATALOG["conditions"]}
  for key in ("steering.stock_hda_sync", "steering.stock_hda_road_override", "steering.stock_lfa_green"):  # B: LFA green too
    assert key not in BY_KEY and key in RETIRED_KEYS, key
  assert not {"stockHdaSyncCapable", "stockLfaGreenCapable"} & set(conditions)
  assert BY_KEY["steering.stock_hands_off_clear"]["order"] == 140
  assert _sha({**BY_KEY["steering.stock_hands_off_clear"], "order": 107}) == LFA_SHA256["steering.stock_hands_off_clear"]
  assert _sha(conditions["handsOffClearCapable"]) == LFA_SHA256["handsOffClearCapable"]


# ---- ② the level -> the road limit profile -----------------------------------------------------------------------
def test_2_the_level_gives_the_road_limit_profile():
  assert ROAD_LIMIT_PROFILE == {P.aggressive: 3, P.standard: 2, P.relaxed: 1, P.moreRelaxed: 1}  # 3-2 A: level 4 early
  assert [road_limit_profile(level) for level in LEVELS] == [3, 2, 1, 1]
  assert road_limit_profile(None) == 2  # no selfdriveState yet: standard
  # what the profile changes: the speed back up after a limit rises or ends; slowing down is 1.2 m/s^2 at most on every level
  assert [RECOVERY_ACCEL_MPS2[road_limit_profile(level)] for level in LEVELS] == [0.8, 0.55, 0.35, 0.35]
  assert STOCK_NAVI_DECEL_MPS2 == 1.2


# ---- ③ the sync 0 and 1: no road limit slowdown, 2: the level's profile ----------------------------------------------
# KOVA kova_limitlower_1208 (janpoo 12/08 20:16 '2. A'): the tests below save the old key (0, 1, 2) as an old comma has it; the
# store moves it (2 -> on, 1 and 0 -> off), so their expectations hold as they were. KOVA: 옛 키로 저장 — 옮겨져 결과 같음.
def kova(values) -> dict:
  return {KOVA_PARAMS_KEY: {"schemaVersion": 1, "revision": 0, "values": dict(values)}}


@pytest.mark.parametrize("sync", [0, 1, 2])
def test_3_the_road_limit_kind_follows_the_sync_and_the_level(sync):
  for level in (None, *LEVELS):
    profiles = read_profiles(kova({ROAD_LIMIT_SYNC_OLD_KEY: sync}), level)
    assert profiles == {CAMERA_KIND: 0, BUMP_KIND: 0, ROAD_LIMIT_KIND: road_limit_profile(level) if sync == 2 else 0}, level
  # a saved old profile is not read: the sync alone turns it on
  for old in (0, 1, 2, 3):
    assert read_profiles(kova({ROAD_LIMIT_SYNC_OLD_KEY: sync, ROAD_LIMIT_PROFILE_KEY: old}), P.relaxed)[ROAD_LIMIT_KIND] == (1 if sync == 2 else 0)


# ---- the plannerd main loop (as test_navcamd_profile_off.run_plannerd, the real read_profiles on the saved values) ----------
def run_plannerd(monkeypatch, folder, *, values, levels, busy_until=0, frames=8):
  """plannerd.main for `frames` model frames with these saved KovaParams values and the driving personality of each frame
  (levels[i] for frame i + 1, the last one after). Returns the profiles plannerd published after its start and after every
  frame, and the road limit runtimes it made (frame, profile, kwargs). The road limit runtime limits the speed while the frame
  is under busy_until (a point slowing the car now)."""
  from openpilot.selfdrive.controls import plannerd

  folder.mkdir(exist_ok=True)
  car_params_path = folder / "CarParams"
  car_params_path.write_bytes(car.CarParams.new_message(openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.5,
                                                        radarUnavailable=True, pcmCruise=True).to_bytes())
  plannerd_path = folder / "plannerd.json"
  monkeypatch.setattr(camera_runtime, "plannerd_profiles_path", lambda: plannerd_path, raising=False)
  saved = kova(values)

  class Params:
    def get(self, key, block=False):
      return car_params_path.read_bytes() if key == "CarParams" else deepcopy(saved.get(key))

    def get_bool(self, key):
      return False

    def get_param_path(self, key=""):
      return str(folder / key)

  class LiveProfiles:  # the saved settings do not change while it runs
    def __init__(self, params, profiles):
      pass

    def poll(self, now_ns):
      return None

  made = []

  class Runtime:
    def __init__(self, profile, **kwargs):
      self.kind, self.profile, self.kwargs = kwargs.get("kind"), profile, kwargs
      self.cap_decel_mps2, self.cap_recovery = None, False
      if self.kind == ROAD_LIMIT_KIND:
        made.append((inputs.frame, profile, kwargs))

    def update(self, event):
      pass

    def invalidate(self):
      pass

    def speed_cap(self, now_ns, ego_mps, cruise_mps):
      return 20.0 if self.kind == ROAD_LIMIT_KIND and inputs.frame < busy_until else None

  class Done(Exception):
    pass

  inputs = planner_inputs()
  inputs.frame = 0
  inputs.updated = {"modelV2": True}
  inputs.logMonoTime = {"modelV2": 0}
  seen = []

  def update():
    seen.append(json.loads(plannerd_path.read_text())["profiles"] if plannerd_path.exists() else None)
    inputs.frame += 1
    if inputs.frame > frames:
      raise Done
    inputs["selfdriveState"].personality = levels[min(inputs.frame - 1, len(levels) - 1)]
    inputs.logMonoTime["modelV2"] = inputs.frame * 50_000_000

  inputs.update = update
  monkeypatch.setattr(plannerd, "Params", Params)
  monkeypatch.setattr(plannerd, "config_realtime_process", Mock())
  monkeypatch.setattr(kova_plannerd, "LiveProfiles", LiveProfiles)
  monkeypatch.setattr(kova_plannerd, "CameraRuntime", Runtime)
  monkeypatch.setattr(plannerd, "LaneDepartureWarning", lambda: SimpleNamespace(update=Mock(), left=False, right=False))
  monkeypatch.setattr(plannerd, "LongitudinalPlanner", lambda CP: SimpleNamespace(update=Mock(), publish=Mock()))
  monkeypatch.setattr(kova_plannerd, "CurveSlowdownPreference", lambda *args: SimpleNamespace(poll=lambda *a, **k: None))
  monkeypatch.setattr(kova_plannerd, "publish_applied_curve_slowdown", Mock())
  monkeypatch.setattr(plannerd.messaging, "SubMaster", lambda *args, **kwargs: inputs)
  monkeypatch.setattr(plannerd.messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(send=Mock()))
  monkeypatch.setattr(plannerd.messaging, "sub_sock", lambda *args, **kwargs: object())
  monkeypatch.setattr(plannerd.messaging, "recv_one_or_none", lambda sock: None)
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: inputs.frame * 50_000_000)
  with pytest.raises(Done):
    plannerd.main()
  return [None if s is None else s[ROAD_LIMIT_KIND] for s in seen], made


@pytest.mark.parametrize("sync", [0, 1, 2])
@pytest.mark.parametrize("level", list(LEVELS))
def test_3_plannerd_runs_the_road_limit_only_with_the_sync_2_at_the_level(monkeypatch, tmp_path, sync, level):
  road, made = run_plannerd(monkeypatch, tmp_path / "run", values={ROAD_LIMIT_SYNC_OLD_KEY: sync}, levels=[level])
  if sync != 2:
    assert road == [0] * len(road) and made == []  # no road limit runtime: no road limit slowdown, as before
    return
  wanted = road_limit_profile(level)
  # the start reads no selfdriveState (standard, 2); the first frame takes the level's at once (nothing slows the car)
  assert road[0] == 2 and road[1:] == [wanted] * (len(road) - 1)
  assert made[-1][1] == wanted and all(profile for _, profile, _ in made)


# ---- ④ a level changed while driving waits for the road limit point slowing the car now --------------------------------
def test_4_a_new_level_while_driving_after_the_point_slowing_the_car(monkeypatch, tmp_path):
  levels = [P.standard, P.standard, P.relaxed]  # 2칸, then 3칸 from frame 3
  road, made = run_plannerd(monkeypatch, tmp_path / "run", values={ROAD_LIMIT_SYNC_OLD_KEY: 2}, levels=levels, busy_until=6)
  # seen[i] is after frame i: the cap holds until frame 5, the switch is in frame 6 (profile_switches)
  assert road == [2, 2, 2, 2, 2, 2, 1, 1, 1]
  assert [(frame, profile) for frame, profile, _ in made] == [(0, 2), (6, 1)]
  # the same helper keeps a pending level and gives it up when the level comes back before the point is done
  pending = road_limit_switch({}, {ROAD_LIMIT_KIND: 2}, {ROAD_LIMIT_KIND: 2}, P.relaxed)
  assert pending == {ROAD_LIMIT_KIND: 1} and profile_switches(pending, {ROAD_LIMIT_KIND: 20.0}) == {}
  assert road_limit_switch(pending, {ROAD_LIMIT_KIND: 2}, {ROAD_LIMIT_KIND: 2}, P.standard) == {}
  # the sync off while driving: 0, as a saved profile turned off was
  assert road_limit_switch({CAMERA_KIND: 1}, {ROAD_LIMIT_KIND: 2}, {ROAD_LIMIT_KIND: 0}, P.aggressive) == {CAMERA_KIND: 1, ROAD_LIMIT_KIND: 0}


# ---- ⑤ the old sync 2 + profile 1, 2, 3 = the new sync 2 at the matching level -----------------------------------------
def _road_limit_drive(runtime: CameraRuntime) -> list[tuple]:
  """A road limit 100 -> 60 -> 100 km/h from navcamd's tracker into one road limit runtime, the speed of a car that follows
  the cap at once; the caps, their planned deceleration and recovery flag every 0.1 s."""
  tracker = RoadLimitTracker("s")
  out, odo, speed = [], 0.0, 100 / 3.6
  for step in range(400):
    now = SEC + step * 100_000_000
    limit = 100.0 if step < 50 or step >= 250 else 60.0
    tracker.update(limit, now, odo, speed)
    events = tracker.step(now, odo)
    message = messaging.new_message(CAMERA_EVENT_SERVICE, valid=True, logMonoTime=now)
    message.kovaCameraEvents.init("events", len(events))  # kova_up10_1215 5부 B: the list is its events field
    for index, event in enumerate(events):
      message.kovaCameraEvents.events[index] = event
    runtime.update(message.as_reader())
    cap = runtime.speed_cap(now, speed, 100 / 3.6)
    out.append((None if cap is None else round(cap, 6), runtime.cap_decel_mps2, runtime.cap_recovery))
    speed = min(100 / 3.6, cap) if cap is not None else 100 / 3.6
    odo += speed * 0.1
  return out


@pytest.mark.parametrize("old,level", [(1, P.relaxed), (2, P.standard), (3, P.aggressive), (1, P.moreRelaxed)])
def test_5_the_old_profile_and_the_matching_level_slow_the_same(monkeypatch, tmp_path, old, level):
  # saved as an old comma has it: the sync 2 and the old profile (retired, not read)
  _, made = run_plannerd(monkeypatch, tmp_path / "run", values={ROAD_LIMIT_SYNC_OLD_KEY: 2, ROAD_LIMIT_PROFILE_KEY: old}, levels=[level])
  frame, profile, kwargs = made[-1]
  assert profile == old
  # the runtime of before for the profile, with plannerd's arguments of before (speed_runtime did not change): the same caps
  assert kwargs["kind"] == ROAD_LIMIT_KIND and kwargs["estimated_distance_sources"] == {ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2}
  assert kwargs["min_finish_m"] == 0.0 and kwargs["max_decel_mps2"] is None
  before, now = _road_limit_drive(CameraRuntime(old, **kwargs)), _road_limit_drive(CameraRuntime(profile, **kwargs))
  assert before == now and any(cap is not None for cap, _, _ in now)


def test_5_the_old_raise_and_lower_without_a_profile_is_gone(monkeypatch, tmp_path):
  # 3-3 A: the sync 2 with the profile 0 (off: the cruise deceleration after 3 s) runs the level's profile now (4칸: early)
  road, made = run_plannerd(monkeypatch, tmp_path / "run", values={ROAD_LIMIT_SYNC_OLD_KEY: 2, ROAD_LIMIT_PROFILE_KEY: 0},
                            levels=[P.moreRelaxed])
  assert road[-1] == 1 and made[-1][1] == 1


# ---- ⑥ the retired key: not read, dropped at the next write, skipped by the import ------------------------------------
class Backend:
  def __init__(self, values):
    self.value = {"schemaVersion": 1, "revision": 5, "values": dict(values)}
    self.puts = 0

  def get(self, key):
    return deepcopy(self.value) if key == KOVA_PARAMS_KEY else None

  def put(self, key, value, block=False):
    self.value, self.puts = deepcopy(value), self.puts + 1


def test_6_the_retired_profile_key_is_not_read_dropped_and_skipped(tmp_path):
  backend = Backend({ROAD_LIMIT_SYNC_KEY: 1, ROAD_LIMIT_PROFILE_KEY: 3, "steering.always_on": 1})
  store = KovaParamsStore(backend)
  values = store.values()
  assert ROAD_LIMIT_PROFILE_KEY not in values and values[ROAD_LIMIT_SYNC_KEY] == 1 and values["steering.always_on"] == 1
  assert backend.puts == 0 and ROAD_LIMIT_PROFILE_KEY in backend.value["values"]  # reading writes nothing
  store.update("steering.always_on", 0, 5, is_offroad=True)
  assert ROAD_LIMIT_PROFILE_KEY not in backend.value["values"] and backend.value["values"][ROAD_LIMIT_SYNC_KEY] == 1
  # the settings import skips it as retired, the rest as before
  data = {"format": "kova-settings", "formatVersion": 1, "schemaVersion": 1,
          "values": {ROAD_LIMIT_PROFILE_KEY: 2, ROAD_LIMIT_SYNC_OLD_KEY: 2, LABS_ENABLED_KEY: 1}}  # KOVA kova_limitlower_1208: the old key
  plan = imp.plan_import(KovaParamsStore(Backend({})), data)
  assert (ROAD_LIMIT_PROFILE_KEY, 2, "retired setting") in plan.skipped
  assert plan.changes == {ROAD_LIMIT_SYNC_KEY: 1, LABS_ENABLED_KEY: 1}  # KOVA kova_limitlower_1208: the old 2 moves to on


# ---- ⑦ labs off: the diagnostics hidden and off on the car (saved value kept); on: as before ------------------------------
def test_7_the_labs_switch_hides_the_diagnostics_and_turns_it_off_on_the_car():
  met = dict.fromkeys((c["id"] for c in CATALOG["conditions"]), sc.MET)
  for labs in (0, 1):
    values = {s["key"]: s["defaultValue"] for s in CATALOG["settings"]} | {LABS_ENABLED_KEY: labs, CRUISE_SYNC_SHADOW_KEY: 1,
                                                                          CRUISE_SYNC_KEY: 1}
    item = sc.evaluate(CATALOG["settings"], values, met, CATALOG["conditions"])[CRUISE_SYNC_SHADOW_KEY]
    assert item["visibility"] == (sc.SHOWN if labs else sc.CONDITION_HIDDEN) and item["parent"] == LABS_ENABLED_KEY
    assert item["effective"] == labs
    if not labs:
      assert item["guide"]["ko"] == "'순정 ACC 동기화 진단' 설정이 보이려면: ① '실험실 기능' 설정을 '켬' 값으로 하기"
    backend = Backend({LABS_ENABLED_KEY: labs, CRUISE_SYNC_SHADOW_KEY: 1, CRUISE_SYNC_KEY: 1})
    store = KovaParamsStore(backend)
    assert read_cruise_sync_settings(store) == (True, bool(labs))  # the accelerator sync does not follow the labs switch
    assert read_labs_enabled(store) == labs
    assert backend.value["values"][CRUISE_SYNC_SHADOW_KEY] == 1 and backend.puts == 0  # the saved value stays
  # with labs on the car conditions are card's own as before: the reader does not judge them
  backend = Backend({LABS_ENABLED_KEY: 1, CRUISE_SYNC_SHADOW_KEY: 1})
  assert read_cruise_sync_settings(KovaParamsStore(backend)) == (False, True)
  assert read_cruise_sync_settings(KovaParamsStore(Backend({CRUISE_SYNC_SHADOW_KEY: 1}))) == (False, False)


# ---- ⑧ the labs switch row is off at its off value -----------------------------------------------------------------
def test_8_the_labs_row_is_off_at_its_off_value():
  setting = BY_KEY[LABS_ENABLED_KEY]
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied", "dependencies": []}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]


# ---- ⑨ navcamd sends the road limit events with the sync 2 ----------------------------------------------------------
@pytest.mark.parametrize("sync", [0, 1, 2])
def test_9_navcamd_road_limit_events_only_with_the_sync_2(sync):
  assert ROAD_LIMIT_KEY == ROAD_LIMIT_SYNC_KEY
  profiles = read_profiles(kova({ROAD_LIMIT_SYNC_OLD_KEY: sync}))
  nav = navcamd.NavCamera((1, HDA_INFO_4A3_ADDR), session="s1", road_limit=bool(profiles[ROAD_LIMIT_KIND]),
                          vehicle_cameras=bool(profiles[CAMERA_KIND] or profiles[ROAD_LIMIT_KIND]))
  assert (nav.road_limit is not None) == (sync == 2)
  assert navcamd.provide_inputs(nav, profiles) == (2 if sync == 2 else 0)  # standard without selfdriveState: 2, the events sent
  assert (nav.road_limit is not None) == (sync == 2) and nav.vehicle_cameras == (sync == 2)
