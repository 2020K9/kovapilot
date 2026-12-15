"""KOVA kova_limitlower_1208 (janpoo 2026-12-08 20:11:50 "제한속도를 올리는걸 빼야겠네 내리기만 하고 만약 운전자가 제한 속도이상으로
속도를 올리면 그냥 유지해주는걸로 / 사용자 설정을 변경해야겠어 끔과 켬만 둬야겠다. 키면 현재 속도가 제한속도 이상일 때 제한 속도로
맞추게", 20:16:59 "1. A 2. A"): the road speed limit sync is a switch, 0 off / 1 on, on = lower only.

12/08 evening (tmp/setspdup_1208, rlog 07f2 8, 11, 19): the old 1 (raise only) took a pedal resume at the current speed (8-15 km/h)
to the app limit 40 3.0 s later, then the driver braked, again seven times. Now: no raise at all; a set speed over the limit
that lasted 3 s goes down to the limit; a set speed the driver changed (also over the limit) stays while that limit lasts, also
after the brake, RES, SET; a different limit held 3 s looks again. The saved old value moves once: 2 -> on, 1 and 0 -> off.

KOVA: 도로 제한 속도 동기화 끔·켬(내리기만) 새 시험 — 안 올림·3초 뒤 내림·운전자 올림 유지(다시 켜도)·다른 제한에서 다시·저장값 옮기기·정의.
"""
import json
import random
from types import SimpleNamespace

from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_KIND, ROAD_LIMIT_KIND, read_profiles
from openpilot.kovapilot.bridges.road_limit_sync import (MODES, SYNC_STATE_SERVICE, RoadLimitFollow, RoadLimitSyncBridge,
                                                       read_road_limit_sync)
from openpilot.kovapilot.config.kova_params import (RENAMED_KEYS, RETIRED_KEYS, ROAD_LIMIT_SYNC_KEY, ROAD_LIMIT_SYNC_OLD_KEY,
                                                  KovaParamsStore, load_bundled_catalog)
from openpilot.kovapilot.config.personality_weights import road_limit_profile
from openpilot.kovapilot.longitudinal import road_limit_sync as policy_module
from openpilot.kovapilot.longitudinal.road_limit_sync import (OFF, ON, SYNC_HOLD_NS, RoadLimitSync, limit_number, limit_set_kph,
                                                            sync_set_speed)
from openpilot.kovapilot.navigation.vehicle_navi import MPH_TO_KPH
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_gateway_runtime_states import document
from openpilot.kovapilot.tests.test_kova_params_share import Params as ShareParams
from openpilot.kovapilot.tests.test_kova_params_share import imp, share_file
from openpilot.kovapilot.tests.test_kova_params_share import store as share_store
from openpilot.kovapilot.tests.test_paramstree_1208 import Backend, kova
from openpilot.kovapilot.tests.test_road_limit_sync import STEP_NS, Card, engaged_at, synced
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.cruise import VCruiseHelper
from opendbc.car.structs import car

SEC = 1_000_000_000
NEW, OLD = ROAD_LIMIT_SYNC_KEY, ROAD_LIMIT_SYNC_OLD_KEY


def follows(drive) -> bool:
  return drive.car.road_limit_sync.policy.follows(drive.car.road_limit_sync_mode)


def run_max(drive, seconds, **kwargs):
  """The highest cluster set number over every card step of `seconds` (a raise on any step shows here)."""
  return max(drive.step(**kwargs).vCruiseCluster for _ in range(round(seconds * 100)))


def brake_resume(drive, speed_kph):
  """Brake (standby), released while moving: engaged again at the current speed (resume_set_speed)."""
  drive.run(1.0, speed_kph=speed_kph, enabled=False, brake=True)
  drive.step(speed_kph, enabled=False)
  drive.step(speed_kph)


def res_resume(drive, speed_kph):
  """CANCEL (standby), then RES: back at the kept set speed."""
  drive.run(1.0, speed_kph=speed_kph, enabled=False)
  drive.step(speed_kph, buttons=(("resumeCruise", True),), enabled=False)
  drive.step(speed_kph, buttons=(("resumeCruise", False),), enabled=False)
  drive.step(speed_kph)


def set_engage(drive, speed_kph):
  """CANCEL (standby), then SET at the current speed."""
  drive.run(1.0, speed_kph=speed_kph, enabled=False)
  drive.press("decelCruise", speed_kph=speed_kph, enabled=False)
  drive.step(speed_kph)


# ---- off ---------------------------------------------------------------------------------------------------------------

def test_off_changes_nothing(monkeypatch):
  for set_kph, limit in ((80.0, 50), (12.0, 40), (50.0, 50)):
    drive = engaged_at(monkeypatch, set_kph, limit, mode=OFF)
    assert run_max(drive, 10.0, speed_kph=set_kph) == set_kph and drive.set_kph == set_kph
    assert not follows(drive) and drive.car.road_limit_sync.policy == RoadLimitSync()  # the policy is never run


# ---- on: no raise --------------------------------------------------------------------------------------------------------

def test_on_keeps_12_after_the_pedal_resume_under_the_limit_40(monkeypatch):
  # rlog 07f2 8 19:40:04: engaged at 12 under the app limit 40 -> was 40 after 3.0 s; now 12 for 30 s, after the brake 10
  drive = engaged_at(monkeypatch, 12.0, 40, mode=ON)
  assert run_max(drive, 30.0, speed_kph=12.0) == 12.0
  brake_resume(drive, 10.0)
  assert drive.set_kph == 10.0
  assert run_max(drive, 30.0, speed_kph=10.0) == 10.0


def test_on_never_raises_whatever_the_limit(monkeypatch):
  # rlog 11 19:43:17 41 -> 60, rlog 19 19:51:32 54 -> 60, 12/07 28 -> 120 (all raises of before)
  for set_kph, limit in ((41.0, 60), (54.0, 60), (28.0, 120), (84.0, 100), (8.0, 50)):
    drive = engaged_at(monkeypatch, set_kph, limit, mode=ON)
    assert run_max(drive, 10.0, speed_kph=set_kph) == set_kph, (set_kph, limit)
    drive.limit = limit + 10  # a new higher limit held 3 s: nothing either
    assert run_max(drive, 5.0, speed_kph=set_kph) == set_kph


# ---- on: lower to the limit, 3 s, driving --------------------------------------------------------------------------------

def test_on_lowers_80_to_the_limit_50_3_s_after(monkeypatch):
  drive = engaged_at(monkeypatch, 80.0, 50, mode=ON)
  out = drive.run(2.9, speed_kph=80.0)
  assert drive.set_kph == 80.0 and out.vCruiseCluster == 80.0
  out = drive.run(0.2, speed_kph=80.0)
  assert drive.set_kph == 50.0 and out.vCruiseCluster == 50.0 and out.vCruise == 50.0
  assert drive.run(10.0, speed_kph=60.0).vCruiseCluster == 50.0


def test_on_lowers_only_on_one_limit_for_3_s(monkeypatch):
  drive = engaged_at(monkeypatch, 80.0, 50, mode=ON)
  for _ in range(4):  # 50 for 2.5 s, then 60 for 0.5 s: never 3 s of one value
    drive.limit = 50
    drive.run(2.5, speed_kph=80.0)
    drive.limit = 60
    drive.run(0.5, speed_kph=80.0)
  assert drive.set_kph == 80.0
  for limit in (0, None):  # no limit
    drive = engaged_at(monkeypatch, 80.0, limit, mode=ON)
    assert drive.run(10.0, speed_kph=80.0).vCruiseCluster == 80.0
  # a gap keeps the hold of the same limit
  drive = engaged_at(monkeypatch, 80.0, 50, mode=ON)
  drive.run(2.0, speed_kph=80.0)
  drive.limit = 0
  drive.run(0.6, speed_kph=80.0)
  drive.limit = 50
  assert drive.run(0.6, speed_kph=80.0).vCruiseCluster == 50.0
  # a lost limit after the lowering: the set speed stays
  drive.limit = None
  assert drive.run(10.0, speed_kph=50.0).vCruiseCluster == 50.0


def test_on_not_in_standby_braking_stopped_or_with_a_button_held(monkeypatch):
  drive = Card(monkeypatch, mode=ON)
  drive.limit = 50
  drive.step(80.0, enabled=False)
  drive.step(80.0)
  drive.step(80.0, enabled=False)
  assert drive.run(5.0, speed_kph=80.0, enabled=False).vCruiseCluster == 80.0  # standby
  drive = engaged_at(monkeypatch, 80.0, 50, mode=ON)
  assert drive.run(5.0, speed_kph=80.0, brake=True).vCruiseCluster == 80.0  # the brake held
  assert drive.run(5.0, speed_kph=0.0).vCruiseCluster == 80.0  # stopped
  drive = engaged_at(monkeypatch, 80.0, 50, mode=ON)
  drive.step(80.0, buttons=(("gapAdjustCruise", True),))
  assert drive.run(4.0, speed_kph=80.0).vCruiseCluster == 80.0  # a cruise button held
  drive.step(80.0, buttons=(("gapAdjustCruise", False),))
  assert drive.step(80.0).vCruiseCluster == 50.0


def test_on_waits_3_s_of_driving_after_an_engagement(monkeypatch):
  drive = Card(monkeypatch, mode=ON)
  drive.limit = 50
  drive.run(10.0, speed_kph=80.0, enabled=False)  # the limit lasted long before
  drive.step(80.0)
  assert drive.set_kph == 80.0
  drive.run(2.9, speed_kph=80.0)
  assert drive.set_kph == 80.0
  assert drive.run(0.2, speed_kph=80.0).vCruiseCluster == 50.0


def test_on_compares_the_cluster_number_not_the_ratio_set_speed(monkeypatch):
  # IONIQ 9: vCruise = cluster set x 0.96 - 104 shows 99.8 there, still over the limit 100 on the cluster
  drive = engaged_at(monkeypatch, 104.0, 100, mode=ON)
  out = drive.run(3.5, speed_kph=104.0, cluster_ratio=0.96)
  assert out.vCruiseCluster == 100.0 and drive.set_kph == 100.0
  drive = engaged_at(monkeypatch, 100.0, 100, mode=ON)  # the same number: nothing
  assert drive.run(10.0, speed_kph=100.0, cluster_ratio=0.96).vCruiseCluster == 100.0


def test_on_imperial_car_lowers_to_the_mph_number():
  sync = RoadLimitSync()
  limit_kph = 65 * MPH_TO_KPH
  set_kph = 70 * 1.6  # 70 mph on VCruiseHelper's imperial grid
  target = None
  for step in range(round(3.2 * 100)):
    target = sync.update(now_ns=step * STEP_NS, mode=ON, limit_kph=limit_kph, is_metric=False, engaged=True, driving=True,
                         buttons=False, set_kph=set_kph if target is None else target) or target
  assert target == limit_set_kph(limit_number(limit_kph, False), False) == 65 * 1.6


def test_the_one_place_and_the_constants():
  assert (OFF, ON) == (0, 1) and MODES == (OFF, ON)
  assert not hasattr(policy_module, "RAISE_ONLY") and not hasattr(policy_module, "RAISE_AND_LOWER")
  assert not hasattr(policy_module, "RAISE_REACH_KPH")
  assert sync_set_speed(ON, 80.0, 50.0) == 50.0
  assert sync_set_speed(ON, 50.0, 50.0) is None and sync_set_speed(ON, 50.04, 50.0) is None
  assert sync_set_speed(ON, 12.0, 40.0) is None and sync_set_speed(ON, 28.0, 120.0) is None
  for mode in (OFF, 2, 3):
    assert sync_set_speed(mode, 80.0, 50.0) is None, mode


def test_on_never_raises_in_random_scenes():
  rng = random.Random(1208)
  for _ in range(30):
    sync = RoadLimitSync()
    set_kph, limit = float(rng.randrange(8, 140)), None
    for step in range(3000):
      if rng.random() < 0.003:
        limit = rng.choice([None, 0.0, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0, 120.0])
      if rng.random() < 0.002:
        set_kph = float(min(max(set_kph + rng.choice([-10, -1, 1, 10]), 8), 145))  # the driver
      engaged = rng.random() > 0.01
      target = sync.update(now_ns=step * STEP_NS, mode=ON, limit_kph=limit, is_metric=True, engaged=engaged,
                           driving=engaged and rng.random() > 0.01, buttons=rng.random() < 0.01, set_kph=set_kph)
      if target is not None:
        assert target < set_kph and target == float(round(limit)), (set_kph, target, limit)
        set_kph = target


# ---- the driver: kept while that limit lasts, also after engaging again ------------------------------------------------

def test_driver_over_the_limit_is_kept_after_brake_res_and_set(monkeypatch):
  drive = synced(monkeypatch, 80.0, 50, mode=ON)
  assert drive.set_kph == 50.0 and follows(drive)
  for _ in range(10):  # the driver, + over the limit 50
    drive.press("accelCruise", speed_kph=50.0)
  assert drive.set_kph == 60.0 and not follows(drive)
  assert run_max(drive, 20.0, speed_kph=60.0) == 60.0 and drive.set_kph == 60.0
  brake_resume(drive, 55.0)  # the brake, released at 55: 55 stays (janpoo 12/08 20:16: '그대로 55')
  assert drive.set_kph == 55.0 and drive.run(10.0, speed_kph=55.0).vCruiseCluster == 55.0 and not follows(drive)
  res_resume(drive, 55.0)  # RES: before a new engagement synced again (50 after 3 s); now kept
  assert drive.set_kph == 55.0 and drive.run(10.0, speed_kph=55.0).vCruiseCluster == 55.0 and not follows(drive)
  set_engage(drive, 58.0)  # SET at 58: kept too
  assert drive.set_kph == 58.0 and drive.run(10.0, speed_kph=58.0).vCruiseCluster == 58.0 and not follows(drive)


def test_driver_choice_ends_with_a_different_limit_held_3_s(monkeypatch):
  drive = synced(monkeypatch, 80.0, 50, mode=ON)
  for _ in range(20):
    drive.press("accelCruise", speed_kph=50.0)
  assert drive.set_kph == 70.0
  drive.limit = 60  # 2 s, then 50 again: kept
  drive.run(2.0, speed_kph=70.0)
  drive.limit = 50
  assert drive.run(10.0, speed_kph=70.0).vCruiseCluster == 70.0 and not follows(drive)
  drive.limit = 0  # lost, the same 50 back: kept
  drive.run(2.0, speed_kph=70.0)
  drive.limit = 50
  assert drive.run(10.0, speed_kph=70.0).vCruiseCluster == 70.0
  drive.limit = 60  # 60 held 3 s: looked at again, 70 over 60 -> 60 (janpoo 12/08 20:16 '설정 70 이면 60')
  drive.run(2.9, speed_kph=70.0)
  assert drive.set_kph == 70.0 and follows(drive)
  assert drive.run(0.6, speed_kph=70.0).vCruiseCluster == 60.0


def test_driver_under_the_limit_then_a_lower_limit(monkeypatch):
  drive = synced(monkeypatch, 45.0, 50, mode=ON)
  drive.press("decelCruise", speed_kph=45.0)  # 44 under 50: nothing to do, kept
  assert drive.set_kph == 44.0 and drive.run(10.0, speed_kph=44.0).vCruiseCluster == 44.0
  drive.limit = 40  # a different limit held 3 s: 44 over 40 -> 40
  assert drive.run(3.5, speed_kph=44.0).vCruiseCluster == 40.0


def test_a_pedal_resume_over_the_limit_without_a_driver_change_is_lowered(monkeypatch):
  drive = synced(monkeypatch, 80.0, 50, mode=ON)
  assert drive.set_kph == 50.0
  brake_resume(drive, 60.0)  # engaged again at 60: not the driver's change (janpoo 12/08 20:16 '바꿈 없이 페달 재개 60 → 3초 뒤 50')
  assert drive.set_kph == 60.0 and follows(drive)
  drive.run(2.9, speed_kph=60.0)
  assert drive.set_kph == 60.0
  assert drive.run(0.2, speed_kph=60.0).vCruiseCluster == 50.0


def test_follows_with_on_and_no_driver_change():
  sync = RoadLimitSync()
  assert not sync.follows(ON)  # no limit
  sync.update(now_ns=0, mode=ON, limit_kph=50.0, is_metric=True, engaged=True, driving=True, buttons=False, set_kph=80.0)
  assert sync.follows(ON) and not sync.follows(OFF) and not sync.follows(2)
  sync.update(now_ns=STEP_NS, mode=ON, limit_kph=50.0, is_metric=True, engaged=True, driving=True, buttons=False, set_kph=81.0)
  assert sync.declined and not sync.follows(ON)  # the driver
  sync.update(now_ns=2 * STEP_NS, mode=ON, limit_kph=50.0, is_metric=True, engaged=False, driving=False, buttons=False, set_kph=81.0)
  sync.update(now_ns=3 * STEP_NS, mode=ON, limit_kph=50.0, is_metric=True, engaged=True, driving=True, buttons=False, set_kph=70.0)
  assert sync.declined and not sync.follows(ON)  # engaged again: kept
  t = 4 * STEP_NS
  sync.update(now_ns=t, mode=ON, limit_kph=60.0, is_metric=True, engaged=True, driving=True, buttons=False, set_kph=70.0)
  assert sync.follows(ON)  # a different limit: followed by plannerd at once, the number 3 s later
  assert sync.update(now_ns=t + SYNC_HOLD_NS, mode=ON, limit_kph=60.0, is_metric=True, engaged=True, driving=True, buttons=False,
                     set_kph=70.0) == 60.0


# ---- card, plannerd, the camera side ---------------------------------------------------------------------------------------

def test_card_message_and_plannerd():
  helper = VCruiseHelper(car.CarParams(openpilotLongitudinalControl=True))
  bridge = RoadLimitSyncBridge(helper, subscribe=False)
  bridge.policy.limit = 50
  for mode, sent, follows_limit in ((ON, 1, True), (OFF, 0, False), (2, 0, False), (3, 0, False)):
    state = bridge.message(mode)
    assert state.which() == SYNC_STATE_SERVICE
    assert (state.kovaRoadLimitSync.mode, state.kovaRoadLimitSync.limitNumber, state.kovaRoadLimitSync.follows) == \
      (sent, 50, follows_limit), mode
  follow = RoadLimitFollow(subscribe=False)
  for mode, follows_limit, wanted in ((ON, True, 20.0), (ON, False, None), (OFF, True, None), (2, True, None)):
    follow.receive(SimpleNamespace(mode=mode, follows=follows_limit), SEC)
    assert follow.cruise(20.0, SEC) == wanted, (mode, follows_limit)


def test_card_reads_the_saved_value_moved():
  instance = object.__new__(card.Car)
  instance.road_limit_sync = object()
  for old, mode in ((0, OFF), (1, OFF), (2, ON)):
    instance._read_road_limit_sync(KovaParamsStore(Backend({OLD: old})))
    assert instance.road_limit_sync_mode == mode, old
  instance._read_road_limit_sync(KovaParamsStore(Backend({NEW: 1})))
  assert instance.road_limit_sync_mode == ON


def test_read_takes_only_off_and_on():
  for value, wanted in ((0, OFF), (1, ON), (2, OFF), (3, OFF), (True, OFF), (None, OFF), ("1", OFF), (1.0, OFF)):
    assert read_road_limit_sync(SimpleNamespace(values=lambda value=value: {NEW: value})) == wanted, value
  assert read_road_limit_sync(SimpleNamespace(values=dict)) == OFF
  # an old key handed over as it is (no store) is not read: only the store moves it
  assert read_road_limit_sync(SimpleNamespace(values=lambda: {OLD: 2})) == OFF


def test_the_camera_side_runs_the_road_limit_only_with_on():
  for values, on in (({NEW: 0}, False), ({NEW: 1}, True), ({OLD: 0}, False), ({OLD: 1}, False), ({OLD: 2}, True), ({}, False)):
    profiles = read_profiles(kova(values))
    assert profiles == {CAMERA_KIND: 0, BUMP_KIND: 0, ROAD_LIMIT_KIND: road_limit_profile(None) if on else 0}, values


# ---- the saved value: one move, 2 -> on, 1 and 0 -> off ----------------------------------------------------------------------

def test_the_saved_old_value_moves_once():
  assert RENAMED_KEYS[OLD] == (NEW, {0: 0, 1: 0, 2: 1}) and OLD in RETIRED_KEYS
  for old, moved in ((0, 0), (1, 0), (2, 1), (True, 0), (3, 0), ("2", 0)):
    backend = Backend({OLD: old, "steering.always_on": 1})
    store = KovaParamsStore(backend)
    values = store.values()
    assert values[NEW] == moved and OLD not in values and values["steering.always_on"] == 1, old
    assert store.values() == values and backend.puts == 0  # reading twice: the same, nothing written
    store.update("steering.always_on", 0, 5, is_offroad=True)  # a write: the new key saved, the old one gone
    assert backend.value["values"].get(NEW, 0) == moved and OLD not in backend.value["values"]
    assert KovaParamsStore(backend).values()[NEW] == moved  # read again after the write: no second move
  assert KovaParamsStore(Backend({})).values()[NEW] == 0  # no old key: the default, off
  for new in (0, 1):  # the new key already saved: the old one is not looked at (no second move: on stays on, off stays off)
    for old in (0, 1, 2):
      assert KovaParamsStore(Backend({OLD: old, NEW: new})).values()[NEW] == new, (old, new)


def test_initialize_writes_the_moved_value_once():
  backend = Backend({OLD: 2})
  store = KovaParamsStore(backend)
  store.initialize_storage()
  assert backend.puts == 1 and backend.value["values"][NEW] == 1 and OLD not in backend.value["values"]
  KovaParamsStore(backend).initialize_storage()
  assert backend.puts == 1


def test_a_settings_file_with_the_old_key(tmp_path):
  for old, moved in ((2, 1), (1, 0), (0, 0)):
    target = ShareParams(revision=4)
    assert imp.main([str(share_file(tmp_path, {OLD: old}))] + ["--apply"], params=target) == 0
    assert share_store(target).values()[NEW] == moved and OLD not in target.state["values"], old
  target = ShareParams(revision=4)
  plan = imp.plan_import(share_store(target), json.loads(share_file(tmp_path, {OLD: 2, NEW: 0}).read_text()))
  assert (OLD, 2, f"old name of {NEW}, which the file also has") in plan.skipped and NEW not in plan.changes


# ---- the definition -----------------------------------------------------------------------------------------------------

def test_the_definition_is_an_off_on_switch():
  settings = {setting["key"]: setting for setting in load_bundled_catalog()["settings"]}
  assert OLD not in settings and NEW == "navigation.road_speed_limit_lower"
  sync = settings[NEW]
  assert (sync["type"], sync["control"], sync["options"], sync["defaultValue"], sync["offValue"]) == ("enum", "switch", [0, 1], 0, 0)
  assert sync["optionTitles"] == {"0": {"ko": "끔", "en": "Off"}, "1": {"ko": "켬", "en": "On"}}
  assert sync["title"] == {"ko": "도로 제한 속도 동기화", "en": "Road speed limit sync"}
  assert sync["statusTitle"] == {"ko": "제한 속도 동기화", "en": "Speed limit sync"}
  assert sync["readers"] == ["openpilot.kovapilot.bridges.road_limit_sync", "openpilot.kovapilot.bridges.camera_runtime"]
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 09:13:08 '4.응'): also a Tesla with openpilot longitudinal (was openpilotCruiseSpeedOwner). KOVA: 테슬라도
  assert [d["condition"] for d in sync["dependencies"]] == ["openpilotLongitudinalApplied", "roadLimitSyncCapable"]
  # KOVA kova_mobilecam_1215 (janpoo 12/15 09:31:09): one place on, after the mobile camera slowdown (121)
  assert (sync["groupId"], sync["bundleId"], sync["order"]) == ("cruise", "navigation.speed_limits", 122)
  assert (sync["risk"], sync["applyPolicy"], sync["savePolicy"], sync["access"]) == ("control", "immediate", "anytime", "readWrite")
  ko, en = sync["description"]["ko"], sync["description"]["en"]
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 09:13:08 '4.응'): the new text (was 1.2 m/s², levels 0.8/0.55/0.35, no raise). KOVA: 새 설명 글
  for text in ("같은 제한이 3초 이어지면 설정 속도를 그 제한 속도로 내립니다", "설정 속도를 올리지는 않습니다",
               "그 제한이 이어지는 동안은 그대로 둡니다", "브레이크 뒤 다시 켜져도 그대로", "다른 제한이 3초 이어지면 다시 봅니다",
               "제한 정보가 끊기면 설정 속도는 그대로", "더 높은 제한이 3초 이어지면 운전자가 정한 설정 속도까지 다시 올리고",
               "3초 잡은 뒤 천천히", "TACC 숫자는 그대로", "바로 적용됩니다"):
    assert text in ko, text
  for text in ("the set speed is lowered to that limit once the same limit has lasted 3 s", "It never raises the set speed",
               "it is left alone while that limit lasts, also when cruise engages again after braking",
               "a different limit that lasts 3 s is looked at again", "When the limit is lost, the set speed stays",
               "When a higher limit then lasts 3 s it goes back up to the set speed you chose", "3 s after the limit holds, gently",
               "the TACC number on the car screen stays", "Applies at once"):
    assert text in en, text
  assert "올리기만" not in ko and "Raise only" not in en and "올리고 내리기" not in ko and "Raise and lower" not in en
  # the numbers of the text are the code's
  from openpilot.kovapilot.navigation.camera_profile import RECOVERY_ACCEL_MPS2, STOCK_NAVI_DECEL_MPS2
  assert STOCK_NAVI_DECEL_MPS2 == 1.2 and RECOVERY_ACCEL_MPS2 == {1: 0.35, 2: 0.55, 3: 0.8} and SYNC_HOLD_NS == 3 * SEC


def test_the_link_row_is_off_with_0():
  raw = car_params(long=True)
  rows = {value: document(raw=raw, values={NEW: value})[NEW]["runtimeStates"] for value in (0, 1)}
  assert rows[0][0]["state"] == "off" and rows[1][0]["state"] in ("active", "waiting")
  assert rows[0][0]["title"] == {"ko": "제한 속도 동기화", "en": "Speed limit sync"}
