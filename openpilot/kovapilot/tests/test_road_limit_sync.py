"""Road speed limit sync (navigation.road_speed_limit_sync, kova_limitsync_1203, janpoo 12/03 20:18 and 21:05 "3번으로 하자"):
0 off, 1 raise only, 2 raise and lower. While cruise drives the car and the same road speed limit has lasted 3 s, the cluster
set speed goes to the limit number (1: only up, 2: up or down).

KOVA: 도로 제한 속도 동기화 — 0이면 그대로, 1은 같은 제한 3초 뒤 계기 설정 숫자를 제한 숫자까지 올림(내리지 않음), 2는 올리고
내림. 운전자가 바꾸면 그 제한 동안 그대로, 제한이 끊기면 그대로, 제한 값은 '도로 제한 감속'과 같은 고르기(앱 → 순정 내비),
비율 vCruise와 견주지 않음.

KOVA kova_limitlower_1208 (janpoo 12/08 20:11, 20:16 '1. A 2. A'): the setting is now off / on (lower only). A test of the old
values 1 and 2 runs the value a saved old one moves to (1 -> off, 2 -> on); a raise of before is no raise in the same scene,
and a new engagement keeps the driver's choice.
KOVA: 옛 1·2 시험은 옮겨진 값(1 → 끔, 2 → 켬)으로 — 같은 장면에서 '안 올림', 다시 켜도 운전자 바꿈 그대로.
"""
import time
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.addon import card as kova_card  # kova_up10_1215 3부: card's KOVA part moved there
from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CruiseAcceleratorSyncBridge
from openpilot.kovapilot.bridges.road_limit_sync import (LIMIT_TIMEOUT_NS, RoadLimitSyncBridge, read_road_limit_sync,
                                                       road_limit_sync_supported)
from openpilot.kovapilot.config.kova_params import (RENAMED_KEYS, ROAD_LIMIT_SYNC_KEY, ROAD_LIMIT_SYNC_OLD_KEY, SPEED_BUMP_PROFILE_KEY,
                                                  KovaParamsStore, load_bundled_catalog)
from openpilot.kovapilot.longitudinal.resume_set_speed import ResumeSetSpeed
from openpilot.kovapilot.longitudinal.road_limit_sync import (ON, SYNC_HOLD_NS, RoadLimitSync, limit_number, limit_set_kph,
                                                            sync_set_speed)
from openpilot.kovapilot.navigation.navcamd import NavCamera, navigation_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR, MPH_TO_KPH
from openpilot.kovapilot.tests.test_nav_speed_limit_group import (PHONE, WIFI, FakeV2, MemoryBackend, can_event, hda_info,
                                                                road_events)
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_MIN, VCruiseHelper

SEC = 1_000_000_000
STEP_NS = 10_000_000  # card runs at 100 Hz
NAV_NS = 200_000_000  # navcamd sends kovaNavigation every 0.2 s
# KOVA kova_limitlower_1208 (janpoo 12/08 20:16 '2. A'): the old saved values and the value each moves to (RENAMED_KEYS)
# KOVA: 옛 저장값 1(올리기만)·2(올리고 내리기)와 옮겨지는 값(1 → 끔, 2 → 켬)
RAISE_ONLY, RAISE_AND_LOWER = 1, 2
MOVED = RENAMED_KEYS[ROAD_LIMIT_SYNC_OLD_KEY][1]


def navigation_reader(limit_kph):
  return messaging.log_from_bytes(navigation_message(
    {"source": "none", **({"selectedRoadLimitKph": round(limit_kph)} if limit_kph else {})}).to_bytes()).kovaNavigation


class SubMaster(dict):
  def update(self, timeout):
    pass

  def all_checks(self, services):
    return True


class Card:
  """card.Car.state_update with a fake CAN, a 100 Hz clock and kovaNavigation every 0.2 s
  (as test_cruise_accelerator_sync_engage_card)."""

  def __init__(self, monkeypatch, *, mode=ON, is_metric=True):  # KOVA kova_limitlower_1208: on (was 1 raise only)
    instance = object.__new__(card.Car)
    instance.CP = car.CarParams(openpilotLongitudinalControl=True)
    instance.v_cruise_helper = VCruiseHelper(instance.CP)
    instance.cruise_accelerator_sync = CruiseAcceleratorSyncBridge(instance.v_cruise_helper)
    instance.resume_set_speed = ResumeSetSpeed()
    instance.road_limit_sync = RoadLimitSyncBridge(instance.v_cruise_helper, subscribe=False)
    instance.road_limit_sync_mode = mode
    instance.cruise_sync_settings = (False, False, False)
    instance.is_metric = is_metric
    instance.initial_cruise_speed = 40
    instance.can_rcv_cum_timeout_counter = 0
    instance.initialized_prev = True
    instance.can_sock = None
    instance.CC_prev = car.CarControl(enabled=False)
    instance.CS_prev = car.CarState()
    instance.sm = SubMaster(carControl=car.CarControl(enabled=False), onroadEvents=[])
    instance.RI = SimpleNamespace(update=lambda _: None)
    monkeypatch.setattr(card, "can_capnp_to_list", lambda _: [])
    monkeypatch.setattr(kova_card, "REPLAY", False)
    monkeypatch.setattr(card.messaging, "drain_sock_raw", lambda *args, **kwargs: [b"CAN"])
    monkeypatch.setattr(card.time, "monotonic_ns", lambda: self.now)
    self.car = instance
    self.now = 100 * SEC
    self.next_nav_ns = self.now
    self.limit = None  # what navcamd sends as selectedRoadLimitKph; None: nothing sent (navcamd stopped)

  def step(self, speed_kph=84.0, *, enabled=True, buttons=(), brake=False, gas=False, main=True, cluster_ratio=1.0):
    if self.limit is not None and self.now >= self.next_nav_ns:
      self.car.road_limit_sync.receive(navigation_reader(self.limit), self.now)
    if self.now >= self.next_nav_ns:
      self.next_nav_ns += NAV_NS
    self.car.sm["carControl"] = car.CarControl(enabled=enabled, longActive=enabled and not gas)
    state = car.CarState(canValid=True, gasPressed=gas, brakePressed=brake, vEgo=speed_kph * cluster_ratio * CV.KPH_TO_MS,
                         vEgoCluster=speed_kph * CV.KPH_TO_MS, standstill=speed_kph == 0, cruiseState={"available": main},
                         buttonEvents=[{"type": kind, "pressed": pressed} for kind, pressed in buttons])
    self.car.CI = SimpleNamespace(update=lambda _: state)
    out = self.car.state_update()[0]
    self.car.CC_prev = self.car.sm["carControl"]
    self.car.CS_prev = out
    self.now += STEP_NS
    return out

  def run(self, seconds, **kwargs):
    out = None
    for _ in range(round(seconds * 100)):
      out = self.step(**kwargs)
    return out

  def press(self, kind, **kwargs):
    self.step(buttons=((kind, True),), **kwargs)
    return self.step(buttons=((kind, False),), **kwargs)

  @property
  def set_kph(self):
    return self.car.v_cruise_helper.v_cruise_kph


def engaged_at(monkeypatch, set_kph, limit, **kwargs):
  """Cruise engaged (SET at the current speed) at set_kph, the limit sent from the start."""
  drive = Card(monkeypatch, **kwargs)
  drive.limit = limit
  drive.step(set_kph, enabled=False)
  drive.step(set_kph)
  assert drive.set_kph == set_kph
  return drive


def synced(monkeypatch, set_kph, limit, **kwargs):
  """engaged_at, then 3.5 s of driving at the same limit."""
  drive = engaged_at(monkeypatch, set_kph, limit, **kwargs)
  drive.run(3.5, speed_kph=set_kph)
  return drive


# --- the setting ----------------------------------------------------------------------------------

def test_catalog_item_next_to_the_road_speed_limit_profile():
  settings = {setting["key"]: setting for setting in load_bundled_catalog()["settings"]}
  # kova_paramstree_1208: the road speed limit profile is retired; the sync sits between the camera and the bump profile
  sync, camera = settings[ROAD_LIMIT_SYNC_KEY], settings["navigation.speed_camera_profile"]
  # KOVA kova_limitlower_1208 (janpoo 12/08 20:11, 20:16): a new key, an off / on switch and the new description (pins only)
  assert ROAD_LIMIT_SYNC_KEY == "navigation.road_speed_limit_lower"
  assert sync["title"] == {"ko": "도로 제한 속도 동기화", "en": "Road speed limit sync"}
  assert (sync["type"], sync["options"], sync["defaultValue"]) == ("enum", [0, 1], 0)
  assert sync["control"] == "switch"  # off / on
  assert sync["optionTitles"] == {"0": {"ko": "끔", "en": "Off"}, "1": {"ko": "켬", "en": "On"}}
  ko, en = sync["description"]["ko"], sync["description"]["en"]
  assert "설정 속도를 그 제한 속도로 내립니다" in ko and "설정 속도를 올리지는 않습니다" in ko
  assert "그 제한이 이어지는 동안은 그대로 둡니다" in ko
  assert "the set speed is lowered to that limit once the same limit has lasted 3 s" in en
  assert "It never raises the set speed" in en
  for field in ("groupId", "bundleId", "access", "risk", "savePolicy", "availability"):
    assert sync[field] == camera[field], field
  # kova_settingsfix_1204: the profile follows its parent, the sync (a setting dependency is drawn under its parent);
  # kova_paramstree_1208: no profile any more, the sync in the item between the camera and the bump
  assert camera["order"] < sync["order"] < settings[SPEED_BUMP_PROFILE_KEY]["order"]
  assert sync["applyPolicy"] == "immediate"  # card reads it every 0.1 s
  # kova_settingsfix_1204: verifiedCameraInput (met whenever the car was known) is gone from the definition
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): also a Tesla with openpilot longitudinal (was openpilotCruiseSpeedOwner). KOVA: 테슬라도
  assert [d["condition"] for d in sync["dependencies"]] == ["openpilotLongitudinalApplied", "roadLimitSyncCapable"]


def test_setting_defaults_off_and_saves_while_driving():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.initialize_storage()
  assert store.values()[ROAD_LIMIT_SYNC_KEY] == 0
  assert read_road_limit_sync(store) == 0
  for mode in (1, 0):  # KOVA kova_limitlower_1208: off / on (2 is no value of the new key)
    store.update(ROAD_LIMIT_SYNC_KEY, mode, backend.value["revision"], is_offroad=False)
    assert read_road_limit_sync(store) == mode
  broken = SimpleNamespace(values=lambda: (_ for _ in ()).throw(RuntimeError("unreadable")))
  assert read_road_limit_sync(broken) == 0
  assert read_road_limit_sync(SimpleNamespace(values=lambda: {ROAD_LIMIT_SYNC_KEY: 3})) == 0


def test_only_where_kova_owns_the_set_speed():
  assert road_limit_sync_supported(car.CarParams(openpilotLongitudinalControl=True))
  assert not road_limit_sync_supported(car.CarParams(openpilotLongitudinalControl=True, pcmCruise=True))
  assert not road_limit_sync_supported(car.CarParams(openpilotLongitudinalControl=False))
  assert not road_limit_sync_supported(car.CarParams(openpilotLongitudinalControl=True, passive=True))


# --- 0 and 1 ---------------------------------------------------------------------------------------

def test_off_changes_nothing(monkeypatch):
  drive = engaged_at(monkeypatch, 84.0, 100, mode=0)
  assert drive.run(10.0).vCruiseCluster == 84.0
  drive = engaged_at(monkeypatch, 110.0, 100, mode=0)
  assert drive.run(10.0, speed_kph=110.0).vCruiseCluster == 110.0


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_raises_84_to_the_limit_100_after_3_s(monkeypatch, mode):
  # KOVA kova_limitlower_1208: no raise any more - the same scene keeps 84 under the limit 100 (was 100 after 3 s)
  drive = engaged_at(monkeypatch, 84.0, 100, mode=MOVED[mode])
  out = drive.run(2.9)
  assert drive.set_kph == 84.0 and out.vCruiseCluster == 84.0
  out = drive.run(0.2)
  # the cluster and the comma screen show vCruiseCluster; the planner gets vCruise (cluster ratio 1 here)
  assert drive.set_kph == 84.0 and out.vCruiseCluster == 84.0 and out.vCruise == 84.0
  assert drive.run(10.0).vCruiseCluster == 84.0


def test_raise_only_keeps_a_set_speed_at_or_above_the_limit(monkeypatch):
  for set_kph in (100.0, 110.0):  # KOVA kova_limitlower_1208: a saved raise only moves to off
    drive = engaged_at(monkeypatch, set_kph, 100, mode=MOVED[RAISE_ONLY])
    assert drive.run(10.0, speed_kph=set_kph).vCruiseCluster == set_kph


def test_raise_only_does_not_lower_on_a_lower_limit(monkeypatch):
  drive = synced(monkeypatch, 84.0, 100, mode=MOVED[RAISE_ONLY])  # KOVA kova_limitlower_1208: moved to off, no raise (was 100)
  assert drive.set_kph == 84.0
  drive.limit = 80
  assert drive.run(10.0).vCruiseCluster == 84.0


# --- 2 ---------------------------------------------------------------------------------------------

def test_raise_and_lower_follows_the_limit_both_ways(monkeypatch):
  drive = synced(monkeypatch, 100.0, 100, mode=ON)
  drive.limit = 80  # reaches card with the next message (within 0.2 s)
  drive.run(2.9, speed_kph=100.0)
  assert drive.set_kph == 100.0
  assert drive.run(0.4, speed_kph=100.0).vCruiseCluster == 80.0
  drive.limit = 100
  drive.run(2.9, speed_kph=80.0)
  assert drive.set_kph == 80.0
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 09:13:08 '4.응'): a higher limit held 3 s -> back to the set speed 100 (was 80). KOVA: 100 까지 다시
  assert drive.run(0.4, speed_kph=80.0).vCruiseCluster == 100.0


def test_raise_and_lower_lowers_110_to_100_and_keeps_the_driver_choice(monkeypatch):
  drive = engaged_at(monkeypatch, 110.0, 100, mode=ON)
  drive.run(2.9, speed_kph=110.0)
  assert drive.set_kph == 110.0
  assert drive.run(0.2, speed_kph=110.0).vCruiseCluster == 100.0
  for _ in range(10):  # the driver goes back to 110 with the buttons: kept while the limit is 100
    drive.press("accelCruise", speed_kph=100.0)
  assert drive.set_kph == 110.0
  assert drive.run(20.0, speed_kph=110.0).vCruiseCluster == 110.0
  drive.limit = 90  # a different limit for 3 s: synced again
  assert drive.run(3.5, speed_kph=110.0).vCruiseCluster == 90.0


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_a_lost_limit_changes_nothing_and_the_same_value_back_is_no_change(monkeypatch, mode):
  drive = synced(monkeypatch, 84.0, 80, mode=MOVED[mode])
  if mode == RAISE_ONLY:
    assert drive.set_kph == 84.0  # above the limit: raise only (moved to off, kova_limitlower_1208) leaves it
  else:
    assert drive.set_kph == 80.0
  before = float(drive.set_kph)
  drive.limit = 0  # the app sent no limit: the set speed stays, also for 10 s
  assert drive.run(10.0, speed_kph=before).vCruiseCluster == before
  drive.limit = None  # navcamd stopped: stale after 1 s
  assert drive.run(10.0, speed_kph=before).vCruiseCluster == before
  drive.limit = 80  # the same value back: no change, nothing to do
  assert drive.run(5.0, speed_kph=before).vCruiseCluster == before
  # lowered by the driver under 80 (2: also lowering counts as the driver's choice), then the limit drops out and comes back
  drive.press("decelCruise", speed_kph=before)
  chosen = float(drive.set_kph)
  drive.limit = 0
  drive.run(2.0, speed_kph=chosen)
  drive.limit = 80
  assert drive.run(10.0, speed_kph=chosen).vCruiseCluster == chosen


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_a_short_other_limit_or_no_limit_changes_nothing(monkeypatch, mode):
  drive = engaged_at(monkeypatch, 84.0, 100, mode=MOVED[mode])
  for _ in range(4):  # 100 for 2.5 s, then 90 for 0.5 s: never 3 s of one value
    drive.limit = 100
    drive.run(2.5)
    drive.limit = 90
    drive.run(0.5)
  assert drive.set_kph == 84.0
  for limit in (0, None):
    drive = engaged_at(monkeypatch, 84.0, limit, mode=MOVED[mode])
    assert drive.run(10.0).vCruiseCluster == 84.0


def test_a_gap_keeps_the_hold_of_the_same_limit(monkeypatch):
  drive = engaged_at(monkeypatch, 84.0, 100)
  drive.run(2.0)
  drive.limit = 0
  drive.run(0.6)
  drive.limit = 100  # the same value back: the 3 s started before the gap
  assert drive.run(0.6).vCruiseCluster == 84.0  # KOVA kova_limitlower_1208: on raises nothing (was 100)


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_not_in_standby_off_or_while_braking(monkeypatch, mode):
  set_kph = 84.0 if mode == RAISE_ONLY else 110.0
  drive = Card(monkeypatch, mode=MOVED[mode])
  drive.limit = 100
  drive.step(set_kph, enabled=False)
  drive.step(set_kph)
  drive.step(set_kph, enabled=False)  # standby: the set speed is kept
  assert drive.run(5.0, speed_kph=set_kph, enabled=False).vCruiseCluster == set_kph
  assert drive.run(5.0, speed_kph=set_kph, enabled=False, main=False).vCruiseCluster == 255.0  # MAIN off
  drive = engaged_at(monkeypatch, set_kph, 100, mode=MOVED[mode])
  assert drive.run(5.0, speed_kph=set_kph, brake=True).vCruiseCluster == set_kph  # engaged with the brake held
  assert drive.run(5.0, speed_kph=0.0).vCruiseCluster == set_kph  # stopped behind a lead


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_a_brake_resume_keeps_the_choice_a_new_engagement_syncs_again(monkeypatch, mode):
  # KOVA kova_limitlower_1208: no raise (84 stays under the limit 100) and a new engagement keeps the driver's choice
  drive = synced(monkeypatch, 84.0, 100, mode=MOVED[mode])
  assert drive.set_kph == 84.0
  drive.press("decelCruise")
  drive.press("decelCruise")
  assert drive.set_kph == 82.0
  # brake: standby, released while moving: engaged again at the current speed (resume_set_speed), not a new engagement
  drive.run(1.0, speed_kph=80.0, enabled=False, brake=True)
  drive.step(80.0, enabled=False)
  drive.step(80.0)
  assert drive.set_kph == 80.0
  assert drive.run(10.0, speed_kph=80.0).vCruiseCluster == 80.0
  # CANCEL, then SET: a new engagement syncs again after 3 s
  drive.run(1.0, speed_kph=80.0, enabled=False)
  drive.press("decelCruise", speed_kph=80.0, enabled=False)
  drive.step(80.0)
  assert drive.set_kph == 80.0
  drive.run(2.9, speed_kph=80.0)
  assert drive.set_kph == 80.0
  assert drive.run(0.2, speed_kph=80.0).vCruiseCluster == 80.0  # KOVA kova_limitlower_1208: kept, no raise (was 100)


def test_a_limit_that_changed_in_standby_is_followed_once_driving_again(monkeypatch):
  drive = synced(monkeypatch, 100.0, 100, mode=ON)
  drive.run(1.0, speed_kph=100.0, enabled=False)  # standby (CANCEL)
  drive.limit = 70
  drive.run(5.0, speed_kph=100.0, enabled=False)
  assert drive.set_kph == 100.0
  drive.step(100.0, buttons=(("resumeCruise", True),), enabled=False)
  drive.step(100.0, buttons=(("resumeCruise", False),), enabled=False)
  drive.step(100.0)  # RES: a new engagement, back at the kept 100
  assert drive.set_kph == 100.0
  drive.run(2.9, speed_kph=100.0)
  assert drive.set_kph == 100.0
  assert drive.run(0.2, speed_kph=100.0).vCruiseCluster == 70.0


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_the_accelerator_does_not_matter(monkeypatch, mode):
  drive = engaged_at(monkeypatch, 84.0, 100, mode=MOVED[mode])
  assert drive.run(3.1, gas=True).vCruiseCluster == 84.0  # KOVA kova_limitlower_1208: no raise (was 100)


def test_not_while_a_cruise_button_is_held(monkeypatch):
  drive = engaged_at(monkeypatch, 84.0, 100)
  drive.step(buttons=(("gapAdjustCruise", True),))
  assert drive.run(4.0).vCruiseCluster == 84.0  # still held
  drive.step(buttons=(("gapAdjustCruise", False),))
  assert drive.step().vCruiseCluster == 84.0  # KOVA kova_limitlower_1208: no raise (was 100)


def test_within_the_min_and_max_set_speed(monkeypatch):
  drive = engaged_at(monkeypatch, 120.0, 150)
  assert drive.run(3.5, speed_kph=120.0).vCruiseCluster == 120.0  # KOVA kova_limitlower_1208: no raise (was V_CRUISE_MAX)
  for is_metric in (True, False):
    for limit_kph in range(10, 201):
      number = limit_number(limit_kph, is_metric)
      assert V_CRUISE_MIN <= limit_set_kph(number, is_metric) <= V_CRUISE_MAX


def test_compares_the_cluster_number_not_the_ratio_set_speed(monkeypatch):
  # IONIQ 9: the cluster shows about 4 % more than the wheel speed (rlog 79f), vCruise = cluster set x 0.96
  for mode in (RAISE_ONLY, RAISE_AND_LOWER):
    drive = engaged_at(monkeypatch, 100.0, 100, mode=MOVED[mode])
    out = drive.run(10.0, speed_kph=100.0, cluster_ratio=0.96)
    assert out.vCruise < 99.0 and out.vCruiseCluster == 100.0 and drive.set_kph == 100.0
  drive = engaged_at(monkeypatch, 84.0, 100)
  out = drive.run(3.5, cluster_ratio=0.96)
  # KOVA kova_limitlower_1208: no raise (was the cluster 100)
  assert out.vCruiseCluster == 84.0 and out.vCruise == pytest.approx(84.0 * drive.car.v_cruise_helper.cluster_ratio.ratio)


def test_lowered_by_the_driver_stays_for_that_limit_and_syncs_on_a_new_one(monkeypatch):
  # KOVA kova_limitlower_1208: on raises nothing - 84 stays, the driver's 83 stays, the new limit 110 raises nothing (was 110)
  drive = synced(monkeypatch, 84.0, 100)
  assert drive.set_kph == 84.0
  drive.press("decelCruise")
  assert drive.set_kph == 83.0
  assert drive.run(20.0).vCruiseCluster == 83.0  # the same limit: kept
  drive.limit = 110  # a different limit held 3 s (it reaches card with the next message, within 0.2 s): looked at again
  drive.run(2.9)
  assert drive.set_kph == 83.0
  drive.run(0.4)
  assert drive.set_kph == 83.0
  # lowered under a limit that then flickers to another value for less than 3 s: still kept
  drive.press("decelCruise")
  drive.limit = 90
  drive.run(2.0)
  drive.limit = 110
  assert drive.run(10.0).vCruiseCluster == 82.0


def test_engaging_waits_3_s_too(monkeypatch):
  # the limit has lasted long before the engagement: still 3 s of driving first
  drive = Card(monkeypatch)
  drive.limit = 100
  drive.run(10.0, speed_kph=84.0, enabled=False)
  drive.step(84.0)
  assert drive.set_kph == 84.0
  drive.run(2.9)
  assert drive.set_kph == 84.0
  assert drive.run(0.2).vCruiseCluster == 84.0  # KOVA kova_limitlower_1208: no raise (was 100)


# --- imperial, the decision and the policy alone ----------------------------------------------------------

def test_imperial_car_gets_the_mph_number():
  sync = RoadLimitSync()
  limit_kph = 65 * MPH_TO_KPH  # 0x4A3 SPEED_LIMIT 65 on a mph car (vehicle_navi.decode_hda_info_4a3)
  assert limit_number(limit_kph, False) == 65 and limit_number(limit_kph, True) == 105
  assert limit_number(round(limit_kph), False) == 65  # kovaNavigation sends km/h rounded: the mph number survives
  set_kph = 60 * 1.6  # VCruiseHelper's imperial grid (IMPERIAL_INCREMENT)
  target = None
  for step in range(round(3.2 * 100)):
    # KOVA kova_limitlower_1208: on (no new_engagement argument any more); 60 mph under the limit 65 mph is not raised
    target = sync.update(now_ns=step * STEP_NS, mode=ON, limit_kph=limit_kph, is_metric=False, engaged=True,
                         driving=True, buttons=False, set_kph=set_kph if target is None else target) or target
  assert target is None  # was 65 x 1.6


def test_one_place_decides_the_change():
  assert sync_set_speed(ON, 84.0, 100.0) is None  # KOVA kova_limitlower_1208: no raise (was 100)
  assert sync_set_speed(ON, 100.0, 100.0) is None
  assert sync_set_speed(MOVED[RAISE_ONLY], 110.0, 100.0) is None  # no lowering (raise only moved to off)
  assert sync_set_speed(ON, 110.0, 100.0) == 100.0
  assert sync_set_speed(ON, 99.97, 100.0) is None  # the same number


def test_policy_hold_counts_while_driving_only():
  sync = RoadLimitSync()

  def update(t, **kwargs):
    # KOVA kova_limitlower_1208: on, no new_engagement argument any more
    inputs = {"mode": ON, "limit_kph": 100.0, "is_metric": True, "engaged": True, "driving": True,
              "buttons": False, "set_kph": 84.0} | kwargs
    return sync.update(now_ns=t, **inputs)

  assert update(0) is None
  assert update(2 * SEC, driving=False) is None
  assert update(SYNC_HOLD_NS + SEC) is None  # driving again since now
  assert update(2 * SYNC_HOLD_NS + SEC - 1) is None
  assert update(2 * SYNC_HOLD_NS + SEC) is None  # KOVA kova_limitlower_1208: 84 under 100 is not raised (was 100)


# --- the limit: the same choice as the road speed limit profile ------------------------------------

def test_navcamd_sends_the_limit_the_road_limit_profile_follows():
  # the app wins while it reports
  nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=True, v2=FakeV2(100))
  nav.handle_can(can_event(hda_info(80, 1), SEC))
  assert road_events(nav.step(SEC)) == [("present", 100)]
  assert nav.navigation(SEC)["selectedRoadLimitKph"] == 100
  nav.v2.limit = 0  # the app does not know: no limit, the stock one stays suppressed
  assert road_events(nav.step(SEC + NAV_NS)) == [("passed", 100)]
  assert "selectedRoadLimitKph" not in nav.navigation(SEC + NAV_NS)
  # no app: the stock navigation, also with the road speed limit profile off (no tracker, no camera events)
  for road_limit, vehicle_cameras in ((True, True), (False, False)):
    stock = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=road_limit, vehicle_cameras=vehicle_cameras)
    stock.handle_can(can_event(hda_info(80, 1), SEC))
    events = stock.step(SEC)
    assert road_events(events) == ([("present", 80)] if road_limit else [])
    state = stock.navigation(SEC)
    assert state["selectedRoadLimitKph"] == 80
    assert messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation.selectedRoadLimitKph == 80
  # a legacy UDP app is connected: no limit (it sends none navcamd reads), the stock one suppressed
  legacy = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=True)
  legacy.handle_can(can_event(hda_info(80, 1), SEC))
  assert legacy.receive(b'{"nRoadLimitSpeed": 80}', PHONE, SEC, WIFI) == "accepted"
  assert road_events(legacy.step(SEC)) == [("present", 80)]
  assert legacy.navigation(SEC)["selectedRoadLimitKph"] == 80


def test_navcamd_sends_only_valid_limits_in_kph():
  # a mph car: 65 mph is sent as 105 km/h and comes back as 65 mph; 250 mph (402 km/h) is not a limit (road_limit.valid_limit)
  for limit, sent in ((65, 105), (250, None)):
    nav = NavCamera((0, HDA_INFO_4A3_ADDR), is_metric=False, session="s", vehicle_cameras=False)
    nav.handle_can(can_event(hda_info(limit, 1), SEC))
    nav.step(SEC)
    state = nav.navigation(SEC)
    assert state.get("selectedRoadLimitKph") == sent
    assert messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation.selectedRoadLimitKph == (sent or 0)


def test_bridge_reads_without_waiting_and_drops_an_old_limit():
  helper = VCruiseHelper(car.CarParams(openpilotLongitudinalControl=True))
  bridge = RoadLimitSyncBridge(helper)
  started = time.monotonic()
  bridge._poll()  # nothing published: returns at once
  assert time.monotonic() - started < 0.1
  assert bridge.limit(SEC) is None
  bridge.receive(navigation_reader(100), SEC)
  assert bridge.limit(SEC + LIMIT_TIMEOUT_NS) == 100.0
  assert bridge.limit(SEC + LIMIT_TIMEOUT_NS + 1) is None
  bridge.receive(navigation_reader(0), SEC)
  assert bridge.limit(SEC) is None
