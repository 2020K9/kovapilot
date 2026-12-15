"""The road speed limit profile slows the car only with the road speed limit sync on 2 (raise and lower), while the cluster
number follows the limit (kova_speedfix_1204, janpoo 2026-12-04 09:04: "동기화 옵션 자체가 올리기만할지 올리고 내리기를 할지가
있는거라, 끔 상태에서는 그냥 운전자가 설정한 설정 속도 악셀 동기화되는 것을 그냥 유지하면되고, 도로 제한 속도 동기화 옵션을 켰을
때만 들어오는 제한 속도에 맞춰 옵션의 기능을 반영하면되 그렇게 진행하자").

- card (RoadLimitSync.follows, RoadLimitSyncBridge.message) sends kovaRoadLimitSync every step; plannerd (RoadLimitFollow)
  gives the road limit runtime the cruise speed only while it says mode 2 and follows.
- 0 off: the road limit neither changes the number nor slows the car (rlog 7d4 07:38:42 60 / 67, 07:42:57 60 / 76,
  07:47:00 50 / 61 held at the limit, 07:38:03 the cap stuck at the accelerator release speed).
- 1 raise only: raising the number is as before, a lower limit changes nothing.
- 2: the number goes to the limit 3 s after it as before, with the profile's deceleration (kova_limitsync2_1203 (다)); once the
  driver changes the number under that limit (buttons, accelerator sync), nothing slows the car to it until a different limit.

KOVA: 도로 제한 상한은 동기화 2가 그 제한을 따를 때만 쓴다. 0·1이면 운전자가 정한 숫자(버튼·악셀 동기화)대로 가고, 2에서 운전자가
숫자를 바꾸면 다음 새 제한까지 상한을 안 쓴다(붙잡음 0·굳는 상한 0). 2에서 운전자가 안 바꾸면 바탕과 프레임마다 같다.

KOVA kova_limitlower_1208 (janpoo 12/08 20:11, 20:16): 2 is now on (lower only), 1 moved to off - the raise of 1 is no raise in the
same scene, a new engagement keeps the driver's choice. KOVA: 2 → 켬, 1 → 끔(같은 장면에서 안 올림), 다시 켜도 운전자 바꿈 그대로.
"""
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.bridges.road_limit_sync import SYNC_STATE_SERVICE, SYNC_STATE_TIMEOUT_NS, RoadLimitFollow
from openpilot.kovapilot.config.personality_weights import cruise_accel_limits
from openpilot.kovapilot.longitudinal.road_limit_sync import OFF, ON, RoadLimitSync
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message, navigation_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_cap_over_set_speed import DELAY_S, KPH, RATIO, inputs, road_limit_runtime
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.kovapilot.tests.test_nav_speed_limit_group import can_event, hda_info
from openpilot.kovapilot.tests.test_road_limit_sync import MOVED, RAISE_ONLY, synced  # KOVA kova_limitlower_1208: the old 1 moved
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_SPEED_CAP_MIN, LongitudinalPlanner

SEC = 1_000_000_000
DT_NS = int(DT_MDL * 1e9)
# the cruise deceleration with the personality 2칸 (standard, personality_weights.CRUISE_ACCEL_LIMITS, c973866df)
CRUISE_DECEL_2 = cruise_accel_limits(log.LongitudinalPersonality.standard, 20.0)[0]


# --- card: RoadLimitSync.follows and kovaRoadLimitSync ---------------------------------------------------------------------

def follows(drive) -> bool:
  return drive.car.road_limit_sync.policy.follows(drive.car.road_limit_sync_mode)


@pytest.mark.parametrize("mode", [OFF, RAISE_ONLY])
def test_off_and_raise_only_never_follow(monkeypatch, mode):
  drive = synced(monkeypatch, 76.0, 50, mode=MOVED[mode])
  assert drive.set_kph == 76.0 and not follows(drive)
  drive.limit = 100
  drive.run(3.5, speed_kph=76.0)
  assert drive.set_kph == 76.0 and not follows(drive)  # KOVA kova_limitlower_1208: raise only moved to off, no raise (was 100)


def test_raise_and_lower_follows_a_new_limit_at_once_and_the_driver_ends_it(monkeypatch):
  drive = synced(monkeypatch, 76.0, 76, mode=ON)
  drive.limit = 50
  drive.run(0.3, speed_kph=76.0)
  assert drive.set_kph == 76.0 and follows(drive)  # before the number follows (3 s): the profile may start slowing
  drive.run(3.0, speed_kph=70.0)
  assert drive.set_kph == 50.0 and follows(drive)
  drive.press("accelCruise", speed_kph=50.0)  # the driver: + under the limit 50
  assert drive.set_kph == 51.0 and not follows(drive)
  drive.run(20.0, speed_kph=51.0)
  assert drive.set_kph == 51.0 and not follows(drive)
  drive.limit = None  # lost, then the same 50 again (another source with the same number is the same input)
  drive.run(2.0, speed_kph=51.0)
  drive.limit = 50
  drive.run(5.0, speed_kph=51.0)
  assert drive.set_kph == 51.0 and not follows(drive)
  drive.limit = 40  # a new limit: followed at once, the number 3 s later
  drive.run(0.3, speed_kph=51.0)
  assert follows(drive) and drive.set_kph == 51.0
  drive.run(3.2, speed_kph=51.0)
  assert drive.set_kph == 40.0 and follows(drive)


def test_the_accelerator_sync_ends_it_too(monkeypatch):
  drive = synced(monkeypatch, 76.0, 60, mode=ON)
  assert drive.set_kph == 60.0 and follows(drive)
  drive.car.cruise_sync_settings = (True, False, False)  # cruise accelerator sync on
  drive.run(0.5, speed_kph=60.0)  # a released pedal first arms it (cruise_accelerator_sync)
  for speed in (62.0, 66.0, 70.0, 74.0, 76.0):
    drive.run(0.5, speed_kph=speed, gas=True)
  drive.run(0.5, speed_kph=76.0)
  assert drive.set_kph > 60.0 and not follows(drive)
  assert drive.run(20.0, speed_kph=76.0).vCruiseCluster == drive.set_kph and not follows(drive)


def test_a_short_other_limit_back_to_the_changed_one_does_not_follow(monkeypatch):
  drive = synced(monkeypatch, 76.0, 50, mode=ON)
  drive.press("accelCruise", speed_kph=50.0)
  drive.limit = 60  # under 3 s, then back to 50: card keeps the driver's number (test_road_limit_sync)
  drive.run(2.0, speed_kph=51.0)
  assert follows(drive)  # 60 would be followed once it lasts 3 s
  drive.limit = 50
  drive.run(5.0, speed_kph=51.0)
  assert drive.set_kph == 51.0 and not follows(drive)


def test_a_brake_resume_keeps_it_a_new_engagement_follows_again(monkeypatch):
  drive = synced(monkeypatch, 76.0, 50, mode=ON)
  drive.press("accelCruise", speed_kph=50.0)
  assert not follows(drive)
  drive.run(1.0, speed_kph=45.0, enabled=False, brake=True)
  drive.step(45.0, enabled=False)
  drive.step(45.0)
  assert not follows(drive)
  drive.run(1.0, speed_kph=45.0, enabled=False)  # CANCEL, then SET: a new engagement
  drive.press("decelCruise", speed_kph=45.0, enabled=False)
  drive.step(45.0)
  assert not follows(drive)  # KOVA kova_limitlower_1208: a new engagement keeps the driver's choice (was: follows again)


def navigation(limit_kph, source):
  return messaging.log_from_bytes(navigation_message({"source": source, "selectedRoadLimitKph": limit_kph}).to_bytes()).kovaNavigation


def test_the_same_limit_from_another_source_keeps_the_driver_number(monkeypatch):
  # a source change only (the app on or off, navcamd road_limit_choice) with the same 50 is no new limit (janpoo 12/04 09:04)
  drive = synced(monkeypatch, 76.0, 50, mode=ON)
  drive.press("accelCruise", speed_kph=50.0)
  assert drive.set_kph == 51.0 and not follows(drive)
  drive.limit = None  # kovaNavigation is sent here
  for source in ("kovaNaviV2", "none", "kovaNaviLegacy", "kovaNaviV2"):
    for _ in range(25):  # 5 s, every 0.2 s as navcamd
      drive.car.road_limit_sync.receive(navigation(50, source), drive.now)
      drive.run(0.2, speed_kph=51.0)
    assert drive.set_kph == 51.0 and not follows(drive), source


def test_card_sends_the_state_every_step(monkeypatch):
  drive = synced(monkeypatch, 76.0, 50, mode=ON)
  sent = []
  drive.car.pm = SimpleNamespace(send=lambda service, msg: sent.append((service, msg)))
  drive.car.sm.frame = 1
  drive.car.last_actuators_output = car.CarControl.Actuators()
  drive.car.rk = SimpleNamespace(remaining=0.0)
  drive.car.state_publish(drive.step(50.0), None)
  states = [messaging.log_from_bytes(msg.to_bytes()) for service, msg in sent if service == SYNC_STATE_SERVICE]
  assert len(states) == 1 and states[0].which() == SYNC_STATE_SERVICE
  state = states[0].kovaRoadLimitSync
  assert (state.mode, state.limitNumber, state.follows) == (ON, 50, True)
  # a Car made without the sync (no road_limit_sync) sends nothing more than before
  sent.clear()
  drive.car.road_limit_sync = None
  drive.car.state_publish(drive.step(50.0), None)
  assert SYNC_STATE_SERVICE not in [service for service, _ in sent]


# --- plannerd: RoadLimitFollow --------------------------------------------------------------------------------------------

def state(mode, follows_limit):
  return SimpleNamespace(mode=mode, follows=follows_limit)


def test_plannerd_gives_the_cruise_speed_only_while_sync_2_follows():
  follow = RoadLimitFollow(subscribe=False)
  assert follow.cruise(20.0, SEC) is None  # nothing from card (no sync on this car, card not sending)
  follow.receive(state(ON, True), SEC)
  assert follow.cruise(20.0, SEC) == 20.0 and follow.cruise(None, SEC) is None
  assert follow.cruise(20.0, SEC + SYNC_STATE_TIMEOUT_NS) == 20.0
  assert follow.cruise(20.0, SEC + SYNC_STATE_TIMEOUT_NS + 1) is None  # stale
  for mode, follows_limit in ((OFF, True), (2, True), (ON, False)):  # KOVA kova_limitlower_1208: an old 2 is no on
    follow.receive(state(mode, follows_limit), SEC)
    assert follow.cruise(20.0, SEC) is None, (mode, follows_limit)


def test_plannerd_gates_only_the_road_limit_runtime():
  # the speed camera and speed bump runtimes get the cruise speed as before (their caps and recovery unchanged)
  src = (Path(__file__).resolve().parents[2] / "selfdrive" / "controls" / "plannerd.py").read_text()
  assert "camera.speed_cap(sm.logMonoTime['modelV2'], sm['carState'].vEgo, cruise_speed)" in src
  assert "bump.speed_cap(sm.logMonoTime['modelV2'], sm['carState'].vEgo, cruise_speed)" in src
  assert "road_limit_cruise = road_limit_follow.cruise(cruise_speed, now_ns)" in src
  assert "road_limit.speed_cap(sm.logMonoTime['modelV2'], sm['carState'].vEgo, road_limit_cruise)" in src


# --- closed loop: card sync + plannerd gate + road limit runtime + planner ------------------------------------------------

@dataclass
class Row:
  t: float
  v: float  # km/h
  a: float
  number: float  # cluster set number
  cap: float | None  # road limit cap from the runtime, km/h
  road: bool  # the planner follows (or releases) the road limit cap
  follows: bool


def drive(*, mode, v0, number0, limit, seconds, gas=None, button=None, accel_sync=True, gate=True, profile=2):
  """Closed loop at 20 Hz as test_cap_over_set_speed.drive, plus card's road speed limit sync (RoadLimitSync on the cluster
  number at the model rate) and plannerd's RoadLimitFollow. limit(t): the stock navigation road limit (None: none);
  gas(t): the driver's acceleration while the accelerator is pressed (None: released; cruise speed None as in
  camera_cruise_speed, the planner reset as longControlState off); button(t): a number the driver sets with the buttons.
  With accel_sync the number follows the cluster speed while the accelerator is pressed above it. gate=False is the
  behaviour before (the runtime always gets the cruise speed). profile=0: no road limit runtime, as plannerd speed_runtime
  with the road speed limit profile 0."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
  v = v0 * KPH
  plan = LongitudinalPlanner(cp, init_v=v)
  number = float(number0)
  sm = inputs(vEgo=v, vCruise=number * RATIO)
  nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=True)
  runtime = road_limit_runtime() if profile else None
  policy = RoadLimitSync()
  follow = RoadLimitFollow(subscribe=False)
  pipe = [0.0] * int(round(DELAY_S / DT_MDL))
  rows = []
  for i in range(int(seconds / DT_MDL)):
    t, now = i * DT_MDL, SEC + i * DT_NS
    pressed = gas(t) if gas is not None else None
    if button is not None and (wanted := button(t)) is not None:
      number = float(wanted)
    if pressed is not None and accel_sync:
      number = max(number, float(round(v / KPH / RATIO)))
    target = policy.update(now_ns=now, mode=mode, limit_kph=limit(t), is_metric=True, engaged=True, driving=True,
                           buttons=False, set_kph=number)  # KOVA kova_limitlower_1208: no new_engagement argument
    if target is not None:
      number = target
    follow.receive(state(mode, policy.follows(mode)), now)
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.vCruise, cs.gasPressed = v, pipe[-1], number * RATIO, pressed is not None
    sm["controlsState"].longControlState = LongCtrlState.off if pressed is not None else LongCtrlState.pid
    set_model(sm, v, 1.0)
    if runtime is not None and i % 2 == 0 and limit(t) is not None:
      nav.handle_can(can_event(hda_info(limit(t), 1), now))
      nav.update_speed(now, v)
      message = camera_message(nav.step(now))
      message.logMonoTime = now
      runtime.update(message.as_reader())
    cruise = None if pressed is not None else number * RATIO * KPH
    cap = runtime.speed_cap(now, v, follow.cruise(cruise, now) if gate else cruise) if runtime is not None else None
    plan.update(sm, now_ns=now, road_limit_speed_cap=cap, road_limit_eligible=runtime is not None and cruise is not None,
                road_limit_decel_mps2=runtime.cap_decel_mps2 if runtime is not None else None)
    a = float(pressed) if pressed is not None else float(plan.output_a_target)
    rows.append(Row(t, v / KPH, a, number, cap / KPH if cap is not None else None,
                    plan.speed_cap_source == "road_limit" and plan.a_speed_cap is not None, policy.follows(mode)))
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def after(rows, t0):
  return [r for r in rows if r.t >= t0]


def held_under_number(rows, t0=0.0):
  """Seconds the road limit cap is followed while it is under the set speed the number gives (the car held under it)."""
  return sum(DT_MDL for r in after(rows, t0) if r.road and r.cap is not None and r.cap < r.number * RATIO - 0.5)


def at(rows, t):
  return min(rows, key=lambda r: abs(r.t - t))


def test_off_limit_60_number_76_follows_the_number():
  rows = drive(mode=OFF, v0=76 * RATIO, number0=76, limit=lambda t: 60, seconds=30.0)
  base = drive(mode=OFF, v0=76 * RATIO, number0=76, limit=lambda t: 60, seconds=30.0, gate=False)
  assert held_under_number(base) > 10.0 and at(base, 29.0).v < 61.0  # before: held at the limit 60, the number 76
  assert not any(r.road or r.cap is not None for r in rows) and held_under_number(rows) == 0.0
  assert all(r.number == 76 for r in rows) and abs(at(rows, 29.0).v - 76 * RATIO) < 0.5


def test_off_limit_30_then_60_number_67_goes_to_67():
  # rlog 7d4 07:38:36: the limit 30 -> 60 with the number 67; before, the car went to 60 only (59 s, with the app camera 60)
  rows = drive(mode=OFF, v0=46.0, number0=67, limit=lambda t: 30 if t < 5.0 else 60, seconds=40.0)
  base = drive(mode=OFF, v0=46.0, number0=67, limit=lambda t: 30 if t < 5.0 else 60, seconds=40.0, gate=False)
  assert at(base, 39.0).v < 60.5
  assert not any(r.road for r in rows) and abs(at(rows, 39.0).v - 67 * RATIO) < 0.5


def test_off_accelerator_over_the_limit_leaves_no_stuck_cap():
  # rlog 7d4 07:38:03: released at 47.8 under the limit 30 and the number 67, then 46 to 48 for 32 s
  def gas(t):
    return 1.0 if 2.0 <= t < 4.0 else None
  rows = drive(mode=OFF, v0=40.0, number0=67, limit=lambda t: 30, seconds=40.0, gas=gas)
  base = drive(mode=OFF, v0=40.0, number0=67, limit=lambda t: 30, seconds=40.0, gas=gas, gate=False)
  assert held_under_number(base, 4.0) > 20.0
  assert held_under_number(rows) == 0.0 and abs(at(rows, 39.0).v - 67 * RATIO) < 0.5


def test_raise_only_raises_84_to_100_and_ignores_a_lower_limit():
  # KOVA kova_limitlower_1208: raise only moved to off - no raise (was 100 at 4.2 s)
  rows = drive(mode=MOVED[RAISE_ONLY], v0=84 * RATIO, number0=84, limit=lambda t: 100 if t >= 1.0 else None, seconds=30.0)
  assert at(rows, 3.9).number == 84 and at(rows, 4.2).number == 84 and abs(at(rows, 29.0).v - 84 * RATIO) < 0.5
  rows = drive(mode=MOVED[RAISE_ONLY], v0=76 * RATIO, number0=76, limit=lambda t: 50 if t >= 1.0 else None, seconds=30.0)
  assert all(r.number == 76 and not r.road for r in rows) and abs(at(rows, 29.0).v - 76 * RATIO) < 0.5


def lower_50(t):
  return 50 if t >= 1.0 else None


def test_raise_and_lower_without_the_driver_is_as_before_frame_by_frame():
  rows = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=40.0)
  base = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=40.0, gate=False)
  assert rows == base
  assert at(rows, 3.9).number == 76 and at(rows, 4.1).number == 50
  # the profile's deceleration as before (stock navigation road limit planned up to 1.2 m/s^2, kova_limitsync2_1203)
  assert min(r.a for r in rows) <= -1.0 and min(r.a for r in rows) >= A_SPEED_CAP_MIN - 1e-6
  assert any(r.road for r in after(rows, 4.1)) and abs(at(rows, 39.0).v - 50 * RATIO) < 0.6


def test_raise_and_lower_with_the_profile_off_slows_at_the_cruise_as_before():
  # 도로 제한 감속 0: no road limit cap; the number goes to 50 3 s after the limit and the cruise (2칸) slows the car
  rows = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=40.0, profile=0)
  base = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=40.0, profile=0, gate=False)
  assert rows == base
  assert not any(r.road or r.cap is not None for r in rows)
  assert at(rows, 3.9).number == 76 and at(rows, 4.1).number == 50
  profile_2 = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=40.0)
  assert min(r.a for r in rows) >= CRUISE_DECEL_2 - 1e-6 and min(r.a for r in profile_2) <= -1.0
  assert abs(at(rows, 39.0).v - 50 * RATIO) < 0.6


@pytest.mark.parametrize("how", ["accelerator", "buttons"])
def test_raise_and_lower_the_driver_back_to_76_keeps_it(how):
  # after the sync to 50: the accelerator (with the accelerator sync) or the buttons back to 76 -> 76 until a new limit
  gas = (lambda t: 1.0 if 30.0 <= t < 37.0 else None) if how == "accelerator" else None
  button = (lambda t: 76 if t >= 30.0 else None) if how == "buttons" else None
  rows = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=80.0, gas=gas, button=button)
  base = drive(mode=ON, v0=76 * RATIO, number0=76, limit=lower_50, seconds=80.0, gas=gas, button=button, gate=False)
  assert at(rows, 29.0).number == 50 and abs(at(rows, 29.0).v - 50 * RATIO) < 0.6
  assert at(rows, 79.0).number >= 74
  assert not any(r.follows for r in after(rows, 38.0))
  assert held_under_number(rows, 30.0) == 0.0 and not any(r.road for r in after(rows, 40.0))
  assert abs(at(rows, 79.0).v - at(rows, 79.0).number * RATIO) < 0.6
  if how == "buttons":
    assert held_under_number(base, 30.0) > 10.0  # before: held at 50 under the number 76
  else:
    # before: the cap re-made at the release speed (the number the accelerator sync took, 07:39:55 '우연히 설정을 따름')
    assert abs(at(base, 79.0).v - at(base, 79.0).number * RATIO) < 1.5


def test_raise_and_lower_after_the_driver_a_lost_same_limit_keeps_it_a_new_one_follows():
  def limit(t):
    if t < 1.0:
      return None
    if 45.0 <= t < 47.0:
      return None  # lost, then the same 50
    return 40 if t >= 60.0 else 50

  rows = drive(mode=ON, v0=76 * RATIO, number0=76, limit=limit, seconds=100.0,
               button=lambda t: 76 if 30.0 <= t < 60.0 else None)
  assert not any(r.road for r in after(rows, 31.0) if r.t < 60.0)
  assert abs(at(rows, 59.0).v - 76 * RATIO) < 0.6
  assert at(rows, 62.9).number == 76 and at(rows, 63.2).number == 40  # the new limit 40, 3 s later
  assert any(r.road for r in after(rows, 60.0)) and abs(at(rows, 99.0).v - 40 * RATIO) < 0.6
  assert held_under_number([r for r in rows if 31.0 <= r.t < 60.0]) == 0.0


def test_no_road_limit_is_as_before_frame_by_frame():
  for mode in (OFF, ON):  # KOVA kova_limitlower_1208: off / on
    rows = drive(mode=mode, v0=60.0, number0=76, limit=lambda t: None, seconds=20.0)
    base = drive(mode=mode, v0=60.0, number0=76, limit=lambda t: None, seconds=20.0, gate=False)
    assert rows == base, mode
