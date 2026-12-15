"""Road speed limit sync raises only within reach of the current speed (kova_setspd120_1207, janpoo 2026-12-07 05:51:40
"방금전 주행에서 나는 완전히 서행중이었고 시동 후 30kmh를 넘긴적이 없는데 계기판에 설정속도가 120kmh으로 되어있었어").

qlog 000007e5 05:49:10: raise only, engaged at 28 at 26.2 km/h with the accelerator held, the set speed went to 120; at
05:49:25 again 14 -> 120 at 6.7 km/h. rlog 000007d9 / 000007d7 / 000007e4: the v2 app sent 120 at the end of a route, in a
parking lot and on a free drive, only at 0-59 km/h. A raise now goes at most RAISE_REACH_KPH (60 km/h) over the current
cluster speed; the limit waits, held, until the car is that fast. Lowering (2), the 3 s, the driver's choice: as before.

KOVA: 서행 중 앱이 보낸 120 같은 제한으로 설정 속도를 올리지 않음(지금 계기 속도 + 60 km/h까지만 올림, 내리기는 그대로).

KOVA kova_limitlower_1208 (janpoo 12/08 20:11): no raise at all now (on = lower only, the old 1 moved to off): the same scenes
keep the set speed and the 60 km/h bound went with the raise; lowering as before.
KOVA: 이제 올림이 아예 없음 — 같은 장면에서 설정 그대로(60 한도도 없어짐), 내리기는 그대로.
"""
import pytest

from openpilot.kovapilot.longitudinal import road_limit_sync
from openpilot.kovapilot.longitudinal.road_limit_sync import ON, SYNC_HOLD_NS, RoadLimitSync, sync_set_speed
from openpilot.kovapilot.tests.test_road_limit_sync import MOVED, RAISE_AND_LOWER, RAISE_ONLY, STEP_NS, Card, engaged_at


def test_reach_is_60_kmh():
  assert not hasattr(road_limit_sync, "RAISE_REACH_KPH")  # KOVA kova_limitlower_1208: no raise, so no raise bound (was 60)


def test_the_one_place_bounds_a_raise_by_the_current_speed():
  # KOVA kova_limitlower_1208: never a raise (no speed argument any more); the old 1 moves to off, the old 2 to on
  for old in (RAISE_ONLY, RAISE_AND_LOWER):
    mode = MOVED[old]
    assert sync_set_speed(mode, 28.0, 120.0) is None  # qlog 7e5 05:49:10
    assert sync_set_speed(mode, 14.0, 120.0) is None  # 05:49:25
    assert sync_set_speed(mode, 53.0, 120.0) is None  # rlog 7d7 (2 at the time)
    # the raises of the recorded drives with a right limit are no raise now (were 70, 100, 50)
    assert sync_set_speed(mode, 30.0, 70.0) is None  # rlog 7e4
    assert sync_set_speed(mode, 67.0, 100.0) is None  # rlog 7d5
    assert sync_set_speed(mode, 8.0, 50.0) is None  # rlog 7db
    assert sync_set_speed(mode, 120.0, 120.0) is None
  # lowering is not bound
  assert sync_set_speed(ON, 120.0, 50.0) == 50.0


@pytest.mark.parametrize("mode", [RAISE_ONLY, RAISE_AND_LOWER])
def test_qlog_7e5_slow_with_the_accelerator_keeps_28(monkeypatch, mode):
  drive = engaged_at(monkeypatch, 28.0, 120, mode=MOVED[mode])
  out = drive.run(20.0, speed_kph=26.2, gas=True)
  assert drive.set_kph == 28.0 and out.vCruiseCluster == 28.0
  out = drive.run(20.0, speed_kph=26.2)
  assert out.vCruiseCluster == 28.0


def test_qlog_7e5_engaged_again_at_7_kmh_keeps_14(monkeypatch):
  drive = Card(monkeypatch)
  drive.limit = 120
  drive.run(30.0, speed_kph=14.0, enabled=False)  # the limit lasted long before the engagement
  drive.step(14.0)
  assert drive.set_kph == 14.0
  assert drive.run(10.0, speed_kph=6.7, gas=True).vCruiseCluster == 14.0


def test_a_held_far_limit_is_taken_once_the_car_is_that_fast(monkeypatch):
  drive = engaged_at(monkeypatch, 28.0, 120)
  drive.run(10.0, speed_kph=26.0)
  assert drive.set_kph == 28.0
  assert drive.run(5.0, speed_kph=59.0).vCruiseCluster == 28.0
  # KOVA kova_limitlower_1208: no raise at any speed (was 120 just over 60 km/h)
  assert drive.step(60.5).vCruiseCluster == 28.0


def test_the_cluster_speed_not_the_wheel_speed(monkeypatch):
  # IONIQ 9: cluster about 4 % over the wheel speed; the reach counts from the cluster speed, like the set speeds
  drive = engaged_at(monkeypatch, 28.0, 120)
  assert drive.run(5.0, speed_kph=60.5, cluster_ratio=0.96).vCruiseCluster == 28.0  # wheel 58.1; KOVA kova_limitlower_1208: was 120
  drive = engaged_at(monkeypatch, 28.0, 120)
  assert drive.run(5.0, speed_kph=59.0, cluster_ratio=1.04).vCruiseCluster == 28.0


@pytest.mark.parametrize("set_kph,limit,speed", [(30.0, 70, 25.4), (67.0, 100, 47.7), (8.0, 50, 5.7), (84.0, 100, 84.0)])
def test_recorded_right_raises_still_after_3_s(monkeypatch, set_kph, limit, speed):
  drive = engaged_at(monkeypatch, set_kph, limit)
  drive.run(2.9, speed_kph=speed)
  assert drive.set_kph == set_kph
  assert drive.run(0.2, speed_kph=speed).vCruiseCluster == set_kph  # KOVA kova_limitlower_1208: no raise (was the limit)


def test_raise_and_lower_lowers_from_a_far_set_speed_at_any_speed(monkeypatch):
  drive = engaged_at(monkeypatch, 120.0, 50, mode=ON)
  drive.run(2.9, speed_kph=20.0)
  assert drive.set_kph == 120.0
  assert drive.run(0.2, speed_kph=20.0).vCruiseCluster == 50.0


def test_rlog_7d7_a_short_120_between_50s_changes_nothing_at_46_kmh(monkeypatch):
  drive = engaged_at(monkeypatch, 53.0, 50, mode=ON)
  drive.run(3.5, speed_kph=46.0)
  assert drive.set_kph == 50.0
  drive.limit = 120  # 3.9 s of 120, then 50 again (rlog 7d7 234.58-238.46)
  drive.run(3.9, speed_kph=46.0)
  assert drive.set_kph == 50.0
  drive.limit = 50
  assert drive.run(5.0, speed_kph=46.0).vCruiseCluster == 50.0


def test_the_driver_still_raises_over_the_reach(monkeypatch):
  drive = engaged_at(monkeypatch, 28.0, 120)
  for _ in range(5):
    drive.press("accelCruise", speed_kph=26.0)
  assert drive.set_kph == 33.0
  assert drive.run(10.0, speed_kph=26.0).vCruiseCluster == 33.0


def test_policy_waits_with_the_hold_kept():
  sync = RoadLimitSync()

  def update(t, speed_kph):
    del speed_kph  # KOVA kova_limitlower_1208: on, no speed nor new_engagement argument (no raise bound)
    return sync.update(now_ns=t, mode=ON, limit_kph=120.0, is_metric=True, engaged=True, driving=True,
                       buttons=False, set_kph=28.0)

  t = 0
  while t < 2 * SYNC_HOLD_NS:
    assert update(t, 26.2) is None
    t += STEP_NS
  assert update(t, 60.0) is None  # KOVA kova_limitlower_1208: no raise (was 120)
