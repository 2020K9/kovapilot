"""KOVA kova_limitshow_1215 (janpoo 12/15 20:54:03 '정보가 있는것만 보내면 될것 같아', 20:59:40 '콤마의 제한 속도 표시가 목표속도에
다가가기 위해 조절되는 속도로 표시되는데 그렇 필요 없이 최종 목표 속도만 표시해주면되 그리고 링크에도 LIMIT 에 표시되는 값이 변하지 않고
계속 60으로 표시되고 있어. 제한속도가 표시되고 해제가 되면 링크에도 값을 없애주면되', 21:02:23 '링크에 카메라 제한 속도도 표시는 해야지',
21:06:55 'A') and kova_limitshow2_1215 3B (22:04:21 '3. B'):
- the comma screen number (longitudinalPlan.kovaLimitTargetKph) is the final target of the cap followed from the start of the
  slowing down: a speed camera or bump its limit on the cluster (the target / the set speed's ratio, as the hold showed it), a curve or
  a navigation turn the curve (turn) speed its cap comes down to - a new target of the model after 0.5 s as before; passed: 2 s more
  and none; the start and the end as before; the road limit (Hyundai sync, Tesla target) as before;
- 3B: a curve or navigation turn cap climbing back after it: the number 2 s more and none, not again on that climb; a new bend anew;
- the caps, the plan and every other longitudinalPlan field as before, frame by frame;
- KovaLink LIMIT (speedLimitKph) = that number while it is a speed camera, a section or the road limit; none for a bump, a curve, a
  navigation turn, no limit, 0 or without a fresh longitudinalPlan, and no more from the app's road limit; km/h as the screen's field
  (both the comma screen and KovaLink in mph show the same number) - as kova_limitshow_1215 (janpoo 22:15:03 '도로 제한도 정보가
  사라지면 지워줘야되, 지금은 계속 보여서 내가 문제를 제기한거거든', 22:39:54 '그렇게해' = A).
KOVA: 콤마 화면 숫자 = 최종 목표(카메라·방지턱 = 계기판 제한, 커브·회전 = 그 속도, 감속 시작부터) · 커브·회전 지나 다시 오르면 2초 뒤
지움(3B) · 시작·끝·바뀜 규칙·계획 그대로 · 링크 LIMIT = 1차 그대로(A, 22:39:54)."""
import inspect
from types import SimpleNamespace

import pytest
from openpilot.cereal import custom, log
from openpilot.kovapilot.addon import plannerd as kova_plannerd  # kova_up10_1215 3부: plannerd's KOVA body moved there
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_KIND
from openpilot.kovapilot.bridges.nav_turn_runtime import NavTurnRuntime
from openpilot.kovapilot.display import limit_hud
from openpilot.kovapilot.gateway import navigation_status, telemetry
from openpilot.kovapilot.gateway.navigation_status import LIMIT_REASONS, limit_fields
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.longitudinal.curve_slowdown import (MIN_MOVING_SPEED_MPS, CurveApproach, CurveEstimate, CurveLimiter, CurveLimits,
                                                           _approach_speed)
from openpilot.kovapilot.longitudinal.limit_display import limit_targets
from openpilot.kovapilot.longitudinal.road_limit_sync import ON
from openpilot.kovapilot.tests.test_camera_decel_1207 import KPH, MS, REPORT_NS, SEC, message, runtime
from openpilot.kovapilot.tests.test_gateway_navigation import guided_state, navigation_reader
from openpilot.kovapilot.tests.test_limit_display_1211 import HYUNDAI, TESLA, hyundai_drive, inputs, plan_rows, shown
from openpilot.selfdrive.controls.lib.longitudinal_planner import (A_CRUISE_MIN, CRUISE_ACCEL_RESPONSE_TIME, J_CRUISE_VALS,
                                                                   LongitudinalPlanner)

FRAME_NS = int(DT_MDL * 1e9)
HOLD = int(round(ld.END_HOLD_S / DT_MDL))  # 40 frames: shown 1.95 s more, gone at 2 s
RATIO = 71.475 / 75.0  # test_camera_cluster_target_1214: set 75 on the cluster -> planner 71.475
LIMITS = CurveLimits(decel_mps2=-A_CRUISE_MIN, jerk_mps3=min(J_CRUISE_VALS), response_s=CRUISE_ACCEL_RESPONSE_TIME + 0.15,
                     min_turn_speed_mps=MIN_MOVING_SPEED_MPS)  # plannerd's (longitudinalActuatorDelay 0.15)

def displays(new, old):
  return (new.kova_limit_display.kph, new.kova_limit_display.reason), (old.kova_limit_display.kph, old.kova_limit_display.reason)


def first(rows, index=0):
  return next(i for i, row in enumerate(rows) if row[index][1] != ld.NONE)


def last(rows, index=0):
  return max(i for i, row in enumerate(rows) if row[index][1] != ld.NONE)


# ---- speed camera, section and bump: the limit on the cluster from the start ------------------------------------------------------
def camera_drive(kind=CAMERA_KIND, *, limit_kph=30.0, cluster_kph=60.0, ratio=1.0, d0_m=500.0, seconds=60.0):
  """plannerd's frames (a report every REPORT_NS, the car at the cap, never faster) through two planners: one given limit_targets,
  one not (as before). Rows (new (kph, reason), old (kph, reason), cap km/h or None, recovery, distance m)."""
  rt = runtime(1, kind=kind)
  rt.cluster_ratio = ratio if ratio != 1.0 else None
  set_kph = cluster_kph * ratio  # the planner's (wheel) set speed
  sm = inputs(v_ego=set_kph * KPH, v_cruise_kph=set_kph, cluster_kph=cluster_kph)
  new, old = LongitudinalPlanner(HYUNDAI, init_v=set_kph * KPH), LongitudinalPlanner(HYUNDAI, init_v=set_kph * KPH)
  event_id = "bump-1" if kind == BUMP_KIND else "camera-1"
  v, x, seq, sent, rows = set_kph * KPH, 0.0, 0, 13 * MS, []
  for i in range(int(seconds / DT_MDL)):
    now = i * FRAME_NS
    while sent <= now + 6 * MS:
      seq += 1
      distance = d0_m - (x + v * (sent - now) / SEC)
      rt.update(message(seq, max(distance, 0.0), sent, target_mps=limit_kph * KPH, event_id=event_id,
                        state="present" if distance > 0 else "passed"))
      sent += REPORT_NS
    sm["carState"].vEgo = v
    sm.logMonoTime = {"modelV2": now}
    cap = rt.speed_cap(now, v, set_kph * KPH)
    kwargs = {f"{kind}_speed_cap": cap, f"{kind}_eligible": True, f"{kind}_recovery": rt.cap_recovery}
    if kind == CAMERA_KIND:
      kwargs["camera_decel_mps2"] = rt.cap_decel_mps2
    targets = limit_targets(rt if kind == CAMERA_KIND else None, rt if kind == BUMP_KIND else None, None, None)
    new.update(sm, now_ns=now, limit_targets=targets, **kwargs)
    old.update(sm, now_ns=now, **kwargs)
    rows.append((*displays(new, old), None if cap is None else cap / KPH, rt.cap_recovery, d0_m - x))
    if cap is not None:
      v = min(v, cap)
    x += v * DT_MDL
  return rows


@pytest.mark.parametrize("cluster_kph, ratio, limit", [(60.0, 1.0, 30.0), (75.0, RATIO, 50.0), (100.0, RATIO, 60.0)])
def test_camera_shows_its_limit_from_the_start_and_clears_2_s_after_passing(cluster_kph, ratio, limit):
  rows = camera_drive(cluster_kph=cluster_kph, ratio=ratio, limit_kph=limit)
  start, end = first(rows), last(rows)
  assert (start, end) == (first(rows, 1), last(rows, 1))  # the start and the end as before
  assert {row[0] for row in rows[start:end + 1]} == {(int(limit), ld.CAMERA)}  # one number, no number coming down
  assert max(row[1][0] for row in rows[start:end + 1]) > limit + 5  # before: the cap coming down was shown
  passed = next(i for i, row in enumerate(rows) if row[3])  # the recovery ramp after the camera
  assert rows[start][2] > limit + 5 and rows[passed][4] < 20  # it started while the cap was still high; passed at the point
  assert end == passed + HOLD - 2 and rows[end + 1][0] == (0, ld.NONE)  # 1.95 s shown, gone at 2 s
  assert set(rows[end + 1:]) == {((0, ld.NONE), (0, ld.NONE), *row[2:]) for row in rows[end + 1:]}


def test_bump_shows_its_limit_from_the_start():
  rows = camera_drive(BUMP_KIND, limit_kph=30.0, cluster_kph=50.0, d0_m=250.0, seconds=40.0)
  start, end = first(rows), last(rows)
  assert (start, end) == (first(rows, 1), last(rows, 1))
  assert {row[0] for row in rows[start:end + 1]} == {(30, ld.BUMP)} and max(row[1][0] for row in rows[start:end + 1]) > 35


def test_the_camera_target_is_the_hold_cap_and_none_for_a_recovery():
  rows, rt = [], runtime(1)
  for i in range(120):
    rt.update(message(i + 1, 200.0 - 0.8 * i, i * FRAME_NS, target_mps=40 * KPH))
    cap = rt.speed_cap(i * FRAME_NS, 60 * KPH, 60 * KPH)
    rows.append((cap, rt.cap_target_mps))
  assert sum(cap is not None for cap, _ in rows) > 60
  assert all(target == pytest.approx(40 * KPH) and cap >= target for cap, target in rows if cap is not None)
  assert all((cap is None) == (target is None) for cap, target in rows)
  rt.update(message(999, 0.0, 120 * FRAME_NS, target_mps=40 * KPH, state="passed"))
  assert rt.speed_cap(121 * FRAME_NS, 40 * KPH, 60 * KPH) is not None and rt.cap_recovery and rt.cap_target_mps is None


# ---- curve and navigation turn: the curve (turn) speed the cap comes down to, 3B the climb back ---------------------------------
class Limited:
  """plannerd's curve or navigation turn runtime as limit_targets reads it."""
  def __init__(self):
    self.limiter = CurveLimiter(jerk_mps3=LIMITS.jerk_mps3)


def curve_rows(turns, *, set_kph=60.0, relief_frames=700):
  """turns: (distance m, turn km/h) of the model's curve per frame (None: a straight road), then relief_frames of a straight road.
  Rows (new, old, cap km/h, the limiter's target km/h or None, climbing)."""
  curve = Limited()
  sm = inputs(v_ego=set_kph * KPH, v_cruise_kph=set_kph)
  new, old = LongitudinalPlanner(HYUNDAI, init_v=set_kph * KPH), LongitudinalPlanner(HYUNDAI, init_v=set_kph * KPH)
  v, rows = set_kph * KPH, []
  for i, turn in enumerate(list(turns) + [None] * relief_frames):
    now = i * FRAME_NS
    if turn is None:
      estimate = CurveEstimate(None, True)
    else:
      distance, turn_mps = turn[0], turn[1] * KPH
      estimate = CurveEstimate(CurveApproach(distance, turn_mps, _approach_speed(distance, turn_mps, set_kph * KPH, 0.0, LIMITS), True), True)
    cap = curve.limiter.update(now, estimate, set_kph * KPH)
    sm["carState"].vEgo = v
    sm.logMonoTime = {"modelV2": now}
    new.update(sm, now_ns=now, curve_speed_cap=cap, curve_eligible=True, limit_targets=limit_targets(None, None, curve, None))
    old.update(sm, now_ns=now, curve_speed_cap=cap, curve_eligible=True)
    target = curve.limiter.target_mps
    rows.append((*displays(new, old), None if cap is None else cap / KPH, None if target is None else target / KPH,
                 curve.limiter.climbing))
    v = min(v, cap) if cap is not None else v
  return rows


def test_curve_shows_its_turn_speed_and_ends_2_s_after_the_climb_back_starts():
  # the model sees a 26 km/h curve 120 m ahead, from frame 40 its 19 km/h part 20 m further; the car at the cap
  turns = [(120.0 - 0.8 * i, 26.0) for i in range(40)] + [(max(0.0, 108.0 - 0.8 * i), 19.0) for i in range(150)]
  rows = curve_rows(turns)
  start = first(rows)
  assert start == first(rows, 1) and rows[start][2] > 40  # shown from the same frame, with the cap still high
  lower = next(i for i, row in enumerate(rows) if row[3] is not None and row[3] < 20)  # the limiter takes the 19 km/h part
  assert 40 <= lower < 190 and {row[0] for row in rows[start:lower + 9]} == {(26, ld.CURVE)}  # 9 frames more: under 0.5 s
  assert rows[lower + 9][0] == (19, ld.CURVE) and {row[0] for row in rows[lower + 9:190]} == {(19, ld.CURVE)}
  assert max(row[1][0] for row in rows[start:190]) > 30  # before: the cap coming down
  # 3B: climbing back after the curve - the number 1.95 s more, gone at 2 s, not again on that climb (before: the climbing cap)
  climbing = next(i for i, row in enumerate(rows) if row[4])
  assert climbing > lower and rows[climbing - 1][0] == (19, ld.CURVE) and not any(row[4] for row in rows[:climbing])
  assert {row[0] for row in rows[climbing:climbing + HOLD - 1]} == {(19, ld.CURVE)}
  assert {row[0] for row in rows[climbing + HOLD - 1:]} == {(0, ld.NONE)}
  assert all(row[4] or row[2] is None for row in rows[climbing:])  # the same climb up to the end of the cap
  later = [row for row in rows[climbing + HOLD - 1:] if row[1][1] != ld.NONE]
  assert later and max(row[1][0] for row in later) > 40 and {row[1][1] for row in later} == {ld.CURVE}  # before: 21 -> ... -> 59
  assert rows[-1][0] == rows[-1][1] == (0, ld.NONE) and rows[-1][2] is None


def test_a_new_bend_on_the_climb_starts_anew():
  # a 26 km/h bend, a straight road (the cap climbs back, the number ends), then a 22 km/h bend while still climbing
  bend = [(max(0.0, 120.0 - 0.8 * i), 26.0) for i in range(150)]
  straight = [None] * 120
  second = [(max(0.0, 140.0 - 0.8 * i), 22.0) for i in range(170)]
  rows = curve_rows(bend + straight + second, relief_frames=0)
  climbing = next(i for i, row in enumerate(rows) if row[4])
  assert 150 < climbing < 270 and {row[0] for row in rows[climbing + HOLD - 1:270]} == {(0, ld.NONE)}
  assert rows[269][4] and rows[269][2] < 59  # still climbing when the second bend comes
  again = next(i for i, row in enumerate(rows) if i >= 270 and row[0][1] != ld.NONE)
  assert not rows[again][4] and rows[again][3] == pytest.approx(22.0) and rows[again][0] == (22, ld.CURVE)  # a new approach: anew
  assert rows[again][2] < 59 - ld.OFF_KPH  # by the start rule: the cap more than 1 km/h under the set speed


def test_limiter_target_and_climbing():
  limiter = CurveLimiter()
  far = CurveEstimate(CurveApproach(80.0, 5.0, 12.0, True), True)
  assert limiter.update(0, far, 20.0) == 12.0 and limiter.target_mps == 5.0 and not limiter.climbing
  higher = CurveEstimate(CurveApproach(60.0, 7.0, 13.0, True), True)
  assert limiter.update(FRAME_NS, higher, 20.0) == 12.0 and limiter.target_mps == 5.0  # a higher cap: kept, its target too
  lower = CurveEstimate(CurveApproach(30.0, 8.0, 10.0, True), True)
  assert limiter.update(2 * FRAME_NS, lower, 20.0) == 10.0 and limiter.target_mps == 8.0  # the approach that set it last
  clear = CurveEstimate(None, True)
  now = 2 * FRAME_NS
  while limiter.recovery is None:
    now += FRAME_NS
    limiter.update(now, clear, 20.0)
    assert limiter.climbing == (limiter.recovery is not None)
  assert limiter.target_mps is None and limiter.climbing  # climbing back
  rising = limiter.cap_mps
  for _ in range(20):
    now += FRAME_NS
    limiter.update(now, clear, 20.0)
  assert limiter.cap_mps > rising and limiter.climbing
  # a new approach under the climbing cap: not climbing, its target
  now += FRAME_NS
  lowered = limiter.cap_mps - 0.5
  assert limiter.update(now, CurveEstimate(CurveApproach(40.0, 6.0, lowered, True), True), 20.0) == lowered
  assert not limiter.climbing and limiter.target_mps == 6.0
  while limiter.cap_mps is not None:
    now += FRAME_NS
    limiter.update(now, clear, 20.0)
  assert limiter.target_mps is None and not limiter.climbing  # the cap ended at the set speed


def test_navigation_turn_shows_the_turn_speed_and_ends_2_s_after_the_climb_back():
  turn = NavTurnRuntime(LIMITS)
  sm = inputs(v_ego=60 * KPH, v_cruise_kph=60.0)
  new, old = LongitudinalPlanner(HYUNDAI, init_v=60 * KPH), LongitudinalPlanner(HYUNDAI, init_v=60 * KPH)
  v, x, rows = 60 * KPH, 0.0, []
  for i in range(int(60 / DT_MDL)):
    now = i * FRAME_NS
    if i % 4 == 0:  # navcamd: every 200 ms
      distance = max(0.0, 400.0 - x)
      current = SimpleNamespace(valid=True, distanceM=distance, turnType=12)
      turn.receive(SimpleNamespace(source="kovaNaviV2", guidanceActive=True, offRoute=False, current=current,
                                   next=SimpleNamespace(valid=False, distanceM=0.0, turnType=0)), now)
    cap = turn.speed_cap(now, v, 0.0, 60 * KPH)
    sm["carState"].vEgo = v
    sm.logMonoTime = {"modelV2": now}
    new.update(sm, now_ns=now, nav_turn_speed_cap=cap, nav_turn_eligible=True, limit_targets=limit_targets(None, None, None, turn))
    old.update(sm, now_ns=now, nav_turn_speed_cap=cap, nav_turn_eligible=True)
    rows.append((*displays(new, old), turn.limiter.climbing))
    v = min(v, cap) if cap is not None else v
    x += v * DT_MDL
  start = first(rows)
  assert start == first(rows, 1)
  shown_new = {row[0] for row in rows[start:] if row[0][1] != ld.NONE}
  assert shown_new == {(20, ld.NAV_TURN)}  # left turn: 19.7 km/h (nav_turn.TURN_RADIUS_M 15 m)
  assert max(row[1][0] for row in rows) > 30  # before: the cap coming down
  climbing = next((i for i, row in enumerate(rows) if row[2]), None)
  if climbing is not None:  # 3B: a climb back after the turn ends the number 2 s later (old: climbing numbers)
    assert {row[0] for row in rows[climbing:climbing + HOLD - 1]} <= {(20, ld.NAV_TURN), (0, ld.NONE)}
    assert {row[0] for row in rows[climbing + HOLD - 1:]} == {(0, ld.NONE)}


def test_display_ends_a_climbing_curve_or_turn_cap_as_a_recovery_ramp():
  for source, reason in (("curve", ld.CURVE), ("nav_turn", ld.NAV_TURN)):
    display = ld.LimitDisplay(HYUNDAI, DT_MDL)
    kwargs = {"followed": True, "source": source, "recovery": False, "v_cruise": 60 * KPH}
    display.update(inputs(), caps={source: 30 * KPH}, targets={source: 19 * KPH}, **kwargs)
    assert (display.kph, display.reason) == (19, reason)
    rows = []
    for i in range(60):  # climbing: the cap rising 30 -> 59
      display.update(inputs(), caps={source: (30 + i / 2) * KPH}, targets={source: None, "climbing": (source,)}, **kwargs)
      rows.append((display.kph, display.reason))
    assert rows[:HOLD - 1] == [(19, reason)] * (HOLD - 1) and set(rows[HOLD - 1:]) == {(0, ld.NONE)}
    # the other source climbing changes nothing here
    display = ld.LimitDisplay(HYUNDAI, DT_MDL)
    other = "nav_turn" if source == "curve" else "curve"
    display.update(inputs(), caps={source: 30 * KPH}, targets={source: 19 * KPH, "climbing": (other,)}, **kwargs)
    assert (display.kph, display.reason) == (19, reason)


# ---- as before: the road limit, the start rule, no target, the plan --------------------------------------------------------------
def test_road_limit_paths_as_before():
  targets = {"camera": 10 * KPH, "bump": 10 * KPH, "curve": 10 * KPH, "nav_turn": 10 * KPH, "climbing": ("curve", "nav_turn")}
  for target, tacc in ((80.0, 100.0), (79.0, 99.0)):
    sm = inputs(v_cruise_kph=target, tacc_kph=tacc)
    assert shown(TESLA, [{"limit_targets": targets}] * 3, sm=sm) == shown(TESLA, [{}] * 3, sm=inputs(v_cruise_kph=target, tacc_kph=tacc))
  frames = [(100, True, True)] * 10 + [(80, True, True)] * 20 + [(100, True, True)] * 45
  display = ld.LimitDisplay(HYUNDAI, 0.05)
  display.publish(subscribe=False)
  sm, rows = inputs(), []
  for i, (set_kph, active, follows) in enumerate(frames):
    sm.logMonoTime = {"modelV2": i * FRAME_NS}
    sm["carState"].vCruise = sm["carState"].vCruiseCluster = set_kph
    sm["carControl"].longActive = active
    display.follow.receive(SimpleNamespace(mode=ON, follows=follows), i * FRAME_NS)
    display.update(sm, followed=False, source=None, recovery=False, caps={}, v_cruise=set_kph * KPH, targets=targets)
    rows.append((display.kph, display.reason))
  assert rows == hyundai_drive(frames)


def test_numbers_never_over_the_cap_or_the_set_speed_and_none_without_a_target():
  display = ld.LimitDisplay(HYUNDAI, DT_MDL)
  kwargs = {"followed": True, "source": "curve", "recovery": False}
  display.update(inputs(), caps={"curve": 50 * KPH}, v_cruise=100 * KPH, targets={"curve": 70 * KPH}, **kwargs)
  assert (display.kph, display.reason) == (50, ld.CURVE)  # a target over the cap: the cap
  for targets in (None, {}, {"curve": None}, {"curve": float("nan")}, {"curve": 0.0}, {"camera": 20 * KPH}, {"climbing": ()}):
    display = ld.LimitDisplay(HYUNDAI, DT_MDL)
    display.update(inputs(), caps={"curve": 50 * KPH}, v_cruise=100 * KPH, targets=targets, **kwargs)
    assert (display.kph, display.reason) == (50, ld.CURVE), targets  # as before
  # followed on once the set speed is under the cap (a camera cap the car is still faster than): min(target, set speed)
  display = ld.LimitDisplay(HYUNDAI, DT_MDL)
  camera = {"followed": True, "source": "camera", "recovery": False, "caps": {"camera": 45 * KPH}, "targets": {"camera": 40 * KPH}}
  display.update(inputs(), v_cruise=60 * KPH, **camera)
  assert (display.kph, display.reason) == (40, ld.CAMERA)
  for _ in range(10):
    display.update(inputs(), v_cruise=38 * KPH, **camera)
  assert (display.kph, display.reason) == (38, ld.CAMERA)
  assert limit_targets(None, None, None, None) == {"camera": None, "bump": None, "curve": None, "nav_turn": None, "climbing": ()}
  climbing = SimpleNamespace(limiter=SimpleNamespace(target_mps=None, climbing=True))
  assert limit_targets(None, None, climbing, climbing)["climbing"] == ("curve", "nav_turn")
  assert limit_targets(None, None, SimpleNamespace(limiter=SimpleNamespace(climbing=1)), None)["climbing"] == ()  # only True


SCENES = [([{"camera_speed_cap": 30 * KPH, "camera_eligible": True, "camera_decel_mps2": 1.2, "limit_targets": {"camera": 25 * KPH}}] * 20
           + [{}] * 10, {}),
          ([{"curve_speed_cap": 50 * KPH, "curve_eligible": True, "bump_speed_cap": 40 * KPH, "bump_eligible": True,
             "limit_targets": {"curve": 30 * KPH, "bump": 35 * KPH}}] * 20, {}),
          ([{"nav_turn_speed_cap": 40 * KPH, "nav_turn_eligible": True, "limit_targets": {"nav_turn": 20 * KPH}}] * 20, {}),
          ([{"limit_targets": {"camera": 20 * KPH}}] * 20, {"v_cruise_kph": 80.0, "tacc_kph": 100.0}),
          ([{"curve_speed_cap": 50 * KPH, "curve_eligible": True, "limit_targets": {"curve": 30 * KPH}}] * 10
           + [{"curve_speed_cap": (50 + i) * KPH, "curve_eligible": True, "limit_targets": {"curve": None, "climbing": ("curve",)}}
              for i in range(20)], {})]


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_plan_and_other_fields_as_before(CP):
  for steps, scene in SCENES:
    with_targets = plan_rows(CP, steps, inputs(**scene), base=False)
    assert with_targets == plan_rows(CP, steps, inputs(**scene), base=True), scene
    without = [{k: v for k, v in step.items() if k != "limit_targets"} for step in steps]
    assert with_targets == plan_rows(CP, without, inputs(**scene), base=False), scene
  assert shown(HYUNDAI, SCENES[0][0])[19] == (25, ld.CAMERA)


def test_plannerd_gives_the_targets_and_the_planner_passes_them_on():
  from openpilot.selfdrive.controls import plannerd
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  assert "limit_targets=limit_targets(camera, bump, curve, nav_turn))" in inspect.getsource(plannerd.main) + inspect.getsource(kova_plannerd)
  assert "targets=limit_targets)" in inspect.getsource(lp.LongitudinalPlanner.update)


# ---- KovaLink LIMIT ---------------------------------------------------------------------------------------------------------------
def scene(plan=None, *, plan_ns=SEC, plan_valid=True, navigation=None):
  """road_scene at SEC + 1 of a fresh carState (an old selfdriveState and modelV2), with these as test_gateway_navigation's Sample."""
  times = {"carState": SEC, "selfdriveState": 1, "modelV2": 1}
  data = {"carState": SimpleNamespace(vEgo=10., steeringAngleDeg=4., vCruise=72., vCruiseCluster=72., gearShifter="drive",
                                      leftBlinker=False, rightBlinker=False, brakePressed=False, leftBlindspot=False,
                                      rightBlindspot=False)}
  if plan is not None:
    times["longitudinalPlan"], data["longitudinalPlan"] = plan_ns, log.LongitudinalPlan.new_message()
    data["kovaLongitudinalPlan"] = plan  # kova_up10_1215 5부 B: our fields, the freshness its longitudinalPlan's
  if navigation is not None:
    times["kovaNavigation"], data["kovaNavigation"] = SEC, navigation
  valid = {name: plan_valid or name != "longitudinalPlan" for name in times}

  class Sample(dict):
    pass

  sample = Sample(data)
  sample.valid, sample.alive, sample.logMonoTime = valid, dict.fromkeys(times, True), times
  return road_scene(sample, SEC + 1, 0)


def plan(kph, reason):
  # kova_up10_1215 5부 B: the two fields are kovaLongitudinalPlan's (sent with longitudinalPlan)
  return custom.KovaLongitudinalPlan.new_message(kovaLimitTargetKph=kph, kovaLimitReason=reason)


def test_link_limit_is_the_comma_screen_number_for_a_camera_a_section_or_the_road_limit():
  assert LIMIT_REASONS == (ld.CAMERA, ld.SECTION, ld.ROAD_LIMIT)
  for reason in (ld.CAMERA, ld.SECTION, ld.ROAD_LIMIT):
    assert scene(plan(30, reason))["speedLimitKph"] == 30.0 and limit_fields(plan(254, reason)) == {"speedLimitKph": 254.0}
  for reason in (ld.NONE, ld.BUMP, ld.CURVE, ld.NAV_TURN, 7):
    assert "speedLimitKph" not in scene(plan(30, reason)), reason
  for kph in (0, 255):
    assert "speedLimitKph" not in scene(plan(kph, ld.CAMERA)), kph
  assert limit_fields(None) == {} and limit_fields(SimpleNamespace()) == {}  # display only: never raises


def test_link_limit_needs_a_fresh_valid_plan_and_leaves_the_rest_as_before():
  assert scene(plan(30, ld.CAMERA), plan_ns=1)["speedLimitKph"] == 30.0  # 1 s old
  assert "speedLimitKph" not in scene(plan(30, ld.CAMERA), plan_ns=0)  # older
  assert "speedLimitKph" not in scene(plan(30, ld.CAMERA), plan_valid=False)
  assert "speedLimitKph" not in scene()  # no longitudinalPlan (older samples): nothing, no error
  # the app's road limit (50) no more; the other fields as before, the limit added
  navigation = navigation_reader(guided_state())
  assert navigation.roadLimitKph == 50 and "speedLimitKph" not in scene(navigation=navigation)
  with_limit = scene(plan(30, ld.CAMERA), navigation=navigation)
  assert with_limit.pop("speedLimitKph") == 30.0 and with_limit == scene(navigation=navigation)
  assert "speedLimitKph" not in navigation_status.navigation_fields(navigation, SEC)
  assert '"longitudinalPlan"' in inspect.getsource(telemetry.CerealTelemetry.__init__)


def test_link_limit_unit_shows_the_comma_screen_number():
  # km/h as the comma screen's field; KovaLink converts it to its own unit (display_units.dart fromKph: kph / 1.609344), the comma
  # screen to the car's (limit_hud: kph x 0.621371) - in mph on both they show the same number, in km/h the same as the field
  for kph in range(1, 255):
    assert round(kph * 0.621371) == round(kph / 1.609344), kph
  ui = SimpleNamespace(started=True, is_metric=True, received_since_started=lambda name: True,
                       sm={"kovaLongitudinalPlan": plan(47, ld.CAMERA)})
  assert limit_hud.LimitHud().shown(ui) == ("47", ld.CAMERA) and scene(plan(47, ld.CAMERA))["speedLimitKph"] == 47.0
