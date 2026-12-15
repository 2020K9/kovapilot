"""Entering a section zone (구간단속) faster than its limit (kova_sectentry_1208, janpoo 12/08 08:39:13 '1. B 2. A').

Inside a zone the section event is present at distance 0 (the app's kova_navi_udp "section-N", the stock zone's "car-section-N",
kova_stocksectfix_1208), so an approach's progress (the distance driven towards the point) stayed 0 and the cap held the entry
speed (b1c4bde0e). Now such an approach moves along the same ramp as a speed camera's (0.6 m/s^3 in and out, at most 1.2 m/s^2)
with the time since it started: 100 km/h into an 80 zone comes down to 80 after 6.6 s and 166 m (a constant 1.2 m/s^2 from the
first instant would take 4.6 s and 116 m). A new section approach in the same zone takes over from the last one: the same limit
keeps its ramp (the stock zone an app section ends), another limit starts at the cap then. Entered at or under the limit, and for
cameras, speed bumps, road limits and the stock camera warning, nothing changes (the way before: SECTION_EVENT_PREFIXES = ()). An
app section that met the stock zone keeps that zone ended until it ends (정할 것 2 A).

KOVA: 구간에 제한보다 빠르게 들어가면 구간 안(거리 0)에서도 시작한 뒤 지난 시간으로 카메라와 같은 램프(1.2 m/s² 까지)를 따라 제한까지.
"""
import itertools
import math

import pytest

from openpilot.kovapilot.bridges import camera_shadow
from openpilot.kovapilot.bridges.camera_runtime import (BUMP_KIND, CAMERA_KIND, CAMERA_MIN_FINISH_M, ROAD_LIMIT_KIND, ROAD_LIMIT_SOURCE,
                                                      CameraRuntime)
from openpilot.kovapilot.navigation.camera_profile import RECOVERY_ACCEL_MPS2, STOCK_NAVI_DECEL_MPS2, speed_ramp
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message
from openpilot.kovapilot.navigation.vehicle_navi import SECTION_SOURCE, VEHICLE_SOURCE
from openpilot.kovapilot.tests.test_stock_section_1208 import (APP, APP_SECTION, DELAY_S, FD, FRAME_NS, KPH, NO_ITEM, PHONE, SEC, STEP_NS,
                                                               WIFI, app_section_events, drive, legacy, runtime, sections, stock_only, zone)
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME, J_CRUISE_VALS

JERK = min(J_CRUISE_VALS)  # plannerd's camera ramp jerk
RAMP_100_80 = speed_ramp(100 * KPH, 80 * KPH, -A_SPEED_CAP_MIN, max_jerk_mps3=JERK)
STEP_MPS = -A_SPEED_CAP_MIN * FRAME_NS / SEC  # the most a 1.2 m/s^2 cap comes down in a frame
SEQUENCE = itertools.count(1)


def old_way(monkeypatch):
  """The way before kova_sectentry_1208: no approach is a section one (its progress is the distance driven, 0 inside a zone)."""
  monkeypatch.setattr(camera_shadow, "SECTION_EVENT_PREFIXES", ())


def event(event_id, state, limit_kph, now, distance_m=0.0, source=APP):
  return {"source": source, "session": "a", "eventId": event_id, "sequence": next(SEQUENCE), "observedMonoTime": now, "state": state,
          "roadMatch": True, "verifiedSinglePoint": True, "distanceM": distance_m, "targetMps": limit_kph / 3.6}


def plain(rows):
  """drive rows without the approach objects: (t, speed, cap, cap decel, recovery)."""
  return [(t, v, cap, decel, recovery) for t, v, cap, decel, _, recovery in rows]


def caps_of(rows):
  return [cap for _, _, cap, *_ in rows]


def steady_down(caps):
  """Never up and never steeper than 1.2 m/s^2."""
  return all(0.0 <= a - b <= STEP_MPS + 1e-9 for a, b in zip(caps, caps[1:], strict=False))


def handover(app_limit_kph=80, at_s=3.0):
  """The stock zone 80 alone, then the app section (06:03:55 꼴, here while the cap is coming down)."""
  nav = NavCamera(FD, session="s")

  def feed(now, v):
    nav.update_speed(now, v)
    nav.receive(legacy(**({**APP_SECTION, "nSdiSpeedLimit": app_limit_kph} if now >= at_s * SEC else NO_ITEM)), PHONE, now, WIFI)
    zone(nav, now, 79, 80)
    return nav.step(now)
  return feed


@pytest.mark.parametrize("profile", [1, 2, 3])
def test_1_faster_into_an_app_section_comes_down_to_its_limit(profile, monkeypatch):
  """100 km/h (set 120) into the app's 80: the cap goes from 100 down to 80 at most at 1.2 m/s^2 (never under 80), the car that
  follows it reaches 80 when the camera ramp ends (6.6 s, 166 m — [셈] 4.6 s at a constant 1.2 m/s^2), whatever the profile."""
  rows, _ = drive(app_section_events(), seconds=15, v0_kph=100.0, cruise_kph=120.0, profile=profile)
  caps, speeds = caps_of(rows), [v for _, v, *_ in rows]
  assert caps[0] == pytest.approx(100 * KPH) and caps[-1] == pytest.approx(80 * KPH, abs=1e-5)
  assert all(cap is not None and 80 * KPH - 1e-5 <= cap <= 100 * KPH + 1e-9 for cap in caps) and steady_down(caps)
  assert all(v >= 80 * KPH - 1e-5 for v in speeds)
  assert all(a - b <= STEP_MPS + 1e-9 for a, b in zip(speeds, speeds[1:], strict=False))  # the car: at most 1.2 m/s^2 too
  assert all(decel == pytest.approx(-A_SPEED_CAP_MIN) for _, _, _, decel, *_ in rows)
  reached_s = next(t for t, v, *_ in rows if v <= 80 * KPH + 1e-5) / SEC
  assert RAMP_100_80.duration_s == pytest.approx(6.63, abs=0.01) and RAMP_100_80.distance_m == pytest.approx(165.7, abs=0.1)
  assert abs(reached_s - RAMP_100_80.duration_s) <= 1.0
  assert sum(v * FRAME_NS / SEC for t, v, *_ in rows if t < reached_s * SEC) == pytest.approx(RAMP_100_80.distance_m, abs=5.0)
  old_way(monkeypatch)
  old_rows, _ = drive(app_section_events(), seconds=15, v0_kph=100.0, cruise_kph=120.0, profile=profile)
  assert all(cap == pytest.approx(100 * KPH) for cap in caps_of(old_rows))  # the way before: the entry speed held


def test_2_the_stock_section_the_same_frame_by_frame():
  stock_rows, stock_sent = drive(stock_only(NavCamera(FD, session="s")), seconds=15, v0_kph=100.0, cruise_kph=120.0)
  app_rows, _ = drive(app_section_events(), seconds=15, v0_kph=100.0, cruise_kph=120.0)
  assert {e["source"] for e in stock_sent} == {SECTION_SOURCE}
  assert [row[1:4] for row in stock_rows] == [row[1:4] for row in app_rows]
  assert stock_rows[-1][2] == pytest.approx(80 * KPH, abs=1e-5) and steady_down(caps_of(stock_rows))


def test_3_set_at_the_entry_speed_the_cap_comes_under_it(monkeypatch):
  """Set 100 = entered at 100: the cap starts at the set speed (not taken), then comes under it and down to 80."""
  rows, _ = drive(app_section_events(), seconds=15, v0_kph=100.0, cruise_kph=100.0)
  caps = caps_of(rows)
  assert caps[0] is None and all(cap is not None and cap < 100 * KPH for cap in caps[1:])
  assert caps[-1] == pytest.approx(80 * KPH, abs=1e-5) and steady_down(caps[1:])
  old_way(monkeypatch)
  old_rows, _ = drive(app_section_events(), seconds=15, v0_kph=100.0, cruise_kph=100.0)
  assert all(cap is None for cap in caps_of(old_rows))  # the way before: never under the set speed, never taken


@pytest.mark.parametrize("v0_kph", [77.2, 79.4])
def test_4_at_or_under_the_limit_as_before(v0_kph, monkeypatch):
  feeds = (app_section_events, lambda: stock_only(NavCamera(FD, session="s")), handover)
  new = [plain(drive(make(), seconds=15, v0_kph=v0_kph, cruise_kph=120.0)[0]) for make in feeds]
  old_way(monkeypatch)
  old = [plain(drive(make(), seconds=15, v0_kph=v0_kph, cruise_kph=120.0)[0]) for make in feeds]
  assert new == old
  assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for rows in new for _, _, cap, _, _ in rows)


def kinds_runtimes():
  """plannerd's speed runtimes (speed_runtime): cameras, road limits, speed bumps, profile 1."""
  common = {"decel_limit_mps2": -A_CRUISE_MIN, "jerk_limit_mps3": JERK, "response_time_s": CRUISE_ACCEL_RESPONSE_TIME + DELAY_S}
  return {CAMERA_KIND: CameraRuntime(1, **common, estimated_distance_sources={VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2}, kind=CAMERA_KIND,
                                     min_finish_m=CAMERA_MIN_FINISH_M, max_decel_mps2=-A_SPEED_CAP_MIN),
          ROAD_LIMIT_KIND: CameraRuntime(1, **common, estimated_distance_sources={ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2},
                                         kind=ROAD_LIMIT_KIND),
          BUMP_KIND: CameraRuntime(1, **common, kind=BUMP_KIND)}


def drive_kinds(feed, *, seconds, v0_kph, cruise_kph=100.0):
  """drive with the three runtimes; the car follows the lowest cap. Rows (t, speed, caps, decels, recoveries) and the approaches
  seen (kind, event id, in_section)."""
  runtimes = kinds_runtimes()
  v = v0_kph * KPH
  rows, seen = [], set()
  for index in range(int(seconds * SEC / FRAME_NS)):
    now = index * FRAME_NS
    if now % STEP_NS == 0:
      events = feed(now, v)
      if events:
        message = camera_message(events)
        message.logMonoTime = now
        reader = message.as_reader()
        for rt in runtimes.values():
          rt.update(reader)
    caps = [rt.speed_cap(now, v, cruise_kph * KPH) for rt in runtimes.values()]
    seen |= {(kind, event_id, plan.in_section) for kind, rt in runtimes.items() for event_id, plan in rt.policy.approaches.items()}
    rows.append((now, v, tuple(caps), tuple(rt.cap_decel_mps2 for rt in runtimes.values()),
                 tuple(rt.cap_recovery for rt in runtimes.values())))
    live = [cap for cap in caps if cap is not None]
    goal = min(live) if live else cruise_kph * KPH
    v = max(goal, v - 1.3 * FRAME_NS / SEC) if goal < v else min(goal, v + 0.5 * FRAME_NS / SEC)
  return rows, seen


def app_kinds():
  """The app: a camera 60 and a speed bump ahead (their distance driven down)."""
  nav = NavCamera(FD, session="s", road_limit=True)
  odo = [0.0]

  def feed(now, v):
    nav.update_speed(now, v)
    odo[0] += v * STEP_NS / SEC
    camera_m, bump_m = int(700 - odo[0]), int(400 - odo[0])
    values = {"nSdiType": 1, "nSdiSpeedLimit": 60, "nSdiDist": camera_m} if camera_m > 0 else {"nSdiType": -1}
    if bump_m > 0:
      values.update(nSdiPlusType=22, nSdiPlusDist=bump_m)
    nav.receive(legacy(**values), PHONE, now, WIFI)
    return nav.step(now)
  return feed


def stock_warning():
  """No app: the stock camera warning 60 (0x4A3 MapSource 2) without a zone (0x4B4 0), and its limit as the road limit (the
  legacy app carries none)."""
  nav = NavCamera(FD, session="s", road_limit=True)

  def feed(now, v):
    nav.update_speed(now, v)
    zone(nav, now, 0, 60, map_source=2)
    return nav.step(now)
  return feed


def camera_at_0():
  """An app camera present at distance 0: no section, so the way before."""
  def feed(now, v):
    return [event("camera-9", "present", 60, now)]
  return feed


@pytest.mark.parametrize("case", ["app_camera_and_bump", "stock_camera_warning_and_road_limit", "camera_at_distance_0"])
def test_5_cameras_bumps_road_limits_and_the_stock_warning_as_before(case, monkeypatch):
  make = {"app_camera_and_bump": app_kinds, "stock_camera_warning_and_road_limit": stock_warning, "camera_at_distance_0": camera_at_0}[case]
  rows, seen = drive_kinds(make(), seconds=40, v0_kph=96.0)
  old_way(monkeypatch)
  old_rows, old_seen = drive_kinds(make(), seconds=40, v0_kph=96.0)
  assert rows == old_rows and seen == old_seen
  assert seen and not any(in_section for _, _, in_section in seen)
  kinds = {kind for kind, _, _ in seen}
  assert kinds == {"app_camera_and_bump": {CAMERA_KIND, BUMP_KIND, ROAD_LIMIT_KIND}, "stock_camera_warning_and_road_limit": {CAMERA_KIND, ROAD_LIMIT_KIND},
                   "camera_at_distance_0": {CAMERA_KIND}}[case]
  assert any(cap is not None for _, _, caps, *_ in rows for cap in caps)


def test_6_zone_end_mid_ramp_releases_through_the_recovery():
  def feed(now, v):
    if now < 3 * SEC:
      return [event("section-1", "present", 80, now)]
    return [event("section-1", "passed", 80, now)] if now < 4 * SEC else []
  rows, _ = drive(feed, seconds=40, v0_kph=100.0, cruise_kph=120.0)
  before = [cap for t, _, cap, *_ in rows if t < 3 * SEC]
  after = [(cap, recovery) for t, _, cap, _, _, recovery in rows if t >= 3 * SEC]
  assert 80 * KPH + 1.0 < before[-1] < 100 * KPH - 1.0 and steady_down(before)  # the end came mid-ramp
  assert after[0][1] and after[0][0] == pytest.approx(before[-1], abs=1e-9)  # no jump: the recovery starts at the cap
  caps = [cap for cap, _ in after if cap is not None]
  assert all(0.0 <= b - a <= RECOVERY_ACCEL_MPS2[1] * FRAME_NS / SEC + 1e-9 for a, b in zip(caps, caps[1:], strict=False))
  assert after[-1][0] is None  # back at the set speed


@pytest.mark.parametrize("change_s", [8.0, 3.0])
@pytest.mark.parametrize("source", ["app", "stock"])
def test_7_a_new_limit_in_the_zone_goes_on_from_the_cap(source, change_s):
  """80 -> 60 in the zone (both trackers: the old section passed, a new one present): after reaching 80 (8 s) or mid-ramp (3 s)."""
  nav = NavCamera(FD, session="s")

  def feed(now, v):
    if source == "stock":
      nav.update_speed(now, v)
      zone(nav, now, 79, 80 if now < change_s * SEC else 60)
      return nav.step(now)
    if now < change_s * SEC:
      return [event("section-1", "present", 80, now)]
    return ([event("section-1", "passed", 80, now)] if now < (change_s + 1) * SEC else []) + [event("section-2", "present", 60, now)]
  rows, _ = drive(feed, seconds=30, v0_kph=100.0, cruise_kph=120.0)
  caps = caps_of(rows)
  assert all(cap is not None for cap in caps) and steady_down(caps)  # never up at the change, at most 1.2 m/s^2
  assert caps[-1] == pytest.approx(60 * KPH, abs=1e-5) and min(caps) >= 60 * KPH - 1e-5
  index = int(change_s * SEC / FRAME_NS)
  assert caps[index] == pytest.approx(caps[index - 1], abs=1e-9)  # the new approach starts at the cap then
  assert all(decel == pytest.approx(-A_SPEED_CAP_MIN) for _, _, _, decel, *_ in rows)


def test_8_stock_zone_then_the_app_section_mid_ramp_goes_on():
  """The stock zone 80 at 100 km/h, the app section 80 from 3 s (mid-ramp): the cap goes on as if the stock zone went on (the app
  approach takes over the stock one's ramp: no new start), the stock section ends there."""
  rows, sent = drive(handover(), seconds=20, v0_kph=100.0, cruise_kph=120.0)
  stock_rows, _ = drive(stock_only(NavCamera(FD, session="s")), seconds=20, v0_kph=100.0, cruise_kph=120.0)
  stock_present = [e["observedMonoTime"] for e in sent if e["source"] == SECTION_SOURCE and e["state"] == "present"]
  assert stock_present and max(stock_present) < 3 * SEC and any(e["source"] == APP and e["state"] == "present" for e in sent)
  assert [row[1:4] for row in rows] == [row[1:4] for row in stock_rows]
  assert 80 * KPH + 1.0 < caps_of(rows)[int(3 * SEC / FRAME_NS)] < 100 * KPH - 1.0  # mid-ramp
  app_plans = [approaches["section-1"] for *_, approaches, _ in rows if "section-1" in approaches]
  stock_plan = next(approaches["car-section-1"] for *_, approaches, _ in rows if "car-section-1" in approaches)
  assert len({id(plan) for plan in app_plans}) == 1
  assert app_plans[0].ramp == stock_plan.ramp and app_plans[0].ramp_ns == stock_plan.ramp_ns == 0


def test_9_after_the_app_section_the_stock_zone_tail_caps_no_more():
  """12/07 06:07:46 꼴: the stock zone ends 0.47 s after the app section (정할 것 2 A) — entered at 100 km/h this time."""
  def run(stock):
    nav = NavCamera(FD, session="s")

    def feed(now, v):
      nav.update_speed(now, v)
      t = now / SEC
      nav.receive(legacy(**(APP_SECTION if t < 20.0 else NO_ITEM)), PHONE, now, WIFI)
      zone(nav, now, 80 if stock and 0.1 <= t < 20.47 else 0, 80)
      return nav.step(now)
    return drive(feed, seconds=40, v0_kph=100.0, cruise_kph=120.0)
  rows, sent = run(True)
  rows_app, _ = run(False)
  assert sections(sent) == []
  assert [row[1:4] for row in rows] == [row[1:4] for row in rows_app]
  assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for t, _, cap, *_ in rows if 7 * SEC <= t < 20 * SEC)
  after = [cap for t, _, cap, *_ in rows if t >= 20 * SEC and cap is not None]
  assert after and all(b >= a - 1e-9 for a, b in zip(after, after[1:], strict=False))


@pytest.mark.parametrize("case", ["standstill", "creep", "stop_in_the_zone"])
def test_10_standstill_and_slow_no_bad_cap(case):
  """At a standstill, 0.1 km/h, or stopped right after a fast entry (no wheel distance): the cap stays a finite speed between the
  limit and the entry speed, and comes down with the time (to 80 even while stopped)."""
  def speed(t):
    if case == "standstill":
      return 0.0
    if case == "creep":
      return 0.1 * KPH
    return max(0.0, 100 * KPH - 4.0 * t) if t < 15.0 else min(60 * KPH, 1.0 * (t - 15.0))
  rt = runtime()
  caps, decels = [], []
  for index in range(int(30 * SEC / FRAME_NS)):
    now = index * FRAME_NS
    if now % STEP_NS == 0:
      message = camera_message([event("section-1", "present", 80, now)])
      message.logMonoTime = now
      rt.update(message.as_reader())
    caps.append(rt.speed_cap(now, speed(now / SEC), 120 * KPH))
    decels.append(rt.cap_decel_mps2)
  assert all(cap is not None and math.isfinite(cap) and 80 * KPH - 1e-5 <= cap <= 100 * KPH + 1e-9 for cap in caps)
  assert all(decel is not None and math.isfinite(decel) and 0 < decel <= -A_SPEED_CAP_MIN + 1e-9 for decel in decels)
  if case == "stop_in_the_zone":
    assert caps[0] == pytest.approx(100 * KPH) and steady_down(caps)
    assert caps[int(7 * SEC / FRAME_NS)] == pytest.approx(80 * KPH, abs=1e-5)  # down to 80 though the car stopped at 6.9 s
  else:
    assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for cap in caps)
