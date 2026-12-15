"""Stock navigation section zone (구간단속) while the app reports no section (kova_stocksectfix_1208, janpoo 12/08 07:06:59
'앱의 정보가 없으면 우리도 순정의 정보를 쓰게 하자. 그리고 A', 07:19:42 '바로 고치고 master-jh 에 넣어줘').

A CAN-FD car's navigation reports a section zone on the camera warning's bus: 0x4B4 POS_RANGE_AVG_SPEED is non-zero inside one
and 0x4A3 SPEED_LIMIT is its limit (carrot _update_vehicle_navi_events; the IONIQ 9 rlogs of 12/07 06:03 and 06:06 have both at
80). navcamd turns it into a section event like the app's (distance 0, the limit as it is, no x1.05) while the app reports no
section (not connected, suspended, off route or no section item), so plannerd follows it the app section's way (the same caps and
planned deceleration; entered faster than the limit that way holds the entry speed, test_5). An app section ends it, and that stock
zone stays ended until it ends (app
priority: at 12/07 06:07:46 the stock zone ended 0.47 s after the app's). Without that signal nothing changes.

KOVA: 앱이 구간을 안 보낼 때만 순정 구간(거리 0·제한 그대로), 앱 구간이 오면 끝·그 순정 구간은 끝날 때까지 다시 안 씀.
"""
import ipaddress
import json

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_KIND, CAMERA_MIN_FINISH_M, ROAD_LIMIT_KIND, CameraRuntime
from openpilot.kovapilot.navigation import navcamd
from openpilot.kovapilot.navigation.camera_profile import STOCK_NAVI_DECEL_MPS2
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message, provide_inputs
from openpilot.kovapilot.navigation.vehicle_navi import (HDA_INFO_4A3_ADDR, NAVI_HU_ADDR, PASSED_REPORT_NS, SECTION_SOURCE,
                                                         SIGNAL_TIMEOUT_NS, VEHICLE_SOURCE, decode_navi_position_4b4)
from openpilot.kovapilot.tests.test_navcamd import hda_info, navi_hu
from openpilot.kovapilot.tests.test_navcamd_v2 import App
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME, J_CRUISE_VALS

SEC = 1_000_000_000
MS = 1_000_000
STEP_NS = navcamd.STEP_NS
FRAME_NS = 50 * MS  # plannerd, 20 Hz
KPH = 1 / 3.6
DELAY_S = 0.5
WIFI = ipaddress.IPv4Network("192.168.43.0/24")
PHONE = ("192.168.43.20", 40000)
FD = (0, HDA_INFO_4A3_ADDR)  # HYUNDAI_IONIQ_9 (test_navcamd.test_vehicle_signal_bus_per_platform)
APP = "kova_navi_app"
APP_SECTION = {"nSdiType": 4, "nSdiSpeedLimit": 80, "nSdiDist": 1500}  # carrot SDI section, as the app sent it at 06:03:55
NO_ITEM = {"nSdiType": -1}


def position(average, extra=0):
  """0x4B4 with POS_RANGE_AVG_SPEED (21|9@1+) = average; extra: other bits."""
  return ((average & 0x1FF) << 21 | extra).to_bytes(8, "little")


def can(mono_ns, *frames, bus=0):
  event = messaging.new_message("can", len(frames), logMonoTime=mono_ns)
  for index, (address, dat) in enumerate(frames):
    event.can[index] = {"address": address, "dat": dat, "src": bus}
  return event.as_reader()


def zone(nav, now, average=80, limit=80, map_source=1, extra=(), bus=0):
  """The stock navigation frames of one moment: 0x4A3 (limit, MapSource 2 = camera warning) and 0x4B4 (the zone average)."""
  nav.handle_can(can(now, (HDA_INFO_4A3_ADDR, hda_info(limit, map_source)), (0x4B4, position(average)), *extra, bus=bus))


def legacy(**values):
  return json.dumps({"nRoadLimitSpeed": 80, "roadcate": 6, **values}).encode()


def sections(events, source=SECTION_SOURCE):
  return [(e["eventId"], e["state"], e["distanceM"], round(e["targetMps"] * 3.6, 6)) for e in events if e["source"] == source]


def runtime(profile=1):
  """plannerd speed_runtime(CAMERA_KIND, {VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2}) at a 0.5 s actuator delay."""
  return CameraRuntime(profile, decel_limit_mps2=-A_CRUISE_MIN, jerk_limit_mps3=min(J_CRUISE_VALS),
                       response_time_s=CRUISE_ACCEL_RESPONSE_TIME + DELAY_S,
                       estimated_distance_sources={VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2}, kind=CAMERA_KIND,
                       min_finish_m=CAMERA_MIN_FINISH_M, max_decel_mps2=-A_SPEED_CAP_MIN)


def drive(feed, *, seconds, v0_kph, cruise_kph=100.0, follow=True, profile=1):
  """navcamd steps every STEP_NS (feed(now, speed) returns that step's events, sent as one kovaCameraEvents), plannerd's camera
  runtime every FRAME_NS. follow: the car follows the cap (down at up to 1.3 m/s^2, up at 0.5), else it keeps its speed.
  Returns rows (t, speed, cap, cap decel, approaches {event id: object}, recovery) and every event sent."""
  rt = runtime(profile)
  v = v0_kph * KPH
  rows, sent = [], []
  for index in range(int(seconds * SEC / FRAME_NS)):
    now = index * FRAME_NS
    if now % STEP_NS == 0:
      events = feed(now, v)
      if events:
        sent += events
        message = camera_message(events)
        message.logMonoTime = now
        rt.update(message.as_reader())
    cap = rt.speed_cap(now, v, cruise_kph * KPH)
    rows.append((now, v, cap, rt.cap_decel_mps2, dict(rt.policy.approaches), rt.cap_recovery))
    if follow:
      goal = cruise_kph * KPH if cap is None else cap
      v = max(goal, v - 1.3 * FRAME_NS / SEC) if goal < v else min(goal, v + 0.5 * FRAME_NS / SEC)
  return rows, sent


def stock_only(nav, average=79, limit=80, map_source=1):
  def feed(now, v):
    nav.update_speed(now, v)
    zone(nav, now, average, limit, map_source)
    return nav.step(now)
  return feed


def app_section_events(limit_kph=80.0):
  """The app tracker's section as navcamd publishes it (kova_navi_udp.EventTracker: distance 0 while present)."""
  def feed(now, v):
    return [{"source": APP, "session": "a", "eventId": "section-1", "sequence": now // STEP_NS + 1, "observedMonoTime": now,
             "state": "present", "roadMatch": True, "verifiedSinglePoint": True, "distanceM": 0.0, "targetMps": limit_kph / 3.6}]
  return feed


def test_decode_section_average():
  assert decode_navi_position_4b4(position(79)) == 79
  assert decode_navi_position_4b4(position(510)) == 510
  assert decode_navi_position_4b4(position(0, extra=0x1FFFFF | 0xFFFFFFFF << 30)) == 0  # POS_OFFSET and the rest are not it
  assert decode_navi_position_4b4(bytes(7)) is None
  assert decode_navi_position_4b4(bytes(24)) is None


def test_1_no_app_stock_zone_is_a_section_at_its_limit_as_it_is():
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, average=79, limit=80)
  assert sections(nav.step(SEC)) == [("car-section-1", "present", 0.0, 80.0)]
  rows, _ = drive(stock_only(NavCamera(FD, session="s")), seconds=5, v0_kph=77.2, follow=False)
  assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for _, _, cap, *_ in rows)  # 80 km/h (float32 targetMps), not 80 x 1.05


@pytest.mark.parametrize("stock_limit", [60, 80, 100])
def test_2_app_section_alone_whatever_the_stock_limit(stock_limit):
  nav = NavCamera(FD, session="s")

  def feed(now, v):
    nav.update_speed(now, v)
    assert nav.receive(legacy(**APP_SECTION), PHONE, now, WIFI) == "accepted"
    zone(nav, now, 80, stock_limit)
    return nav.step(now)
  rows, sent = drive(feed, seconds=10, v0_kph=77.2, cruise_kph=120.0, follow=False)
  assert [e for e in sent if e["source"] == SECTION_SOURCE] == []
  assert {e["eventId"] for e in sent if e["source"] == APP} == {"section-1"}
  assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for _, _, cap, *_ in rows)


def present_stock(events):
  return [s for s in sections(events) if s[1] == "present"]


def test_3_stock_zone_while_the_app_sends_no_section():
  # the legacy app connected without a section item
  nav = NavCamera(FD, session="s")
  assert nav.receive(legacy(**NO_ITEM), PHONE, SEC, WIFI) == "accepted"
  zone(nav, SEC)
  events = nav.step(SEC)
  assert nav.app.connected(SEC) and present_stock(events) == [("car-section-1", "present", 0.0, 80.0)]
  # v2: the section suspended, then the app off route
  speed = {"road_limit_kph": 80, "section": {"active": True, "suspended": True, "speed_limit_kph": 80, "remaining_distance_m": 2500}}
  nav = NavCamera(FD, session="s")
  App(nav).send("speed", speed, SEC)
  zone(nav, SEC)
  events = nav.step(SEC)
  assert nav.v2_live and [e for e in events if e["source"] == APP] == [] and len(present_stock(events)) == 1
  nav = NavCamera(FD, session="s")
  app = App(nav)
  app.send("navigation_status", {"mode": "off_route", "off_route": True}, SEC)
  app.send("speed", {**speed, "section": {**speed["section"], "suspended": False}}, SEC)
  zone(nav, SEC)
  events = nav.step(SEC)
  assert nav.v2_live and nav.snapshot.off_route and [e for e in events if e["source"] == APP] == [] and len(present_stock(events)) == 1
  # the same v2 section active: the app's only
  nav = NavCamera(FD, session="s")
  App(nav).send("speed", {**speed, "section": {**speed["section"], "suspended": False}}, SEC)
  zone(nav, SEC)
  events = nav.step(SEC)
  assert [(e["eventId"], e["state"]) for e in events if e["source"] == APP] == [("section-1", "present")]
  assert sections(events) == []


def test_4_stock_zone_end_or_lost_signal_ends_the_section():
  nav = NavCamera(FD, session="s")
  zone(nav, SEC)
  nav.step(SEC)
  zone(nav, 2 * SEC, average=0)
  assert sections(nav.step(2 * SEC)) == [("car-section-1", "passed", 0.0, 80.0)]
  assert sections(nav.step(2 * SEC + PASSED_REPORT_NS + 1)) == []
  zone(nav, 5 * SEC)
  assert sections(nav.step(5 * SEC)) == [("car-section-2", "present", 0.0, 80.0)]
  nav.handle_can(can(5 * SEC + SIGNAL_TIMEOUT_NS, (HDA_INFO_4A3_ADDR, hda_info(80, 1))))  # 0x4A3 still there, 0x4B4 gone
  assert sections(nav.step(5 * SEC + SIGNAL_TIMEOUT_NS + 1)) == [("car-section-2", "clear", 0.0, 0.0)]
  # on the road: the cap is released through the recovery ramp back to the set speed
  nav = NavCamera(FD, session="s")

  def feed(now, v):
    nav.update_speed(now, v)
    zone(nav, now, 80 if now < 10 * SEC else 0)
    return nav.step(now)
  rows, _ = drive(feed, seconds=40, v0_kph=77.2)
  during = [cap for t, _, cap, *_ in rows if t < 10 * SEC]
  after = [(cap, recovery) for t, _, cap, _, _, recovery in rows if t >= 10 * SEC]
  assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for cap in during)
  assert after[0][1] and after[-1][0] is None
  caps = [cap for cap, _ in after if cap is not None]
  assert all(b >= a - 1e-9 for a, b in zip(caps, caps[1:], strict=False))


def test_5_faster_entry_takes_the_app_section_way():
  """100 km/h into an 80 zone: the stock section takes the app section's way frame by frame (the same cap and planned deceleration,
  1.2 m/s^2 at once). [시험] That way holds the entry speed: a section's distance stays 0, so its ramp does not move on (the app
  section's way since 0d61e7d66, RESULT2 정할 것); the cap never rises above the entry speed and never falls faster than 1.2."""
  stock_rows, _ = drive(stock_only(NavCamera(FD, session="s")), seconds=25, v0_kph=100.0, cruise_kph=120.0)
  app_rows, _ = drive(app_section_events(), seconds=25, v0_kph=100.0, cruise_kph=120.0)
  assert [row[1:4] for row in stock_rows] == [row[1:4] for row in app_rows]
  decels = [row[3] for row in stock_rows if row[3] is not None]
  assert decels and max(decels) == pytest.approx(-A_SPEED_CAP_MIN) and -A_SPEED_CAP_MIN <= 1.2
  caps = [cap for _, _, cap, *_ in stock_rows]
  assert all(cap is not None and cap <= 100 * KPH + 1e-9 for cap in caps)
  assert all(a - b <= 1.2 * FRAME_NS / SEC + 1e-9 for a, b in zip(caps, caps[1:], strict=False))  # never steeper than 1.2 m/s^2
  assert all(b <= a + 1e-9 for a, b in zip(caps, caps[1:], strict=False))  # never up again: no restart


def old(nav):
  """The same NavCamera without the stock section step (the navcamd before kova_stocksectfix_1208)."""
  nav.section_step = lambda now_ns, events, warning: []
  return nav


def same_as_before(make, inputs, seconds=6.0):
  new, before = make(), old(make())
  for index in range(int(seconds * SEC / STEP_NS)):
    now = SEC + index * STEP_NS
    for nav in (new, before):
      inputs(nav, now)
    assert new.step(now) == before.step(now)
    assert new.navigation(now) == before.navigation(now)


@pytest.mark.parametrize("case", ["can_car", "fd_camera_only", "fd_average_0", "fd_gv80", "fd_start_up", "fd_app_first", "fd_setting_off"])
def test_6_without_the_stock_zone_the_same_events_as_before(case):
  def inputs(nav, now):
    nav.update_speed(now, 20.0)
    if case == "can_car":
      nav.handle_can(can(now, (NAVI_HU_ADDR, navi_hu(60, True)), (0x4B4, position(80))))
    elif case == "fd_camera_only":
      nav.handle_can(can(now, (HDA_INFO_4A3_ADDR, hda_info(80, 2))))
    elif case == "fd_average_0":
      zone(nav, now, 0, 80, 2)
    elif case == "fd_gv80":
      zone(nav, now, 80, 80, 2, extra=((0x4B5, bytes(8)),))
    elif case == "fd_start_up":
      zone(nav, now, 510, 255, 7)
    elif case == "fd_app_first":
      nav.receive(legacy(**APP_SECTION), PHONE, now, WIFI)
      zone(nav, now, 80, 60 if now > 3 * SEC else 80, 1)
    else:
      zone(nav, now, 80, 80, 2)
  make = (lambda: NavCamera(FD, session="s", vehicle_cameras=False)) if case == "fd_setting_off" else \
    (lambda: NavCamera((0, NAVI_HU_ADDR) if case == "can_car" else FD, session="s"))
  same_as_before(make, inputs)


def test_7_cameras_bumps_and_road_limits_stay_beside_the_stock_section():
  new, before = NavCamera(FD, session="s", road_limit=True), old(NavCamera(FD, session="s", road_limit=True))
  extra = 0
  for index in range(60):
    now = SEC + index * STEP_NS
    for nav in (new, before):
      nav.update_speed(now, 22.0)
      if index >= 30:  # the app: a camera and a speed bump, no section
        nav.receive(legacy(nSdiType=1, nSdiSpeedLimit=60, nSdiDist=400 - index, nSdiPlusType=22, nSdiPlusDist=90), PHONE, now, WIFI)
      zone(nav, now, 80, 80, 2)  # the stock camera warning and the stock zone
    events, events_before = new.step(now), before.step(now)
    extra += len(sections(events))
    assert [e for e in events if e["source"] != SECTION_SOURCE] == events_before
    if events_before[-1]["source"] == "road_limit":
      assert events[-1]["source"] == "road_limit"  # road limits stay last
  assert extra == 60


def test_gv80_style_navigation_reads_no_zone():
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, extra=((0x4B5, bytes(8)),))
  assert sections(nav.step(SEC)) == []
  nav.handle_can(can(2 * SEC, (0x4B9, bytes(8))))  # a car that sends 0x4B9 too: 0x4B4 is the zone average (carrot)
  zone(nav, 2 * SEC)
  assert present_stock(nav.step(2 * SEC)) == [("car-section-1", "present", 0.0, 80.0)]
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, extra=((0x4DE, bytes(8)),))
  assert sections(nav.step(SEC)) == []
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, extra=((0x4B5, bytes(16)),))  # not that 8-byte 0x4B5
  assert len(present_stock(nav.step(SEC))) == 1
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, bus=1)  # another bus
  assert sections(nav.step(SEC)) == []


def test_start_up_510_and_limit_0_or_255_are_no_new_zone():
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, 510, 255, 7)  # 12/07 17:38:52 and 19:20:02, about 17 s after the start
  assert sections(nav.step(SEC)) == []
  zone(nav, 2 * SEC, 510, 80)  # 510 is no zone here (carrot takes < 511)
  assert sections(nav.step(2 * SEC)) == []
  zone(nav, 3 * SEC, 79, 255)
  assert sections(nav.step(3 * SEC)) == []
  zone(nav, 4 * SEC, 79, 0)
  assert sections(nav.step(4 * SEC)) == []
  zone(nav, 5 * SEC, 79, 80)
  assert sections(nav.step(5 * SEC)) == [("car-section-1", "present", 0.0, 80.0)]
  for t, limit in ((6, 255), (7, 0)):  # no valid limit: the zone stays as it is
    zone(nav, t * SEC, 79, limit)
    assert sections(nav.step(t * SEC)) == [("car-section-1", "present", 0.0, 80.0)]


def test_limit_30_or_below_ends_the_zone_and_a_new_limit_a_new_section():
  nav = NavCamera(FD, session="s")
  zone(nav, SEC, 79, 30)
  assert sections(nav.step(SEC)) == []
  zone(nav, 2 * SEC, 79, 80)
  assert sections(nav.step(2 * SEC)) == [("car-section-1", "present", 0.0, 80.0)]
  zone(nav, 3 * SEC, 79, 30)
  assert sections(nav.step(3 * SEC)) == [("car-section-1", "passed", 0.0, 80.0)]
  zone(nav, 5 * SEC, 79, 80)
  assert sections(nav.step(5 * SEC)) == [("car-section-2", "present", 0.0, 80.0)]
  zone(nav, 6 * SEC, 79, 60)
  assert sections(nav.step(6 * SEC)) == [("car-section-2", "passed", 0.0, 80.0), ("car-section-3", "present", 0.0, 60.0)]


def test_mph_limit():
  nav = NavCamera(FD, session="s", is_metric=False)
  zone(nav, SEC, 50, 50)
  assert sections(nav.step(SEC)) == [("car-section-1", "present", 0.0, round(50 * 1.609344, 6))]
  nav = NavCamera(FD, session="s", is_metric=False)
  zone(nav, SEC, 30, 30)  # 30 mph: carrot's 30 is the raw value
  assert sections(nav.step(SEC)) == []


def test_setting_off_no_stock_section():
  nav = NavCamera(FD, session="s", vehicle_cameras=False)
  zone(nav, SEC)
  assert sections(nav.step(SEC)) == []
  nav = NavCamera(FD, session="s")
  zone(nav, SEC)
  assert len(present_stock(nav.step(SEC))) == 1
  provide_inputs(nav, {CAMERA_KIND: 0, ROAD_LIMIT_KIND: 0, BUMP_KIND: 1})  # speed camera and road limit profiles off while driving
  zone(nav, 2 * SEC)
  assert sections(nav.step(2 * SEC)) == [("car-section-1", "clear", 0.0, 0.0)]


def test_8_no_app_stock_camera_warning_and_zone_together():
  """Both 12/07 zones came with the 0x4A3 camera warning (MapSource 2) all along: without the app, the stock camera warning's
  estimated approach (1.2 m/s^2) brings 100 km/h down to 80 and the section holds it."""
  rows, sent = drive(stock_only(NavCamera(FD, session="s"), 80, 80, map_source=2), seconds=30, v0_kph=100.0, cruise_kph=120.0)
  assert {e["source"] for e in sent if e["state"] == "present"} == {VEHICLE_SOURCE, SECTION_SOURCE}
  caps = [cap for _, _, cap, *_ in rows]
  assert all(cap is not None for cap in caps) and caps[-1] == pytest.approx(80 * KPH, abs=0.01)
  assert all(decel is None or decel <= 1.2 + 1e-9 for _, _, _, decel, *_ in rows)
  assert all(a - b <= 1.2 * FRAME_NS / SEC + 1e-9 and b <= a + 1e-9 for a, b in zip(caps, caps[1:], strict=False))
  first = {}
  for *_, approaches, _ in rows:
    for event_id, plan in approaches.items():
      assert first.setdefault(event_id, plan) is plan  # each approach kept from its first frame: no restart


@pytest.mark.parametrize("tail_s", [0.47, 5.0])
def test_9_app_section_end_then_stock_zone_alone_caps_no_more(tail_s):
  """12/07 06:06:48-06:07:46: the app section from 48.66, the stock zone from 48.78; the app passed at 46.11, the stock zone ended
  0.47 s later. That stock zone met the app section: nothing of it after the app's end (no cap again, no deceleration)."""
  def run(stock):
    nav = NavCamera(FD, session="s")

    def feed(now, v):
      nav.update_speed(now, v)
      t = now / SEC
      nav.receive(legacy(**(APP_SECTION if t < 20.0 else NO_ITEM)), PHONE, now, WIFI)
      zone(nav, now, 80 if stock and 0.1 <= t < 20.0 + tail_s else 0, 80)
      return nav.step(now)
    return drive(feed, seconds=40, v0_kph=85.0)
  rows, sent = run(True)
  rows_app, _ = run(False)
  assert sections(sent) == []
  assert [row[1:4] for row in rows] == [row[1:4] for row in rows_app]
  after = [cap for t, _, cap, *_ in rows if t >= 20 * SEC and cap is not None]
  assert after and all(b >= a - 1e-9 for a, b in zip(after, after[1:], strict=False))


@pytest.mark.parametrize("app_limit", [60, 80, 100])
def test_10_stock_zone_alone_then_app_section(app_limit):
  """12/07 06:03:48.76: the stock zone 80 at 77 km/h, the app section 80 from 06:03:55.15 (6.4 s later): the cap goes on (the
  same limit: never released, never above), the stock section ends there and is not published again, the app approach starts
  once. With another app limit the app's governs: the stock cap's way back up never takes the cap above 80 or the app's."""
  nav = NavCamera(FD, session="s")
  handover = 6.4

  def feed(now, v):
    nav.update_speed(now, v)
    t = now / SEC
    nav.receive(legacy(**({**APP_SECTION, "nSdiSpeedLimit": app_limit} if t >= handover else NO_ITEM)), PHONE, now, WIFI)
    zone(nav, now, 79, 80)
    return nav.step(now)
  rows, sent = drive(feed, seconds=40, v0_kph=77.2, cruise_kph=120.0, follow=False)
  stock = [(e["state"], e["observedMonoTime"]) for e in sent if e["source"] == SECTION_SOURCE]
  assert stock and max(t for state, t in stock if state == "present") < handover * SEC
  assert all(t < (handover + 1.2) * SEC for _, t in stock)  # 'passed' for a second, then nothing
  app_plans = {id(approaches["section-1"]) for *_, approaches, _ in rows if "section-1" in approaches}
  assert len(app_plans) == 1
  caps = [(t, cap) for t, _, cap, *_ in rows]
  assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for t, cap in caps if t < handover * SEC)
  if app_limit == 80:
    assert all(cap == pytest.approx(80 * KPH, abs=1e-5) for _, cap in caps)
  elif app_limit == 60:
    # 77.2 km/h into the app's 60: the app section's way holds the entry speed (test_5)
    assert all(cap <= 77.2 * KPH + 1e-6 for t, cap in caps if t >= handover * SEC)
  else:
    assert all(cap <= 100 * KPH + 1e-5 for _, cap in caps)
    assert caps[-1][1] == pytest.approx(100 * KPH, abs=1e-5)
