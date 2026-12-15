"""KOVA: cluster NAV icon — the stock navigation events ahead (CAN-FD 0x4BE/0x4B8 profile type 16: camera, speed bump, limit zone,
school zone) count as car navigation info for 120 s after the last one, each new one restarting the 120 s; the app's 4 s and
0x4A3's 1 s are as they were, and the camera events, sections, road limits and source do not change (display only).
The behaviour tests import nothing new, so on the code before (a920a0914) the unchanged ones pass and the new ones fail.

KOVA kova_navfix_1210 (janpoo 12/10 13:11 '신호가 들어올 때마다 타이머 갱신', 13:25 A 120초, 13:30 '앱은 따로'): 순정 앞길 사건 120초 NAV 초록
시험 — 앱 4초·0x4A3 1초·카메라 사건·구간·도로 제한·source 는 그대로."""
import json

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.hud.navigation import navigation_active
from openpilot.kovapilot.navigation.kova_navi_udp import APP_TIMEOUT_NS
from openpilot.kovapilot.navigation.kova_navi_v2 import Snapshot
from openpilot.kovapilot.navigation.navcamd import STEP_NS, NavCamera, navigation_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR, NAVI_HU_ADDR, SIGNAL_TIMEOUT_NS
from openpilot.kovapilot.tests.test_navcamd import PHONE, WIFI, can_event, hda_info, navi_hu

SEC = 1_000_000_000
HOLD = 120 * SEC
PROFILE_4BE, PROFILE_4B8 = 0x4BE, 0x4B8  # carrot hyundai_canfd.dbc BO_ 1214 NEW_MSG_4BE / BO_ 1208 NEW_MSG_4B8
POSITION_4B4, SEGMENT_4B9 = 0x4B4, 0x4B9


def profile(value, offset, ptype=16, counter=0, update=0, path_index=0):
  """A 0x4BE / 0x4B8 frame: PROLONG_VALUE 0|32, OFFSET 32|13, CYCLIC_COUNTER 45|2, UPDATE 47|1, PATH_INDEX 48|6, PROFILE_TYPE 54|5."""
  raw = ((value & 0xFFFFFFFF) | (offset & 0x1FFF) << 32 | (counter & 0x3) << 45 | (update & 0x1) << 47 |
         (path_index & 0x3F) << 48 | (ptype & 0x1F) << 54)
  return raw.to_bytes(8, "little")


# the kinds carrot names (_classify_vehicle_navi_profile); the NAV icon only asks whether one is ahead
CAMERA_80 = profile((17 << 4) | 0, 1999)  # fixed camera 80 km/h, 1,999 m ahead (seen in the app drives)
BUMP = bytes.fromhex("060000003d410804")  # speed bump 317 m ahead (carrot test_navi_profile_4b8 frame)
SECTION_50 = profile((11 << 4) | 7, 0)  # limit zone 50 km/h: kind 7, no distance (seen in 000007f7: 30·40·50)
SCHOOL = profile(9, 200)  # school zone 200 m ahead
EVENTS = {"camera": CAMERA_80, "bump": BUMP, "section": SECTION_50, "school": SCHOOL}
NOT_EVENTS = {
  "type 31": profile(6, 317, ptype=31), "type 15": profile(6, 317, ptype=15), "value 0": profile(0, 317),
  "value 0xFFFFFFFF": profile(0xFFFFFFFF, 317), "value 0x200": profile(0x200, 317), "camera with no distance": profile(0x110, 0),
  "distance 8191": profile(0x110, 8191),
}


def reader(state):
  return messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation


def nav_canfd(bus=0, **kwargs):
  return NavCamera((bus, HDA_INFO_4A3_ADDR), session="s", **kwargs)


def feed(nav, address, dat, mono_ns, bus=0):
  nav.handle_can(can_event(address, dat, bus, mono_ns))


def valid_at(nav, now_ns):
  nav.step(now_ns)
  return nav.vehicle_valid


def test_decode_and_classify_profile_frames():
  from openpilot.kovapilot.navigation.vehicle_navi import (NAVI_PROFILE_ADDRS, STOCK_PROFILE_HOLD_NS, NaviProfile, decode_navi_profile,
                                                           navi_profile_event)
  assert NAVI_PROFILE_ADDRS == frozenset((PROFILE_4BE, PROFILE_4B8))
  assert STOCK_PROFILE_HOLD_NS == HOLD
  assert decode_navi_profile(BUMP) == NaviProfile(6, 317, 16)
  assert decode_navi_profile(CAMERA_80) == NaviProfile(0x110, 1999, 16)
  assert decode_navi_profile(SECTION_50) == NaviProfile(0xB7, 0, 16)
  assert decode_navi_profile(profile(9, 200, counter=3, update=1, path_index=63)) == NaviProfile(9, 200, 16)
  for name, dat in EVENTS.items():
    assert navi_profile_event(decode_navi_profile(dat)), name
  for name, dat in NOT_EVENTS.items():
    assert not navi_profile_event(decode_navi_profile(dat)), name
  # the edges of the measured rule: any kind with a distance 1..8190 m, a limit zone only with no distance
  assert navi_profile_event(decode_navi_profile(profile(0x1FF, 8190)))
  assert navi_profile_event(decode_navi_profile(profile(0x1F3, 1)))
  assert navi_profile_event(decode_navi_profile(profile(0x07, 0)))
  assert not navi_profile_event(decode_navi_profile(profile(0x1F3, 0)))
  for length in (0, 7, 12, 64):
    assert decode_navi_profile(bytes(length)) is None
  assert not navi_profile_event(None)


def test_stock_event_ahead_is_navigation_info_without_a_0x4a3_limit():
  # rlog 000007f7 2026-12-09 (no app): 0x4A3 limit 0 the whole drive, the events ahead came anyway
  for name, dat in EVENTS.items():
    for address in (PROFILE_4BE, PROFILE_4B8):
      nav = nav_canfd(vehicle_cameras=False)
      feed(nav, HDA_INFO_4A3_ADDR, hda_info(0, 1, 0), SEC)
      assert not valid_at(nav, SEC), name
      feed(nav, address, dat, SEC + 100_000_000)
      assert valid_at(nav, SEC + 100_000_000), (name, hex(address))
      state = nav.navigation(SEC + 100_000_000)
      assert state["vehicleNaviValid"] is True and state["source"] == "none"
      assert navigation_active(reader(state), SEC + 100_000_000, SEC + 100_000_000)


def test_hold_is_120_s_after_the_last_event():
  nav = nav_canfd()
  feed(nav, PROFILE_4BE, BUMP, SEC)
  for t, valid in ((SEC, True), (SEC + 60 * SEC, True), (SEC + 119_900_000_000, True), (SEC + HOLD, True),
                   (SEC + 120_100_000_000, False), (SEC + 300 * SEC, False)):
    # 0x4A3 with no road info keeps coming (every 200 ms on the car) and changes nothing
    feed(nav, HDA_INFO_4A3_ADDR, hda_info(0, 1, 0), t)
    assert valid_at(nav, t) is valid, t / SEC


def test_each_new_event_restarts_the_120_s():
  nav = nav_canfd()
  feed(nav, PROFILE_4BE, CAMERA_80, SEC)
  feed(nav, PROFILE_4BE, SECTION_50, 101 * SEC)  # 100 s later: a new event
  assert valid_at(nav, 101 * SEC + 119 * SEC)
  feed(nav, PROFILE_4BE, profile(6, 317, ptype=31), 200 * SEC)  # not an event: no restart
  assert not valid_at(nav, 101 * SEC + 120_100_000_000)
  feed(nav, PROFILE_4B8, BUMP, 230 * SEC)  # 0x4B8 restarts it too
  assert valid_at(nav, 230 * SEC + 119 * SEC)
  assert not valid_at(nav, 230 * SEC + 120_100_000_000)


def test_frames_that_are_not_events_are_ignored():
  for name, dat in NOT_EVENTS.items():
    nav = nav_canfd()
    feed(nav, PROFILE_4BE, dat, SEC)
    feed(nav, PROFILE_4B8, dat, SEC)
    assert not valid_at(nav, SEC), name
  for length in (7, 12, 64):  # not 8 bytes: not this layout
    nav = nav_canfd()
    feed(nav, PROFILE_4BE, CAMERA_80 + bytes(length - 8) if length > 8 else CAMERA_80[:length], SEC)
    assert not valid_at(nav, SEC), length


def test_other_bus_is_ignored():
  nav = nav_canfd(bus=0)
  for bus in (1, 2, 128):
    feed(nav, PROFILE_4BE, BUMP, SEC, bus=bus)
  assert not valid_at(nav, SEC)
  # a car whose camera warning is on bus 1 (CANFD_LKA_STEER_MSG): the events on bus 1 count, bus 0 not
  nav = nav_canfd(bus=1)
  feed(nav, PROFILE_4BE, BUMP, SEC, bus=0)
  assert not valid_at(nav, SEC)
  feed(nav, PROFILE_4BE, BUMP, 2 * SEC, bus=1)
  assert valid_at(nav, 2 * SEC)


def test_can_car_0x544_and_no_signal_car_as_before():
  nav = NavCamera((0, NAVI_HU_ADDR), session="s", vehicle_cameras=False)
  feed(nav, PROFILE_4BE, BUMP, SEC)
  feed(nav, PROFILE_4B8, CAMERA_80, SEC)
  assert not valid_at(nav, SEC)
  feed(nav, NAVI_HU_ADDR, navi_hu(50, True), 2 * SEC)
  assert valid_at(nav, 2 * SEC)
  feed(nav, PROFILE_4BE, BUMP, 2 * SEC)
  assert not valid_at(nav, 2 * SEC + SIGNAL_TIMEOUT_NS + 1)
  nav = NavCamera(None, session="s")
  feed(nav, PROFILE_4BE, BUMP, SEC)
  assert not valid_at(nav, SEC)


def test_0x4a3_cases_as_before():
  # test_nav_icon.test_vehicle_navigation_road_info: the same answers with no event ahead, and the same 1 s
  for dat, valid in ((hda_info(0, 1, 0), False), (hda_info(255, 1, 7), False), (hda_info(80, 1, 1), True),
                     (hda_info(0, 2, 0), True), (hda_info(70, 2, 5), True)):
    nav = nav_canfd(vehicle_cameras=False)
    feed(nav, HDA_INFO_4A3_ADDR, dat, SEC)
    assert valid_at(nav, SEC) is valid, dat.hex()
    assert not valid_at(nav, SEC + SIGNAL_TIMEOUT_NS + 1), dat.hex()


def test_event_does_not_lengthen_the_legacy_app_4_s():
  sources = {}
  for with_event in (False, True):
    nav = nav_canfd()
    data = json.dumps({"nRoadLimitSpeed": 60}).encode()
    assert nav.receive(data, PHONE, SEC, WIFI) == "accepted"
    if with_event:
      feed(nav, PROFILE_4BE, BUMP, SEC)
    seen = []
    for t in (SEC, SEC + APP_TIMEOUT_NS, SEC + APP_TIMEOUT_NS + STEP_NS, 10 * SEC):
      nav.step(t)
      state = nav.navigation(t)
      seen.append((state["source"], navigation_active(reader(state), t, t)))
    sources[with_event] = seen
  assert [s for s, _ in sources[False]] == [s for s, _ in sources[True]] == ["kovaNaviLegacy", "kovaNaviLegacy", "none", "none"]
  assert [a for _, a in sources[False]] == [True, True, False, False]
  assert [a for _, a in sources[True]] == [True, True, True, True]  # the stock event, 120 s


class FakeV2:
  def __init__(self):
    self.connected, self.received_ns = False, None

  def snapshot(self, now_ns):
    return Snapshot(connected=self.connected, last_received_ns=self.received_ns)


def test_event_does_not_lengthen_the_v2_app_4_s_or_a_lost_connection():
  seen = {}
  for with_event in (False, True):
    v2 = FakeV2()
    nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", v2=v2)
    v2.connected, v2.received_ns = True, SEC
    if with_event:
      feed(nav, PROFILE_4BE, CAMERA_80, SEC)
    out = []
    for t, connected in ((SEC, True), (SEC + APP_TIMEOUT_NS, True), (SEC + APP_TIMEOUT_NS + STEP_NS, True), (6 * SEC, False)):
      v2.connected = connected
      if t == 6 * SEC:
        v2.received_ns = 6 * SEC  # a packet, but the connection is lost
      nav.step(t)
      out.append((nav.navigation(t)["source"], nav.vehicle_valid))
    seen[with_event] = out
  assert [s for s, _ in seen[False]] == [s for s, _ in seen[True]] == ["kovaNaviV2", "kovaNaviV2", "none", "none"]
  assert [v for _, v in seen[False]] == [False] * 4
  assert [v for _, v in seen[True]] == [True] * 4


def _drive(with_events):
  """60 s at 20 m/s on IONIQ 9 style frames: camera warning, road limit, section zone, no road info; events ahead at 4, 24, 44 s."""
  nav = nav_canfd(road_limit=True)
  steps = []
  for i in range(600):
    now = SEC + i * STEP_NS
    t = i * STEP_NS / SEC
    nav.update_speed(now, 20.0)
    if i % 2 == 0:
      dat = hda_info(60, 2) if t < 10 else hda_info(80, 1) if t < 40 else hda_info(0, 1)
      feed(nav, HDA_INFO_4A3_ADDR, dat, now)
      if 20 <= t < 40:
        feed(nav, POSITION_4B4, (70 << 21).to_bytes(8, "little"), now)
        feed(nav, SEGMENT_4B9, bytes(8), now)
    if with_events and i in (40, 240, 440):
      feed(nav, PROFILE_4BE, (CAMERA_80, SECTION_50, BUMP)[i // 200], now)
    events = nav.step(now)
    steps.append((events, nav.navigation(now)))
  return steps


def test_camera_events_sections_road_limits_and_source_do_not_change():
  before, after = _drive(False), _drive(True)
  kinds = {(e["source"], e["state"]) for events, _ in before for e in events}
  assert {("vehicle_navi", "present"), ("vehicle_navi_section", "present")} <= kinds  # the drive has cameras and a section
  assert any(state.get("selectedRoadLimitKph") for _, state in before)
  changed = 0
  for (events_b, state_b), (events_a, state_a) in zip(before, after, strict=True):
    assert events_a == events_b  # kovaCameraEvents: cameras, section, road limit
    valid_b, valid_a = state_b.pop("vehicleNaviValid", False), state_a.pop("vehicleNaviValid", False)
    assert state_a == state_b  # source, selectedRoadLimitKph and the rest of kovaNavigation
    assert valid_a or not valid_b
    changed += valid_a != valid_b
  assert changed == 200  # 40.0 s .. 59.9 s: 0x4A3 has no road info any more, the events ahead at 24 s and 44 s hold it


def test_profiles_off_still_count_the_event_for_the_nav_icon():
  # a speed camera / road limit profile off (vehicle_cameras False): no camera events, the NAV icon as with 0x4A3
  nav = nav_canfd(vehicle_cameras=False)
  feed(nav, PROFILE_4BE, CAMERA_80, SEC)
  assert nav.step(SEC) == []
  assert nav.vehicle_valid and nav.navigation(SEC)["vehicleNaviValid"] is True


def test_either_signal_keeps_it_and_a_frame_from_ahead_waits():
  nav = nav_canfd()
  feed(nav, HDA_INFO_4A3_ADDR, hda_info(80, 1), SEC)
  feed(nav, PROFILE_4BE, CAMERA_80, SEC)
  assert valid_at(nav, SEC)
  assert valid_at(nav, SEC + SIGNAL_TIMEOUT_NS + 1)  # 0x4A3 stale: the event ahead keeps it
  assert not valid_at(nav, SEC + HOLD + 1)
  # like 0x4A3 (0 <= now - received): a frame stamped after the step counts from its own time on
  nav = nav_canfd()
  feed(nav, PROFILE_4BE, BUMP, 5 * SEC)
  assert not valid_at(nav, 5 * SEC - 1)
  assert valid_at(nav, 5 * SEC)


def test_hud_navigation_active_follows_vehicle_navi_valid():
  nav = nav_canfd()
  feed(nav, PROFILE_4BE, SCHOOL, SEC)
  for t, active in ((SEC, True), (SEC + HOLD, True), (SEC + HOLD + STEP_NS, False)):
    nav.step(t)
    state = nav.navigation(t)
    assert navigation_active(reader(state), t, t) is active, t / SEC
    assert bool(reader(state).vehicleNaviValid) is active
  # kovaNavigation itself older than 1 s (navcamd stopped) is none, as before
  nav = nav_canfd()
  feed(nav, PROFILE_4BE, SCHOOL, SEC)
  nav.step(SEC)
  assert not navigation_active(reader(nav.navigation(SEC)), SEC, 2 * SEC + 1)
