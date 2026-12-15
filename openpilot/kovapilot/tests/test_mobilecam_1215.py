"""KOVA kova_mobilecam_1215 (janpoo 2026-12-15 07:46:12 'A' a switch, off by default; 08:48:34 '1. A 2. A' applied at once while
driving; 09:31:09 '추천대로햐' place B: in the navigation speed limits item right under the speed camera profile, shown with openpilot
longitudinal whatever the camera profile, and the old test pins): navigation.mobile_camera_slowdown on = the app's mobile speed cameras
(TMAP type 7) are slowed for like the fixed ones (by the speed camera profile); off = as before.

  ① off: type 7 ignored (UDP 7706 and v2), also with section blocks 2 / 3
  ② on: type 7 is the fixed camera item: the same items, events, distances, targets and end as type 0
  ③ on: the other types stay ignored; 0, 1, 2, 3, 8, 75, 76, 4 and 22 give the same on and off
  ④ on: type 7 with a section block 2 / 3 is a section (as the fixed camera)
  ⑤ while driving: on -> off cleared farther than 50 m, followed until passed within 50 m; off -> on from the next report; navcamd
     reads the switch again when LiveProfiles read the saved settings again (its main loop too)
  ⑥ the camera profile 0: no slowdown with the switch on; with 2 the car is at 60 km/h 100 m before the camera at the latest and back
     to 80 after it, as for a fixed camera (closed loop with plannerd's camera runtime)
  ⑦ the definition: default 0, off value, statusTitle, readers; the item navigation.speed_limits, order 121 right after the camera
     profile, no parent; the road limit sync 122, the speed bump 123; shown with the camera profile 0; hidden without openpilot
     longitudinal; off in KovaLink at its off value; KovaLink's cruise rows as the base (camera 0 / 2 x the switch 0 / 1)
KOVA: 이동식 카메라 감속 칸 — 끔(기본) = 지금 그대로, 켬 = 앱 이동식(7)도 고정식처럼(카메라 감속 프로필대로, 프로필 0 이면 0)."""
from copy import deepcopy
import ipaddress
import os
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_EVENT_SERVICE, CAMERA_KIND, ROAD_LIMIT_KIND, LiveProfiles, read_profiles
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import (CAMERA_PROFILE_KEY, KOVA_PARAMS_KEY, MOBILE_CAMERA_KEY, ROAD_LIMIT_SYNC_KEY,
                                                   SPEED_BUMP_PROFILE_KEY, KovaParamsStore, ParamsKovaParamsBackend, load_bundled_catalog)
from openpilot.kovapilot.gateway import runtime_states
from openpilot.kovapilot.navigation import navcamd
from openpilot.kovapilot.navigation.kova_navi_udp import (LOST_HOLD_M, MOBILE_CAMERA_TYPE, EventTracker, KovaNaviApp, app_section,
                                                         mobile_as_camera, parse_packet, select_items)
from openpilot.kovapilot.navigation.kova_navi_v2 import sdi_values
from openpilot.kovapilot.navigation.navcamd import MobileCamera, NavCamera, camera_message, read_mobile_camera
from openpilot.kovapilot.tests.test_camera_decel_1207 import runtime as plannerd_camera_runtime
from openpilot.kovapilot.tests.test_kova_navi_udp import PHONE, WIFI, packet
from openpilot.kovapilot.tests.test_lcsub_1210 import gateway_items, kovalink_groups
from openpilot.kovapilot.tests.test_nav_speed_limit_group import follow
from openpilot.kovapilot.tests.test_navcamd_profile_off import _Pm, _Sm, _Stop
from openpilot.kovapilot.tests.test_navcamd_v2 import App, present
from openpilot.kovapilot.tests.test_settings_structure import Backend, FakeParams

SEC = 1_000_000_000
STEP_NS = 100_000_000
CATALOG = load_bundled_catalog()
BY_KEY = {setting["key"]: setting for setting in CATALOG["settings"]}
MET = dict.fromkeys((condition["id"] for condition in CATALOG["conditions"]), sc.MET)
DEFAULTS = {setting["key"]: setting["defaultValue"] for setting in CATALOG["settings"]}


def udp(on=False):
  link = KovaNaviApp(EventTracker("kova_navi_app", "s1"))
  link.mobile_camera = on
  return link


def rows(events):
  return [(e["eventId"].split("-")[0], e["state"], round(e["distanceM"], 3), round(e["targetMps"] * 3.6, 3)) for e in events]


def run(link, reports):
  """(time s, odo m, packet fields) -> the events of each step."""
  out = []
  for t, odo, fields in reports:
    assert link.receive(packet(**fields), PHONE, int(t * SEC), odo, WIFI) == "accepted"
    out.append(rows(link.step(int(t * SEC), odo)))
  return out


def approach(sdi_type):
  # 300 m, 180 m, then the app stops reporting it 20 m before it (followed by wheel distance), then passed
  return [(0, 0.0, {"nSdiType": sdi_type, "nSdiSpeedLimit": 60, "nSdiDist": 300}),
          (1, 115.0, {"nSdiType": sdi_type, "nSdiSpeedLimit": 60, "nSdiDist": 180}), (2, 275.0, {}), (3, 301.0, {})]


# ---- ① off -------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("block", [{}, {"nSdiBlockType": 2, "nSdiBlockDist": 900}, {"nSdiBlockType": 3, "nSdiBlockDist": 400}])
def test_1_off_the_mobile_camera_is_ignored(block):
  assert MOBILE_CAMERA_TYPE == 7 and KovaNaviApp(EventTracker("x", "y")).mobile_camera is False  # off by default
  fields = {"nSdiType": 7, "nSdiSpeedLimit": 60, "nSdiDist": 300, **block}
  parsed = parse_packet(packet(**fields))
  assert parsed.sdi and parsed.items == () and parsed.section is None
  link = udp()
  assert run(link, [(0, 0.0, fields)]) == [[]] and link.section is None
  # v2: the speed item with an sdi of type 7
  nav = NavCamera(None, session="s")
  assert nav.app.mobile_camera is False and nav.v2.mobile_camera is False
  app = App(nav)
  sdi = {"type": 7, "distance_m": 300, "speed_limit_kph": 60}
  if block:
    sdi.update(block_type=block["nSdiBlockType"], block_distance_m=block["nSdiBlockDist"])
  app.send("speed", {"road_limit_kph": 80, "sdi": sdi}, 0)
  assert present(nav.step(0)) == [] and nav.snapshot.speed_items == () and nav.snapshot.section is None


# ---- ② on: the fixed camera item -------------------------------------------------------------------------------------------------
def test_2_on_the_mobile_camera_is_the_fixed_camera():
  mobile = run(udp(True), approach(7))
  assert mobile == run(udp(True), approach(0)) == run(udp(False), approach(0))
  assert [[row[:2] for row in step] for step in mobile] == [[("camera", "present")], [("camera", "present")], [("camera", "present")],
                                                            [("camera", "passed")]]
  assert mobile[0] == [("camera", "present", 300.0, 60.0)] and mobile[2] == [("camera", "present", 20.0, 60.0)]
  assert parse_packet(packet(nSdiType=7, nSdiSpeedLimit=60, nSdiDist=300), True) == parse_packet(packet(nSdiType=0, nSdiSpeedLimit=60, nSdiDist=300))
  # v2: the same camera events as the fixed one
  got = {}
  for sdi_type in (7, 0):
    nav = NavCamera(None, session="s")
    nav.set_mobile_camera(True)
    assert nav.app.mobile_camera is True and nav.v2.mobile_camera is True
    app = App(nav)
    app.send("speed", {"road_limit_kph": 80, "sdi": {"type": sdi_type, "distance_m": 400, "speed_limit_kph": 60}}, 0)
    first = nav.step(0)
    nav.update_speed(0, 20.0)
    nav.update_speed(SEC // 5, 20.0)
    got[sdi_type] = (rows(first), rows(nav.step(SEC // 5)))
  assert got[7] == got[0] == ([("camera", "present", 400.0, 60.0)], [("camera", "present", 396.0, 60.0)])


# ---- ③ on: every other type as before ---------------------------------------------------------------------------------------------
def test_3_on_the_other_types_are_as_before():
  for sdi_type in (5, 6, 9, 10, 13, 20, 21):  # not followed before, not now
    for on in (False, True):
      assert run(udp(on), [(0, 0.0, {"nSdiType": sdi_type, "nSdiSpeedLimit": 60, "nSdiDist": 300})]) == [[]], (sdi_type, on)
  for sdi_type in (0, 1, 2, 3, 8, 75, 76, 4, 22):
    for extra in ({}, {"nSdiBlockType": 2, "nSdiBlockDist": 900}, {"nSdiBlockType": 3, "nSdiBlockDist": 400},
                  {"nSdiPlusType": 22, "nSdiPlusDist": 90}, {"roadcate": 1}):
      fields = {"nSdiType": sdi_type, "nSdiSpeedLimit": 60, "nSdiDist": 300, **extra}
      assert parse_packet(packet(**fields), True) == parse_packet(packet(**fields), False), fields
      assert run(udp(True), [(0, 0.0, fields), (1, 50.0, fields)]) == run(udp(False), [(0, 0.0, fields), (1, 50.0, fields)]), fields
      values = sdi_values({"sdi": {"type": sdi_type, "distance_m": 300, "speed_limit_kph": 60}}, 6, False)
      assert mobile_as_camera(values) is values and select_items(mobile_as_camera(values)) == select_items(values)


# ---- ④ on: with a section block a section ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("block", [2, 3])
def test_4_on_a_mobile_camera_with_a_section_block_is_a_section(block):
  fields = {"nSdiSpeedLimit": 80, "nSdiDist": 3000, "nSdiBlockType": block, "nSdiBlockDist": 2500}
  mobile, fixed = parse_packet(packet(nSdiType=7, **fields), True), parse_packet(packet(nSdiType=0, **fields))
  assert mobile == fixed and [item.kind for item in mobile.items] == ["section"]
  assert (mobile.section.limit_kph, mobile.section.remaining_m) == (80, 2500.0)
  assert run(udp(True), [(0, 0.0, {"nSdiType": 7, **fields})]) == [[("section", "present", 0.0, 80.0)]]
  values = sdi_values({"sdi": {"type": 7, "distance_m": 3000, "speed_limit_kph": 80, "block_type": block, "block_distance_m": 2500}}, 6, False)
  assert [item.kind for item in select_items(values)] == [] and app_section(values) is None  # off
  assert [item.kind for item in select_items(mobile_as_camera(values))] == ["section"]
  assert app_section(mobile_as_camera(values)).remaining_m == 2500.0
  nav = NavCamera(None, session="s")
  nav.set_mobile_camera(True)
  App(nav).send("speed", {"road_limit_kph": 80, "sdi": {"type": 7, "distance_m": 3000, "speed_limit_kph": 80, "block_type": block,
                                                        "block_distance_m": 2500}}, 0)
  assert rows(nav.step(0)) == [("section", "present", 0.0, 80.0)] and nav.snapshot.section.remaining_m == 2500.0


# ---- ⑤ while driving -------------------------------------------------------------------------------------------------------------
def test_5_turned_off_while_driving_far_is_cleared_near_is_followed_until_passed():
  mobile = {"nSdiType": 7, "nSdiSpeedLimit": 60}
  far = udp(True)
  assert run(far, [(0, 0.0, {**mobile, "nSdiDist": 300})]) == [[("camera", "present", 300.0, 60.0)]]
  far.mobile_camera = False  # the app still reports it 200 m ahead: no longer followed, farther than 50 m -> cleared at once
  assert 200.0 > LOST_HOLD_M
  assert run(far, [(1, 100.0, {**mobile, "nSdiDist": 200})]) == [[("camera", "clear", 0.0, 0.0)]]
  assert run(far, [(2, 120.0, {**mobile, "nSdiDist": 180})]) == [[]]
  near = udp(True)
  run(near, [(0, 0.0, {**mobile, "nSdiDist": 300}), (10, 260.0, {**mobile, "nSdiDist": 40})])
  near.mobile_camera = False  # 40 m ahead: followed by wheel distance until passed, then nothing
  assert run(near, [(11, 270.0, {**mobile, "nSdiDist": 30})]) == [[("camera", "present", 30.0, 60.0)]]
  assert run(near, [(12, 301.0, {**mobile, "nSdiDist": 1})]) == [[("camera", "passed", -1.0, 60.0)]]
  assert run(near, [(14, 330.0, {})]) == [[]]
  # off -> on: from the next report
  later = udp(False)
  assert run(later, [(0, 0.0, {**mobile, "nSdiDist": 600})]) == [[]]
  later.mobile_camera = True
  assert run(later, [(1, 20.0, {**mobile, "nSdiDist": 580})]) == [[("camera", "present", 580.0, 60.0)]]


def _saved(tmp_path):
  params = Params(tmp_path.as_posix())
  store = KovaParamsStore(ParamsKovaParamsBackend(params))
  store.initialize_storage()
  return params, store


def _save(params, store, key, value, stamp_ns):
  store.update(key, value, store.document()["revision"], is_offroad=False)
  os.utime(params.get_param_path(KOVA_PARAMS_KEY), ns=(stamp_ns, stamp_ns))  # a new file stamp without waiting


def test_5_navcamd_reads_the_switch_again_when_the_saved_settings_change(tmp_path):
  params, store = _saved(tmp_path)
  live = LiveProfiles(params, read_profiles(params), poll_ns=0)
  mobile = MobileCamera(params, live)
  assert mobile.on is False and mobile.poll() is None  # the default: off, nothing read again
  _save(params, store, MOBILE_CAMERA_KEY, 1, 10 * SEC)
  assert mobile.poll() is None  # LiveProfiles has not looked at the file yet
  assert live.poll(1) is None and live.reads == 1  # the profiles are the same, the file was read again
  assert mobile.poll() is True and mobile.on is True and mobile.poll() is None
  _save(params, store, "display.onroad_screen_mode", 1, 20 * SEC)
  assert live.poll(2) is None and live.reads == 2 and mobile.poll() is None  # read again, still on
  _save(params, store, MOBILE_CAMERA_KEY, 0, 30 * SEC)
  live.poll(3)
  assert mobile.poll() is False and mobile.on is False
  # without openpilot longitudinal (no LiveProfiles) always off; a broken store is off
  _save(params, store, MOBILE_CAMERA_KEY, 1, 40 * SEC)
  assert read_mobile_camera(params) is True
  none = MobileCamera(params, None)
  assert none.on is False and none.poll() is None
  assert read_mobile_camera(FakeParams(broken=True)) is False and read_mobile_camera(FakeParams({})) is False
  assert read_mobile_camera(FakeParams({MOBILE_CAMERA_KEY: 1})) is True


def run_main(monkeypatch, *, start_on, switch_at, end_s=3.0):
  """navcamd.main on a scripted clock (the harness of test_navcamd_profile_off): the camera profile 2, the app sends a mobile camera
  (type 7, 60 km/h, 900 m ahead) every 0.1 s, the saved switch changes at switch_at {s: on} (LiveProfiles reads the file again then).
  Returns the app camera events sent: (ns, state)."""
  clock = {"now": 0}
  pm = _Pm(clock)
  changes = sorted(switch_at.items())
  saved = {"on": start_on}
  cp = car.CarParams.new_message(brand="hyundai", openpilotLongitudinalControl=True).to_bytes()

  class FakeParamsMain:
    def get(self, key, block=False):
      return {"CarParams": cp, "Version": b"test"}.get(key)

    def get_bool(self, key):
      return key == "IsMetric"

  class Live:
    def __init__(self, params, profiles):
      self.reads = 0

    def poll(self, now_ns):
      if changes and now_ns >= changes[0][0] * SEC:
        saved["on"] = changes.pop(0)[1]
        self.reads += 1  # the saved file changed and was read again; the profiles are the same
      return None

  last = {"ns": None}

  def receive():
    if last["ns"] is not None and clock["now"] - last["ns"] < STEP_NS:
      return []
    last["ns"] = clock["now"]
    return [(packet(nSdiType=7, nSdiSpeedLimit=60, nSdiDist=900), PHONE)]

  def sleep(seconds):
    clock["now"] += int(seconds * SEC)
    if clock["now"] > end_s * SEC:
      raise _Stop

  network = SimpleNamespace(interface=ipaddress.IPv4Interface("192.168.43.1/24"), refresh=lambda now: None, receive=receive,
                            advertise=lambda *args: None)
  monkeypatch.setattr(navcamd, "set_core_affinity", lambda cores: None)
  monkeypatch.setattr(navcamd, "Params", FakeParamsMain)
  monkeypatch.setattr(navcamd, "read_profiles", lambda params: {CAMERA_KIND: 2, BUMP_KIND: 0, ROAD_LIMIT_KIND: 0})
  monkeypatch.setattr(navcamd, "LiveProfiles", Live)
  monkeypatch.setattr(navcamd, "read_mobile_camera", lambda params: saved["on"])
  monkeypatch.setattr(navcamd, "vehicle_navi_signal", lambda CP: None)
  monkeypatch.setattr(navcamd, "V2Server", lambda *args, **kwargs: SimpleNamespace(start=lambda: None))
  monkeypatch.setattr(navcamd, "Network", lambda: network)
  monkeypatch.setattr(navcamd.messaging, "SubMaster", lambda services: _Sm(clock))
  monkeypatch.setattr(navcamd.messaging, "PubMaster", lambda services: pm)
  monkeypatch.setattr(navcamd.time, "monotonic_ns", lambda: clock["now"])
  monkeypatch.setattr(navcamd.time, "sleep", sleep)
  with pytest.raises(_Stop):
    navcamd.main()
  return [(now, state) for now, service, events in pm.sent if service == CAMERA_EVENT_SERVICE
          for source, _, state in events if source == "kova_navi_app"]


def test_5_navcamd_main_turns_it_on_and_off_while_driving(monkeypatch):
  on = run_main(monkeypatch, start_on=False, switch_at={1.0: True})
  assert on and min(now for now, _ in on) >= 1.0 * SEC and min(now for now, _ in on) < 1.0 * SEC + 3 * STEP_NS
  assert {state for _, state in on} == {"present"}
  off = run_main(monkeypatch, start_on=True, switch_at={1.0: False})
  assert off[0] == (0, "present") and all(state == "present" for now, state in off if now < 1.0 * SEC)
  cleared = [now for now, state in off if state == "clear"]
  assert len(cleared) == 1 and 1.0 * SEC <= cleared[0] < 1.0 * SEC + 3 * STEP_NS  # 900 m ahead: cleared at once
  assert all(now <= cleared[0] for now, _ in off)
  kept = run_main(monkeypatch, start_on=False, switch_at={})
  assert kept == []  # off all along: as before


# ---- ⑥ the car: by the camera profile, none with 0 --------------------------------------------------------------------------------
def drive(sdi_type, *, on, profile, camera_m=1500.0, v0_kph=80.0, seconds=120.0):
  """UDP 7706 reports of one camera every second, navcamd's events into plannerd's camera runtime (test_camera_decel_1207.runtime;
  test_nav_speed_limit_group.follow: the car follows the cap down exactly). Rows per 100 ms: (t, v, cap, m to the camera)."""
  nav = NavCamera(None, session="s")
  nav.set_mobile_camera(on)
  rt = plannerd_camera_runtime(profile)
  v = cruise = v0_kph / 3.6
  out = []
  for step in range(int(seconds * 10)):
    now = SEC + step * STEP_NS
    remaining = camera_m - nav.odo_m
    if step % 10 == 0 and remaining >= 1.0:
      nav.receive(packet(nSdiType=sdi_type, nSdiSpeedLimit=60, nSdiDist=int(remaining)), PHONE, now, WIFI)
    nav.update_speed(now, v)
    message = camera_message(nav.step(now))
    message.logMonoTime = now
    rt.update(message.as_reader())
    cap = rt.speed_cap(now, v, cruise)
    out.append((step / 10, v, cap, camera_m - nav.odo_m))
    v = follow(cap, v, 0.1, cruise)
  return out


def test_6_the_car_slows_by_the_camera_profile_and_not_with_0():
  mobile = drive(7, on=True, profile=2)
  assert mobile == drive(0, on=True, profile=2) == drive(0, on=False, profile=2)  # the fixed camera, frame by frame
  assert next(v for _, v, _, remaining in mobile if remaining <= 100.0) <= 60 / 3.6 + 1e-6  # 60 km/h 100 m before it at the latest
  assert min(v for _, v, _, _ in mobile) == pytest.approx(60 / 3.6, abs=0.05)
  assert mobile[-1][1] == pytest.approx(80 / 3.6, abs=0.05) and mobile[-1][3] < 0  # back to 80 after it
  assert all(cap is None for _, _, cap, _ in drive(7, on=False, profile=2))  # off: as before
  assert all(cap is None for _, _, cap, _ in drive(7, on=True, profile=0))  # the camera profile 0 ('사용 안 함'): none
  assert all(cap is None for _, _, cap, _ in drive(0, on=True, profile=0))


# ---- ⑦ the definition and KovaLink ----------------------------------------------------------------------------------------------
def _members(items, catalog):
  """The settings KovaLink lists in the navigation speed limits item, in order (kova_params_document.dart entriesOf: order, key)."""
  shown = {i["key"] for i in items if i.get("visibility") == "shown"}
  inside = sorted((s for s in catalog["settings"] if s.get("bundleId") == "navigation.speed_limits"), key=lambda s: (s["order"], s["key"]))
  return [s["key"] for s in inside if s["key"] in shown and sc.parent_of(s) is None]


def test_7_the_definition():
  new = BY_KEY[MOBILE_CAMERA_KEY]
  assert (new["type"], new["control"], new["options"], new["defaultValue"], new["offValue"]) == ("enum", "switch", [0, 1], 0, 0)
  assert new["statusTitle"] == new["title"] == {"ko": "이동식 카메라 감속", "en": "Mobile camera slowdown"}
  assert new["optionTitles"] == {"0": {"ko": "끔", "en": "Off"}, "1": {"ko": "켬", "en": "On"}}
  assert new["readers"] == ["openpilot.kovapilot.navigation.navcamd"]
  assert (new["risk"], new["applyPolicy"], new["savePolicy"], new["access"]) == ("control", "immediate", "anytime", "readWrite")
  assert [(d.get("condition"), d.get("setting")) for d in new["dependencies"]] == [(sc.LONGITUDINAL, "cruise.openpilot_longitudinal")]
  assert sc.parent_of(new) is None and "optionRequires" not in new
  item = sorted((s for s in CATALOG["settings"] if s.get("bundleId") == "navigation.speed_limits"), key=lambda s: s["order"])
  assert [(s["key"], s["order"], s["groupId"]) for s in item] == [(CAMERA_PROFILE_KEY, 120, "cruise"), (MOBILE_CAMERA_KEY, 121, "cruise"),
                                                                  (ROAD_LIMIT_SYNC_KEY, 122, "cruise"), (SPEED_BUMP_PROFILE_KEY, 123, "cruise")]
  assert all(sc.parent_of(s) is None for s in item)  # rule 3: no parent or child in an item
  orders = [s["order"] for s in CATALOG["settings"] if s["groupId"] == "cruise"]
  assert len(orders) == len(set(orders))  # rule 4
  ko, en = new["description"]["ko"], new["description"]["en"]
  for text in ("이동식 카메라에서도 고정식 카메라처럼 카메라 감속 프로필대로", "카메라 감속 프로필이 사용 안 함이면 켜도 줄이지 않습니다",
               "순정 내비 경고는 카메라 종류를 몰라 이 칸과 상관없습니다", "주행 중에도 바로 적용됩니다"):
    assert text in ko, text
  for text in ("like fixed cameras, by the speed camera profile", "With the speed camera profile off it does not slow down",
               "the stock navigation warning does not tell the camera type", "Applies at once, also while driving"):
    assert text in en, text
  assert KovaParamsStore(Backend()).values()[MOBILE_CAMERA_KEY] == 0  # a fresh store: off


def test_7_shown_with_any_camera_profile_hidden_without_openpilot_longitudinal_and_off_in_kovalink():
  for camera in (0, 1, 2, 3):
    for value in (0, 1):
      judged = sc.evaluate(CATALOG["settings"], {**DEFAULTS, CAMERA_PROFILE_KEY: camera, MOBILE_CAMERA_KEY: value}, MET, CATALOG["conditions"])
      assert (judged[MOBILE_CAMERA_KEY]["visibility"], judged[MOBILE_CAMERA_KEY]["parent"]) == (sc.SHOWN, None), camera
      assert judged[MOBILE_CAMERA_KEY]["effective"] == value  # the car: the saved value (the camera profile 0 slows nothing, ⑥)
  assert MOBILE_CAMERA_KEY in judged["cruise.openpilot_longitudinal"]["dependents"]
  for state in (sc.UNMET, sc.PENDING_RESTART):
    item = sc.evaluate(CATALOG["settings"], {**DEFAULTS, MOBILE_CAMERA_KEY: 1}, {**MET, sc.LONGITUDINAL: state}, CATALOG["conditions"])[MOBILE_CAMERA_KEY]
    assert item["visibility"] == sc.CONDITION_HIDDEN and item["effective"] == 0 and "openpilot 종방향 제어" in item["guide"]["ko"]
  new = BY_KEY[MOBILE_CAMERA_KEY]
  row = {**new, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in new["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows_ = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows_)
  assert rows_[0]["runtimeStates"] == [{"title": new["statusTitle"], "state": "off"}]


def test_7_kovalink_draws_the_cruise_group_as_before():
  base = deepcopy(CATALOG)  # the definition without the new switch (orders back), what KovaLink drew before
  base["settings"] = [s for s in base["settings"] if s["key"] != MOBILE_CAMERA_KEY]
  by_base = {s["key"]: s for s in base["settings"]}
  by_base[ROAD_LIMIT_SYNC_KEY]["order"], by_base[SPEED_BUMP_PROFILE_KEY]["order"] = 121, 122
  cruise = [("cruise.accelerator_sync", 0), ("navigation.speed_limits", 0), ("cruise.curve_slowdowns", 0)]
  for camera in (0, 2):
    before = kovalink_groups(gateway_items(base, {**DEFAULTS, CAMERA_PROFILE_KEY: camera}, MET), base)
    assert before["cruise"] == cruise
    for value in (0, 1):
      values = {**DEFAULTS, CAMERA_PROFILE_KEY: camera, MOBILE_CAMERA_KEY: value}
      items = gateway_items(CATALOG, values, MET)
      drawn = kovalink_groups(items, CATALOG)
      assert drawn == before, (camera, value)  # every group the same, the cruise group three rows
      assert _members(items, CATALOG) == [CAMERA_PROFILE_KEY, MOBILE_CAMERA_KEY, ROAD_LIMIT_SYNC_KEY, SPEED_BUMP_PROFILE_KEY]
  # without openpilot longitudinal the item is not drawn, the new switch neither
  hidden = gateway_items(CATALOG, DEFAULTS, {**MET, sc.LONGITUDINAL: sc.UNMET})
  assert _members(hidden, CATALOG) == [] and ("navigation.speed_limits", 0) not in kovalink_groups(hidden, CATALOG).get("cruise", [])
