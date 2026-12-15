"""KOVA kova_navfill_1215 (janpoo 12/15 16:49:01 '준비는 모두 해두고 값이 없으면 안쓰면 되잖아? 이후 네이버지도나 다른 네비게이션이
붙을 수도 있고 연결 길이 달라질 수도 있는데?', 16:54:43 'A', 17:47:23 '그 값을 하나의 interface에 맞춰넣고 차량 감속이나 가속,
정보 표시등에 사용하면되는거야'): navigation values by value, not by the app's name.

The one rule (guidance.guidance_reported), the UDP 7706 road limit and guide fields (A), the same six readers for the same turn
values over v2 or 7706, nMirror2's unread field names (once, names only), one field table row and a further receiver in the list.
KOVA: 앱 이름 대신 값 — 도움 함수·7706 제한·턴 칸·6곳 같음·nMirror 안 읽는 칸 이름·표 한 줄·가짜 받는 쪽(시험 안에서만).
"""
import json
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.gateway.navigation_status import navigation_fields
from openpilot.kovapilot.hud.vw_meb_cluster import guide_point
from openpilot.kovapilot.longitudinal.free_accel import guidance_known
from openpilot.kovapilot.longitudinal.nav_turn import turn_points, turn_speed
from openpilot.kovapilot.navigation import kova_navi_nmirror, kova_navi_udp, navcamd
from openpilot.kovapilot.navigation.guidance import AppFrame, AppReceiver, guidance_reported
from openpilot.kovapilot.navigation.kova_navi_udp import EventTracker
from openpilot.kovapilot.navigation.kova_navi_v2 import Guide
from openpilot.kovapilot.navigation.nav_blinker import LEFT, guidance_from_navigation, navigation_live
from openpilot.kovapilot.navigation.navcamd import NavCamera, navigation_message
from openpilot.kovapilot.tests.test_navcamd_v2 import PHONE, WIFI, App

SEC = 1_000_000_000
TMAP = ("192.168.43.30", 50000)
TURN = {"nTBTTurnType": 12, "nTBTDist": 300, "szTBTMainText": "좌회전", "szNearDirName": "구리", "nTBTTurnTypeNext": 101,
        "nTBTDistNext": 900, "nGoPosDist": 12_300, "nGoPosTime": 840}


def reader(state):
  return messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation


def logged_bytes(state) -> bytes:
  message = navigation_message(state)
  message.logMonoTime = 0
  return message.to_bytes()


def packet(**values) -> bytes:
  """A 7706 packet in the fields and types carrot's modified app sends (tests/test_kova_navi_udp.packet); turn fields as given."""
  return json.dumps({"carrotIndex": 7, "nRoadLimitSpeed": 80, "nSdiType": -1, "nSdiSpeedLimit": 0, "nSdiDist": -1, "roadcate": 6,
                     "nTBTDist": 0, "nTBTTurnType": -1, "nPosSpeed": 60.0, **values}).encode()


def v2_state():
  nav = NavCamera(None, session="s")
  app = App(nav)
  app.send("guidance_current", {"distance_m": 300, "turn_type": 12, "main_text": "좌회전", "near_direction": "구리"}, SEC)
  app.send("guidance_next", {"distance_m": 900, "turn_type": 101}, SEC)
  app.send("route", {"remain_distance_m": 12_300, "remain_time_sec": 840}, SEC)
  app.send("navigation_status", {"guidance_active": True, "off_route": False}, SEC)
  app.send("speed", {"road_limit_kph": 80}, SEC)  # the 80 of packet(): the same road limit over both
  nav.step(SEC)
  return nav.navigation(SEC)


def legacy_state(**values):
  nav = NavCamera(None, session="s")
  assert nav.receive(packet(**values), TMAP, SEC, WIFI) == "accepted"
  nav.step(SEC)
  return nav.navigation(SEC)


def six(navigation, now_ns=SEC):
  """What the six readers make of one kovaNavigation; the gateway's app word and version are left out (they name the app)."""
  fields = navigation_fields(navigation, now_ns)
  link = dict(fields.get("navigation", {}))
  link.pop("source", None)
  link.pop("appVersion", None)
  return (turn_points(navigation), navigation_live(navigation, now_ns, now_ns), guidance_from_navigation(navigation),
          guidance_known(navigation), guide_point(navigation, now_ns, now_ns), {**fields, "navigation": link})


def test_guidance_reported_by_the_field_not_the_name():
  assert guidance_reported(reader({"source": "kovaNaviV2"}))  # v2 always, without the field: its bytes stay
  assert not guidance_reported(reader({"source": "kovaNaviLegacy"}))  # 7706 without guide values: as before
  assert guidance_reported(reader({"source": "kovaNaviLegacy", "guidanceReported": True}))
  assert not guidance_reported(reader({"source": "kovaNmirror"})) and not guidance_reported(reader({"source": "none"}))
  assert guidance_reported(reader({"source": "kovaNmirror", "guidanceReported": True}))  # any app with the field
  # objects without the field (a build or a test before it) read as before
  assert not guidance_reported(SimpleNamespace(source="kovaNaviLegacy")) and guidance_reported(SimpleNamespace(source="kovaNaviV2"))
  with pytest.raises(AttributeError):
    guidance_reported(None)  # as reading navigation.source did: each reader keeps its own except
  # the Bool takes a free data bit: the same length with or without it, and without it the bytes of a message before it
  plain = {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC}
  assert len(logged_bytes(plain)) == len(logged_bytes({**plain, "guidanceReported": True}))
  assert logged_bytes(plain) == logged_bytes({**plain, "guidanceReported": False})


def test_udp_7706_guide_fields_are_read_by_the_v2_rules():
  guide = kova_navi_udp.parse_packet(packet(**TURN)).nav
  assert guide.guidance and guide.guidance_active and not guide.off_route and guide.road_limit_kph == 80
  current, following = guide.current, guide.next
  assert (current.turn_type, current.distance_m, current.main_text, current.near_direction) == (12, 300, "좌회전", "구리")
  assert (following.turn_type, following.distance_m) == (101, 900)  # from the current guide point (carrot _update_tbt)
  assert (guide.route_valid, guide.remaining_distance_m, guide.remaining_time_s) == (True, 12_300, 840)
  # no turn (-1 or absent), out of the v2 ranges, not a number: no guide values (the road limit stays); the packet as before
  for bad in ({}, {"nTBTTurnType": -1, "nTBTDist": 300}, {"nTBTTurnType": 12, "nTBTDist": -5}, {"nTBTTurnType": 12, "nTBTDist": None},
              {"nTBTTurnType": "왼쪽", "nTBTDist": 300}, {"nTBTTurnType": 12, "nTBTDist": float("nan")},
              {"nTBTTurnType": 12, "nTBTDist": 3_000_000}, {"nTBTTurnType": True, "nTBTDist": 300}):
    parsed = kova_navi_udp.parse_packet(packet(**bad))
    assert parsed is not None and parsed.sdi and not parsed.nav.guidance and parsed.nav.road_limit_kph == 80, bad
    assert kova_navi_udp.parse_packet(packet(**bad, nRoadLimitSpeed=0)).nav is None, bad  # neither: no values
  # a bad next point or route drops that part only
  guide = kova_navi_udp.parse_packet(packet(**{**TURN, "nTBTTurnTypeNext": -1, "nGoPosDist": -1})).nav
  assert guide.guidance and not guide.next.valid and not guide.route_valid and guide.remaining_distance_m == 0
  # a packet without nRoadLimitSpeed carries no values (carrot reads them only with it)
  assert kova_navi_udp.parse_packet(json.dumps({"carrotIndex": 8, **TURN}).encode()).nav is None


def test_7706_road_limit_by_the_v2_rule():
  """janpoo 12/15 17:47:23: the 7706 road limit goes where every app's goes (roadLimitKph, the road limit followed, KovaLink), checked
  as v2's (10-200 in steps of 10, kova_navi_v2.road_limit_kph), none for 4 s without one; carrot's 7706 fixes are not taken."""
  state = legacy_state()
  assert state == {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC, "selectedRoadLimitKph": 80, "appSpeedKph": 60.0,
                   "roadLimitKph": 80}
  assert navigation_fields(reader(state), SEC) == {
    "navigation": {"source": "carrotLegacy", "appVersion": None, "lastReceivedAgeMs": 0}, "speedLimitKph": 80.0}
  assert legacy_state(nRoadLimitSpeed="60")["roadLimitKph"] == 60  # a number as text, as v2 (_integer)
  # not a limit there: none, as before (the stock one stays suppressed while the app is connected)
  for bad in (0, 5, 115, 250, -10, "115"):
    assert legacy_state(nRoadLimitSpeed=bad) == {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC, "appSpeedKph": 60.0}, bad
  # none 4 s after the last packet with nRoadLimitSpeed while other packets keep the app
  nav = NavCamera(None, session="s")
  nav.receive(packet(), TMAP, SEC, WIFI)
  later = SEC + kova_navi_udp.GUIDE_TIMEOUT_NS + SEC // 10
  nav.receive(json.dumps({"carrotIndex": 10}).encode(), TMAP, later, WIFI)
  nav.step(later)
  assert "roadLimitKph" not in nav.navigation(later) and nav.road_limit_kph is None
  # v2 reporting: its limit is followed, not 7706's
  nav = NavCamera(None, session="s")
  App(nav).send("speed", {"road_limit_kph": 50}, SEC)
  nav.receive(packet(), TMAP, SEC, WIFI)
  nav.step(SEC)
  assert nav.navigation(SEC)["roadLimitKph"] == 50 and nav.road_limit_kph == 50


def test_without_guide_fields_or_limit_7706_writes_what_it_wrote_before():
  plain = legacy_state(nRoadLimitSpeed=0)
  assert plain == {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC, "appSpeedKph": 60.0}
  assert legacy_state(nRoadLimitSpeed=0, nTBTTurnType=None, nTBTDist=None) == plain  # absent (null) as -1
  navigation = reader(plain)
  assert six(navigation)[0] is None and six(navigation)[2] is None and not six(navigation)[3]
  assert navigation_fields(navigation, SEC)["navigation"]["source"] == "carrotLegacy"


def test_the_same_turn_over_v2_or_7706_gives_the_six_readers_the_same():
  v2, udp = reader(v2_state()), reader(legacy_state(**TURN))
  assert str(udp.source) == "kovaNaviLegacy" and udp.guidanceReported and not v2.guidanceReported
  assert six(v2) == six(udp)
  points, live, guidance, known, guide, fields = six(udp)
  assert points == [(300.0, turn_speed(12))]  # 101 (a ramp) is no turn speed (nav_turn.TURN_RADIUS_M)
  assert live and guidance.side == LEFT and known and guide == (12, 300.0) and fields["tbt"]["maneuver"] == "turnLeft"
  assert navigation_fields(udp, SEC)["navigation"]["source"] == "carrotV2"  # KovaLink shows the turn card for this word only


def test_7706_guide_point_counts_down_and_is_dropped_after_4_s():
  nav = NavCamera(None, session="s")
  nav.receive(packet(**TURN), TMAP, SEC, WIFI)
  now = SEC
  nav.update_speed(now, 10.0)
  nav.step(now)
  while now < 3 * SEC:  # 20 m by wheel distance, no new report
    now += SEC // 5
    nav.update_speed(now, 10.0)
    nav.receive(json.dumps({"carrotIndex": 9}).encode(), TMAP, now, WIFI)  # keeps the app, no guide values
  nav.step(now)
  assert nav.navigation(now)["current"]["distanceM"] == pytest.approx(280.0)
  later = SEC + kova_navi_udp.GUIDE_TIMEOUT_NS + SEC // 10
  nav.receive(json.dumps({"carrotIndex": 10}).encode(), TMAP, later, WIFI)
  nav.step(later)
  state = nav.navigation(later)
  assert state["source"] == "kovaNaviLegacy" and "current" not in state and "guidanceReported" not in state
  assert "roadLimitKph" not in state  # its road limit goes with it (the same packet, the same 4 s)


def test_nmirror_fields_not_read_are_logged_once_by_name(monkeypatch):
  lines = []
  monkeypatch.setattr(kova_navi_nmirror.cloudlog, "info", lambda fmt, *args: lines.append(fmt % args))
  app, other = kova_navi_nmirror.NmirrorApp(), kova_navi_nmirror.NmirrorApp()
  tracker, plain_tracker = EventTracker("kova_navi_app", "s"), EventTracker("kova_navi_app", "s")
  document = {"road_limit": {"road_limit_speed": 80, "tbt_turn": 12345, "current_road_name": "강변북로"}, "active": 1,
              "tbt": {"turn": 12345}, "echo": 1, "traffic_signal": {"distance": 120, "isRedLightOn": 1}}
  plain = {"road_limit": {"road_limit_speed": 80}, "echo": 1, "traffic_signal": {"distance": 120}}
  assert app.receive(json.dumps(document).encode(), PHONE, SEC, 0.0, 0.0, [WIFI], tracker) == "caught"
  assert other.receive(json.dumps(plain).encode(), PHONE, SEC, 0.0, 0.0, [WIFI], plain_tracker) == "caught"
  names = sorted(line.split(" field ")[1].split(" not read")[0] for line in lines if "nMirror2 field" in line)
  assert names == ["active", "road_limit.current_road_name", "road_limit.tbt_turn", "tbt", "traffic_signal.isRedLightOn"]
  assert not any("12345" in line or "강변북로" in line for line in lines)  # names only, never a value
  # nothing else changes: the same values, frame and camera events as without those fields
  assert app.frame(SEC) == other.frame(SEC) and tracker.step(SEC, 0.0) == plain_tracker.step(SEC, 0.0)
  count = len(lines)
  app.receive(json.dumps(document).encode(), PHONE, 2 * SEC, 0.0, 0.0, [WIFI], tracker)
  assert len(lines) == count  # once
  # another phone (not caught) is not read at all
  app.receive(json.dumps({"road_limit": {"road_limit_speed": 50}, "other": 1}).encode(), ("192.168.43.21", 40002), 2 * SEC, 0.0,
              0.0, [WIFI], tracker)
  assert len(lines) == count
  # at most 64 names of at most 40 characters
  many = {"road_limit": {"road_limit_speed": 80}, **{f"k{i:03d}" + "x" * 41: 1 for i in range(70)}}
  fresh = kova_navi_nmirror.NmirrorApp()
  fresh.receive(json.dumps(many).encode(), PHONE, SEC, 0.0, 0.0, [WIFI], EventTracker("kova_navi_app", "s"))
  assert len(fresh.logged) == kova_navi_nmirror.MAX_FIELD_NAMES and max(map(len, fresh.logged)) == 40


def test_one_field_table_row_brings_a_new_field(monkeypatch):
  monkeypatch.setattr(kova_navi_nmirror, "NMIRROR_FIELDS", (("tbt.turn_type", "guidance_current", "turn_type"),
                                                           ("tbt.distance", "guidance_current", "distance_m")))
  nav = NavCamera(None, session="s")
  document = {"road_limit": {"road_limit_speed": 80}, "tbt": {"turn_type": 13, "distance": 250}}
  nav.receive_nmirror([(json.dumps(document).encode(), PHONE)], SEC, [WIFI])
  nav.step(SEC)
  state = nav.navigation(SEC)
  assert state["source"] == "kovaNmirror" and state["guidanceReported"] and state["current"]["turnType"] == 13
  assert turn_points(reader(state)) == [(250.0, turn_speed(13))]
  assert "tbt" not in nav.nmirror.logged  # the row's keys are read now
  # the same for a 7706 field: one row, here the guide point's road name
  monkeypatch.setattr(kova_navi_udp, "LEGACY_FIELDS", (*kova_navi_udp.LEGACY_FIELDS, ("szTBTRoadName", "guidance_current", "road_name")))
  assert legacy_state(**TURN, szTBTRoadName="테헤란로")["current"]["roadName"] == "테헤란로"


class FurtherApp(AppReceiver):
  """A further app in this test only: caught at its first poll, a left turn 400 m ahead and a 70 km/h road limit."""
  name = "further"
  source = "kovaNmirror"  # a real one adds its own KovaNavigation.Source name (capnp first); this test borrows one

  def __init__(self):
    self.polls = []

  def poll(self, now_ns, odo_m, tracker, *, searching, blocked):
    self.polls.append((searching, blocked))
    if blocked:
      return False
    self.last_packet_ns = now_ns
    return True

  def frame(self, now_ns):
    return AppFrame(guidance=True, guidance_active=True, current=Guide(12, 400), current_received_ns=self.last_packet_ns,
                    next=Guide(), road_limit_kph=70)


def test_a_further_receiver_in_the_list_is_chosen_written_and_read(monkeypatch):
  assert navcamd.EXTRA_RECEIVERS == () and NavCamera(None, session="s").choice.dropped == {"tmap": 0, "nmirror": 0}
  monkeypatch.setattr(navcamd, "EXTRA_RECEIVERS", (FurtherApp,))
  nav = NavCamera(None, session="s")
  nav.step(SEC)
  state = nav.navigation(SEC)
  assert nav.choice.caught == "further" and nav.receivers[0].polls == [(True, False)]
  assert state["guidanceReported"] and state["current"]["turnType"] == 12 and state["current"]["distanceM"] == 400.0
  assert state["roadLimitKph"] == 70 and state["selectedRoadLimitKph"] == 70  # its road limit is followed, as v2's
  navigation = reader(state)
  assert turn_points(navigation) == [(400.0, turn_speed(12))] and guidance_from_navigation(navigation).side == LEFT
  assert guidance_known(navigation) and guide_point(navigation, SEC, SEC) == (12, 400.0)
  assert navigation_fields(navigation, SEC)["tbt"]["maneuver"] == "turnLeft"
  # the first caught alone: 7706 dropped, a v2 connection refused (1013), nMirror2 dropped
  assert nav.receive(packet(**TURN), TMAP, SEC, WIFI) == "dropped"
  with pytest.raises(LookupError):
    App(nav)
  nav.receive_nmirror([(json.dumps({"road_limit": {"road_limit_speed": 50}}).encode(), PHONE)], SEC, [WIFI])
  assert nav.choice.dropped["nmirror"] == 1 and nav.nmirror.peer is None


def test_nmirror_road_limit_reaches_kovalink_and_nothing_else_changes():
  nav = NavCamera(None, session="s")
  nav.receive_nmirror([(json.dumps({"road_limit": {"road_limit_speed": 80}}).encode(), PHONE)], SEC, [WIFI])
  nav.step(SEC)
  state = nav.navigation(SEC)
  assert state == {"source": "kovaNmirror", "lastReceivedMonoTime": SEC, "selectedRoadLimitKph": 80, "roadLimitKph": 80}
  assert navigation_fields(reader(state), SEC) == {
    "navigation": {"source": "carrotLegacy", "appVersion": None, "lastReceivedAgeMs": 0}, "speedLimitKph": 80.0}
  assert six(reader(state))[0] is None  # no guidance: the readers as before
