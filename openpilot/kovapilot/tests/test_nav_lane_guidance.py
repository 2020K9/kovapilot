"""The lane picture of the navigation app (lane_current available[], turn_info[], etc_info[], distance_m, visible) kept in
kovaNavigation and sent to KovaLink as laneGuidance (kova_navlanefix_1203, janpoo 2026-12-03 21:57).

KOVA: 내비 앱 lane_current의 차로 그림(권장 표시·화살표·기타·거리·보임)을 버리지 않고 kovaNavigation에 남기고, 게이트웨이가
KovaLink laneGuidance[{directions, recommended}]로 보낸다. currentLane은 '내 차로'로 보내지 않는다. 2초 규칙·차로 수·현재 차로
값과 그것을 쓰는 곳(자동 차선 변경)은 그대로다.
"""
import json
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.gateway.navigation_status import LANE_ARROWS, lane_directions, lane_guidance, navigation_fields
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.navigation.kova_navi_v2 import LANE_TIMEOUT_NS, LaneGuide, parse_lane, parse_lane_guide
from openpilot.kovapilot.navigation.navcamd import NavCamera, navigation_message
from openpilot.kovapilot.tests.test_navcamd_v2 import App

SEC = 1_000_000_000
NEW_FIELDS = ("laneAvailable", "laneTurnInfo", "laneEtcInfo", "laneDistanceM", "laneVisible")
# KovaLink 76aa132 lib/src/models/road_scene.dart:939 enum LaneDirection { straight, left, right, uTurn }
KOVALINK_DIRECTIONS = ("straight", "left", "right", "uTurn")
# a right turn ahead: lane 1 left, lane 2 straight, lane 3 straight or right, lane 4 right; lanes 3 and 4 recommended
LANE = {"count": 4, "current_lane": 3, "road_category": 6, "distance_m": 350, "visible": True,
        "available": [0, 0, 8, 32], "turn_info": [2, 8, 8 | 32, 32], "etc_info": [1, 0, 0x80, 0x80 | 64]}
PICTURE = {"laneAvailable": [0, 0, 8, 32], "laneTurnInfo": [2, 8, 40, 32], "laneEtcInfo": [1, 0, 128, 192], "laneDistanceM": 350,
           "laneVisible": True}


def reader(state):
  return messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation


def lane_state(value, now_ns=SEC):
  nav = NavCamera(None, session="s")
  app = App(nav)
  app.send("guidance_current", {"distance_m": 400, "turn_type": 13}, now_ns)
  app.send("lane_current", value, now_ns)
  nav.step(now_ns)
  return nav.navigation(now_ns)


def kovalink_lanes(frame: dict) -> list[tuple[tuple[str, ...], bool]]:
  """laneGuidance as KovaLink 76aa132 reads it from a frame (road_scene.dart:820-822 and LaneGuide.fromJson 947-958): no
  field is no lanes; an item that is not an object, directions that is not a list or recommended that is not a bool would
  make the Dart cast throw (the app then drops the whole frame, gateway_controller.dart:233-278); an unknown name reads as
  straight."""
  items = frame.get("laneGuidance")
  if items is None:
    return []
  assert isinstance(items, list)
  lanes = []
  for item in items:
    assert isinstance(item, dict)
    directions, recommended = item.get("directions"), item.get("recommended")
    assert directions is None or isinstance(directions, list)
    assert recommended is None or isinstance(recommended, bool)
    names = [name for name in directions or [] if isinstance(name, str)]
    assert set(names) <= set(KOVALINK_DIRECTIONS)  # no name falls back to straight
    lanes.append((tuple(names), bool(recommended)))
  return lanes


def test_the_lane_picture_is_kept_with_the_lane_count():
  assert parse_lane(LANE) == (4, 3)
  assert parse_lane_guide(LANE, 4) == LaneGuide(available=(0, 0, 8, 32), turn_info=(2, 8, 40, 32), etc_info=(1, 0, 128, 192),
                                                distance_m=350, visible=True)
  # carrot converts with int(): a float or a short numeric string is a value there too
  assert parse_lane_guide({**LANE, "available": [0, 0, 8.0, "32"]}, 4).available == (0, 0, 8, 32)
  # the Int16 ends carrot keeps are values
  assert parse_lane_guide({**LANE, "etc_info": [-32768, 0, 0, 32767]}, 4).etc_info == (-32768, 0, 0, 32767)
  # without a usable distance_m the picture stays and the distance is -1
  for distance in (None, -5, 2_000_001, "far", True, float("nan")):
    assert parse_lane_guide({**LANE, "distance_m": distance}, 4).distance_m == -1
  no_distance = dict(LANE)
  del no_distance["distance_m"]
  assert parse_lane_guide(no_distance, 4).distance_m == -1
  assert parse_lane_guide(LANE, 0) is None and parse_lane_guide(LANE, 17) is None


@pytest.mark.parametrize("key", ["available", "turn_info", "etc_info"])
@pytest.mark.parametrize("bad", [[0, 8, 8], [0, 8, 8, 32, 0], [], None, "0,8,8,32", {"0": 0}, 8, [0, 8, 8, 32768],
                                 [0, 8, 8, -32769], [0, 8, True, 32], [0, 8, None, 32], [0, 8, "x", 32], [0, 8, float("nan"), 32],
                                 [0, 8, float("inf"), 32], [0, 8, [8], 32], [0, 8, "1234567890123", 32]])
def test_a_picture_that_does_not_fit_is_dropped_alone(key, bad):
  value = {**LANE, key: bad}
  assert parse_lane_guide(value, 4) is None
  state = lane_state(value)
  assert (state["laneValid"], state["laneCount"], state["currentLane"]) == (True, 4, 3)  # as before
  assert not set(NEW_FIELDS) & state.keys()
  logged = reader(state)
  assert (list(logged.laneAvailable), list(logged.laneTurnInfo), list(logged.laneEtcInfo)) == ([], [], [])
  assert (logged.laneDistanceM, logged.laneVisible, logged.laneCount, logged.currentLane) == (-1, False, 4, 3)
  assert "laneGuidance" not in navigation_fields(logged, SEC)


@pytest.mark.parametrize("key", ["available", "turn_info", "etc_info"])
def test_a_missing_list_drops_the_picture_alone(key):
  value = dict(LANE)
  del value[key]
  state = lane_state(value)
  assert (state["laneCount"], state["currentLane"]) == (4, 3) and not set(NEW_FIELDS) & state.keys()


def test_navcamd_logs_the_picture_with_lane_valid():
  state = lane_state(LANE)
  assert (state["laneValid"], state["laneCount"], state["currentLane"]) == (True, 4, 3)
  assert {key: state[key] for key in NEW_FIELDS} == PICTURE
  logged = reader(state)
  assert {key: (list(getattr(logged, key)) if key.endswith("Info") or key == "laneAvailable" else getattr(logged, key))
          for key in NEW_FIELDS} == PICTURE
  assert (logged.laneValid, logged.laneCount, logged.currentLane) == (True, 4, 3)
  assert list(reader(lane_state({**LANE, "etc_info": [-32768, 0, 0, 32767]})).laneEtcInfo) == [-32768, 0, 0, 32767]
  sixteen = {**LANE, "count": 16, "current_lane": 16, "available": [8] * 16, "turn_info": [8] * 16, "etc_info": [0] * 16}
  assert list(reader(lane_state(sixteen)).laneTurnInfo) == [8] * 16


def test_no_picture_without_lane_valid():
  # an impossible current lane or lane count is no lane count (as before), so no picture either though the lists fit
  for change in ({"current_lane": 0}, {"current_lane": 5}, {"current_lane": None}, {"count": 0}, {"count": True}):
    state = lane_state({**LANE, **change})
    assert "laneValid" not in state and not set(NEW_FIELDS) & state.keys(), change
  seventeen = {**LANE, "count": 17, "available": [8] * 17, "turn_info": [8] * 17, "etc_info": [0] * 17}
  assert parse_lane(seventeen) == (0, 0)
  assert not set(NEW_FIELDS) & lane_state(seventeen).keys()


def test_the_picture_is_dropped_after_2_s_like_the_lane_count():
  nav = NavCamera(None, session="s")
  app = App(nav)
  app.send("guidance_current", {"distance_m": 400, "turn_type": 13}, SEC)
  app.send("lane_current", LANE, SEC)
  nav.step(SEC + LANE_TIMEOUT_NS)
  at_2s = nav.navigation(SEC + LANE_TIMEOUT_NS)
  assert at_2s["laneValid"] and at_2s["laneTurnInfo"] == [2, 8, 40, 32]
  assert len(navigation_fields(reader(at_2s), SEC + LANE_TIMEOUT_NS)["laneGuidance"]) == 4
  app.send("guidance_current", {"distance_m": 380, "turn_type": 13}, SEC + LANE_TIMEOUT_NS)  # the app is still there
  nav.step(SEC + LANE_TIMEOUT_NS + 1)
  later = nav.navigation(SEC + LANE_TIMEOUT_NS + 1)
  assert "laneValid" not in later and not set(NEW_FIELDS) & later.keys() and later["current"]["valid"]
  assert "laneGuidance" not in navigation_fields(reader(later), SEC + LANE_TIMEOUT_NS + 1)
  # an absent lane_current (present false) is no picture at once
  app.send("lane_current", None, 4 * SEC, present=False)
  nav.step(4 * SEC)
  assert not set(NEW_FIELDS) & nav.navigation(4 * SEC).keys()


def test_visible_false_is_logged_and_shows_no_lane_guidance():
  for visible in (False, None, "true", 1):
    state = lane_state({**LANE, "visible": visible})
    assert state["laneVisible"] is False and state["laneTurnInfo"] == [2, 8, 40, 32], visible  # kept for the log
    assert reader(state).laneVisible is False
    assert "laneGuidance" not in navigation_fields(reader(state), SEC)
  hidden = dict(LANE)
  del hidden["visible"]
  assert lane_state(hidden)["laneVisible"] is False


def test_lane_guidance_goes_to_kovalink_in_its_shape():
  fields = navigation_fields(reader(lane_state(LANE)), SEC + 250_000_000)
  frame = json.loads(json.dumps(fields))  # aiohttp send_json
  assert frame["laneGuidance"] == [
    {"directions": ["left"], "recommended": False},
    {"directions": ["straight"], "recommended": False},
    {"directions": ["straight", "right"], "recommended": True},
    {"directions": ["right"], "recommended": True},
  ]
  for item in frame["laneGuidance"]:
    assert set(item) == {"directions", "recommended"}  # what KovaLink LaneGuide reads; no distance, no lane of the car
  assert kovalink_lanes(frame) == [(("left",), False), (("straight",), False), (("straight", "right"), True), (("right",), True)]
  # the other fields are those of the same frame without a lane picture, laneGuidance comes last
  plain = navigation_fields(reader(lane_state({"count": 4, "current_lane": 3, "road_category": 6})), SEC + 250_000_000)
  assert "laneGuidance" not in plain and {k: v for k, v in fields.items() if k != "laneGuidance"} == plain
  assert list(fields)[-1] == "laneGuidance"


def test_turn_info_bits_become_kovalink_arrows():
  table = {0: [], 1: ["uTurn"], 2: ["left"], 4: ["left"], 8: ["straight"], 16: ["right"], 32: ["right"], 2 | 4: ["left"],
           2 | 8: ["left", "straight"], 8 | 32: ["straight", "right"], 8 | 16: ["straight", "right"], 1 | 2: ["uTurn", "left"],
           63: ["uTurn", "left", "straight", "right"], 64: [], 128: [], 8 | 64: ["straight"], 32767: ["uTurn", "left", "straight", "right"],
           -1: [], -32768: []}
  assert {bits: lane_directions(bits) for bits in table} == table
  # every TMAP SDK arrow bit (1 U-turn .. 32 right) lands on exactly one KovaLink name, in left-to-right order
  assert [name for _, name in LANE_ARROWS] == ["uTurn", "left", "straight", "right"]
  assert sorted(bit for bits, _ in LANE_ARROWS for bit in (1, 2, 4, 8, 16, 32, 64, 128) if bits & bit) == [1, 2, 4, 8, 16, 32]
  frame = json.loads(json.dumps(navigation_fields(reader(lane_state({**LANE, "turn_info": [1, 4, 16, 64]})), SEC)))
  assert kovalink_lanes(frame) == [(("uTurn",), False), (("left",), False), (("right",), True), ((), True)]


def test_recommended_is_available_above_0():
  guidance = navigation_fields(reader(lane_state({**LANE, "available": [-1, 0, 1, 8]})), SEC)["laneGuidance"]
  assert [lane["recommended"] for lane in guidance] == [False, False, True, True]
  # etc_info 0x80 (TMAP SDK suggested lane) does not decide it
  guidance = navigation_fields(reader(lane_state({**LANE, "available": [0, 0, 0, 0], "etc_info": [0x80] * 4})), SEC)["laneGuidance"]
  assert [lane["recommended"] for lane in guidance] == [False] * 4


def test_without_a_lane_picture_the_frame_has_no_lane_guidance():
  # KovaLink reads a missing laneGuidance as an empty list (road_scene.dart:820); leaving it out keeps the bytes of frames
  # without a lane picture (test_navi_wire_bytes)
  for state in (lane_state({"count": 4, "current_lane": 3}), NavCamera(None, session="s").navigation(SEC),
                {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC}):
    fields = navigation_fields(reader(state), SEC)
    assert "laneGuidance" not in fields and kovalink_lanes(fields) == []
  # only a v2 message: a picture in a legacy message (navcamd writes none) is not followed
  legacy = {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC, "laneValid": True, "laneCount": 1, "currentLane": 1,
            "laneAvailable": [8], "laneTurnInfo": [8], "laneEtcInfo": [0], "laneVisible": True}
  assert "laneGuidance" not in navigation_fields(reader(legacy), SEC)
  # lists that do not fit laneCount (navcamd writes none) are no lane guidance; the rest of the frame stays
  odd = navigation_fields(reader({**lane_state(LANE), "laneTurnInfo": [8, 8, 8]}), SEC)
  assert "laneGuidance" not in odd and odd["tbt"]["maneuver"] == "turnRight"
  assert lane_guidance(SimpleNamespace(laneValid=True, laneCount=4)) is None  # a build without the fields
  assert lane_guidance(None) is None


def test_kovalink_gets_no_lane_as_the_cars_lane():
  fields = navigation_fields(reader(lane_state(LANE)), SEC)
  text = json.dumps(fields)
  assert "currentLane" not in text and "laneCount" not in text and "current_lane" not in text
  # the same lanes whichever lane the navigation names (currentLane follows the guidance, not the car: kova_navlane_1203)
  for lane in (1, 2, 4):
    assert navigation_fields(reader(lane_state({**LANE, "current_lane": lane})), SEC)["laneGuidance"] == fields["laneGuidance"]


def test_scene_carries_lane_guidance_only_while_kova_navigation_is_fresh():
  class Sample(dict):
    valid = {"carState": True, "selfdriveState": True, "modelV2": True, "kovaNavigation": True}
    alive = valid
    logMonoTime = {"carState": SEC, "selfdriveState": 1, "modelV2": 1, "kovaNavigation": SEC}

  car = SimpleNamespace(vEgo=10., steeringAngleDeg=4., vCruise=72., vCruiseCluster=72., gearShifter="drive", leftBlinker=False,
                        rightBlinker=False, brakePressed=False, leftBlindspot=False, rightBlindspot=False)
  sm = Sample(carState=car, kovaNavigation=reader(lane_state(LANE)))
  scene = road_scene(sm, SEC + 1, 0)
  assert kovalink_lanes(json.loads(json.dumps(scene)))[2] == (("straight", "right"), True)
  sm.logMonoTime = {**sm.logMonoTime, "kovaNavigation": 0}  # 1 s old
  later = road_scene(sm, SEC + 1, None)
  assert "laneGuidance" not in later and "navigation" not in later
