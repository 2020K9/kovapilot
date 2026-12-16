"""KOVA automatic turn signal (steering.auto_blinker, kovapilot/navigation/nav_blinker.py) and the outermost-lane block of
the automatic lane change (kovapilot/lateral/auto_lane_change.py, navigation lane position). The 2026-12-03 turn changes
(turn and ramp codes, the start distance by speed, stopped at a light, the heading for turned) are in
test_auto_blinker_turns.py."""
import math
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, AutoState
from openpilot.kovapilot.navigation import nav_blinker as nb
from openpilot.kovapilot.navigation.nav_blinker import (MODE_LANE, MODE_OFF, MODE_TURN, NAVIGATION_TIMEOUT_NS,
                                                       TURN_START_DISTANCE_M, NavBlinker, nav_edge, nav_lane)
from openpilot.kovapilot.tests.test_auto_lane_change import Drive, model, no_tracks
from openpilot.kovapilot.tests.test_kova_params import MemoryBackend
from openpilot.kovapilot.vehicle.auto_blinker import FLAG, apply_auto_blinker, session_supported
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import kova_spas

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
TS = custom.KovaTurnSignal
SEC = 1_000_000_000
FRAME_NS = int(DT_MDL * SEC)


# card set the automatic turn signal panda flag at this start (nav_blinker.SESSION_FLAG, kova_settingsapply_1203)
SESSION_CONFIGS = [SimpleNamespace(safetyModel="hyundaiCanfd", safetyParam=2048)]


def navigation(turn_type=12, distance=150.0, lanes=None, source="kovaNaviV2", off_route=False):
  current = SimpleNamespace(valid=turn_type is not None, turnType=-1 if turn_type is None else turn_type, distanceM=distance)
  count, lane = lanes if lanes is not None else (0, 0)
  return SimpleNamespace(source=source, offRoute=off_route, current=current, laneValid=lanes is not None, laneCount=count,
                         currentLane=lane)


class SM(dict):
  def __init__(self, items, log_mono_time):
    super().__init__(items)
    self.logMonoTime = log_mono_time


class World:
  """NavBlinker at the model rate. The car lamp follows the request; the driver's stalk, steering and gear are set here.
  60 km/h: a turn comes on within TURN_START_DISTANCE_M as at any speed before 2026-12-03 (now about 7 s ahead, 100 m at
  60 km/h). The heading (carControl.orientationNED, NED yaw: right raises it) turns by yaw_rate rad/s."""

  def __init__(self, mode=MODE_TURN, supported=True):
    self.nb = NavBlinker(SimpleNamespace(brand="hyundai", kovaFlags=kova_spas(supported), safetyConfigs=SESSION_CONFIGS), mode=mode)
    self.cs = SimpleNamespace(vEgo=60 / 3.6, leftBlinker=False, rightBlinker=False, leftBlinkerStalk=False,
                              rightBlinkerStalk=False, blinkerStalkFresh=True, steeringPressed=False, steeringTorque=0.0,
                              steeringAngleDeg=0.0, gearShifter="drive", buttonEvents=[], cruiseState=SimpleNamespace(available=True),
                              standstill=False, steerFaultTemporary=False, steerFaultPermanent=False)
    self.cc = SimpleNamespace(enabled=True, latActive=True, orientationNED=[0.0, 0.0, 0.0])
    self.ss = SimpleNamespace(active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)
    self.yaw, self.yaw_rate, self.pose = 0.0, 0.0, True  # pose False: controlsd has no calibrated pose yet
    self.nav = navigation()
    self.nav_ns = 0
    self.now = 10 * SEC
    self.lc_state, self.lc_dir = LCS.off, LCD.none
    self.signal = TS.none
    self.lamp = True  # the lamp follows the request

  def step(self, n=1, nav=True):
    for _ in range(n):
      self.now += FRAME_NS
      if nav:
        self.nav_ns = self.now
        # the guide distance follows wheel distance between reports (navcamd)
        if self.nav.current.valid and self.nav.current.distanceM > 0:
          self.nav.current.distanceM = max(0.0, self.nav.current.distanceM - self.cs.vEgo * DT_MDL)
      self.yaw = math.remainder(self.yaw + self.yaw_rate * DT_MDL, 2 * math.pi)
      self.cc.orientationNED = [0.0, 0.0, self.yaw] if self.pose else []
      sm = SM({"carState": self.cs, "carControl": self.cc, "selfdriveState": self.ss, "kovaSelfdriveState": self.ss, "kovaNavigation": self.nav},
              {"kovaNavigation": self.nav_ns})
      self.signal = self.nb.update(sm, self.now, self.lc_state, self.lc_dir)
      if self.lamp:
        self.cs.leftBlinker, self.cs.rightBlinker = self.signal == TS.left, self.signal == TS.right
    return self.signal

  def until(self, distance):
    """Drive until the guide distance is at most distance."""
    while self.nav.current.distanceM > distance:
      self.step()
    return self.signal


# ---- the setting
def test_catalog_and_rename():
  from openpilot.kovapilot.config.kova_params import RETIRED_KEYS, load_bundled_catalog
  settings = {s["key"]: s for s in load_bundled_catalog()["settings"]}
  setting = settings["steering.auto_blinker"]
  assert (setting["groupId"], setting["options"], setting["defaultValue"], setting["applyPolicy"]) == ("steering", [0, 1, 2], 0, "restart")
  assert [setting["optionTitles"][str(i)]["ko"] for i in range(3)] == ["끔", "내비 회전·진출입 램프", "내비 회전·진출입 램프 + 차선 변경"]
  assert [setting["optionTitles"][str(i)]["en"] for i in range(3)] == ["Off", "Navigation turns and ramps",
                                                                     "Navigation turns, ramps and lane changes"]
  assert "navigation.auto_blinker" not in settings and "navigation.auto_blinker" in RETIRED_KEYS


@pytest.mark.parametrize("old,new", [(0, 0), (1, 1), (False, 0), (True, 1), (None, 0)])
def test_old_navigation_key_moves_and_is_dropped(old, new):
  saved = {} if old is None else {"navigation.auto_blinker": old}
  backend = MemoryBackend({"schemaVersion": 1, "revision": 5, "values": saved})
  store = KovaParamsStore(backend)
  assert store.values()["steering.auto_blinker"] == new
  store.initialize_storage()
  assert backend.value["values"]["steering.auto_blinker"] == new
  assert "navigation.auto_blinker" not in backend.value["values"]


def test_reader_never_raises():
  class Broken:
    def get(self, key):
      raise OSError
  assert nb.read_auto_blinker(Broken()) == MODE_OFF


# ---- the panda flag per session (card)
def _cp(capable=True, model="hyundaiCanfd", param=8, models=None):
  configs = [SimpleNamespace(safetyModel=m, safetyParam=0) for m in (models or [])] + [SimpleNamespace(safetyModel=model, safetyParam=param)]
  return SimpleNamespace(passive=False, dashcamOnly=False, notCar=False, brand="hyundai", kovaFlags=kova_spas(capable), safetyConfigs=configs)


def test_panda_flag_only_with_the_setting_on_a_capable_car():
  for mode, capable, expected in ((MODE_TURN, True, True), (MODE_LANE, True, True), (MODE_OFF, True, False), (MODE_TURN, False, False)):
    CP = _cp(capable, param=8 | FLAG)  # a stale flag is cleared too
    assert apply_auto_blinker(CP, mode) == expected
    assert bool(CP.safetyConfigs[-1].safetyParam & FLAG) == expected
    assert CP.safetyConfigs[-1].safetyParam & 8
  CP = _cp(models=["noOutput"])
  assert apply_auto_blinker(CP, MODE_TURN) and CP.safetyConfigs[-1].safetyParam & FLAG
  # another brand's bit 2048 is left alone; passive / dashcam: nothing
  other = _cp(model="toyota", param=FLAG)
  assert not apply_auto_blinker(other, MODE_OFF) and other.safetyConfigs[-1].safetyParam == FLAG
  for field in ("passive", "dashcamOnly", "notCar"):
    CP = _cp()
    setattr(CP, field, True)
    assert not session_supported(CP) and not apply_auto_blinker(CP, MODE_TURN)


# ---- navigation turns and ramps
def test_turn_signal_within_100m_then_off_30m_past():
  w = World()  # 60 km/h: within 100 m
  w.nav = navigation(12, 200.0)
  assert w.until(TURN_START_DISTANCE_M + 0.9) == TS.none  # a 60 km/h frame is 0.83 m
  assert w.step() == TS.left  # within 100 m
  w.until(0.0)
  assert w.signal == TS.left
  past = 0.0
  while w.step() == TS.left:
    past += w.cs.vEgo * DT_MDL
  assert past == pytest.approx(30.0, abs=2 * w.cs.vEgo * DT_MDL)
  # the same guide point does not come on again
  w.step(20)
  assert w.signal == TS.none


def test_turn_signal_off_when_the_wheel_is_back_after_the_turn():
  w = World()
  w.nav = navigation(13, 80.0)  # right turn
  assert w.step() == TS.right
  w.cs.vEgo = 20 / 3.6
  w.until(5.0)
  w.cs.steeringAngleDeg = -90.0  # turning right (left positive)
  w.yaw_rate = math.radians(45.0)  # the car turns right (NED yaw up), 2026-12-03: turned needs the heading too
  assert w.step(20) == TS.right
  w.yaw_rate = 0.0
  w.cs.steeringAngleDeg = -25.0
  assert w.step() == TS.right
  w.cs.steeringAngleDeg = -15.0  # back within 20 degrees
  assert w.step() == TS.none
  assert w.nb.stop_reason == "turned"


def test_ramps_turns_and_codes_that_do_not_light():
  # 2026-12-03 (janpoo 16:41): Y forks, 'direction' and beside an underpass / overpass are no longer lit, 18 is
  for code, side in ((12, TS.left), (16, TS.left), (17, TS.left), (13, TS.right), (19, TS.right), (18, TS.right),
                     (101, TS.right), (102, TS.left)):
    w = World()
    w.nav = navigation(code, 90.0)
    assert w.step() == side, code
  for code in (6, 7, 117, 118, 123, 124, 14, 201, 51, 131, -1):  # forks passed straight, U-turn, arrival, notices, rotaries
    w = World()
    w.nav = navigation(code, 90.0)
    assert w.step(5) == TS.none, code


@pytest.mark.parametrize("change", ["stalk_same", "stalk_other", "other_lamp", "cancel_button", "disengage",
                                    "nav_lost", "nav_off_route", "nav_legacy", "gear", "lat_off", "stalk_unknown"])
def test_turn_signal_stops_at_once(change):
  w = World()
  w.nav = navigation(12, 90.0)
  assert w.step() == TS.left
  if change == "stalk_same":
    w.cs.leftBlinkerStalk = True
  elif change == "stalk_other":
    w.cs.rightBlinkerStalk = True
  elif change == "other_lamp":
    w.lamp = False
    w.cs.rightBlinker = True
  elif change == "cancel_button":
    w.cs.buttonEvents = [SimpleNamespace(type="cancel", pressed=True)]
  elif change == "disengage":
    w.cc.enabled = False
  elif change == "nav_lost":
    w.step(round(NAVIGATION_TIMEOUT_NS / FRAME_NS), nav=False)
    assert w.signal == TS.left  # 2 s without kovaNavigation is still live
  elif change == "nav_off_route":
    w.nav.offRoute = True
  elif change == "nav_legacy":
    w.nav.source = "kovaNaviLegacy"
  elif change == "gear":
    w.cs.gearShifter = "neutral"
  elif change == "lat_off":
    w.cc.latActive = False
  elif change == "stalk_unknown":
    w.cs.blinkerStalkFresh = False
  assert w.step(nav=change != "nav_lost") == TS.none
  assert w.nb.stop_reason == {"stalk_same": "stalk", "stalk_other": "stalk", "other_lamp": "opposite_lamp",
                              "cancel_button": "cancel", "disengage": "cancel", "nav_lost": "nav_lost",
                              "nav_off_route": "nav_lost", "nav_legacy": "nav_lost", "gear": "gear", "lat_off": "lat_off",
                              "stalk_unknown": "stalk_unknown"}[change]
  # back to normal: this guide point stays off
  w.cs.leftBlinkerStalk = w.cs.rightBlinkerStalk = w.cs.steeringPressed = False
  w.cs.buttonEvents, w.cc.enabled, w.cc.latActive, w.cs.gearShifter, w.cs.blinkerStalkFresh = [], True, True, "drive", True
  w.lamp, w.cs.rightBlinker = True, False
  w.nav = navigation(12, w.nav.current.distanceM)
  assert w.step(10) == TS.none
  # a new guide point lights again
  w.nav = navigation(13, 90.0)
  assert w.step() == TS.right


def test_driver_steering_does_not_stop_it():
  # the approved stop list is the stalk, the other turn signal, a cruise cancel and lost navigation (janpoo 10:57); the
  # driver's hand on the wheel is not on it
  w = World()
  w.nav = navigation(13, 90.0)
  assert w.step() == TS.right
  w.cs.steeringPressed, w.cs.steeringTorque = True, 1.0  # left torque
  assert w.step(10) == TS.right


def test_no_turn_signal_when_off_unsupported_or_lane_change_pending():
  for w in (World(mode=MODE_OFF), World(supported=False)):
    w.nav = navigation(12, 90.0)
    assert w.step(5) == TS.none
  w = World()
  w.nav = navigation(12, 90.0)
  w.lc_state, w.lc_dir = LCS.preLaneChange, LCD.left  # the driver's lane change is pending
  assert w.step(5) == TS.none
  w.lc_state, w.lc_dir = LCS.off, LCD.none
  assert w.step() == TS.left


def test_setting_off_stops_at_once(monkeypatch):
  setting = {"mode": MODE_TURN}
  monkeypatch.setattr(nb, "read_auto_blinker", lambda params: setting["mode"])
  w = World()
  w.nb = NavBlinker(SimpleNamespace(brand="hyundai", kovaFlags=kova_spas(True), safetyConfigs=SESSION_CONFIGS), params=object())
  w.nav = navigation(12, 90.0)
  assert w.nb.mode == MODE_TURN and w.step() == TS.left
  setting["mode"] = MODE_OFF
  w.step(round(1.0 / DT_MDL))
  assert w.signal == TS.none


# ---- lane changes (2)
def test_lane_change_signal_only_while_moving():
  for mode, expected in ((MODE_LANE, TS.right), (MODE_TURN, TS.none)):
    w = World(mode=mode)
    w.nav = navigation(None)
    w.lc_state, w.lc_dir = LCS.preLaneChange, LCD.right
    assert w.step(5) == TS.none  # waiting is not moving (carrot: never in preLaneChange)
    w.lc_state = LCS.laneChangeStarting
    assert w.step() == expected
    w.lc_state = LCS.laneChangeFinishing
    assert w.step() == TS.none
  # the driver touches the stalk: off for this lane change
  w = World(mode=MODE_LANE)
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.left
  assert w.step() == TS.left
  w.cs.leftBlinkerStalk = True
  assert w.step() == TS.none
  w.cs.leftBlinkerStalk = False
  assert w.step(5) == TS.none
  # the next lane change lights again
  w.lc_state, w.lc_dir = LCS.off, LCD.none
  w.step()
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.left
  assert w.step() == TS.left


def test_lane_change_signal_stays_through_the_main_off_until_the_lane_change_ends():
  # janpoo 12/01 12:52: the MAIN off during a lane change keeps its turn signal until the lane change ends, then off
  w = World(mode=MODE_LANE)
  w.nav = navigation(None)
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.left
  assert w.step() == TS.left
  w.cs.cruiseState.available = False  # the driver turned the MAIN off
  assert w.step() == TS.left  # still engaged this frame
  w.cc.enabled = False  # openpilot disengages by the MAIN off (wrongCarMode), always-on lateral steers on
  assert w.step() == TS.left
  assert w.step(40) == TS.left  # the lane change goes on (auto_lane_change.py finishes it)
  w.lc_state = LCS.laneChangeFinishing
  assert w.step() == TS.none
  w.lc_state, w.lc_dir = LCS.off, LCD.none
  assert w.step(5) == TS.none


@pytest.mark.parametrize("change", ("disengage_main_on", "cancel_button_main_off", "lat_off_main_off"))
def test_lane_change_signal_still_stops_for_anything_else(change):
  w = World(mode=MODE_LANE)
  w.nav = navigation(None)
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.right
  assert w.step() == TS.right
  if change == "disengage_main_on":
    w.cc.enabled = False  # cancel button, brake, ... with the MAIN on: the lane change goes back, its signal off
  elif change == "cancel_button_main_off":
    w.cs.cruiseState.available = False
    w.cs.buttonEvents = [SimpleNamespace(type="cancel", pressed=True)]
    w.cc.enabled = False
  elif change == "lat_off_main_off":
    w.cs.cruiseState.available = False
    w.cc.enabled = False
    w.cc.latActive = False  # always-on lateral off: no steering, no lane change
  assert w.step() == TS.none
  w.cs.buttonEvents = []
  assert w.step(5) == TS.none  # stopped for this lane change


def test_navigation_turn_signal_still_stops_on_the_main_off_disengagement():
  # only the lane change signal follows the lane change through the MAIN off; the navigation turn signal stops as before
  w = World()
  w.nav = navigation(12, 90.0)
  assert w.step() == TS.left
  w.cs.cruiseState.available = False
  w.cc.enabled = False
  assert w.step() == TS.none
  assert w.nb.stop_reason == "cancel"


# ---- openpilot's lamp is not the driver's turn signal
def test_driver_blinkers_hide_openpilots_lamp():
  w = World()
  w.nav = navigation(12, 90.0)
  w.step()
  assert w.cs.leftBlinker
  seen = w.nb.driver_blinkers(w.cs)
  assert not seen.leftBlinker and not seen.rightBlinker and seen.vEgo == w.cs.vEgo
  # the driver's other turn signal stays visible (and stops openpilot's)
  w.lamp = False
  w.cs.rightBlinker = True
  assert w.nb.driver_blinkers(w.cs).rightBlinker
  # after the request the lamp is hidden while it still flashes, at most MASK_TAIL_S
  w = World()
  w.nav = navigation(12, 90.0)
  w.step()
  w.cc.latActive = False
  w.lamp = False
  w.cs.leftBlinker = True
  for _ in range(round(nb.MASK_TAIL_S / DT_MDL) - 1):
    w.step()
    assert not w.nb.driver_blinkers(w.cs).leftBlinker
  w.step(2)
  assert w.nb.driver_blinkers(w.cs).leftBlinker
  # the driver touched the stalk: the lamp is the driver's from then on
  w = World()
  w.nav = navigation(12, 90.0)
  w.step()
  w.cs.leftBlinkerStalk = True
  assert w.nb.driver_blinkers(w.cs).leftBlinker
  w.cs.leftBlinkerStalk = False
  assert w.nb.driver_blinkers(w.cs).leftBlinker


class NavDrive(Drive):
  """Drive (DesireHelper + AutoLaneChange) with the navigation lane and NavBlinker as modeld runs them."""

  def __init__(self, lanes=None, turn=None, blinker_mode=MODE_TURN, **kw):
    self.nav = navigation(turn, 90.0, lanes)
    self.now = 10 * SEC
    self.nb = NavBlinker(SimpleNamespace(brand="hyundai", kovaFlags=kova_spas(True), safetyConfigs=SESSION_CONFIGS), mode=blinker_mode)
    self.signal = TS.none
    super().__init__(**kw)
    for name, value in (("leftBlinkerStalk", False), ("rightBlinkerStalk", False), ("blinkerStalkFresh", True),
                      ("steeringAngleDeg", 0.0), ("gearShifter", "drive"), ("buttonEvents", [])):
      setattr(self.cs, name, value)

  def step(self, n=1):
    for _ in range(n):
      self.now += FRAME_NS
      m = model(self.offset, left_lane=self.left_lane)
      sm = SM({"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "kovaNavigation": self.nav},
              {"kovaNavigation": self.now})
      if self.radar:
        sm["radarTracks"] = no_tracks()
      driver_cs = self.nb.driver_blinkers(self.cs) if hasattr(self.cs, "blinkerStalkFresh") else self.cs
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob, driver_cs, self.now)
      self.dh.update(driver_cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      if hasattr(self.cs, "blinkerStalkFresh"):
        self.signal = self.nb.update(sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
    return self.dh.lane_change_state


# ---- the outermost lane
def test_lane_position_reading():
  now = 10 * SEC
  assert nav_lane(navigation(lanes=(3, 1)), now, now) == (3, 1)
  assert nav_lane(navigation(lanes=(3, 1)), now - NAVIGATION_TIMEOUT_NS - 1, now) is None  # navcamd went quiet
  assert nav_lane(navigation(lanes=(3, 1)), now + 5_000_000, now) == (3, 1)  # a few ms ahead (replays): still live
  assert nav_lane(navigation(lanes=(3, 1)), 0, now) is None  # never received
  assert nav_lane(navigation(lanes=None), now, now) is None
  assert nav_lane(navigation(lanes=(3, 0)), now, now) is None and nav_lane(navigation(lanes=(3, 4)), now, now) is None
  assert nav_lane(navigation(lanes=(3, 1), source="kovaNaviLegacy"), now, now) is None
  assert nav_edge((3, 1), LCD.left) and not nav_edge((3, 1), LCD.right)
  assert nav_edge((3, 3), LCD.right) and not nav_edge((3, 3), LCD.left)
  assert nav_edge((1, 1), LCD.left) and nav_edge((1, 1), LCD.right)
  assert not nav_edge((3, 2), LCD.left) and not nav_edge(None, LCD.left)


@pytest.mark.parametrize("lanes,side,blocked", [((3, 1), "left", True), ((3, 1), "right", False), ((3, 3), "right", True),
                                                ((3, 3), "left", False), ((3, 2), "left", False), (None, "left", False)])
def test_automatic_lane_change_blocked_in_the_outermost_lane(lanes, side, blocked):
  d = NavDrive(lanes=lanes, mode=MODE_AUTO)
  d.blinker(side)
  d.seconds(3.0)
  if blocked:
    assert all(s[0] != LCS.laneChangeStarting for s in d.states)
    assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.edgeLane
    assert d.alc.reason == "nav_edge"
  else:
    assert any(s[0] == LCS.laneChangeStarting for s in d.states)


def test_outermost_lane_info_lost_falls_back_to_camera_and_radar():
  d = NavDrive(lanes=(3, 1), mode=MODE_AUTO)
  d.blinker("left")
  d.seconds(2.0)
  assert d.alc.state == AutoState.edgeLane
  d.nav.laneValid = False  # no lane info: the camera and radar decide
  d.seconds(2.0)
  assert any(s[0] == LCS.laneChangeStarting for s in d.states)


def test_driver_nudge_and_nudge_mode_unchanged_in_the_outermost_lane():
  # the driver's own lane change (nudge) is not changed by the navigation lane (janpoo 10:57)
  for mode in (MODE_AUTO, MODE_NUDGE):
    d = NavDrive(lanes=(3, 1), mode=mode)
    d.blinker("left")
    d.seconds(0.5)
    d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
    d.seconds(0.5)
    assert any(s[0] == LCS.laneChangeStarting for s in d.states), mode


def test_turn_signal_in_the_outermost_lane_does_not_change_lanes():
  # leftmost lane, left turn guided 90 m ahead: the turn signal comes on (janpoo 10:57) and the car keeps its lane, in
  # automatic lane change mode too (openpilot's lamp is not the driver's turn signal)
  for lanes in ((3, 1), (3, 2), None):
    d = NavDrive(lanes=lanes, turn=12, mode=MODE_AUTO)
    d.seconds(0.1)
    assert d.signal == TS.left
    for _ in range(round(4.0 / DT_MDL)):
      d.cs.leftBlinker = d.signal == TS.left  # the car lamp follows the request
      d.step()
    assert d.signal == TS.left
    assert all(s[0] == LCS.off for s in d.states), lanes
