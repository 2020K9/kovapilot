"""KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B, 이건 링크에도 전송 되도록', 16:13 '링크에도 그려줘'): the cluster lane
change display while openpilot steers, decided once (kovapilot/hud/lane_change_display.py), put into carControl.hudControl by
controlsd and sent to KovaLink as it is (gateway telemetry clusterLaneChange), there with leftAvailable / rightAvailable
(janpoo 12/05 16:38 #kovalink: latActive and the existing hudControl.left/rightLaneChangeAvailable).

Table: not steering -> all false / left turn signal -> left arrow / hazard lights -> both arrows / preLaneChange (also blocked)
-> arrows only / laneChangeStarting left -> left target lane / laneChangeFinishing and off -> no target lane.

KOVA: 계기판 차선 변경 표시(화살표·넘어갈 차로 초록) 판정·controlsd 실음·링크 칸."""
import itertools
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.gateway.navigation_status import cluster_lane_change_fields
from openpilot.kovapilot.gateway.telemetry import CAR_CONTROL_FRESH_NS, road_scene
from openpilot.kovapilot.hud.lane_change_display import NO_DISPLAY, LaneChangeDisplay, lane_change_display
from openpilot.kovapilot.tests.test_lane_centering import _controls

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
ROOT = Path(__file__).resolve().parents[2]
STATES = (LCS.off, LCS.preLaneChange, LCS.laneChangeStarting, LCS.laneChangeFinishing)
DIRECTIONS = (LCD.none, LCD.left, LCD.right)
SEC = 1_000_000_000
KEYS = ("leftArrow", "rightArrow", "leftTargetLane", "rightTargetLane", "leftAvailable", "rightAvailable")


def expected(lat, left, right, state, direction):
  """The approved table written out on its own (CONTRACT.md 뜻)."""
  if not lat:
    return (False, False, False, False)
  started = state == LCS.laneChangeStarting
  return (left, right, started and direction == LCD.left, started and direction == LCD.right)


# *** the decision ***

def test_not_steering_all_false():
  for left, right, state, direction in itertools.product((False, True), (False, True), STATES, DIRECTIONS):
    assert lane_change_display(False, left, right, state, direction) == NO_DISPLAY


def test_turn_signal_arrows():
  assert lane_change_display(True, True, False, LCS.off, LCD.none) == (True, False, False, False)
  assert lane_change_display(True, False, True, LCS.off, LCD.none) == (False, True, False, False)
  assert lane_change_display(True, False, False, LCS.off, LCD.none) == NO_DISPLAY


def test_hazard_lights_both_arrows():
  assert lane_change_display(True, True, True, LCS.off, LCD.none) == (True, True, False, False)
  assert lane_change_display(True, True, True, LCS.laneChangeStarting, LCD.left) == (True, True, True, False)


def test_waiting_and_blocked_lane_change_arrow_only():
  # preLaneChange: waiting for the driver or the side checks, also while a lane change is blocked (no target lane)
  for direction in DIRECTIONS:
    assert lane_change_display(True, True, False, LCS.preLaneChange, direction) == (True, False, False, False)
    assert lane_change_display(True, False, True, LCS.preLaneChange, direction) == (False, True, False, False)


def test_started_lane_change_target_lane_its_side_only():
  assert lane_change_display(True, True, False, LCS.laneChangeStarting, LCD.left) == (True, False, True, False)
  assert lane_change_display(True, False, True, LCS.laneChangeStarting, LCD.right) == (False, True, False, True)
  # the turn signal already off while the car moves over: the target lane stays, no arrow
  assert lane_change_display(True, False, False, LCS.laneChangeStarting, LCD.left) == (False, False, True, False)
  assert lane_change_display(True, False, False, LCS.laneChangeStarting, LCD.none) == NO_DISPLAY


def test_finishing_and_off_no_target_lane():
  for state in (LCS.laneChangeFinishing, LCS.off):
    for direction in DIRECTIONS:
      assert lane_change_display(True, True, False, state, direction) == (True, False, False, False)
      assert lane_change_display(True, False, False, state, direction) == NO_DISPLAY


def test_full_table():
  for args in itertools.product((False, True), (False, True), (False, True), STATES, DIRECTIONS):
    got = lane_change_display(*args)
    assert isinstance(got, LaneChangeDisplay) and all(isinstance(v, bool) for v in got)
    assert tuple(got) == expected(*args), args


def test_cereal_readers_give_the_same():
  # controlsd passes the modelV2.meta enum readers; the same values as the log enums
  for state, direction in itertools.product(STATES, DIRECTIONS):
    model = messaging.new_message("modelV2")
    model.modelV2.meta.laneChangeState = state
    model.modelV2.meta.laneChangeDirection = direction
    meta = messaging.log_from_bytes(model.to_bytes()).modelV2.meta
    got = lane_change_display(True, True, False, meta.laneChangeState, meta.laneChangeDirection)
    assert got == lane_change_display(True, True, False, state, direction), (state, direction)


# *** controlsd puts it into carControl.hudControl ***

def _published(c, lat_active, left=False, right=False, state="off", direction="none"):
  c.pm.reset_mock()
  cs = c.sm["carState"]
  cs.leftBlinker, cs.rightBlinker = left, right
  meta = c.sm["modelV2"].meta
  meta.laneChangeState, meta.laneChangeDirection = state, direction
  CC = car.CarControl.new_message(enabled=lat_active, latActive=lat_active)
  c.publish(CC, log.ControlsState.LateralAngleState.new_message())
  service, msg = c.pm.send.call_args.args
  assert service == "carControl"
  hud = msg.carControl.hudControl
  return (hud.leftLaneChangeArrow, hud.rightLaneChangeArrow, hud.leftLaneChangeTarget, hud.rightLaneChangeTarget)


@pytest.mark.parametrize("lat", (False, True))
def test_controlsd_fills_the_four_fields(lat):
  c = _controls()
  for left, right, state, direction in itertools.product((False, True), (False, True),
                                                         ("off", "preLaneChange", "laneChangeStarting", "laneChangeFinishing"),
                                                         ("none", "left", "right")):
    got = _published(c, lat, left, right, state, direction)
    want = expected(lat, left, right, getattr(LCS, state), getattr(LCD, direction))
    assert got == want, (lat, left, right, state, direction)


def test_controlsd_source():
  src = (ROOT / "selfdrive/controls/controlsd.py").read_text() + (ROOT / "kovapilot/addon/controlsd.py").read_text()  # kova_up10_1215 3부
  call = "\n".join(("     hudControl.leftLaneChangeTarget, hudControl.rightLaneChangeTarget) = lane_change_display(",
                     "      CC.latActive, CS.leftBlinker, CS.rightBlinker, model.meta.laneChangeState, model.meta.laneChangeDirection)"))
  assert call in src
  # the blinker lines openpilot sends the car stay as they were (preLaneChange included)
  blinkers = "\n".join(("    if model_v2.meta.laneChangeState != LaneChangeState.off:",
                         "      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left",
                         "      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right"))
  assert blinkers in src


def test_hud_fields_in_the_car_schema():
  fields = car.CarControl.HUDControl.schema.fields
  for name in ("leftLaneChangeArrow", "rightLaneChangeArrow", "leftLaneChangeTarget", "rightLaneChangeTarget"):
    assert name in fields
  hud = car.CarControl.new_message().hudControl
  assert not any((hud.leftLaneChangeArrow, hud.rightLaneChangeArrow, hud.leftLaneChangeTarget, hud.rightLaneChangeTarget))


# *** KovaLink: telemetry clusterLaneChange ***

def _car_control(values, lat_active=True, available=(False, False)):
  msg = messaging.new_message("carControl")
  msg.carControl.latActive = lat_active
  hud = msg.carControl.hudControl
  hud.leftLaneChangeArrow, hud.rightLaneChangeArrow, hud.leftLaneChangeTarget, hud.rightLaneChangeTarget = values
  hud.leftLaneChangeAvailable, hud.rightLaneChangeAvailable = available
  return messaging.log_from_bytes(msg.to_bytes()).carControl


def test_fields_as_sent():
  for values in itertools.product((False, True), repeat=4):
    assert cluster_lane_change_fields(_car_control(values)) == {
      "clusterLaneChange": dict(zip(KEYS, (*values, False, False), strict=True))}
  # display only, never raises: nothing without such a message or field
  assert cluster_lane_change_fields(None) == {}
  assert cluster_lane_change_fields(SimpleNamespace()) == {}
  assert cluster_lane_change_fields(SimpleNamespace(hudControl=SimpleNamespace(leftLaneChangeArrow=True))) == {}


def test_available_sides_only_while_steering():
  # NOTE 16:44 (janpoo #kovalink 16:38, side lane color): leftAvailable / rightAvailable = latActive and
  # hudControl.left/rightLaneChangeAvailable (the existing decision, moved as it is)
  fields = cluster_lane_change_fields(_car_control((False,) * 4, available=(True, False)))["clusterLaneChange"]
  assert (fields["leftAvailable"], fields["rightAvailable"]) == (True, False)
  fields = cluster_lane_change_fields(_car_control((False,) * 4, available=(False, True)))["clusterLaneChange"]
  assert (fields["leftAvailable"], fields["rightAvailable"]) == (False, True)
  for available in itertools.product((False, True), repeat=2):
    fields = cluster_lane_change_fields(_car_control((True,) * 4, lat_active=False, available=available))["clusterLaneChange"]
    assert (fields["leftAvailable"], fields["rightAvailable"]) == (False, False), available
    fields = cluster_lane_change_fields(_car_control((False,) * 4, lat_active=True, available=available))["clusterLaneChange"]
    assert (fields["leftAvailable"], fields["rightAvailable"]) == available
  assert all(isinstance(v, bool) for v in fields.values())


def _sample(car_control=None, valid=True, alive=True, age_ns=0):
  services = ("carState", "selfdriveState", "modelV2")

  class Sample(dict):
    pass

  sm = Sample(carState=SimpleNamespace(vEgo=12., steeringAngleDeg=0., vCruiseCluster=80., gearShifter="drive", leftBlinker=True,
                                       rightBlinker=False, brakePressed=False, leftBlindspot=False, rightBlindspot=False),
              selfdriveState=SimpleNamespace(enabled=True), modelV2=None)
  sm.valid = {**dict.fromkeys(services, True), "modelV2": False}
  sm.alive = dict(sm.valid)
  sm.logMonoTime = dict.fromkeys(services, SEC)
  if car_control is not None:
    sm["carControl"] = car_control
    sm.valid["carControl"], sm.alive["carControl"] = valid, alive
    sm.logMonoTime["carControl"] = SEC - age_ns
  return sm


def test_scene_carries_it_only_with_a_fresh_car_control():
  cc = _car_control((True, False, True, False), available=(True, False))
  scene = road_scene(_sample(cc), SEC + 1)
  assert scene["clusterLaneChange"] == {"leftArrow": True, "rightArrow": False, "leftTargetLane": True, "rightTargetLane": False,
                                       "leftAvailable": True, "rightAvailable": False}
  assert scene["schemaVersion"] == 2  # an optional field: the frame schema stays
  assert json.loads(json.dumps(scene))["clusterLaneChange"] == scene["clusterLaneChange"]
  assert road_scene(_sample(cc, age_ns=CAR_CONTROL_FRESH_NS - 1), SEC)["clusterLaneChange"]["leftTargetLane"]
  # left out (no key, not null) when carControl is old, invalid, not alive or not subscribed at all
  assert "clusterLaneChange" not in road_scene(_sample(cc, age_ns=CAR_CONTROL_FRESH_NS + 1), SEC)
  assert "clusterLaneChange" not in road_scene(_sample(cc, valid=False), SEC + 1)
  assert "clusterLaneChange" not in road_scene(_sample(cc, alive=False), SEC + 1)
  assert "clusterLaneChange" not in road_scene(_sample(), SEC + 1)
  assert CAR_CONTROL_FRESH_NS == 500_000_000


def test_scene_values_follow_the_car_control():
  for values in itertools.product((False, True), repeat=4):
    for available in ((False, False), (True, False), (False, True), (True, True)):
      scene = road_scene(_sample(_car_control(values, available=available)), SEC + 1)
      assert tuple(scene["clusterLaneChange"][k] for k in KEYS) == (*values, *available)
      # the arrows the app draws today stay the turn signals (carState), not these fields
      assert scene["leftBlinker"] is True and scene["rightBlinker"] is False


def test_documented_for_kovalink():
  doc = (ROOT.parent / "docs/kovapilot/KOVALINK_GATEWAY.md").read_text()
  section = doc.split("Telemetry frames also carry, display only:")[1].split("`GET /v1/git/status`")[0]
  assert "`clusterLaneChange`" in section
  for key in KEYS:
    assert f'"{key}"' in section
