import pytest

from opendbc.car.structs import CarState
from opendbc.car.hyundai.trailer import TrailerStateObserver
from openpilot.cereal import log
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE
from openpilot.kovapilot.tests.test_auto_lane_change import Drive, LCD, LCS


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
@pytest.mark.parametrize("state", ["unknown", "disconnected"])
def test_trailer_mode_preserves_reference_when_inactive(mode, state):
  reference = Drive(mode=mode)
  candidate = Drive(mode=mode)
  candidate.cs.trailerState = CarState(trailerState=state).trailerState
  for drive in (reference, candidate):
    drive.blinker("left")
    drive.step()
    drive.cs.steeringPressed = True
    drive.cs.steeringTorque = 500.0
    drive.lane_change_prob = 0.9
    drive.seconds(1.5)
  assert candidate.states == reference.states
  assert candidate.dh.desire == reference.dh.desire == log.Desire.laneChangeLeft


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_attachment_cancels_pending_change_and_holds_until_fresh_request(mode):
  drive = Drive(mode=mode)
  drive.blinker("left")
  drive.step()
  assert drive.dh.lane_change_state == LCS.preLaneChange
  for state in ("connected", "staleConnected", "disconnected"):
    drive.cs.trailerState = CarState(trailerState=state).trailerState
    drive.cc.enabled = False
    drive.step()
    drive.cc.enabled = True
    drive.cs.steeringPressed = True
    drive.cs.steeringTorque = 500.0
    drive.seconds(1.5)
    assert drive.dh.lane_change_state == LCS.off
    assert drive.dh.desire == log.Desire.none
    assert not lane_change_available(drive.alc, drive.cs, LCD.left)
    assert drive.cc.latActive

  drive.blinker(None)
  drive.step()
  drive.blinker("left")
  drive.lane_change_prob = 0.9
  drive.seconds(1.5)
  assert drive.dh.desire == log.Desire.laneChangeLeft


def test_attachment_leaves_an_in_progress_change_on_existing_path():
  drive = Drive()
  drive.blinker("left")
  drive.seconds(1.2)
  assert drive.dh.lane_change_state == LCS.laneChangeStarting
  drive.lane_change_prob = 0.9
  drive.cs.trailerState = "connected"
  drive.step()
  assert drive.dh.lane_change_state == LCS.laneChangeStarting
  assert not drive.alc.returning
  assert not lane_change_available(drive.alc, drive.cs, LCD.right)

  drive.lane_change_prob = 0.0
  drive.seconds(0.6)
  assert drive.dh.lane_change_state == LCS.off
  drive.blinker(None)
  drive.step()
  drive.blinker("right")
  drive.seconds(1.5)
  assert drive.dh.lane_change_state == LCS.off


def test_can_signal_switches_trailer_mode_during_the_same_drive():
  drive = Drive()
  observer = TrailerStateObserver(0)
  connected_frame = (0x437, bytes([1]) + bytes(7), 0)
  disconnected_frame = (0x437, bytes(8), 0)
  drive.cs.trailerState = CarState(trailerState=observer.update([(1_000_000_000, [connected_frame])])).trailerState
  drive.blinker("left")
  drive.seconds(1.5)
  assert drive.dh.lane_change_state == LCS.off
  assert drive.alc.trailer_blocked

  drive.blinker(None)
  for second in range(2, 8):
    state = observer.update([(second * 1_000_000_000, [disconnected_frame])])
    drive.cs.trailerState = CarState(trailerState=state).trailerState
    drive.step()
    assert drive.alc.trailer_blocked == (second < 7)

  drive.blinker("left")
  drive.lane_change_prob = 0.9
  drive.seconds(1.5)
  assert drive.dh.desire == log.Desire.laneChangeLeft
