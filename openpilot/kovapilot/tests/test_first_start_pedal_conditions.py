"""First start with pedal resume's lead, blinker and steering conditions (janpoo 11/30 09:01 "앞차, 깜빡이,
핸들조건은 첫 출발에도 적용하자"), and pedal resume from the end of "Getting Ready" instead of 20 s after Drive
("D 넣고 20초 지나기 전은 준비중 메시지가 끝날 때부터는 켜지는것으로").

- At the start moment (press, ready while held, release): a lead closer than 0.8 s at the speed starts only below
  1 m/s. A blinker no longer blocks it (kova_blinkerresume_1204, janpoo 12/04 20:46; before it blocked after that close
  lead check, as in carrot and pedal resume).
- A wheel turned 70 degrees or more blocks at every step of the start window.
- The same functions as pedal resume (engagement/pedal_resume.py accelerator_start_allowed, steering_blocks).
- Pedal resume: no start before comma is ready, one right after Drive once it is.
"""
import pytest

from openpilot.cereal import log
from openpilot.kovapilot.engagement import pedal_resume
from openpilot.kovapilot.engagement.pedal_resume import accelerator_start_allowed, steering_blocks
from openpilot.kovapilot.tests.test_auto_engage_ready_hold import _preparing
from openpilot.kovapilot.tests.test_launch_engage import _stop_in_drive
from openpilot.kovapilot.tests.test_pedal_resume import _canfd_runtime, _main_and_brake
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.selfdrive.selfdrived.state import State

EN = log.OnroadEvent.EventName
GAS = EN.gasPressedOverride


def _lead(runtime, distance):
  sm = runtime.sd.sm
  sm["radarState"] = log.RadarState.new_message(leadOne={"present": True, "dRel": distance})
  sm.valid["radarState"] = sm.alive["radarState"] = True


def _moving_in_drive(runtime, speed=10.0):
  _stop_in_drive(runtime)
  runtime.cs.standstill = False
  runtime.cs.vEgo = runtime.cs.vEgoCluster = speed


def test_shared_conditions():
  assert accelerator_start_allowed(v_ego=10.0, v_ego_cluster=10.0, lead_distance=0.0, blinker=False)
  # Intent changed (kova_blinkerresume_1204, janpoo 12/04 20:46): a blinker does not block (before: no start)
  assert accelerator_start_allowed(v_ego=10.0, v_ego_cluster=10.0, lead_distance=0.0, blinker=True)
  assert not accelerator_start_allowed(v_ego=10.0, v_ego_cluster=10.0, lead_distance=7.9, blinker=False)
  assert accelerator_start_allowed(v_ego=10.0, v_ego_cluster=10.0, lead_distance=8.1, blinker=False)
  # below 1 m/s with a lead closer than 0.8 s: starts, also with a blinker (carrot order, unchanged; janpoo not
  # decided). Standing still (0 m/s) the 0.8 s distance is 0: the blinker blocked there before, now it starts
  assert accelerator_start_allowed(v_ego=0.9, v_ego_cluster=0.9, lead_distance=0.5, blinker=True)
  assert accelerator_start_allowed(v_ego=0.0, v_ego_cluster=0.0, lead_distance=0.5, blinker=True)
  assert steering_blocks(70.0) and steering_blocks(-70.0) and not steering_blocks(69.9)
  # pedal resume uses the very same functions
  assert pedal_resume.accelerator_start_allowed is accelerator_start_allowed
  assert "steering_blocks" in pedal_resume.PedalResume._blocked.__code__.co_names
  assert "accelerator_start_allowed" in pedal_resume.PedalResume._starts.__code__.co_names


@pytest.mark.parametrize("block", ["left", "right", "angle", "angle_neg", "lead"])
def test_first_start_blocked_at_the_press_and_the_release(monkeypatch, tmp_path, block):
  runtime = _runtime(monkeypatch, tmp_path)
  _moving_in_drive(runtime)
  if block == "left":
    runtime.cs.leftBlinker = True
  elif block == "right":
    runtime.cs.rightBlinker = True
  elif block == "angle":
    runtime.cs.steeringAngleDeg = 70.0
  elif block == "angle_neg":
    runtime.cs.steeringAngleDeg = -90.0
  else:
    _lead(runtime, 7.0)  # closer than 0.8 s at 10 m/s
  # Intent changed (kova_blinkerresume_1204, janpoo 12/04 20:46): a blinker does not block the first start (before: no
  # start at the press or the release); the wheel and the close lead still block
  starts = block in ("left", "right")
  runtime.cs.gasPressed = True
  for _ in range(20):
    assert runtime.step(GAS) == starts, block
  runtime.cs.gasPressed = False
  for _ in range(10):
    assert runtime.step() == starts, block


def test_first_start_when_the_condition_clears_at_the_release(monkeypatch, tmp_path):
  # pressed with a lead too close (no start in that hold), the lead far before the release: the release starts
  # (kova_blinkerresume_1204: before, the blinker on in that hold kept the press from starting; it no longer blocks)
  runtime = _runtime(monkeypatch, tmp_path)
  _moving_in_drive(runtime)
  _lead(runtime, 7.0)  # closer than 0.8 s at 10 m/s
  runtime.cs.gasPressed = True
  for _ in range(5):
    assert not runtime.step(GAS)
  _lead(runtime, 30.0)
  for _ in range(5):
    assert not runtime.step(GAS)
  runtime.cs.gasPressed = False
  assert runtime.step()


def test_first_start_wheel_turned_inside_the_window(monkeypatch, tmp_path):
  # the press opens the window, the wheel turned 70 degrees before panda allows controls: no start
  runtime = _runtime(monkeypatch, tmp_path)
  _moving_in_drive(runtime)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.controlsAllowed = False
  runtime.cs.gasPressed = True
  assert not runtime.step(GAS)
  runtime.cs.steeringAngleDeg = 75.0
  panda.controlsAllowed = True
  for _ in range(5):
    assert not runtime.step(GAS)


def test_first_start_standing_behind_a_lead_starts(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  _stop_in_drive(runtime)
  _lead(runtime, 3.0)
  runtime.cs.gasPressed = True
  assert runtime.step(GAS)
  assert runtime.sd.state_machine.state == State.overriding


def test_first_start_far_lead_and_small_angle_start(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  _moving_in_drive(runtime)
  _lead(runtime, 30.0)
  runtime.cs.steeringAngleDeg = 30.0
  runtime.cs.gasPressed = True
  assert runtime.step(GAS)


def test_pedal_resume_from_the_end_of_getting_ready(monkeypatch, tmp_path):
  # comma still getting ready after ignition: pedal moments in Drive do not start, the first one after it does
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _main_and_brake(runtime)
  assert runtime.step()  # ready long ago: the brake release resumes
  runtime.cs.brakePressed = True
  assert not runtime.step(EN.pedalPressed)
  runtime.cs.brakePressed = False
  # a new ignition, already in Drive: the model is not there yet, so comma is getting ready; pedal resume's own
  # inputs (panda, selfdrived, CAN) are all fine, so only the start-up holds it
  sm = runtime.sd.sm
  sm["deviceState"].startedMonoTime = runtime.now_ns
  sm.valid["modelV2"] = False
  for _ in range(5):
    assert not runtime.step()
    assert _preparing(runtime)
  for _ in range(2):
    runtime.cs.brakePressed = True
    assert not runtime.step()
    runtime.cs.brakePressed = False
    assert not runtime.step()
    assert _preparing(runtime)
  sm.valid["modelV2"] = True
  for _ in range(10):
    assert not runtime.step()
  assert not runtime.step()
  assert not _preparing(runtime)
  # about 2 s into this session, well within 20 s: the brake release resumes
  runtime.cs.brakePressed = True
  assert not runtime.step()
  runtime.cs.brakePressed = False
  assert runtime.step()
