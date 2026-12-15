"""First start engages at the accelerator press (janpoo 11/27 22:28).

c02502bb panda allows controls at the press and the heartbeat check ends it within about 3 s when the host does not
engage. KOVA 11/30 (janpoo 07:52): the release is a start moment too (decision 2), for a press that missed its start,
and a press before the system is ready starts the moment it is, with the pedal still held (decision 1)."""
from openpilot.cereal import log
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.selfdrive.selfdrived.state import State

GAS = log.OnroadEvent.EventName.gasPressedOverride


def _drive(runtime, *, speed=15.0, steps=11, ready_after_wait=False):
  assert not runtime.step()
  runtime.cs.gearShifter = "drive"
  runtime.cs.standstill = False
  runtime.cs.vEgo = speed
  # KOVA kova_drive20s_1207: the 20 s wait in Drive first (janpoo 12/07 19:33 1 = A); ready_after_wait: the system
  # conditions (cruise available) come only at its end, counted from one step like the Park step before
  runtime.cs.cruiseState.available = not ready_after_wait
  runtime.wait_in_drive()
  if ready_after_wait:
    runtime.cs.cruiseState.available = True
    runtime.step()
  for _ in range(steps):
    assert not runtime.step()


def test_engages_at_the_press_into_the_accelerator_override(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  _drive(runtime)
  runtime.cs.gasPressed = True
  assert runtime.step(GAS)
  assert runtime.sd.state_machine.state == State.overriding
  for _ in range(40):
    assert runtime.step(GAS)
    assert runtime.sd.state_machine.state == State.overriding
  runtime.cs.gasPressed = False
  assert runtime.step()
  assert runtime.sd.state_machine.state == State.enabled


def test_press_waits_briefly_for_panda_authority(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.controlsAllowed = False
  _drive(runtime)
  runtime.cs.gasPressed = True
  assert not runtime.step(GAS)
  assert not runtime.step(GAS)
  panda.controlsAllowed = True
  assert runtime.step(GAS)


def test_authority_arriving_after_the_wait_does_not_start(monkeypatch, tmp_path):
  # KOVA 11/27 23:12: the wait is now 1.5 s while the pedal stays pressed (LAUNCH_WINDOW_NS, was 0.5 s)
  runtime = _runtime(monkeypatch, tmp_path)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.controlsAllowed = False
  _drive(runtime)
  runtime.cs.gasPressed = True
  for _ in range(16):
    assert not runtime.step(GAS)
  panda.controlsAllowed = True
  for _ in range(20):
    assert not runtime.step(GAS)


def test_release_starts_a_press_that_missed_its_start(monkeypatch, tmp_path):
  # KOVA 11/30 (janpoo 07:52, decision 2): the release starts like pedal resume (was: the release never started)
  runtime = _runtime(monkeypatch, tmp_path)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.controlsAllowed = False
  _drive(runtime)
  runtime.cs.gasPressed = True
  for _ in range(30):
    assert not runtime.step(GAS)
  runtime.cs.gasPressed = False
  panda.controlsAllowed = True
  assert runtime.step()


def test_release_waits_briefly_for_panda_authority(monkeypatch, tmp_path):
  # panda allows controls at the release; authority arriving after the 0.5 s window does not start
  runtime = _runtime(monkeypatch, tmp_path)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.controlsAllowed = False
  _drive(runtime)
  runtime.cs.gasPressed = True
  for _ in range(30):
    assert not runtime.step(GAS)
  runtime.cs.gasPressed = False
  for _ in range(6):
    assert not runtime.step()
  panda.controlsAllowed = True
  for _ in range(30):
    assert not runtime.step()


def test_entry_conditions_must_be_stable_before_the_start(monkeypatch, tmp_path):
  # KOVA 11/30 (janpoo 07:52, decision 1): a press before the system conditions are stable for 1 s starts the moment
  # they are, with the pedal still held (was: not before the next press)
  runtime = _runtime(monkeypatch, tmp_path)
  _drive(runtime, steps=4, ready_after_wait=True)
  runtime.cs.gasPressed = True
  for _ in range(5):
    assert not runtime.step(GAS)
  assert runtime.step(GAS)


def test_press_below_the_initial_cruise_speed_starts(monkeypatch, tmp_path):
  # KOVA 11/27 23:12: no 40 km/h floor any more (was: 8 m/s never started, also not after speeding up)
  runtime = _runtime(monkeypatch, tmp_path)
  _drive(runtime, speed=8.0)
  runtime.cs.gasPressed = True
  assert runtime.step(GAS)
