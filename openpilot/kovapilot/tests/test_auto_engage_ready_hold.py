"""Automatic cruise first start while comma is still starting up (janpoo 11/30 07:52).

Decision 1: a press before the system is ready starts the moment it is, with the pedal still held.
Decision 2: the accelerator release starts too, like pedal resume (since janpoo 12/07 19:13 A after the 20 s in Drive).
While the waiting start cannot come because comma is still starting up after ignition (selfdrived not initialized,
panda safety not set, services the start needs not fresh yet, plus the 1 s the start needs), the status is "preparing"
and selfdrived shows commaPreparing: small, no sound, gone once the start-up is over or openpilot engages. Since
janpoo 11/30 08:45 the alert is comma-wide (test_comma_preparing.py); the "preparing" status stays the start's.
7b4 (11/30): D 2.85 s, first press 3.86 s, panda safety 8.45 s, plan valid 14.0 s, pedal held 14.41 to 21.91 s.
"""
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.kovapilot.tests.test_launch_engage import _status
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, AudibleAlert, Priority
from openpilot.selfdrive.selfdrived.state import State

EN = log.OnroadEvent.EventName
GAS = EN.gasPressedOverride


def _preparing(runtime):
  return EN.commaPreparing in runtime.sd.events.names


def _ignition_in_drive(runtime, *, booting_steps=30):
  # Park, then Drive while selfdrived is not initialized yet and panda still runs no safety
  panda = runtime.sd.sm["pandaStates"][0]
  panda.safetyModel = "noOutput"
  panda.controlsAllowed = False
  runtime.sd.initialized = False
  assert not runtime.step()
  runtime.cs.gearShifter = "drive"
  runtime.wait_in_drive()  # KOVA kova_drive20s_1207: the 20 s wait in Drive, still starting up (janpoo 12/07 19:33 1 = A)
  for _ in range(booting_steps):
    assert not runtime.step()
  return panda


def _finish_start_up(runtime, panda):
  runtime.sd.initialized = True
  panda.safetyModel = "hyundai"


def test_preparing_while_starting_up_then_gone(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  panda = _ignition_in_drive(runtime)
  assert _preparing(runtime)
  assert _status() == ("preparing", "preparing")
  _finish_start_up(runtime, panda)
  # still the 1 s the start needs
  for _ in range(10):
    assert not runtime.step()
    assert _preparing(runtime)
  assert not runtime.step()
  assert not _preparing(runtime)
  assert _status() == ("waiting", "waiting")
  # latched: services lost later are not the start-up
  runtime.sd.sm.alive["modelV2"] = False
  for _ in range(5):
    assert not runtime.step()
    assert not _preparing(runtime)


def test_held_pedal_starts_the_moment_comma_is_ready(monkeypatch, tmp_path):
  # decision 1: pressed long before the start-up ended, held: the start comes when the conditions held 1 s
  runtime = _runtime(monkeypatch, tmp_path)
  panda = _ignition_in_drive(runtime, booting_steps=5)
  runtime.cs.standstill = False
  runtime.cs.vEgo = 5.0
  runtime.cs.gasPressed = True
  for _ in range(40):
    assert not runtime.step(GAS)
    assert _preparing(runtime)
  _finish_start_up(runtime, panda)
  # panda allows controls again while the pedal is held (opendbc ALT_EXP_PEDAL_RESUME)
  panda.controlsAllowed = True
  for _ in range(10):
    assert not runtime.step(GAS)
  assert runtime.step(GAS)
  assert not _preparing(runtime)
  assert runtime.sd.state_machine.state == State.overriding
  runtime.cs.gasPressed = False
  assert runtime.step()
  assert runtime.sd.state_machine.state == State.enabled


def test_held_pedal_without_authority_starts_at_the_release(monkeypatch, tmp_path):
  # one start per hold: missed while held (no authority in its window), the release starts (decision 2)
  runtime = _runtime(monkeypatch, tmp_path)
  panda = _ignition_in_drive(runtime, booting_steps=5)
  runtime.cs.standstill = False
  runtime.cs.vEgo = 5.0
  runtime.cs.gasPressed = True
  for _ in range(10):
    assert not runtime.step(GAS)
  _finish_start_up(runtime, panda)
  for _ in range(10 + 17):
    assert not runtime.step(GAS)
  panda.controlsAllowed = True
  for _ in range(20):
    assert not runtime.step(GAS)
  runtime.cs.gasPressed = False
  assert runtime.step()


def test_release_start_soon_after_drive_needs_no_twenty_seconds(monkeypatch, tmp_path):
  # the first start at the release 2 s after the 20 s wait in Drive (janpoo 12/07 19:13 A; was: 2 s after Drive)
  runtime = _runtime(monkeypatch, tmp_path)
  panda = runtime.sd.sm["pandaStates"][0]
  assert not runtime.step()
  runtime.cs.gearShifter = "drive"
  runtime.wait_in_drive()  # KOVA kova_drive20s_1207 (janpoo 12/07 19:33 1 = A)
  for _ in range(11):
    assert not runtime.step()
  panda.controlsAllowed = False
  runtime.cs.standstill = False
  runtime.cs.vEgo = 3.0
  runtime.cs.gasPressed = True
  for _ in range(9):
    assert not runtime.step(GAS)
  runtime.cs.gasPressed = False
  panda.controlsAllowed = True
  assert runtime.step()


def test_release_start_keeps_the_entry_blocks(monkeypatch, tmp_path):
  for block in ("brake", "cancel", "stop"):
    (tmp_path / block).mkdir()
    runtime = _runtime(monkeypatch, tmp_path / block)
    panda = runtime.sd.sm["pandaStates"][0]
    assert not runtime.step()
    runtime.cs.gearShifter = "drive"
    runtime.wait_in_drive()  # KOVA kova_drive20s_1207 (janpoo 12/07 19:33 1 = A)
    for _ in range(11):
      assert not runtime.step()
    panda.controlsAllowed = False
    runtime.cs.standstill = False
    runtime.cs.vEgo = 3.0
    runtime.cs.gasPressed = True
    for _ in range(20):
      assert not runtime.step(GAS)
    event = None
    if block == "brake":
      runtime.cs.brakePressed = True
      event = EN.pedalPressed
    elif block == "cancel":
      runtime.cs.buttonEvents = [{"type": "cancel", "pressed": True}]
      event = EN.buttonCancel
    else:
      runtime.sd.sm["longitudinalPlan"].shouldStop = True
    runtime.cs.gasPressed = False
    panda.controlsAllowed = True
    assert not runtime.step(event), block
    runtime.cs.buttonEvents = []
    for _ in range(10):
      assert not runtime.step(), block


def test_preparing_also_when_off_locked_or_stock(monkeypatch, tmp_path):
  # Intent changed (janpoo 11/30 08:45 "준비중 표시는 꼭 자동 크루즈만이 아니라 콤마 자체가 기능을 제공하기 전까지"):
  # before, the alert came only for a waiting automatic start; now comma shows it until it can engage, whatever the
  # automatic cruise. The start's own status still says what the start does (off, manualRequired).
  (tmp_path / "off").mkdir()
  runtime = _runtime(monkeypatch, tmp_path / "off", requested=False)
  _ignition_in_drive(runtime)
  assert _preparing(runtime)
  assert _status() == ("off", "off")

  (tmp_path / "cancel").mkdir()
  runtime = _runtime(monkeypatch, tmp_path / "cancel")
  _ignition_in_drive(runtime, booting_steps=2)
  runtime.cs.buttonEvents = [{"type": "cancel", "pressed": True}]
  assert not runtime.step(EN.buttonCancel)
  runtime.cs.buttonEvents = []
  for _ in range(5):
    assert not runtime.step()
    assert _preparing(runtime)
  assert _status() == ("manualRequired", "manualRequired")

  (tmp_path / "stock").mkdir()
  runtime = _runtime(monkeypatch, tmp_path / "stock", stock=True)
  _ignition_in_drive(runtime)
  assert _preparing(runtime)


def test_preparing_alert_is_quiet_small_and_lowest():
  alert = EVENTS[EN.commaPreparing][ET.PERMANENT]
  assert alert.audible_alert == AudibleAlert.none
  assert alert.alert_size == log.SelfdriveState.AlertSize.small
  assert alert.priority == Priority.LOWEST
  assert alert.alert_text_1 == "Getting Ready"
  assert alert.duration <= int(0.2 / DT_CTRL)
  assert set(EVENTS[EN.commaPreparing]) == {ET.PERMANENT}
