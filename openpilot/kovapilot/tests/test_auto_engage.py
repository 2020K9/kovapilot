from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from opendbc.car.structs import car

from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges.auto_engage_runtime import AutoEngageRuntime
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.engagement.pedal_resume import DRIVE_AUTO_START_WAIT_NS
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine


class Inputs(dict):
  pass


DRIVE_WAIT_STEPS = DRIVE_AUTO_START_WAIT_NS // 100_000_000  # KOVA kova_drive20s_1207: 20 s of 0.1 s steps


def _runtime(monkeypatch, tmp_path, *, requested=True, stock=False):
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  cp = car.CarParams.new_message(pcmCruise=stock, openpilotLongitudinalControl=not stock,
                                safetyConfigs=[{"safetyModel": "hyundai", "safetyParam": 1}])
  params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: int(requested)},
  })
  sm = Inputs(
    deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
    pandaStates=[log.PandaState.new_message(safetyModel="hyundai", safetyParam=1, controlsAllowed=True)],
    driverMonitoringState=log.DriverMonitoringState.new_message(),
    kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
    longitudinalPlan=log.LongitudinalPlan.new_message(),
    carControl=car.CarControl.new_message(),
    modelV2=log.ModelDataV2.new_message(),
  )
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  sd = SelfdriveStep(monkeypatch, cp, params, sm)
  return sd


class SelfdriveStep:
  def __init__(self, monkeypatch, cp, params, sm):
    self.now_ns = 1_100_000_000
    self.cs = car.CarState.new_message(canValid=True, gearShifter="park", standstill=True, cruiseState={"available": True})
    self.sd = object.__new__(selfdrived.SelfdriveD)
    self.sd.CP, self.sd.sm = cp, sm
    self.sd.params = params
    self.sd.auto_engage = AutoEngageRuntime(cp, params)
    self.sd.always_lateral = None
    self.sd.initialized = True
    self.sd.enabled = self.sd.active = False
    self.sd.state_machine = StateMachine()
    self.sd.data_sample = lambda: self.cs
    self.sd.update_events = Mock()
    self.sd.update_alerts = Mock()
    self.sd.publish_selfdriveState = Mock()
    monkeypatch.setattr(selfdrived.time, "monotonic_ns", lambda: self.now_ns)

  def step(self, event=None):
    self.now_ns += 100_000_000
    self.sd.events = Events()
    if event is not None:
      self.sd.events.add(event)
    self.sd.sm.logMonoTime.update(dict.fromkeys(self.sd.sm, self.now_ns))
    self.sd.step()
    return self.sd.enabled

  def wait_in_drive(self):
    # KOVA kova_drive20s_1207: the 20 s wait in Drive before a pedal start (janpoo 12/07 19:13 A, 19:33 1 = A)
    for _ in range(DRIVE_WAIT_STEPS):
      self.step()

  def depart(self, *, speed=15.0, press=True):
    # The automatic start is made at the accelerator press (janpoo 11/27 22:28): Park, Drive with the entry
    # conditions stable for 1 s, then the next step() is the press.
    assert not self.step()
    self.cs.gearShifter = "drive"
    self.cs.standstill = False
    self.cs.vEgo = speed
    self.wait_in_drive()
    for _ in range(11):
      assert not self.step()
    self.cs.gasPressed = press


def test_production_state_machine_starts_once_then_observes_axis_pause(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart()
  assert runtime.step()
  runtime.cs.gasPressed = False
  controls = runtime.sd.sm["carControl"]
  controls.latActive = True
  assert runtime.step()
  status = auto_engage_settings.read_auto_engage_status()
  assert (status["lateral"], status["longitudinal"]) == ("active", "paused")
  controls.longActive = True
  assert runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "active"
  assert not runtime.step(log.OnroadEvent.EventName.buttonCancel)
  for _ in range(14):
    assert not runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "manualRequired"


def test_denied_authority_never_requests_enable(monkeypatch, tmp_path):
  # KOVA 11/27 23:12: the 40 km/h floor is gone (test_launch_engage.py); was: 8 m/s never started, then denied authority
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.sd.sm["pandaStates"][0].controlsAllowed = False
  runtime.depart(speed=8.0)
  for _ in range(15):
    assert not runtime.step()
  runtime.cs.vEgo = 15.0
  for _ in range(15):
    assert not runtime.step()


@pytest.mark.parametrize("disengage_event", [
  log.OnroadEvent.EventName.pedalPressed,
  log.OnroadEvent.EventName.canBusMissing,
])
def test_brake_and_can_disconnect_require_manual_reengagement(monkeypatch, tmp_path, disengage_event):
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart()
  assert runtime.step()
  runtime.cs.gasPressed = False

  # Supply the event normally generated by selfdrived's input processing.
  runtime.cs.brakePressed = disengage_event == log.OnroadEvent.EventName.pedalPressed
  runtime.cs.canValid = disengage_event != log.OnroadEvent.EventName.canBusMissing
  assert not runtime.step(disengage_event)
  assert not runtime.sd.active
  assert auto_engage_settings.read_auto_engage_status()["lateral"] == "manualRequired"

  runtime.cs.brakePressed = False
  runtime.cs.canValid = True
  runtime.cs.gasPressed = True
  assert not runtime.step()
  runtime.cs.gasPressed = False
  for _ in range(15):
    assert not runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "manualRequired"
  assert runtime.step(log.OnroadEvent.EventName.buttonEnable)


def test_fault_and_same_session_restart_require_manual_enable(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart()
  assert not runtime.step(log.OnroadEvent.EventName.relayMalfunction)
  for _ in range(15):
    assert not runtime.step()
  runtime.sd.auto_engage = AutoEngageRuntime(runtime.sd.CP, runtime.sd.params)
  runtime.cs.gearShifter = "park"
  runtime.cs.standstill = True
  runtime.cs.vEgo = 0.0
  runtime.depart()
  for _ in range(15):
    assert not runtime.step()
  assert runtime.step(log.OnroadEvent.EventName.buttonEnable)


def test_disabled_preference_and_stock_acc_preserve_existing_entry(monkeypatch, tmp_path):
  for requested, stock in ((False, False), (True, True)):
    runtime = _runtime(monkeypatch, tmp_path, requested=requested, stock=stock)
    runtime.depart()
    for _ in range(15):
      assert not runtime.step()
    assert runtime.step(log.OnroadEvent.EventName.buttonEnable)


def _panda_starting(runtime):
  # pandad sets the panda safety some seconds after card; its rx checks are invalid at first (7b4 11/30)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.safetyModel, panda.safetyParam, panda.controlsAllowed = "elm327", 1, False


def test_start_up_mismatch_in_drive_does_not_lock_the_departure(monkeypatch, tmp_path):
  # 7b4 11/30 (Ioniq 9): Drive 2.85 s and the accelerator at 3.86 s after ignition, panda safety 8.45 s, rx checks
  # valid 9.36 s; the controlsMismatch meanwhile locked the start and pedal resume engaged only at 28.86 s.
  # 시동 직후 판다 안전 켜지는 동안의 controlsMismatch로 첫 출발이 잠기지 않음.
  runtime = _runtime(monkeypatch, tmp_path)
  _panda_starting(runtime)
  runtime.sd.initialized = False
  runtime.depart(speed=2.0)
  assert not runtime.step(log.OnroadEvent.EventName.selfdriveInitializing)  # the press before the system is up
  runtime.cs.gasPressed = False
  runtime.sd.initialized = True
  panda = runtime.sd.sm["pandaStates"][0]
  panda.safetyModel, panda.safetyParam, panda.safetyRxChecksInvalid = "hyundai", 1, True
  for _ in range(9):
    assert not runtime.step(log.OnroadEvent.EventName.controlsMismatch)
  panda.safetyRxChecksInvalid = False
  panda.controlsAllowed = True
  for _ in range(11):
    assert not runtime.step()
  runtime.cs.gasPressed = True
  assert runtime.step()


def test_mismatch_after_panda_ready_still_locks_the_departure(monkeypatch, tmp_path):
  # once panda ran this safety with valid rx checks, a mismatch in Drive is a fault and locks as before
  # 판다가 한 번 준비된 뒤의 controlsMismatch는 고장이라 그대로 잠김.
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart()
  runtime.cs.gasPressed = False
  panda = runtime.sd.sm["pandaStates"][0]
  panda.safetyRxChecksInvalid = True
  assert not runtime.step(log.OnroadEvent.EventName.controlsMismatch)
  panda.safetyRxChecksInvalid = False
  for _ in range(11):
    assert not runtime.step()
  runtime.cs.gasPressed = True
  for _ in range(15):
    assert not runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "manualRequired"
