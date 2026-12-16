"""kova_drive20s_1207 (janpoo 2026-12-07 19:13 'A를 적용하는게 좋겠어', 19:08 '주차장에서 주차할 때 너무 일찍 크루즈가
켜져서 좀 불편'): like carrot (selfdrive/car/cruise.py autoCruiseControl_cancel_timer, 2c380c9be), nothing starts by itself
in the first 20 s in Drive. Any gear other than Drive (also from the start) fills the 20 s again; the first start and pedal
resume (accelerator press, release, brake release, soft hold) wait alike; the end of the wait is no start moment, the next
pedal moment after it starts; the driver's SET/RES are not held back; standing in Drive is not affected. It replaces janpoo
11/30 09:01 (only the end of "Getting Ready" was waited for).
KOVA: D 넣고 20초 동안 페달로 자동 켜짐 없음(R·N·P 거치면 다시 20초), 20초 뒤 다음 페달부터, 버튼은 그대로 — 12/07 19:13 A.
"""
from types import SimpleNamespace

from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.engagement.auto_engage import AutoEngage, AutoEngageInputs
from openpilot.kovapilot.engagement.pedal_resume import DRIVE_AUTO_START_WAIT_NS, DriveStartWait
from openpilot.kovapilot.tests.test_auto_engage import Inputs, SelfdriveStep
from openpilot.kovapilot.tests.test_pedal_resume import Driver, _cp

FRAME_NS = 10_000_000
STEP_NS = 100_000_000  # SelfdriveStep.step
WAIT_STEPS = DRIVE_AUTO_START_WAIT_NS // STEP_NS


# ***** the timer *****

def test_the_wait_is_carrot_cancel_timer_20_s():
  # carrot: autoCruiseControl_cancel_timer = 20 * 100 frames of DT_CTRL 0.01 s
  assert DRIVE_AUTO_START_WAIT_NS == 20 * 100 * FRAME_NS == 20_000_000_000


def test_full_until_20_s_in_drive_and_full_again_out_of_drive():
  wait = DriveStartWait()
  assert wait.update(in_drive=False, now_ns=0)                     # Park (or the start): full
  assert wait.update(in_drive=True, now_ns=1_000_000_000)          # into Drive at 1 s
  assert wait.update(in_drive=True, now_ns=20_990_000_000)         # 19.99 s in Drive
  assert not wait.update(in_drive=True, now_ns=21_000_000_000)     # 20 s in Drive: over
  assert not wait.update(in_drive=True, now_ns=600_000_000_000)    # standing or driving in Drive: stays over
  for gear_out in range(3):                                        # R, N or unknown for one frame each time
    t = 700_000_000_000 + gear_out * 100_000_000_000
    assert wait.update(in_drive=False, now_ns=t)
    assert wait.update(in_drive=True, now_ns=t + FRAME_NS)
    assert wait.update(in_drive=True, now_ns=t + FRAME_NS + DRIVE_AUTO_START_WAIT_NS - FRAME_NS)
    assert not wait.update(in_drive=True, now_ns=t + FRAME_NS + DRIVE_AUTO_START_WAIT_NS)


def test_from_the_start_in_drive_it_is_full():
  # ignition already in Drive (or a restarted selfdrived): 20 s from the first Drive seen
  wait = DriveStartWait()
  assert wait.update(in_drive=True, now_ns=5_000_000_000)
  assert wait.update(in_drive=True, now_ns=24_990_000_000)
  assert not wait.update(in_drive=True, now_ns=25_000_000_000)


# ***** pedal resume *****

def test_pedal_resume_no_start_in_the_wait_then_the_next_pedal():
  driver = Driver(drive_wait=True)
  assert not driver.brake_tap()
  assert not driver.gas_press()
  assert not driver.gas_release(frames=20)
  assert not driver.gas_release(frames=60)    # held longer than 0.4 s, released in the wait
  driver.values["drive_wait"] = False
  assert not any(driver.hold(50))             # the end of the wait starts nothing
  assert driver.brake_tap()
  driver = Driver(drive_wait=True)
  driver.values["drive_wait"] = False
  assert driver.gas_press()


def test_pedal_resume_accelerator_held_over_the_end_starts_at_the_release():
  driver = Driver(drive_wait=True)
  assert not driver.gas_press()
  assert not any(driver.hold(30, gas_pressed=True))
  driver.values["drive_wait"] = False
  assert not any(driver.hold(100, gas_pressed=True))   # no start at the end of the wait while held
  assert driver.step()                                  # its release starts


def test_soft_hold_counts_only_after_the_wait():
  standing = {"v_ego": 0.0, "v_ego_cluster": 0.0}
  driver = Driver(**standing, drive_wait=True)
  assert not any(driver.hold(200, brake_pressed=True))
  assert not driver.step()                    # released in the wait: no soft hold
  assert not any(driver.hold(100, brake_pressed=True))
  driver.values["drive_wait"] = False
  assert not any(driver.hold(30, brake_pressed=True))   # 0.3 s held after the wait (carrot soft_hold_available)
  assert not driver.step()                    # no soft hold yet, no close lead: no start
  assert not any(driver.hold(70, brake_pressed=True))   # 0.7 s, all after the wait
  assert driver.step()                        # soft hold


def test_comma_ready_and_the_drive_wait_both_needed():
  for comma_ready, drive_wait, expected in ((False, False, False), (True, True, False), (False, True, False),
                                            (True, False, True)):
    driver = Driver(comma_ready=comma_ready, drive_wait=drive_wait)
    assert driver.brake_tap() == expected
    driver = Driver(comma_ready=comma_ready, drive_wait=drive_wait)
    assert driver.gas_press() == expected


# ***** the first start *****

class First:
  def __init__(self):
    self.policy = AutoEngage(seen_session=False)
    self.now = 0
    self.values = {"parked": True, "stopped_off_drive": True, "driving": False, "ready": True, "entry_ok": True,
                   "authority": True, "gas_pressed": False, "manual_engage": False, "hard_stop": False, "enabled": False}
    for _ in range(150):  # 1.5 s standing in Park: Park seen, the system stable
      assert not self.step()
    self.values.update(parked=False, stopped_off_drive=False, driving=True, drive_wait=True)

  def step(self, **kwargs):
    self.now += FRAME_NS
    return self.policy.request(AutoEngageInputs(now_ns=self.now, **{**self.values, **kwargs}))

  def hold(self, frames, **kwargs):
    return [self.step(**kwargs) for _ in range(frames)]


def test_first_start_not_in_the_wait_and_not_used_up():
  first = First()
  assert not first.step()
  assert not any(first.hold(50, gas_pressed=True))    # press and hold in the wait
  assert not first.step()                              # release in the wait
  assert not first.policy.used and not first.policy.locked
  assert first.policy.statuses(enabled=False, lateral_active=False, longitudinal_active=False) == ("waiting", "waiting")
  first.values["drive_wait"] = False
  assert not any(first.hold(50))                       # the end of the wait starts nothing
  assert first.step(gas_pressed=True)                  # the next press starts
  assert first.policy.used


def test_first_start_press_held_over_the_end_starts_at_the_release():
  first = First()
  assert not any(first.hold(80, gas_pressed=True))
  first.values["drive_wait"] = False
  assert not any(first.hold(200, gas_pressed=True))    # held 2 s after the wait: no start
  assert first.step()                                  # the release starts


def test_first_start_ready_while_held_after_the_wait_does_not_start_a_press_of_the_wait():
  # a press made in the wait while the system is not ready (start-up) does not start when it becomes ready still held
  first = First()
  first.values["ready"] = False
  assert not any(first.hold(50, gas_pressed=True))
  first.values.update(drive_wait=False, ready=True)
  assert not any(first.hold(200, gas_pressed=True))
  assert first.step()                                  # its release (system stable 2 s) starts


def test_first_start_without_the_wait_as_before():
  first = First()
  first.values["drive_wait"] = False
  assert first.step(gas_pressed=True)


# ***** selfdrived (runtime) *****

def _runtime_in_park(monkeypatch, tmp_path):
  # Hyundai CAN FD with openpilot longitudinal and the pedal resume flag, the automatic cruise on, standing in Park
  tmp_path.mkdir(parents=True, exist_ok=True)
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  alt = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME
  cp = _cp(alternativeExperience=alt)
  params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: 1},
  })
  sm = Inputs(
    deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
    pandaStates=[log.PandaState.new_message(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=True,
                                            alternativeExperience=alt)],
    driverMonitoringState=log.DriverMonitoringState.new_message(),
    kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
    longitudinalPlan=log.LongitudinalPlan.new_message(),
    carControl=car.CarControl.new_message(),
    modelV2=log.ModelDataV2.new_message(),
    radarState=log.RadarState.new_message(),
  )
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  runtime = SelfdriveStep(monkeypatch, cp, params, sm)
  runtime.sd.disengage_on_accelerator = False
  for _ in range(30):  # 3 s in Park after ignition: comma ready, Park seen
    assert not runtime.step()
  return runtime


def _shift(runtime, gear, speed=0.0):
  runtime.cs.gearShifter = gear
  runtime.cs.standstill = speed == 0.0
  runtime.cs.vEgo = runtime.cs.vEgoCluster = speed


def _steps(runtime, count, **fields):
  for name, value in fields.items():
    setattr(runtime.cs, name, value)
  return [runtime.step() for _ in range(count)]


def test_runtime_p_to_d_nothing_in_19_9_s_then_the_next_press(monkeypatch, tmp_path):
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 3.0)
  assert not runtime.step()                                   # 0.0 s in Drive
  assert not any(_steps(runtime, 194))                        # to 19.4 s
  assert not any(_steps(runtime, 4, gasPressed=True))         # press 19.5 s, held
  assert not any(_steps(runtime, 1, gasPressed=False))        # release 19.9 s
  assert not any(_steps(runtime, 5))                          # 20.0-20.4 s: the end of the wait starts nothing
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "waiting"
  assert _steps(runtime, 1, gasPressed=True) == [True]        # 20.5 s: the next press


def test_runtime_press_at_19_9_s_and_the_first_press_after_20_1_s(monkeypatch, tmp_path):
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 3.0)
  assert not runtime.step()
  assert not any(_steps(runtime, WAIT_STEPS - 2))             # to 19.8 s
  assert _steps(runtime, 1, gasPressed=True) == [False]       # press 19.9 s
  runtime = _runtime_in_park(monkeypatch, tmp_path / "second")
  _shift(runtime, "drive", 3.0)
  assert not runtime.step()
  assert not any(_steps(runtime, WAIT_STEPS))                 # to 20.0 s, no pedal
  assert _steps(runtime, 1, gasPressed=True) == [True]        # 20.1 s: the first press starts


def test_runtime_press_held_over_20_s_starts_at_the_release(monkeypatch, tmp_path):
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 3.0)
  assert not runtime.step()
  assert not any(_steps(runtime, 189))                        # to 18.9 s
  assert not any(_steps(runtime, 26, gasPressed=True))        # 19.0-21.5 s held: none at 20.0 s
  assert _steps(runtime, 1, gasPressed=False) == [True]       # 21.6 s release


def test_runtime_brake_release_and_soft_hold_wait_too(monkeypatch, tmp_path):
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 3.0)
  assert not runtime.step()
  assert not any(_steps(runtime, 20, brakePressed=True))
  assert not any(_steps(runtime, 1, brakePressed=False))      # brake release moving at 2.1 s
  _shift(runtime, "drive", 0.0)
  runtime.sd.sm["radarState"].leadOne.present = True
  runtime.sd.sm["radarState"].leadOne.dRel = 8.0
  assert not any(_steps(runtime, 30, brakePressed=True))
  assert not any(_steps(runtime, 1, brakePressed=False))      # standing, lead 8 m (and soft hold) at 5.2 s
  assert not any(_steps(runtime, 160, brakePressed=True))     # standing with the brake to 21.2 s
  assert _steps(runtime, 1, brakePressed=False) == [True]     # 21.3 s: released after the wait, lead 8 m


def test_runtime_reverse_and_neutral_fill_the_wait_again(monkeypatch, tmp_path):
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive")
  assert not any(_steps(runtime, 250))                        # 25 s standing in Drive
  _shift(runtime, "reverse")
  assert not any(_steps(runtime, 30))                         # 3 s in R
  _shift(runtime, "drive")
  assert not runtime.step()
  assert not any(_steps(runtime, 1, gasPressed=True))         # 0.1 s after R to D
  assert not any(_steps(runtime, 1, gasPressed=False))
  assert not any(_steps(runtime, 100))
  assert not any(_steps(runtime, 1, gasPressed=True))         # 10.3 s
  assert not any(_steps(runtime, 1, gasPressed=False))
  assert not any(_steps(runtime, WAIT_STEPS - 104))           # to 20.0 s
  assert _steps(runtime, 1, gasPressed=True) == [True]
  # moving, N for one step: 20 s again
  runtime = _runtime_in_park(monkeypatch, tmp_path / "neutral")
  _shift(runtime, "drive", 10.0)
  assert not any(_steps(runtime, 250))
  _shift(runtime, "neutral", 10.0)
  assert not runtime.step()
  _shift(runtime, "drive", 10.0)
  assert not runtime.step()
  assert not any(_steps(runtime, 10))
  assert not any(_steps(runtime, 1, gasPressed=True))         # 1.1 s after N to D
  assert not any(_steps(runtime, 1, gasPressed=False))
  assert not any(_steps(runtime, WAIT_STEPS - 12))
  assert _steps(runtime, 1, gasPressed=True) == [True]


def test_runtime_standing_in_drive_is_not_affected(monkeypatch, tmp_path):
  # traffic lights, queues: Drive kept, the timer stays over
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 10.0)
  assert not any(_steps(runtime, 250))
  assert _steps(runtime, 1, gasPressed=True) == [True]        # the first start
  runtime.cs.gasPressed = False
  assert runtime.step()
  runtime.cs.brakePressed = True
  assert not runtime.step(log.OnroadEvent.EventName.pedalPressed)
  _shift(runtime, "drive", 0.0)
  assert not any(_steps(runtime, 300, brakePressed=True))     # stands 30 s with the brake in Drive
  assert _steps(runtime, 1, brakePressed=False) == [True]     # soft hold at the release, at once


def test_runtime_driver_set_or_resume_in_the_wait_engages(monkeypatch, tmp_path):
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 5.0)
  assert not any(_steps(runtime, 30))                         # 3 s in Drive
  assert runtime.step(log.OnroadEvent.EventName.buttonEnable)  # the driver's SET/RES release (card buttonEnable)


def test_runtime_ignition_p_to_d_waits_from_the_shift(monkeypatch, tmp_path):
  # right after ignition: 3 s in Park, Drive, a press at 5 s does not start, the first press after 20 s does
  runtime = _runtime_in_park(monkeypatch, tmp_path)
  _shift(runtime, "drive", 0.0)
  assert not runtime.step()
  assert not any(_steps(runtime, 49))
  assert not any(_steps(runtime, 1, gasPressed=True))         # 5.0 s
  assert not any(_steps(runtime, 1, gasPressed=False))
  assert not any(_steps(runtime, WAIT_STEPS - 51))
  assert _steps(runtime, 1, gasPressed=True) == [True]
