"""kova_cancel5sfix_1204 (janpoo 2026-12-04 15:41): where the 5 s cancel hold in Park acts. selfdrived saves the other
dashcam mode and requests the onroad cycle (update_dashcam_hold, also while in the dashcam mode), card makes the CarParams
passive with it (panda noOutput), and the Params key stays until the driver turns it off: no clear of the manager start,
ignition or onroad/offroad transition removes it. The openpilot switch (OpenpilotEnabledToggle) is never written.

KOVA: 붙인 곳 시험 — selfdrived 저장·다시 띄움(차례·한 번만·막지 않는 쓰기), card passive·noOutput, 시동·재부팅·onroad/offroad
지우기에도 남음, 'openpilot 켜기'는 어느 경우에도 안 바뀜, 키 꺼짐이면 card·selfdrived 그대로.
"""
import gc
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR
from opendbc.car.structs import CarParams, car
from openpilot.cereal import log, messaging
from openpilot.kovapilot.addon import card as kova_card  # kova_up10_1215 3부: card's KOVA part moved there
from openpilot.common.params import ParamKeyFlag, ParamKeyType, Params
from openpilot.common.prefix import OpenpilotPrefix
import openpilot.system.manager.manager as manager
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.engagement.park_cancel_hold import DASHCAM_MODE_PARAM, ParkCancelHold
from openpilot.selfdrive.car import card
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import Events

OP = Path(__file__).resolve().parents[2]
EventName = log.OnroadEvent.EventName
TOGGLE = "OpenpilotEnabledToggle"
CYCLE = "OnroadCycleRequested"
PRESS = (("cancel", True),)
RELEASE = (("cancel", False),)


# ***** selfdrived *****

class RecordingParams:
  """selfdrived's Params as update_dashcam_hold uses it: the writes in order, and any read."""

  def __init__(self):
    self.writes = []
    self.reads = []

  def put_bool(self, key, value, block=False):
    self.writes.append((key, value, block))

  def get_bool(self, key, block=False):
    self.reads.append(key)
    return False

  def get(self, key, *args, **kwargs):
    self.reads.append(key)
    return None


class StepSM(dict):
  """What update_events reads from SubMaster before the dashcam mode return, and carControl for the hold."""

  def __init__(self):
    super().__init__(controlsState=log.ControlsState.new_message().as_reader(),
                     deviceState=log.DeviceState.new_message().as_reader(),
                     modelV2=log.ModelDataV2.new_message().as_reader(),
                     carControl=car.CarControl.new_message().as_reader())
    self.recv_frame = {"lateralManeuverPlan": 0, "alertDebug": 0}
    self.seen = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.updated = {"carControl": False, "userBookmark": False}
    self.logMonoTime = {"carControl": 0}


def selfdrived_step(monkeypatch, *, passive=False, dashcam_mode=False, brand="hyundai", params=None):
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP = car.CarParams.new_message(brand=brand, passive=passive).as_reader()
  sd.sm = StepSM()
  sd.params = RecordingParams() if params is None else params
  sd.events = Events()
  sd.enabled = False
  sd.initialized = True
  sd.startup_event = None
  sd.big_model_loading = sd.big_model_active = sd.big_model_failed = False
  sd.big_model_ready_t = 0.
  sd.chestnut_loading, sd.chestnut_active = False, None
  sd.dashcam_mode = dashcam_mode
  sd.dashcam_mode_saved = False
  sd.dashcam_hold = ParkCancelHold()
  sd.clock = 0.0
  monkeypatch.setattr(selfdrived.time, "monotonic", lambda: sd.clock)
  return sd


def car_state(buttons=(), **fields):
  values = {"gearShifter": "park", "standstill": True, "vEgo": 0.0, "canValid": True}
  values.update(fields)
  state = car.CarState.new_message(**values)
  state.buttonEvents = [car.CarState.ButtonEvent.new_message(type=kind, pressed=pressed) for kind, pressed in buttons]
  return state.as_reader()


def drive(sd, end, events, start=0.0, fields=None, cancel_requests=(), step=None):
  """carState every 10 ms as selfdrived gets it, through update_dashcam_hold (or step, e.g. update_events).
  Returns the times of the steps that saved."""
  events = {round(t, 2): b for t, b in events.items()}
  step = step or sd.update_dashcam_hold
  written = []
  for i in range(int(round((end - start) / 0.01)) + 1):
    t = round(start + i * 0.01, 2)
    sd.clock = t + 0.005
    sd.car_state_mono = int(round(t * 1e9))
    request = any(abs(t - r) < 1e-6 for r in cancel_requests)
    sd.sm.updated["carControl"] = True
    sd.sm.logMonoTime["carControl"] = int(round(t * 1e9))
    sd.sm["carControl"] = car.CarControl.new_message(cruiseControl={"cancel": request}).as_reader()
    before = (len(getattr(sd.params, "writes", ())), sd.dashcam_mode_saved)
    step(car_state(events.get(t, ()), **((fields(t) if callable(fields) else fields) or {})))
    if (len(getattr(sd.params, "writes", ())), sd.dashcam_mode_saved) != before:
      written.append(t)
  return written


def test_the_hold_saves_the_dashcam_mode_then_requests_the_cycle(monkeypatch):
  sd = selfdrived_step(monkeypatch)
  assert drive(sd, 10.0, {4.0: PRESS}) == [9.0]
  # non-blocking (the 100 Hz loop goes on), the key first: the one write thread keeps this order on disk
  assert sd.params.writes == [(DASHCAM_MODE_PARAM, True, False), (CYCLE, True, False)]
  assert sd.params.reads == []  # nothing read in the loop
  assert sd.events.names == []  # no new event: the existing dashcam alerts come with the new start


def test_the_same_hold_in_the_dashcam_mode_turns_it_off(monkeypatch):
  # update_events returns early in the dashcam mode (passive): the hold is before that return
  sd = selfdrived_step(monkeypatch, passive=True, dashcam_mode=True)
  assert drive(sd, 10.0, {4.0: PRESS}, step=sd.update_events) == [9.0]
  assert sd.params.writes == [(DASHCAM_MODE_PARAM, False, False), (CYCLE, True, False)]
  assert sd.events.names == []


def test_a_dashcam_for_another_reason_is_left_alone(monkeypatch):
  # the openpilot switch off, a dashcam only car or no controller, with the key off: no write, no cycle
  sd = selfdrived_step(monkeypatch, passive=True, dashcam_mode=False)
  assert drive(sd, 20.0, {4.0: PRESS, 10.0: RELEASE, 14.0: PRESS}, step=sd.update_events) == []
  assert sd.params.writes == []


def test_once_per_start_and_a_press_held_over_the_restart_does_not_count(monkeypatch):
  sd = selfdrived_step(monkeypatch)
  assert drive(sd, 25.0, {4.0: PRESS, 10.0: RELEASE, 14.0: PRESS}) == [9.0]  # 19.0 again: the cycle is on its way
  assert len(sd.params.writes) == 2
  # the new start (dashcam mode on): card reports the still held button as a new press at once
  new = selfdrived_step(monkeypatch, passive=True, dashcam_mode=True)
  assert drive(new, 14.99, {0.0: PRESS}, step=new.update_events) == []
  assert drive(new, 25.0, {15.0: RELEASE, 19.0: PRESS}, start=15.0, step=new.update_events) == [24.0]  # a new press
  assert new.params.writes == [(DASHCAM_MODE_PARAM, False, False), (CYCLE, True, False)]


@pytest.mark.parametrize("fields", [
  {"gearShifter": "drive"},
  {"gearShifter": "drive", "brakeHoldActive": True},  # stopped in D with brake hold
  {"gearShifter": "neutral"},
  {"gearShifter": "reverse"},
  {"gearShifter": "drive", "standstill": False, "vEgo": 10.0},
  {"standstill": False, "vEgo": 0.3},
  {"cruiseState": {"enabled": True}},
  {"canValid": False},
])
def test_not_outside_park_or_with_cruise_or_bad_can(monkeypatch, fields):
  sd = selfdrived_step(monkeypatch)
  assert drive(sd, 15.0, {4.0: PRESS}, fields=fields) == []


@pytest.mark.parametrize("brand", ["gm", "honda", "toyota", "tesla", "mock"])
def test_hyundai_kia_genesis_only(monkeypatch, brand):
  """Every brand (12/11 14:33:09, was Hyundai/Kia/Genesis only) saves like Hyundai. 모든 브랜드(12/11, 전에는 현대·기아·제네시스만)."""
  sd = selfdrived_step(monkeypatch, brand=brand)
  # KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 '모든 차량'): every brand saves like Hyundai (모든 브랜드 = 현대처럼 저장)
  assert drive(sd, 15.0, {4.0: PRESS}) == [9.0]


def test_not_while_comma_is_engaged(monkeypatch):
  sd = selfdrived_step(monkeypatch)
  sd.enabled = True
  assert drive(sd, 15.0, {4.0: PRESS}) == []


def test_a_cancel_comma_sent_is_not_the_driver(monkeypatch):
  sd = selfdrived_step(monkeypatch)
  assert drive(sd, 15.0, {4.0: PRESS}, cancel_requests=(3.95,)) == []


def test_short_presses_change_nothing_in_the_step(monkeypatch):
  # without a 5 s hold the step is as before: no write, no event, the carState untouched (car events, automatic
  # engagement, pedal resume and driver monitoring get the same inputs)
  sd = selfdrived_step(monkeypatch)
  events = {4.0: PRESS, 6.0: RELEASE, 10.0: PRESS, 10.2: RELEASE, 11.0: PRESS, 11.2: RELEASE, 12.0: PRESS, 16.9: RELEASE}
  seen = []

  def step(cs):
    raw = cs.as_builder().to_bytes()
    sd.update_dashcam_hold(cs)
    seen.append(cs.as_builder().to_bytes() == raw)

  assert drive(sd, 20.0, events, step=step) == []
  assert sd.params.writes == [] and sd.events.names == [] and all(seen)


def test_replay_and_simulation_have_no_hold():
  src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text() + (OP / "kovapilot/addon/selfdrived.py").read_text()  # kova_up10_1215 3부
  assert "self.dashcam_hold = None if REPLAY or SIMULATION else ParkCancelHold()" in src
  init = src[src.index("  def __init__(self, CP=None):"):src.index("  def update_events(self, CS):")]
  init += src[src.index("  def _kova_init(self)"):src.index("  def _kova_dm_disabled(self)")]  # kova_up10_1215 3부: + its addon start part
  assert "self.dashcam_mode = self.params.get_bool(DASHCAM_MODE_PARAM)" in init  # read once at the start, like card
  events = src[src.index("  def update_events(self, CS):"):src.index("  def update_dashcam_hold(self, CS)")]
  assert events.index("self.update_dashcam_hold(CS)") < events.index("if self.CP.passive:\n      return")


# ***** card, Params and the manager *****

def ioniq9_interface():
  fingerprint = gen_empty_fingerprint()
  can = CanBus(None, fingerprint)
  for requirement in (*CANFD_ANGLE_STEERING_PROFILE.required_messages, *CANFD_ANGLE_LONGITUDINAL_PROFILE.required_messages):
    fingerprint[getattr(can, requirement.role.value)][requirement.address] = requirement.dlc
  car_fw = [CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0])
            for (ecu, address, _), versions in FW_VERSIONS[CAR.HYUNDAI_IONIQ_9].items()]
  return CarInterface(CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), fingerprint, car_fw, True, False, False))


@pytest.fixture
def device(monkeypatch):
  """A comma of its own (Params prefix), card without sockets, and the manager start (PREPAREONLY: the clears only)."""
  monkeypatch.setattr(manager, "save_bootlog", lambda: None)
  monkeypatch.setenv("PREPAREONLY", "1")
  monkeypatch.setattr(messaging, "sub_sock", lambda *args, **kwargs: None)
  monkeypatch.setattr(messaging, "SubMaster", lambda *args, **kwargs: SimpleNamespace())
  monkeypatch.setattr(messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(sock={"sendcan": None}))
  monkeypatch.setattr(kova_card, "publish_applied_cruise_sync", lambda enabled: None)
  with OpenpilotPrefix():
    manager.main()
    yield Params()


def new_start():
  """card at the start of a vehicle session (the car interface given: no fingerprinting)."""
  started = card.Car(CI=ioniq9_interface(), RI=None)
  CP = started.CP
  result = {"passive": bool(CP.passive), "safetyModels": [str(c.safetyModel) for c in CP.safetyConfigs],
            "safetyParams": [int(c.safetyParam) for c in CP.safetyConfigs],
            "alternativeExperience": int(CP.alternativeExperience)}
  del started, CP
  kova_params_cache._shared = None  # the readers' shared cache keeps the last Params handle (card's)
  gc.collect()  # card's Params handle ends here, so its non-blocking writes are on disk before the next start
  return result


def ignition_cycle(params):
  """The clears of manager_thread at ignition on and the onroad and offroad transitions."""
  params.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)
  params.clear_all(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION)
  params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)


def hold_in(monkeypatch, start, params):
  """selfdrived of that start with the real Params, cancel held 5 s in Park; the writes are on disk afterwards."""
  sd = selfdrived_step(monkeypatch, passive=start["passive"], dashcam_mode=Params().get_bool(DASHCAM_MODE_PARAM), params=Params())
  written = drive(sd, 10.0, {4.0: PRESS})
  sd.params = None  # its Params handle ends: the write thread has finished (Params::~Params waits)
  return written


def test_the_key_is_persistent_like_the_three_cancel_driver_monitoring_key(device):
  header = (OP / "common/params_keys.h").read_text()
  assert '{"KovaDashcamMode", {PERSISTENT, BOOL}},' in header
  assert '{"DriverMonitoringSessionDisabled", {PERSISTENT, BOOL}},' in header
  assert '{"OpenpilotEnabledToggle", {PERSISTENT, BOOL, "1"}},' in header
  assert device.get_type(DASHCAM_MODE_PARAM) == ParamKeyType.BOOL
  assert device.get_default_value(DASHCAM_MODE_PARAM) is None and not device.get_bool(DASHCAM_MODE_PARAM)
  device.put_bool(DASHCAM_MODE_PARAM, True, block=True)
  for flag in ParamKeyFlag:
    if flag not in (ParamKeyFlag.ALL, ParamKeyFlag.PERSISTENT):
      device.clear_all(flag)  # also DEVELOPMENT_ONLY, cleared on release builds
      assert device.get_bool(DASHCAM_MODE_PARAM), flag


def test_dashcam_mode_stays_over_restarts_ignition_and_drives_until_the_driver_turns_it_off(monkeypatch, device):
  normal = new_start()
  assert normal == {"passive": False, "safetyModels": ["hyundaiCanfd"], "safetyParams": normal["safetyParams"],
                    "alternativeExperience": normal["alternativeExperience"]}
  assert hold_in(monkeypatch, normal, device) == [9.0]
  assert Params().get_bool(DASHCAM_MODE_PARAM) and Params().get_bool(CYCLE)
  Params().put_bool(CYCLE, False, block=True)  # hardwared takes the request

  for cycle in range(3):
    dashcam = new_start()  # the onroad cycle, and every later start
    assert dashcam["passive"] and dashcam["safetyModels"] == ["noOutput"], cycle
    manager.main()  # reboot / openpilot restart: manager_init clears
    ignition_cycle(Params())
    assert Params().get_bool(DASHCAM_MODE_PARAM), cycle
  assert new_start()["passive"]

  # the same hold in Park while in the dashcam mode
  assert hold_in(monkeypatch, new_start(), device) == [9.0]
  assert not Params().get_bool(DASHCAM_MODE_PARAM) and Params().get_bool(CYCLE)
  assert new_start() == normal  # back to normal (the openpilot switch is on)
  assert Params().get_bool(TOGGLE)  # never written


def test_key_off_or_never_written_is_the_start_as_before(device):
  absent = new_start()
  device.put_bool(DASHCAM_MODE_PARAM, False, block=True)
  assert new_start() == absent
  assert not absent["passive"]


def test_openpilot_switch_off_with_the_key_off_the_hold_does_nothing(monkeypatch, device):
  device.put_bool(TOGGLE, False, block=True)
  start = new_start()
  assert start["passive"] and start["safetyModels"] == ["noOutput"]  # the dashcam mode of the switch, as before
  assert hold_in(monkeypatch, start, device) == []
  assert Params().get(DASHCAM_MODE_PARAM) is None and not Params().get_bool(CYCLE)
  assert not Params().get_bool(TOGGLE)
  # turning the switch back on is enough: nothing else was saved
  device.put_bool(TOGGLE, True, block=True)
  assert not new_start()["passive"]


def test_key_on_with_the_switch_off_the_hold_turns_only_the_key_off(monkeypatch, device):
  device.put_bool(TOGGLE, False, block=True)
  device.put_bool(DASHCAM_MODE_PARAM, True, block=True)
  start = new_start()
  assert start["passive"]
  assert hold_in(monkeypatch, start, device) == [9.0]
  assert not Params().get_bool(DASHCAM_MODE_PARAM) and Params().get_bool(CYCLE)
  assert not Params().get_bool(TOGGLE)  # the switch as it was
  assert new_start()["passive"]  # still a dashcam: the switch is off
  device.put_bool(TOGGLE, True, block=True)
  assert not new_start()["passive"]


def test_the_openpilot_switch_does_not_clear_the_dashcam_mode(device):
  device.put_bool(DASHCAM_MODE_PARAM, True, block=True)
  for value in (False, True):
    device.put_bool(TOGGLE, value, block=True)
    assert new_start()["passive"]
    assert device.get_bool(DASHCAM_MODE_PARAM)
