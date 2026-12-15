"""KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 'dm 을 끄는 동작. dashcam mode로 바뀌는 동작은 모든 차량에서 되야해.'): the cancel
held 5 s in Park (dashcam mode, engagement/park_cancel_hold.py as selfdrived runs it) and the parked three-cancel driver monitoring gesture
(engagement/dm_session_disable.py as dmonitoringd runs it) on every brand. The brands come from opendbc (car_helpers interface_names and
the CarParams.brand each interface sets), not from a hand list. Every brand gets the same carStates (Park, standstill, comma not engaged,
cruise off, cancel button events) and the Hyundai results: 5 s saves KovaDashcamMode and requests the onroad cycle once, 5 s in the
dashcam mode turns it off, three presses within 3 s turn monitoring off and three more back on, 4.9 s, D, moving, cruise on and comma
engaged do nothing, and the hold right after the three presses does nothing. The real opendbc carstates of GM, Honda and Volkswagen
(DBC packer -> CAN -> CarInterface.update -> buttonEvents) give the same results. A brand whose carstate reports no cancel press gets no
cancel button events from the car, so neither runs there until opendbc reports one.
KOVA kova_tesladashcamimpl_1211: 모든 브랜드(opendbc 목록) — 같은 carState 로 대시캠 5초 켬·끔, DM 3번 끔·켬, 4.9초·D·움직임·크루즈·콤마
켜짐 = 0, DM 3번 뒤 바로 5초 = 0, 현대와 같은 결과 · GM·혼다·폭스바겐 진짜 carstate(CAN → buttonEvents) 도 같음."""
import pytest

from opendbc.can import CANDefine, CANPacker
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interface_names, interfaces
from opendbc.car.gm.values import CruiseButtons as GmCruiseButtons
from opendbc.car.honda.values import CruiseButtons as HondaCruiseButtons
from opendbc.car.structs import car
from openpilot.kovapilot.config.driver_monitoring import DRIVER_MONITORING_CONFIG, DriverMonitoringDisableReason
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.engagement.dm_session_disable import DriverMonitoringSessionGesture, SessionDisableContext, toggled_session_disabled
from openpilot.kovapilot.engagement.park_cancel_hold import DASHCAM_MODE_PARAM
from openpilot.kovapilot.tests.test_dashcam_mode_runtime import car_state, selfdrived_step

CYCLE = "OnroadCycleRequested"
ON = [(DASHCAM_MODE_PARAM, True, False), (CYCLE, True, False)]
OFF = [(DASHCAM_MODE_PARAM, False, False), (CYCLE, True, False)]
NONE, SESSION = DriverMonitoringDisableReason.NONE, DriverMonitoringDisableReason.SESSION
PRESS = (("cancel", True),)
RELEASE = (("cancel", False),)
DT = 0.01


def opendbc_brands() -> dict[str, str]:
  """The CarParams.brand of every opendbc interface -> one model of it."""
  brands: dict[str, str] = {}
  for models in interface_names.values():
    brands.setdefault(interfaces[models[0]].get_non_essential_params(models[0]).brand, models[0])
  return brands


BRANDS = opendbc_brands()
# three short presses within 3 s (the parked driver monitoring gesture): press 0.2 s, 0.6 s apart
THREE = {4.0: PRESS, 4.2: RELEASE, 4.6: PRESS, 4.8: RELEASE, 5.2: PRESS, 5.4: RELEASE}


class Drive:
  """One carState stream into selfdrived's update_dashcam_hold (update_events in the dashcam mode, as selfdrived) and into the parked
  three-cancel gesture the way dmonitoringd feeds it (stopped in Park with comma not engaged, selfdrive fresh, no lockout or third
  alert, the toggle saved with toggled_session_disabled)."""

  def __init__(self, monkeypatch, brand, *, passive=False, dashcam_mode=False):
    self.sd = selfdrived_step(monkeypatch, brand=brand, passive=passive, dashcam_mode=dashcam_mode)
    self.step = self.sd.update_events if passive else self.sd.update_dashcam_hold
    self.dm = DriverMonitoringSessionGesture(DRIVER_MONITORING_CONFIG)
    self.reason = NONE
    self.saved: list[float] = []
    self.toggles: list[tuple[float, bool]] = []
    self.t = 0.0

  def feed(self, cs, t):
    sd = self.sd
    sd.clock = t + 0.005
    sd.car_state_mono = int(round(t * 1e9))
    sd.sm.updated["carControl"] = True
    sd.sm.logMonoTime["carControl"] = int(round(t * 1e9))
    sd.sm["carControl"] = car.CarControl.new_message().as_reader()
    before = len(sd.params.writes)
    self.step(cs)
    if len(sd.params.writes) != before:
      self.saved.append(t)
    context = SessionDisableContext(now=t + 0.005, event_time=t, can_valid=cs.canValid, selfdrive_valid=True,
                                    selfdrive_enabled=sd.enabled, parked=stopped_in_park(cs) and not sd.enabled, dm_lockout=False,
                                    dm_alert_three=False, disable_reason=self.reason)
    if self.dm.update(context, [(str(be.type), be.pressed) for be in cs.buttonEvents]):
      disabled = toggled_session_disabled(self.reason)
      self.reason = SESSION if disabled else NONE
      self.toggles.append((t, disabled))

  def run(self, end, events=None, fields=None):
    """synthetic carStates every 10 ms up to end (test_dashcam_mode_runtime car_state); events {time: buttonEvents}"""
    events = {round(t, 2): b for t, b in (events or {}).items()}
    while self.t <= end + 1e-9:
      t = round(self.t, 2)
      self.feed(car_state(events.get(t, ()), **(fields or {})), t)
      self.t = round(self.t + DT, 2)
    return self

  def result(self):
    return self.saved, self.sd.params.writes, self.toggles


def test_the_brands_come_from_opendbc():
  assert len(BRANDS) == len(interface_names) >= 15
  assert {"hyundai", "tesla", "gm", "honda", "volkswagen", "toyota", "ford", "mock"} <= set(BRANDS)


@pytest.mark.parametrize("brand", sorted(BRANDS))
def test_five_seconds_turns_the_dashcam_mode_on(monkeypatch, brand):
  d = Drive(monkeypatch, brand).run(10.0, {4.0: PRESS})
  assert d.result() == ([9.0], ON, [])


@pytest.mark.parametrize("brand", sorted(BRANDS))
def test_five_seconds_in_the_dashcam_mode_turns_it_off(monkeypatch, brand):
  d = Drive(monkeypatch, brand, passive=True, dashcam_mode=True).run(10.0, {4.0: PRESS})
  assert d.result() == ([9.0], OFF, [])


@pytest.mark.parametrize("brand", sorted(BRANDS))
def test_three_presses_turn_monitoring_off_and_three_more_back_on(monkeypatch, brand):
  d = Drive(monkeypatch, brand).run(8.0, THREE)
  assert d.toggles == [(5.2, True)] and d.reason == SESSION
  d.run(14.0, {t + 5.0: b for t, b in THREE.items()})
  assert d.toggles == [(5.2, True), (10.2, False)] and d.reason == NONE
  assert d.saved == [] and d.sd.params.writes == []


@pytest.mark.parametrize("case", ["4.9 s", "drive", "moving", "cruise on", "comma engaged"])
@pytest.mark.parametrize("brand", sorted(BRANDS))
def test_nothing_without_every_condition(monkeypatch, brand, case):
  d = Drive(monkeypatch, brand)
  fields = {"drive": {"gearShifter": "drive"}, "moving": {"standstill": False, "vEgo": 0.3},
            "cruise on": {"cruiseState": {"enabled": True}}}.get(case)
  if case == "comma engaged":
    d.sd.enabled = True
  d.run(12.0, {4.0: PRESS, 8.9: RELEASE} if case == "4.9 s" else {4.0: PRESS}, fields)
  assert d.saved == [] and d.sd.params.writes == []
  if case in ("drive", "moving", "comma engaged"):  # the three presses there do nothing either
    e = Drive(monkeypatch, brand)
    if case == "comma engaged":
      e.sd.enabled = True
    assert e.run(8.0, THREE, fields).toggles == []


@pytest.mark.parametrize("brand", sorted(BRANDS))
def test_the_hold_right_after_the_three_presses_does_nothing(monkeypatch, brand):
  # the third press held 6 s: monitoring off once (like a short third press), no dashcam
  held = {4.0: PRESS, 4.2: RELEASE, 4.6: PRESS, 4.8: RELEASE, 5.2: PRESS}
  assert Drive(monkeypatch, brand).run(13.0, held).result() == ([], [], [(5.2, True)])
  # three presses, then a new press 0.5 s later held 6 s: still only monitoring off
  assert Drive(monkeypatch, brand).run(13.0, {**THREE, 5.9: PRESS}).result() == ([], [], [(5.2, True)])


@pytest.mark.parametrize("brand", sorted(BRANDS))
def test_every_brand_gets_the_hyundai_result(monkeypatch, brand):
  events = {**THREE, 9.0: PRESS, 15.0: RELEASE, 19.0: PRESS, 19.1: RELEASE, 19.5: PRESS, 19.6: RELEASE, 20.0: PRESS, 20.1: RELEASE}
  results = {b: Drive(monkeypatch, b).run(24.0, events).result() for b in (brand, "hyundai")}
  assert results[brand] == results["hyundai"] == ([14.0], ON, [(5.2, True), (20.0, False)])


# ***** the real opendbc carstate (CAN packed by the DBC packer -> CarInterface.update -> buttonEvents) *****

# brand: (model, extra bus 0 fingerprint addresses (an automatic gearbox: VW Getriebe_11 0xAD, Honda GEARBOX_CVT 0x191), gear messages,
# (cancel message, signal, released value, pressed value))
REAL = {
  "gm": ("CHEVROLET_BOLT_EUV", (), ("ECMPRDNL2",), ("ASCMSteeringButton", "ACCButtons", GmCruiseButtons.UNPRESS, GmCruiseButtons.CANCEL)),
  "honda": ("HONDA_CIVIC", (0x191,), ("GEARBOX_AUTO", "GEARBOX_CVT"), ("SCM_BUTTONS", "CRUISE_BUTTONS", 0, HondaCruiseButtons.CANCEL)),
  "volkswagen": ("VOLKSWAGEN_GOLF_MK7", (0xAD,), ("Getriebe_11", "Gateway_73"), ("GRA_ACC_01", "GRA_Abbrechen", 0, 1)),
}
GEAR_SIGNAL = {"ECMPRDNL2": "PRNDL2", "GEARBOX_AUTO": "GEAR_SHIFTER", "GEARBOX_CVT": "GEAR_SHIFTER", "Getriebe_11": "GE_Fahrstufe",
               "Gateway_73": "GE_Fahrstufe"}


class RealCar:
  """Every message the brand's carstate reads, packed by its DBC packer every 10 ms (counters and checksums by the packer), in Park
  (the DBC value named P), wheels still, cruise off; the cancel button signal set to the pressed or released value."""

  def __init__(self, brand):
    model, extra, gear_msgs, (self.button_msg, self.button_sig, self.released, self.pressed) = REAL[brand]
    fingerprint = gen_empty_fingerprint()
    for address in extra:
      fingerprint[0][address] = 8
    CarInterface = interfaces[model]
    self.CP = CarInterface.get_params(model, fingerprint, [], False, False, False)
    self.CI = CarInterface(self.CP)
    self.parsers = self.CI.can_parsers
    self.CI.update([])  # registers the messages the carstate reads
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.values: dict[str, dict[str, float]] = {}
    for parser in self.parsers.values():
      names = {state.name for state in parser.message_states.values()}
      for msg in gear_msgs:
        if msg in names:
          labels = CANDefine(parser.dbc_name).dv[msg][GEAR_SIGNAL[msg]]
          self.values[msg] = {GEAR_SIGNAL[msg]: next(raw for raw, label in labels.items() if label in ("P", "PARK"))}
      assert all(sig in DBCFile(parser.dbc_name).name_to_msg[name].sigs for name in names & set(self.values)
                 for sig in self.values[name])
    assert any(msg in self.values for msg in gear_msgs)
    self.nanos = 0

  def step(self, pressed: bool):
    values = {**self.values, self.button_msg: {self.button_sig: self.pressed if pressed else self.released}}
    frames = []
    for key, parser in self.parsers.items():
      for state in parser.message_states.values():
        frames.append(CanData(*self.packers[key].make_can_msg(state.name, parser.bus, values.get(state.name, {}))))
    self.nanos += 10_000_000
    return self.CI.update([(self.nanos, frames)])


@pytest.mark.parametrize("brand", sorted(REAL))
def test_real_carstate_five_seconds_and_three_presses(monkeypatch, brand):
  rc = RealCar(brand)
  assert rc.CP.brand == brand
  d = Drive(monkeypatch, rc.CP.brand)
  presses = []

  def hold(seconds, pressed, check=True):
    for _ in range(round(seconds / DT)):
      cs = rc.step(pressed)
      t = round(rc.nanos / 1e9, 2)
      assert not check or (cs.canValid and stopped_in_park(cs) and not cs.cruiseState.enabled), (brand, t)
      presses.extend((t, be.pressed) for be in cs.buttonEvents if str(be.type) == "cancel")
      d.feed(cs, t)

  hold(1.0, False, check=False)  # the parsers see every message first
  hold(4.0, False)
  hold(6.0, True)  # the cancel held 6 s
  hold(4.0, False)
  for _ in range(3):  # three short presses within 3 s
    hold(0.2, True)
    hold(0.4, False)
  hold(4.0, False)
  assert [p for _, p in presses] == [True, False, True, False, True, False, True, False]
  first = presses[0][0]
  assert d.saved == [round(first + 5.0, 2)] and d.sd.params.writes == ON
  assert d.toggles == [(presses[6][0], True)] and d.reason == SESSION
