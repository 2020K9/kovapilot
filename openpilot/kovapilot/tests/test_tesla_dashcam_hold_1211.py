"""KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 12:14:17 '테슬라에서도 대시캠모드로 전환하는 것을 넣고싶어. 현대기아는 cancel 버튼을 길게
누르면 되게 했는데. 테슬라에서도 휠버튼으로 가능한지 확인하고 가능하다면 동일하게 적용해줘', 12:55:01 '1.A 2.A'): on the Tesla Model Y HW4.5
(Gen2 layout with vehicle CAN) the right scroll wheel held 5 s in Park switches the dashcam mode like the Hyundai cancel. The real opendbc
carstate (0x3C2 page 1 on bus 1, one frame every 0.1 s like the car) feeds selfdrived's update_dashcam_hold (the same function, the same
inputs): held 5 s it saves KovaDashcamMode and requests the onroad cycle once; in the dashcam mode (passive) the same hold turns it off, and
card makes this car passive (panda noOutput) only with that key. A short press, 4.9 s, D/R/N, moving, TACC on, comma engaged, a press within
3 s before (the parked three-press driver monitoring gesture, whose result stays), a press held into Park, a 0x3C2 gap over 0.5 s, the car
reporting the press as released while the wheel is still held, and other Teslas do nothing. Hyundai gets the same result from the same
carStates.
KOVA kova_tesladashcamimpl_1211: 테슬라 HW4.5 — P 에서 오른쪽 휠 5초 = 대시캠 켬(저장·다시 띄움 한 번), 대시캠 동안 또 5초 = 끔, card 는 그 키로만
passive · 짧게·4.9초·D/R/N·움직임·TACC·콤마 켜짐·3초 안 누름(DM 3번 — 그 결과 그대로)·누른 채 P·0x3C2 0.5초 끊김·차가 '뗌'으로 보냄·다른 테슬라
= 0 · 현대도 같은 carState 로 같은 결과."""
import gc
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_dm_button_1210 import D, N, P, PRESSED, R, RELEASED, Wheel
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import gen2_CP
from opendbc.car.tesla.values import CANBUS, CAR, TeslaKovaFlags
from openpilot.cereal import messaging
from openpilot.kovapilot.addon import card as kova_card  # kova_up10_1215 3부: card's KOVA part moved there
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
import openpilot.system.manager.manager as manager
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.driver_monitoring import DRIVER_MONITORING_CONFIG, DriverMonitoringDisableReason
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.engagement.dm_session_disable import DriverMonitoringSessionGesture, SessionDisableContext, toggled_session_disabled
from openpilot.kovapilot.engagement.park_cancel_hold import DASHCAM_MODE_PARAM, HOLD_SECONDS
from openpilot.kovapilot.tests.test_dashcam_mode_runtime import selfdrived_step
from openpilot.selfdrive.car import card
from openpilot.selfdrive.selfdrived import selfdrived

STEP_S = 0.02  # the opendbc harness runs 50 Hz
FRAME_EVERY = 5  # one 0x3C2 page 1 frame every 0.1 s, as the car sends it (recorded page 1 gap median 0.100 s)
CYCLE = "OnroadCycleRequested"
ON = [(DASHCAM_MODE_PARAM, True, False), (CYCLE, True, False)]
OFF = [(DASHCAM_MODE_PARAM, False, False), (CYCLE, True, False)]
NONE, SESSION = DriverMonitoringDisableReason.NONE, DriverMonitoringDisableReason.SESSION


class Car:
  """The Tesla HW4.5 carstate (opendbc Wheel harness, 0x3C2 page 1 every 0.1 s) into selfdrived's update_dashcam_hold the way
  selfdrived calls it (carState logMonoTime, canValid, stopped in Park with comma not engaged, cruiseState.enabled, CarParams brand
  and passive; update_events in the dashcam mode), and into the parked three-cancel driver monitoring gesture as dmonitoringd reads it."""

  def __init__(self, monkeypatch, *, passive=False, dashcam_mode=False, brand=None, CP=None):
    self.mp = monkeypatch
    self.w = Wheel(CP)
    self.CP = self.w.h.CI.CP
    self.CP.passive = passive  # card sets it on the same CarParams at the start
    self.sd = selfdrived_step(monkeypatch, passive=passive, dashcam_mode=dashcam_mode)
    self.sd.CP = self.CP if brand is None else car.CarParams.new_message(brand=brand, passive=passive)
    self.dm = DriverMonitoringSessionGesture(DRIVER_MONITORING_CONFIG)
    self.dm_reason = NONE
    self.dm_toggles: list[bool] = []
    self.saved: list[float] = []
    self.presses: list[float] = []
    self.n = 0
    self.hold(1.0)

  def step(self, gear=P, right=RELEASED, standstill=True, cruise=False, engaged=False):
    frames = [self.w.frame(1, right)] if right is not None and self.n % FRAME_EVERY == 0 else []
    self.n += 1
    cs = self.w.step(gear, frames, standstill)
    if cruise:
      cs.cruiseState.enabled = True
    t = self.w.h.t / 1e9
    sd = self.sd
    sd.enabled = engaged
    sd.clock = t + 0.005
    sd.car_state_mono = self.w.h.t
    sd.sm.updated["carControl"] = True
    sd.sm.logMonoTime["carControl"] = self.w.h.t
    before = len(sd.params.writes)
    (sd.update_events if sd.CP.passive else sd.update_dashcam_hold)(cs)
    if len(sd.params.writes) != before:
      self.saved.append(t)
    buttons = [(str(be.type), be.pressed) for be in cs.buttonEvents]
    self.presses += [t for kind, pressed in buttons if kind == "cancel" and pressed]
    context = SessionDisableContext(now=t + 0.01, event_time=t, can_valid=cs.canValid, selfdrive_valid=True, selfdrive_enabled=engaged,
                                    parked=stopped_in_park(cs) and not engaged, dm_lockout=False, dm_alert_three=False,
                                    disable_reason=self.dm_reason)
    if self.dm.update(context, buttons):
      self.dm_reason = SESSION if toggled_session_disabled(self.dm_reason) else NONE
      self.dm_toggles.append(self.dm_reason == SESSION)
    return cs

  def hold(self, seconds, gear=P, right=RELEASED, **kwargs):
    self.mp.setattr(selfdrived.time, "monotonic", lambda: self.sd.clock)  # this car's clock
    for _ in range(round(seconds / STEP_S)):
      self.step(gear, right, **kwargs)

  def press(self, seconds, gear=P, after=1.0, **kwargs):
    """the wheel held for seconds, then released"""
    self.hold(seconds, gear, PRESSED, **kwargs)
    self.hold(after, gear, RELEASED, **kwargs)


def test_this_car_counts_and_is_not_a_dashcam_for_another_reason():
  CP = gen2_CP()
  assert CP.brand == "tesla"  # every brand counts since 12/11 14:33:09 (no brand list)
  assert CP.kovaFlags == TeslaKovaFlags.PASSIVE_ONLY | TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS
  assert not CP.dashcamOnly and not CP.passive


def test_short_and_4_9_s_change_nothing(monkeypatch):
  c = Car(monkeypatch)
  c.hold(3.5)
  c.press(0.3, after=3.5)
  c.press(4.9, after=3.5)
  assert len(c.presses) == 2
  assert c.saved == [] and c.sd.params.writes == [] and c.dm_toggles == []


def test_5_s_in_park_turns_the_dashcam_mode_on_once(monkeypatch):
  c = Car(monkeypatch)
  c.hold(3.5)
  c.press(6.0)
  assert len(c.presses) == 1 and len(c.saved) == 1
  assert HOLD_SECONDS <= c.saved[0] - c.presses[0] + 1e-6 < HOLD_SECONDS + 2 * STEP_S
  assert c.sd.params.writes == ON  # KovaDashcamMode, then the onroad cycle; the existing dashcam alerts come with the new start
  assert c.sd.events.names == [] and c.dm_toggles == []
  # again in the same start: the cycle is on its way, nothing more
  c.hold(3.5)
  c.press(6.0)
  assert len(c.presses) == 2 and c.sd.params.writes == ON


def test_5_s_in_the_dashcam_mode_turns_it_off(monkeypatch):
  c = Car(monkeypatch, passive=True, dashcam_mode=True)
  c.hold(3.5)
  c.press(4.9, after=3.5)
  assert c.saved == []
  c.press(6.0)
  assert len(c.presses) == 2 and len(c.saved) == 1 and c.sd.params.writes == OFF
  assert c.sd.events.names == []


@pytest.fixture
def device(monkeypatch):
  """A comma of its own (Params prefix), card without sockets, and the manager start (as test_dashcam_mode_runtime.device)."""
  monkeypatch.setattr(manager, "save_bootlog", lambda: None)
  monkeypatch.setenv("PREPAREONLY", "1")
  monkeypatch.setattr(messaging, "sub_sock", lambda *args, **kwargs: None)
  monkeypatch.setattr(messaging, "SubMaster", lambda *args, **kwargs: SimpleNamespace())
  monkeypatch.setattr(messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(sock={"sendcan": None}))
  monkeypatch.setattr(kova_card, "publish_applied_cruise_sync", lambda enabled: None)
  with OpenpilotPrefix():
    manager.main()
    yield Params()


def card_start():
  started = card.Car(CI=CarInterface(gen2_CP()), RI=None)
  result = (bool(started.CP.passive), [str(c.safetyModel) for c in started.CP.safetyConfigs])
  del started
  kova_params_cache._shared = None
  gc.collect()
  return result


def test_card_makes_this_car_passive_only_with_the_dashcam_mode(device):
  passive, safety = card_start()
  assert not passive and "noOutput" not in safety
  device.put_bool(DASHCAM_MODE_PARAM, True, block=True)
  assert card_start() == (True, ["noOutput"])
  device.put_bool(DASHCAM_MODE_PARAM, False, block=True)
  assert not card_start()[0]


@pytest.mark.parametrize("case", ["drive", "reverse", "neutral", "moving", "tacc", "engaged"])
def test_not_outside_park_with_tacc_or_with_comma_engaged(monkeypatch, case):
  kwargs = {"drive": {"gear": D}, "reverse": {"gear": R}, "neutral": {"gear": N}, "moving": {"standstill": False},
            "tacc": {"cruise": True}, "engaged": {"engaged": True}}[case]
  gear = kwargs.pop("gear", P)
  c = Car(monkeypatch)
  c.hold(3.5, gear, **kwargs)
  c.press(6.0, gear, **kwargs)
  assert c.saved == [] and c.sd.params.writes == []


def test_a_press_within_3_s_before_stays_the_driver_monitoring_gesture(monkeypatch):
  results = {}
  for last in (0.3, 6.0):
    c = Car(monkeypatch)
    c.hold(3.5)
    c.press(0.3, after=0.5)
    c.press(0.3, after=0.5)
    c.press(last)  # the third press within 3 s: driver monitoring off, held 6 s or not
    results[last] = (c.dm_toggles, c.saved, c.sd.params.writes, len(c.presses))
  assert results[0.3] == results[6.0] == ([True], [], [], 3)
  # the gesture, then a press 0.5 s after its last release, held 6 s or not: within 3 s of a press, not counted; the gesture the same
  runs = []
  for last in (0.3, 6.0):
    c = Car(monkeypatch)
    c.hold(3.5)
    for _ in range(3):
      c.press(0.3, after=0.5)
    c.press(last)
    runs.append((c.dm_toggles, c.saved, c.sd.params.writes, len(c.presses)))
  assert runs[0] == runs[1] and runs[1][1:] == ([], [], 4) and runs[1][0][:1] == [True]


def test_a_press_held_into_park_counts_after_a_release(monkeypatch):
  c = Car(monkeypatch)
  c.hold(1.0, D)
  c.hold(1.0, D, PRESSED)
  c.hold(8.0, P, PRESSED)  # shifted into Park with the wheel held
  assert c.presses == [] and c.saved == []
  c.hold(3.5)
  c.press(6.0)  # a new press after a release in Park
  assert len(c.presses) == 1 and len(c.saved) == 1 and c.sd.params.writes == ON


def test_a_0x3c2_gap_over_0_5_s_starts_it_over(monkeypatch):
  c = Car(monkeypatch)
  c.hold(3.5)
  c.hold(2.0, right=PRESSED)
  c.hold(0.6, right=None)  # no 0x3C2 for 0.6 s while held: released after 0.5 s
  c.press(5.0)  # back with the wheel still held: not a new press
  assert len(c.presses) == 1 and c.saved == []
  c.hold(3.5)
  c.press(6.0)
  assert len(c.presses) == 2 and len(c.saved) == 1 and c.sd.params.writes == ON


def test_the_car_reporting_released_while_still_held_does_not_count(monkeypatch):
  # if the car sends 2 (pressed) only briefly and 1 again while the wheel is still held, it is a short press
  c = Car(monkeypatch)
  c.hold(3.5)
  c.hold(0.3, right=PRESSED)
  c.hold(6.0, right=RELEASED)
  assert len(c.presses) == 1 and c.saved == []


@pytest.mark.parametrize("variant", ["model_3", "model_y", "hw45_without_vehicle_bus"])
def test_other_teslas_do_nothing(monkeypatch, variant):
  if variant == "hw45_without_vehicle_bus":
    fingerprint = gen2_fingerprint()
    del fingerprint[CANBUS.vehicle][0x3F5]
    CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
  else:
    CP = get_params(CAR.TESLA_MODEL_3 if variant == "model_3" else CAR.TESLA_MODEL_Y, gen1_fingerprint())
  assert CP.brand == "tesla" and not CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS
  h = CanHarness(CP)
  sd = selfdrived_step(monkeypatch, brand="tesla")
  n_events = 0
  for _ in range(round(12.0 / STEP_S)):
    cs = h.step(merge({"DI_systemStatus": {"DI_gear": P}, "ESP_B": {"ESP_vehicleStandstillSts": 1}}))
    sd.clock = h.t / 1e9 + 0.005
    sd.car_state_mono = h.t
    n_events += len(cs.buttonEvents)
    sd.update_dashcam_hold(cs)
  assert n_events == 0 and sd.params.writes == []


def test_hyundai_gets_the_same_result_from_the_same_carstates(monkeypatch):
  results = {}
  for brand in (None, "hyundai"):
    c = Car(monkeypatch, brand=brand)
    c.hold(3.5)
    c.press(0.3, after=3.5)
    c.press(6.0)
    results[brand] = (c.saved, c.sd.params.writes, len(c.presses))
  assert results[None] == results["hyundai"]
  assert len(results[None][0]) == 1 and results[None][1] == ON
