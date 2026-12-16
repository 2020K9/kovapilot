"""kova_lcfix_1203 cruise fault B (janpoo 12/03 09:27 "진행해줘").

With openpilot longitudinal engaged, a fresh pandaStates (sent after the carState of the engagement) without controlsAllowed
for PANDA_DISALLOWED_STEPS steps ends cruise at once with cruiseDisabled (cruise only: always-on steering keeps steering);
before it waited for controlsMismatch at 200 steps (2 s), while the car faulted 0.48 s after panda blocked (drive 000007cf
segment 78). The brake and the other normal ends stay as they are.

KOVA: 켜져 있는데 판다 허락 0을 보면 2초 기다리지 않고 바로 가감속을 끔. 브레이크 등 정상 해제·항시 조향 그대로.
"""
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.bridges.always_lateral_runtime import NOT_LATERAL_EVENTS
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

OP = Path(__file__).resolve().parents[2]
EventName = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState


# ***** cruise fault B (selfdrived) *****

class PandaSM(dict):
  def __init__(self):
    super().__init__()
    self.logMonoTime = {"pandaStates": 0}

  def update(self, timeout):
    pass


class CarStateEvent:
  def __init__(self, t):
    self.logMonoTime = t
    self.carState = car.CarState.new_message().as_reader()


def _panda(allowed, model="hyundaiCanfd"):
  return SimpleNamespace(controlsAllowed=allowed, safetyModel=getattr(car.CarParams.SafetyModel, model))


def _sd(monkeypatch, long=True):
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP = car.CarParams.new_message(openpilotLongitudinalControl=long,
                                    safetyConfigs=[{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]).as_reader()
  sd.sm = PandaSM()
  sd.initialized = True
  sd.car_state_sock = None
  sd.CS_prev = car.CarState.new_message().as_reader()
  sd.enabled = sd.active = True
  sd.mismatch_counter = 0
  sd.T = 0
  monkeypatch.setattr(selfdrived.messaging, "recv_one", lambda sock: CarStateEvent(sd.T))
  return sd


def _sample(sd, t_ms, panda_t_ms, allowed):
  sd.T = int(t_ms * 1e6)
  sd.sm["pandaStates"] = [_panda(allowed)]
  sd.sm.logMonoTime["pandaStates"] = int(panda_t_ms * 1e6)
  sd.data_sample()
  return sd.panda_disallowed_steps


def test_constants():
  assert selfdrived.PANDA_DISALLOWED_STEPS == 5  # 0.05 s at 100 Hz, far below the 0.48 s of drive 000007cf segment 78
  assert EventName.cruiseDisabled in NOT_LATERAL_EVENTS  # cruise only: always-on steering keeps steering
  assert ET.IMMEDIATE_DISABLE in EVENTS[EventName.cruiseDisabled]


def test_fresh_panda_off_counts_each_step(monkeypatch):
  sd = _sd(monkeypatch)
  sd.engaged_mono = int(1000e6)
  steps = [_sample(sd, 1100 + 10 * i, 1090, False) for i in range(6)]
  assert steps == [1, 2, 3, 4, 5, 6]
  assert sd.mismatch_counter == 6  # the stock 2 s counter still counts as before


def test_panda_before_the_engagement_does_not_count(monkeypatch):
  # a pandaStates sent before the carState that engaged may still show the panda before the engagement
  sd = _sd(monkeypatch)
  sd.engaged_mono = int(1000e6)
  assert [_sample(sd, 1010 + 10 * i, 995, False) for i in range(10)] == [0] * 10
  assert sd.mismatch_counter == 10  # the stock check still sees it (controlsMismatch at 200)
  # the next one, sent after the engagement, counts
  assert _sample(sd, 1110, 1095, False) == 1


@pytest.mark.parametrize("case", ["allowed", "disabled", "preEnabled", "stock_long", "silent"])
def test_only_with_our_longitudinal_active(monkeypatch, case):
  sd = _sd(monkeypatch, long=case != "stock_long")
  sd.engaged_mono = 0
  if case == "disabled":
    sd.enabled = sd.active = False
  elif case == "preEnabled":
    sd.active = False  # enabled, not active
  for i in range(8):
    sd.T = int((100 + 10 * i) * 1e6)
    sd.sm["pandaStates"] = [_panda(case == "allowed", "silent" if case == "silent" else "hyundaiCanfd")]
    sd.sm.logMonoTime["pandaStates"] = int(95e6)
    sd.data_sample()
    assert sd.panda_disallowed_steps == 0


def test_panda_allowed_again_resets(monkeypatch):
  sd = _sd(monkeypatch)
  sd.engaged_mono = 0
  assert _sample(sd, 100, 95, False) == 1
  assert _sample(sd, 110, 105, False) == 2
  assert _sample(sd, 120, 115, True) == 0
  assert _sample(sd, 130, 125, False) == 1


def test_brake_ends_it_first(monkeypatch):
  # drive 000007cf 4722.06 s: pandaStates 0 came 0.002 s before the carState with the brake; the brake (pedalPressed,
  # USER_DISABLE) ends cruise in that step, so cruiseDisabled never comes and the quiet brake end stays
  sd = _sd(monkeypatch)
  sd.engaged_mono = 0
  assert _sample(sd, 4722050, 4722048, False) == 1
  sm_state = StateMachine()
  sm_state.state = State.enabled
  ev = Events()
  ev.add(EventName.pedalPressed)
  sd.enabled, sd.active = sm_state.update(ev)
  assert not sd.enabled
  assert _sample(sd, 4722060, 4722048, False) == 0


def test_cruise_disabled_ends_cruise_at_once():
  sm_state = StateMachine()
  sm_state.state = State.enabled
  ev = Events()
  ev.add(EventName.cruiseDisabled)
  enabled, active = sm_state.update(ev)
  assert not enabled and not active and sm_state.state == State.disabled


def test_source_event_and_engagement_time():
  src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text() + (OP / "kovapilot/addon/selfdrived.py").read_text()  # kova_up10_1215 3부
  assert "    if self.panda_disallowed_steps >= PANDA_DISALLOWED_STEPS:\n      self.events.add(EventName.cruiseDisabled)\n" in src
  assert "    if self.enabled and not was_enabled:\n      self.engaged_mono = self.car_state_mono" in src
  # the stock 2 s controlsMismatch stays
  assert "or rx_checks_invalid or self.mismatch_counter >= 200:\n        self.events.add(EventName.controlsMismatch)" in src
