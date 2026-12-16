"""KOVA kova_up10_1215 4부 (janpoo 12/16 09:20:35 '5. a'): comma 1.0 #39574 brakes down to -1.2 m/s^2 on controlsState.forceDecel
(driver unresponsive, soft disable). controlsd sets forceDecel from the driver monitoring only while our driver monitoring is on
(kovapilot/addon/controlsd.py no_response_force_decel): with it off (disableReason not none, a valid driverMonitoringState) the
monitoring's noResponseForceDecel gives no forced deceleration; a soft disable still does.
KOVA: 감시를 끈 차는 감시 쪽 '반응 없음' 강제 감속이 없음(소프트 해제는 그대로) — 그 때만 -1.2.
"""
import inspect
from pathlib import Path

import pytest

from openpilot.cereal import custom, messaging
from openpilot.kovapilot.addon.controlsd import no_response_force_decel
from openpilot.selfdrive.controls.lib import longitudinal_planner

DisableReason = custom.KovaDriverMonitoring.DisableReason
# controlsd.py read as text: importing it pulls modeld (the comma 1.0 tinygrad), which the test kit's .venv does not have
CONTROLSD = Path(__file__).resolve().parents[2] / "selfdrive" / "controls" / "controlsd.py"


class DMSubMaster:
  def __init__(self, *, no_response, reason, valid=True):
    msg = messaging.new_message('driverMonitoringState')
    msg.driverMonitoringState.noResponseForceDecel = no_response
    self.state = msg.driverMonitoringState
    # kova_up10_1215 5부 B: our off reason is in kovaDriverMonitoring (sent just before driverMonitoringState)
    self.kova = messaging.new_message('kovaDriverMonitoring').kovaDriverMonitoring
    self.kova.disableReason = reason
    self.valid = valid

  def all_checks(self, services):
    assert services == ["driverMonitoringState"]
    return self.valid

  def __getitem__(self, service):
    assert service in ("driverMonitoringState", "kovaDriverMonitoring")
    return self.kova if service == "kovaDriverMonitoring" else self.state


@pytest.mark.parametrize("reason", (DisableReason.session, DisableReason.buildConfig))
def test_monitoring_off_unresponsive_gives_no_force_decel(reason):
  # our driver monitoring off (three presses parked: session; or the build): noResponseForceDecel true -> no forced deceleration
  assert not no_response_force_decel(DMSubMaster(no_response=True, reason=reason))


def test_monitoring_on_unresponsive_gives_force_decel():
  assert no_response_force_decel(DMSubMaster(no_response=True, reason=DisableReason.none))
  assert not no_response_force_decel(DMSubMaster(no_response=False, reason=DisableReason.none))


def test_invalid_monitoring_state_is_not_off():
  # a driverMonitoringState that fails its checks is not 'off': the monitoring's own flag counts
  assert no_response_force_decel(DMSubMaster(no_response=True, reason=DisableReason.session, valid=False))


def test_controlsd_force_decel_line():
  # controlsd: forceDecel = our monitoring gate or the soft disable (unchanged by comma 1.0 #39574), and the planner floor is
  # comma 1.0's A_FORCE_DECEL_MIN -1.2 m/s^2 on it
  src = CONTROLSD.read_text(encoding="utf-8")
  assert "cs.forceDecel = bool(no_response_force_decel(self.sm) or" in src
  assert "self.sm['selfdriveState'].state == State.softDisabling" in src
  assert longitudinal_planner.A_FORCE_DECEL_MIN == -1.2
  plan_src = inspect.getsource(longitudinal_planner.LongitudinalPlanner.update)
  assert "a_cruise_min = A_FORCE_DECEL_MIN\n" in plan_src
