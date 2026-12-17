from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.kovapilot.gateway.pairing_display import PairingDisplay
from openpilot.kovapilot.gateway.pairing_stop import OFFROAD_ALERT
from openpilot.kovapilot.tests.test_park_owner import NOW, fixture


def test_home_uses_stopped_banner_and_requires_confirmed_offroad(monkeypatch):
  params, draw = Mock(), Mock()
  code = "0" * 6
  params.get.return_value = {"extra": code, "deadlineNs": NOW + 400000000}
  params.get_bool.side_effect = lambda key: key == "IsOffroad"
  ui = SimpleNamespace(params=params, started=False, sm=fixture())
  screen = PairingDisplay()
  monkeypatch.setattr(screen, "_draw", draw)
  screen.render(ui, NOW, False)
  draw.assert_called_once_with(code, True)
  params.get.assert_called_once_with(OFFROAD_ALERT)
  assert screen.visible(ui, NOW, True) is None
  params.get_bool.return_value = False
  params.get_bool.side_effect = None
  assert screen.visible(ui, NOW + 200000000, False) is None
  params.get_bool.return_value = True
  assert screen.visible(ui, NOW + 400000000, False) is None
  params.get.return_value = None
  assert screen.visible(ui, NOW + 600000000, False) is None


@pytest.mark.parametrize("small", [True, False])
def test_pairing_not_listed_other_alerts_preserved(small, monkeypatch):
  from openpilot.selfdrive.selfdrived.alertmanager import OFFROAD_ALERTS
  stub = Mock(alert_items=[])
  if small:
    from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts
    monkeypatch.setattr("openpilot.selfdrive.ui.mici.layouts.offroad_alerts.AlertItem", Mock())
    MiciOffroadAlerts._build_alerts(stub)
  else:
    from openpilot.selfdrive.ui.widgets.offroad_alerts import OffroadAlert
    OffroadAlert._build_alerts(stub)
  expected = set(OFFROAD_ALERTS) - {OFFROAD_ALERT}
  if small:
    expected.add("UpdateAvailable")
  else:
    expected.discard("Offroad_Pairing")
  assert {item.key for item in stub.sorted_alerts} == expected
