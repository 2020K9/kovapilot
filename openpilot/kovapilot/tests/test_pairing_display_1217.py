import json
import logging
import os
from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest

from openpilot.kovapilot.gateway.pairing_display import PairingDisplay
from openpilot.kovapilot.gateway import pairing_display, pairing_stop
from openpilot.kovapilot.tests.test_park_owner import NOW, fixture


def state():
  return SimpleNamespace(started=True, sm=fixture(), params={pairing_stop.OFFROAD_ALERT: {'extra': '0' * 6, 'deadlineNs': NOW + 2000000000}})


@pytest.mark.skipif(os.environ.get('RAYLIB_BACKEND') != 'headless', reason='uses the real headless framebuffer')
@pytest.mark.parametrize('moving', [False, True])
def test_pairing_overlay_draws_real_font_and_suppresses_recording(moving, monkeypatch):
  import raylib_nb as rl
  from openpilot.system.ui.lib.application import gui_app
  if not rl.is_window_ready():
    gui_app.init_window('pairing overlay test')
  assert isinstance(gui_app.font(), rl.Font)
  screen, ui = PairingDisplay(), state()
  if moving:
    monkeypatch.setattr(pairing_stop, 'CODE_WHILE_MOVING', True)
    ui.sm['carState'].standstill = False
  def pixels(recording):
    rl.begin_drawing()
    try:
      rl.clear_background(rl.BLACK)
      screen.render(ui, NOW, recording)
      return np.any(rl.cpu.screen()[..., :3] > 150, axis=2)
    finally:
      rl.end_drawing()
  ys, xs = pixels(False).nonzero()
  assert len(ys) > 100
  if moving:
    assert 12 <= xs.min() <= 26
  else:
    assert abs((int(xs.min()) + int(xs.max())) / 2 - gui_app.width / 2) < 12
  assert not pixels(True).any()


def test_render_failure_is_private_throttled_and_recovers(monkeypatch, caplog, capsys):
  screen, ui = PairingDisplay(), state()
  log = Mock()
  monkeypatch.setattr(pairing_display, 'cloudlog', log)
  monkeypatch.setattr(pairing_display, '_failure_logged', False)
  draw = Mock(side_effect=TypeError('sensitive renderer detail'))
  monkeypatch.setattr(screen, '_draw', draw)
  for delta in (0, 1, 200000000):
    screen.render(ui, NOW + delta, False)
  assert draw.call_count == 1
  assert screen.alert is None
  assert not caplog.records and capsys.readouterr() == ('', '')
  assert log.mock_calls == [call.event('kova_pairing_display_failed', error=True, exc_type='TypeError')]
  ui.sm.logMonoTime = dict.fromkeys(pairing_stop.SERVICES, NOW + 1000000000)
  draw.side_effect = None
  screen.render(ui, NOW + 1000000000, False)
  assert draw.call_count == 2
  assert len(log.mock_calls) == 1


def test_first_failure_logs_class_name_once_per_process(monkeypatch):
  # KOVA kova_pairui_1217: one record per UI process with the exception class name only; never the code, message or traceback.
  from openpilot.common.logging_extra import SwagFormatter, SwagLogger
  records = []

  class Keep(logging.Handler):
    def emit(self, record):
      records.append(record)

  log = SwagLogger()
  log.setLevel(logging.DEBUG)
  log.addHandler(Keep())
  monkeypatch.setattr(pairing_display, 'cloudlog', log)
  monkeypatch.setattr(pairing_display, '_failure_logged', False)
  code, ui = '123456', state()
  ui.params[pairing_stop.OFFROAD_ALERT]['extra'] = code
  draw = Mock(side_effect=TypeError(f'renderer rejected {code}'))
  first, second = PairingDisplay(), PairingDisplay()
  for screen in (first, second):
    monkeypatch.setattr(screen, '_draw', draw)
  first.render(ui, NOW, False)
  first.render(ui, NOW + 999_999_999, False)  # still inside the unchanged 1 s retry interval
  later = NOW + 1_000_000_000
  ui.sm.logMonoTime = dict.fromkeys(pairing_stop.SERVICES, later)
  first.render(ui, later, False)
  second.render(ui, later, False)
  assert draw.call_count == 3
  assert len(records) == 1
  record = records[0]
  assert record.levelno == logging.ERROR and not record.args and record.exc_info is None and record.stack_info is None
  assert record.msg == {'event': 'kova_pairing_display_failed', 'error': True, 'exc_type': 'TypeError'}
  out = json.loads(SwagFormatter(log).format(record))
  assert out['msg'] == record.msg and 'exc_info' not in out


def test_failure_log_error_does_not_stop_ui(monkeypatch):
  log = Mock()
  log.event.side_effect = OSError('log socket down')
  monkeypatch.setattr(pairing_display, 'cloudlog', log)
  monkeypatch.setattr(pairing_display, '_failure_logged', False)
  ui, draw = state(), Mock(side_effect=TypeError('renderer'))
  for screen in (PairingDisplay(), PairingDisplay()):
    monkeypatch.setattr(screen, '_draw', draw)
    screen.render(ui, NOW, False)
  assert draw.call_count == 2 and log.event.call_count == 1
