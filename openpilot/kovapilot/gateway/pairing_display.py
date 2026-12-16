"""Local ignition-on display. Never send alert contents to telemetry or screen recordings."""

import re

from openpilot.kovapilot.gateway.pairing_stop import OFFROAD_ALERT, may_show, stopped


class PairingDisplay:
  def __init__(self):
    self.next_read = 0
    self.alert = None

  def visible(self, ui, now, recording):
    if recording or not ui.started or not may_show(ui.sm, now):
      self.alert = None
      return None
    if now >= self.next_read:
      self.next_read = now + 200_000_000
      self.alert = ui.params.get(OFFROAD_ALERT)
    alert = self.alert
    if not isinstance(alert, dict) or not isinstance(alert.get("deadlineNs"), int) or now >= alert["deadlineNs"]:
      return None
    code = alert.get("extra")
    return code if isinstance(code, str) and re.fullmatch(r"[0-9]{6}", code) else None

  def render(self, ui, now, recording):
    code = self.visible(ui, now, recording)
    if code is not None:
      import pyray as rl
      from openpilot.system.ui.lib.application import gui_app
      width = gui_app.width
      if not stopped(ui.sm, now):
        # KOVA kova_kovaweb_1216 D1 A only (pairing_stop.CODE_WHILE_MOVING): small, top-left, where no alert draws
        rl.draw_text_ex(gui_app.font(), f"kovaweb {code}", rl.Vector2(16, 12), 26, 1, rl.WHITE)
        return
      size = 38 if width < 1400 else 58
      label = f"kovaweb: {code}"  # KOVA kova_kovaweb_1216_move: the code logs in on kovaweb (was 'KovaLink:')
      at = rl.Vector2((width - rl.measure_text_ex(gui_app.font(), label, size, 1).x) / 2, 12)
      rl.draw_rectangle_rounded(rl.Rectangle(at.x - 12, 4, width - 2 * at.x + 24, size * 1.6), 0.2, 8, rl.BLACK)
      rl.draw_text_ex(gui_app.font(), label, at, size, 1, rl.WHITE)
