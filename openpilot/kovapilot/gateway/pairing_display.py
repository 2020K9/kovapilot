"""Local owner-code banner on Home and at a verified stop. Never send alert contents to telemetry or screen recordings."""

import re

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.gateway.pairing_stop import OFFROAD_ALERT, may_show, stopped

# KOVA kova_pairui_1217: one record per UI process; the overlay retries every second, so later failures stay silent.
_failure_logged = False


def _log_first_failure(exc):
  global _failure_logged
  if _failure_logged:
    return
  _failure_logged = True
  try:
    # The exception class name only: never the code, the exception message or a traceback.
    cloudlog.event("kova_pairing_display_failed", error=True, exc_type=type(exc).__name__)
  except Exception:
    pass  # logging must not stop the UI loop either


class PairingDisplay:
  def __init__(self):
    self.retry_after = 0
    self.next_read = 0
    self.alert = None

  def visible(self, ui, now, recording):
    if recording or (ui.started and not may_show(ui.sm, now)):
      self.alert = None
      return None
    if now >= self.next_read:
      self.next_read = now + 200_000_000
      self.alert = ui.params.get(OFFROAD_ALERT)
    alert = self.alert
    if not isinstance(alert, dict) or not isinstance(alert.get("deadlineNs"), int) or now >= alert["deadlineNs"]:
      return None
    if not ui.started and not ui.params.get_bool("IsOffroad"):
      return None  # An unstarted UI alone is not proof the vehicle is offroad.
    code = alert.get("extra")
    return code if isinstance(code, str) and re.fullmatch(r"[0-9]{6}", code) else None

  def render(self, ui, now, recording):
    if now < self.retry_after:
      return
    try:
      code = self.visible(ui, now, recording)
      if code is not None:
        self._draw(code, not ui.started or stopped(ui.sm, now))
    except Exception as exc:
      # A broken optional overlay must not interrupt the UI loop. Never log the code or the renderer's exception text.
      self.alert = None
      self.retry_after = now + 1_000_000_000
      _log_first_failure(exc)

  @staticmethod
  def _draw(code, parked):
    import raylib_nb as rl
    from openpilot.system.ui.lib.application import FONT_SCALE, font_fallback, gui_app
    font = gui_app.font()
    if not parked:
      rl.draw_text_ex(font, f"kovaweb {code}", rl.Vector2(16, 12), 26, 1, rl.WHITE)
      return
    width = gui_app.width
    size = 38 if width < 1400 else 58
    from openpilot.system.ui.lib.multilang import tr
    label = f"{tr('Owner registration code')}: {code}"
    # Match draw_text_ex's scale and fallback, without caching a credential or a hash of it.
    extent = rl.measure_text_ex(font_fallback(font), label, size * FONT_SCALE, 1).x  # noqa: TID251
    at = rl.Vector2((width - extent) / 2, 12)
    rl.draw_rectangle_rounded(rl.Rectangle(at.x - 12, 4, extent + 24, size * 1.6), 0.2, 8, rl.BLACK)
    rl.draw_text_ex(font, label, at, size, 1, rl.WHITE)
