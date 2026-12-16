"""KOVA addon for selfdrive/ui/onroad/driver_state.py: the comma 3/3X 'DM OFF' circle while our driver monitoring is switched off
(320026f4d 'feat: add session driver monitoring disable'), as a mixin of the stock DriverStateRenderer (kova_up10_1215 5부 — 화면 hook).

The stock file keeps `class DriverStateRenderer(DriverStateAddon, Widget)`, `self._kova_init()` at the end of its __init__, the off
case in its visible condition (dm_off_shown), the replacing branch at the top of _render (the circle is drawn in place of the face, not
after it) and the early return of _update_state, each marked # KOVA. Same code as when it was inside driver_state.py.
KOVA: 콤마 3/3X 감시 꺼짐 'DM OFF' 원(믹스인) — 순정 driver_state.py 는 보이는 조건 한 줄 + _render 첫 갈래 + _update_state 갈래 + __init__ 한 줄.
"""
import raylib_nb as rl

from openpilot.cereal import custom
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

DM_ON = custom.KovaDriverMonitoring.DisableReason.none


def dm_off_shown(ui_state) -> bool:
  """KOVA (320026f4d): shown also without driverStateV2 while this drive's driverMonitoringState says our monitoring is off."""
  return ui_state.received_since_started("kovaDriverMonitoring") and ui_state.sm["kovaDriverMonitoring"].disableReason != DM_ON


class DriverStateAddon:
  def _kova_init(self):
    self.disable_reason = DM_ON
    self.font = gui_app.font(FontWeight.BOLD)

  def _kova_dm_off_render(self) -> bool:
    """The red 'DM OFF' circle in place of the face while our monitoring is off; False (draw the face) otherwise."""
    if self.disable_reason == DM_ON:
      return False
    from openpilot.selfdrive.ui.onroad.driver_state import BTN_SIZE  # the stock file, which imports this one
    rl.draw_circle(int(self.position_x), int(self.position_y), BTN_SIZE // 2, rl.Color(150, 0, 0, 220))
    label = "DM OFF"
    size = 32
    bounds = measure_text_cached(self.font, label, size)
    rl.draw_text_ex(self.font, label, rl.Vector2(self.position_x - bounds.x / 2, self.position_y - size / 2),
                    size, 0, rl.WHITE)
    return True

  def _kova_dm_off_update(self, sm) -> bool:
    """Reads the off state (kovaDriverMonitoring); while off only the circle's place is updated (True: the stock face update is
    skipped)."""
    self.disable_reason = sm["kovaDriverMonitoring"].disableReason
    if self.disable_reason == DM_ON:
      return False
    self.is_active = False
    self._pre_calculate_drawing_elements()
    return True
