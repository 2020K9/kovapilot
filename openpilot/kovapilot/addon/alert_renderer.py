"""KOVA addon for selfdrive/ui/onroad/alert_renderer.py: the selfdrived alerts the UI shows in its language.

The stock file keeps `from openpilot.kovapilot.addon.alert_renderer import TRANSLATED_ALERT_EVENTS, alert_texts` (the
name stays readable there) and one call in get_alert. The texts are in selfdrive/ui/translations/app_*.po.
KOVA: 화면 언어로 보이는 우리 알림 — 순정 alert_renderer.py 는 가져오기 + get_alert 두 줄.
"""
from openpilot.system.ui.lib.multilang import tr, tr_noop

# KOVA: selfdrived alerts shown in the UI language (the texts are in translations/app_*.po)
TRANSLATED_ALERT_EVENTS = {
  "commaPreparing": (tr_noop("Getting Ready"),),
  # KOVA steering.lane_change_mode: the navigation reports the outermost lane (other autoLaneChange texts have no translation)
  "autoLaneChange": (tr_noop("Leftmost Lane: No Auto Lane Change"), tr_noop("Rightmost Lane: No Auto Lane Change")),
  # KOVA: the driver's door or belt while driving with openpilot steering (janpoo 11/30 15:06), the entry block too
  # ("openpilot Unavailable" / "Door Open")
  "doorOpenDriving": (tr_noop("Door Open"), tr_noop("Close the Door")),
  "seatbeltUnlatchedDriving": (tr_noop("Seatbelt Unlatched"), tr_noop("Fasten Your Seatbelt")),
  # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): openpilot steering paused for the driver more than 3 s (Tesla HW4.5)
  "kovaSteerYield": (tr_noop("Yielding Steering"),),
  # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): a boot whose reserved settings were not applied, the small text and the entry block
  # ("openpilot Unavailable" / "Settings Not Applied: Reboot")
  "kovaSettingsNotApplied": (tr_noop("Settings Not Applied: Reboot"),),
}


def alert_texts(alert_type: str, text1: str, text2: str) -> tuple[str, str]:
  """KOVA: the texts of a selfdrived alert, in the UI language for the events in TRANSLATED_ALERT_EVENTS."""
  if alert_type.split("/", maxsplit=1)[0] not in TRANSLATED_ALERT_EVENTS:
    return text1, text2
  # tr("") would return the .po header
  return (tr(text1) if text1 else text1), (tr(text2) if text2 else text2)
