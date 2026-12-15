"""The comma preparing alert in the UI language (janpoo 11/30 07:52: Korean text on the comma screen; 08:45: comma-wide).

selfdrived alerts are English; the UI translates only the events in alert_renderer.TRANSLATED_ALERT_EVENTS, with the
existing .po translations (app_ko.po)."""
from pathlib import Path

from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import EVENTS, ET
from openpilot.selfdrive.ui.onroad import alert_renderer
from openpilot.selfdrive.ui.translations.potools import parse_po
from openpilot.system.ui.lib import multilang as multilang_module
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR

EN = log.OnroadEvent.EventName
TEXT = "Getting Ready"


def test_korean_text_is_in_the_translations():
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app_ko.po")
  assert {entry.msgid: entry.msgstr for entry in entries}[TEXT] == "준비 중"
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app.pot")
  assert TEXT in {entry.msgid for entry in entries}
  assert alert_renderer.TRANSLATED_ALERT_EVENTS["commaPreparing"] == (EVENTS[EN.commaPreparing][ET.PERMANENT].alert_text_1,)


def test_only_listed_alerts_are_translated(monkeypatch):
  monkeypatch.setattr(multilang_module.multilang, "_translations",
                      {"": "header", TEXT: "준비 중", "TAKE CONTROL IMMEDIATELY": "즉시 제어"})
  assert alert_renderer.alert_texts("commaPreparing/permanent", TEXT, "") == ("준비 중", "")
  assert alert_renderer.alert_texts("someAlert/warning", "TAKE CONTROL IMMEDIATELY", "") == ("TAKE CONTROL IMMEDIATELY", "")
  # English UI: no translation entry, the text stays
  monkeypatch.setattr(multilang_module.multilang, "_translations", {})
  assert alert_renderer.alert_texts("commaPreparing/permanent", TEXT, "") == (TEXT, "")
