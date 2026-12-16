"""A boot whose reserved settings were not applied refuses driving assistance (kova_kovaweb_1216_fix3b, D9 A).

janpoo 12/16 D9 A (글 1582710210638778463): a mixed boot whose putting back failed too refuses to turn driving assistance on and the
screen says the settings were not applied - reboot; 12/17 00:48:25 (글 1582786486133195004) '추천대로해' = D13 B, a new KOVA event.
selfdrived reads once at its start (engagement/settings_not_applied.py): the apply journal left and KovaParamsStore.apply_problem() not
None - or a journal that cannot be looked at, or an error on the way - refuse the whole boot: kovaSettingsNotApplied (@117) every step,
an entry block with the small "Settings Not Applied: Reboot" (in Korean KOREAN below, only letters of the UI's Korean font). SET
and the LFA button show the entry block with its sound once, the cruise engagement does not arm always-on lateral and the MAIN does not
turn it on. No journal (replay, tests, a PC, a finished apply): nothing changes.
These tests are new; no older expectation was changed.
KOVA: 설정 반영 실패 부팅 = 주행 보조 켜기 거절(SET·LFA·크루즈 연동·MAIN·자동 크루즈) + 작은 글 · 켜려 하면 거절 알림 · 일지 없으면 그대로.
"""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.bridges.always_lateral_runtime import SETTINGS_NOT_APPLIED, AlwaysLateralRuntime
from openpilot.kovapilot.bridges.auto_engage_runtime import ENTRY_BLOCKING_EVENTS
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsApplyFailed, KovaParamsStore
from openpilot.kovapilot.engagement import settings_not_applied as sna
from openpilot.kovapilot.engagement.settings_not_applied import boot_settings_not_applied
from openpilot.kovapilot.tests.test_always_lateral_runtime import SM as LateralSM, _cp as canfd_cp
from openpilot.kovapilot.tests.test_can_main_steer_1209 import Drive as CanDrive, can_cp
from openpilot.kovapilot.tests.test_kova_params_boot_reread_1216 import (ALWAYS_ON, MIXED, NATIVE_KEY, NATIVE_PARAM, NEW, OLD, Params, boot,
                                                                         journal, journal_fails, readers, store)
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import (EVENT_NAME, EVENTS, ET, AlertSize, AlertStatus, AudibleAlert, Events, Priority,
                                                  VisualAlert)
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.ui.onroad import alert_renderer
from openpilot.selfdrive.ui.translations.potools import parse_po
from openpilot.system.ui.lib import multilang as multilang_module
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations

EN = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState
OP = Path(__file__).resolve().parents[2]
TEXT = "Settings Not Applied: Reboot"
KOREAN = "설정 적용 실패 – 재시작"
UNAVAILABLE = ("openpilot Unavailable", "openpilot 사용 불가")
PERMANENT = "kovaSettingsNotApplied/permanent"
NO_ENTRY = "kovaSettingsNotApplied/noEntry"
KO_FONT = OP / "selfdrive/assets/fonts/NotoSansCJKkr-Regular.otf"


class Recording(Params):
  """The fake Params of test_kova_params_boot_reread_1216 (silent, after, raise by name), every put written down with what it did."""

  def __init__(self, root):
    super().__init__(root)
    self.log = []

  def put(self, key, value, block=False):
    self.log.append((key, value, self.plan[key][0] if self.plan.get(key) else "ok"))
    super().put(key, value, block)


def comma(tmp_path, reserve=True):
  """A comma (its Params folder); with reserve, kovaweb saved both settings for the next boot while driving."""
  p = Recording(tmp_path)
  (tmp_path / "params" / "d").mkdir(parents=True)
  s = store(p)
  s.initialize_storage()
  if reserve:
    revision = s.web_state()["revision"]
    s.reserve(NATIVE_KEY, 1, revision, current=0)
    s.reserve(ALWAYS_ON, 1, revision + 1)
    assert readers(p) == OLD and s.pending() == {NATIVE_KEY: 1, ALWAYS_ON: 1}
  p.log.clear()
  return p


@pytest.fixture
def reserved(tmp_path):
  return comma(tmp_path)


# ***** the event and its alerts *****

def test_the_event_is_117_beside_ours_and_every_other_number_stays():
  names = dict(EN.schema.enumerants)
  assert names["kovaSettingsNotApplied"] == 117 == max(names.values())
  assert sorted(names.values()) == list(range(118))  # one name per number, none skipped
  ours = {"alwaysLateralDisengaged": 107, "alwaysLateralUnavailable": 108, "autoLaneChange": 109, "commaPreparing": 110,
          "doorOpenDriving": 111, "seatbeltUnlatchedDriving": 112, "kovaLeadDeparted": 113, "kovaLeadGo": 114, "kovaSteerYield": 115,
          "alwaysLateralEngaged": 116}
  assert {name: names[name] for name in ours} == ours
  assert SETTINGS_NOT_APPLIED == EN.kovaSettingsNotApplied


def test_alerts_small_text_all_boot_and_the_entry_block_with_its_sound():
  alerts = EVENTS[EN.kovaSettingsNotApplied]
  assert set(alerts) == {ET.PERMANENT, ET.NO_ENTRY}  # no disable, no state change of its own
  small = alerts[ET.PERMANENT]
  assert (small.alert_text_1, small.alert_text_2, small.alert_size, small.alert_status) == (TEXT, "", AlertSize.small, AlertStatus.normal)
  assert (small.priority, small.audible_alert, small.visual_alert, small.creation_delay) == (Priority.LOW, AudibleAlert.none,
                                                                                              VisualAlert.none, 0.)
  block = alerts[ET.NO_ENTRY]
  assert {block.alert_text_1, block.alert_text_2} == {UNAVAILABLE[0], TEXT}  # comma four puts the reason first (stock NoEntryAlert)
  assert (block.alert_size, block.priority, block.audible_alert, block.duration) == (AlertSize.mid, Priority.LOW, AudibleAlert.refuse,
                                                                                  int(3. / DT_CTRL))  # 3 s
  # the refusal sound plays once (soundd: refuse.wav, one loop)
  assert 'AudibleAlert.refuse: ("refuse.wav", 1, MAX_VOLUME),' in (OP / "selfdrive/ui/soundd.py").read_text()


def test_its_block_is_what_the_automatic_engagement_and_the_tesla_presses_read():
  events = Events()
  events.add(EN.kovaSettingsNotApplied)
  # auto_engage_runtime: the automatic cruise, pedal resume and the MAIN start wait while any of these is there
  assert any(events.contains(event_type) for event_type in ENTRY_BLOCKING_EVENTS) and events.contains(ET.NO_ENTRY)
  # card (Tesla automatic cruise): presses only while no onroadEvents entry has noEntry
  assert [(str(e.name), e.noEntry, e.permanent) for e in events.to_msg()] == [("kovaSettingsNotApplied", True, True)]


# ***** the check, state by state *****

def _clean(p, mp):
  assert boot(p) is None


def _finished_journal_left(p, mp):
  journal_fails(mp, "_remove_journal", "silent")  # new and new read back, the journal stays (KovaParams names it finished)
  assert boot(p) is None


def _mixed_silent(p, mp):
  p.plan[KOVA_PARAMS_KEY] = ["silent"]
  p.plan[NATIVE_PARAM] = ["ok", "silent"]
  assert isinstance(boot(p), KovaParamsApplyFailed)


def _mixed_raise(p, mp):
  p.plan[KOVA_PARAMS_KEY] = ["silent"]
  p.plan[NATIVE_PARAM] = ["ok", "raise"]
  assert isinstance(boot(p), KovaParamsApplyFailed)


def _unreadable(p, mp):
  journal(p).write_text("{broken")
  p.plan[KOVA_PARAMS_KEY] = ["silent"]  # the boot cannot finish it forward
  assert isinstance(boot(p), KovaParamsApplyFailed)


def _unverified(p, mp):
  _mixed_silent(p, mp)


def _unfinished(p, mp):
  p.plan[KOVA_PARAMS_KEY] = ["silent"]
  journal_fails(mp, "_remove_journal", "silent")  # old and old read back, the journal could not be removed
  assert isinstance(boot(p), KovaParamsApplyFailed)


# state: (the boot, apply_problem's state, what card and a KovaParams reader see, the journal there, refused)
STATES = {
  "clean apply": (_clean, None, NEW, False, False),
  "finished, journal left": (_finished_journal_left, None, NEW, True, False),
  "mixed (putting back silent)": (_mixed_silent, "mixed", MIXED, True, True),
  "mixed (putting back raised)": (_mixed_raise, "mixed", MIXED, True, True),
  "journalUnreadable": (_unreadable, "journalUnreadable", OLD, True, True),
  "unverified": (_unverified, "unverified", MIXED, True, True),
  "unfinished (the values agree)": (_unfinished, "unfinished", OLD, True, True),
}


@pytest.mark.parametrize("state", list(STATES))
def test_each_state_of_the_boot_apply(reserved, monkeypatch, state):
  setup, want_problem, want_seen, want_journal, want_refused = STATES[state]
  setup(reserved, monkeypatch)
  seen = readers(reserved)
  if state == "unverified":
    reserved.unreadable = {NATIVE_PARAM}  # card's key cannot be read back
  problem = store(reserved).apply_problem()
  assert (seen, (problem or {}).get("state"), journal(reserved).exists()) == (want_seen, want_problem, want_journal)
  assert boot_settings_not_applied(reserved) is want_refused
  if state == "unfinished (the values agree)":
    assert seen == OLD and store(reserved).pending() == {NATIVE_KEY: 1, ALWAYS_ON: 1}  # the old bundle in effect, the apply not ended


def test_a_comma_that_never_reserved_anything_has_no_journal(tmp_path):
  p = comma(tmp_path, reserve=False)
  assert not journal(p).exists() and store(p).apply_problem() is None
  assert boot_settings_not_applied(p) is False


def _raise(*args, **kwargs):
  raise RuntimeError("cannot")


def test_no_journal_is_not_looked_further_even_when_the_store_is_broken(tmp_path, monkeypatch):
  p = comma(tmp_path, reserve=False)
  monkeypatch.setattr(sna, "KovaParamsStore", _raise)
  assert boot_settings_not_applied(p) is False


def test_fail_closed_journal_that_cannot_be_looked_at(tmp_path, monkeypatch):
  p = comma(tmp_path, reserve=False)
  real = os.lstat

  def lstat(path, *a, **k):
    if Path(path) == journal(p):
      raise PermissionError("journal")
    return real(path, *a, **k)
  monkeypatch.setattr(sna.os, "lstat", lstat)
  assert boot_settings_not_applied(p) is True


@pytest.mark.parametrize("where", ["apply_problem", "the store"])
def test_fail_closed_an_error_while_working_it_out(reserved, monkeypatch, where):
  _mixed_silent(reserved, monkeypatch)
  if where == "apply_problem":
    monkeypatch.setattr(KovaParamsStore, "apply_problem", _raise)
  else:
    monkeypatch.setattr(sna, "KovaParamsStore", _raise)
  assert boot_settings_not_applied(reserved) is True


def test_fail_closed_params_without_a_path():
  assert boot_settings_not_applied(SimpleNamespace()) is True


# ***** selfdrived itself on that comma *****

class SM(LateralSM):
  """What selfdrived's step reads here (always-on lateral's messages) and the frame its alerts count."""

  def __init__(self):
    super().__init__()
    self.frame = 0


class PM:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = msg.to_bytes()  # what goes over msgq


class Selfdrived:
  """SelfdriveD on the comma (its Params): __init__'s state, _kova_init itself, then SelfdriveD.step itself each step with the car
  events of that step (data_sample and update_events given). The automatic engagement is left out (its own messages are not in this
  fake): what it reads of this event is test_its_block_is_what_the_automatic_engagement_and_the_tesla_presses_read."""

  def __init__(self, params, cp=None):
    sd = object.__new__(selfdrived_module.SelfdriveD)
    sd.CP = canfd_cp() if cp is None else cp
    sd.params = params
    sd.events, sd.state_machine, sd.AM = Events(), StateMachine(), AlertManager()
    sd.is_metric, sd.personality = True, log.LongitudinalPersonality.standard
    sd.initialized, sd.enabled, sd.active = True, False, False
    sd.events_prev, sd.CS_prev, sd.pm, sd.sm = [], car.CarState.new_message(), PM(), SM()
    sd._kova_init()
    sd.auto_engage = None
    sd.data_sample, sd.update_events = self._sample, self._car_events
    self.sd, self.events = sd, ()
    self.cs = car.CarState.new_message(gearShifter="drive", vEgo=20.0, canValid=True)

  def _sample(self):
    self.sd.sm.frame += 1
    return self.cs

  def _car_events(self, CS):
    self.sd.events.clear()
    for name in self.events:
      self.sd.events.add(name)

  def step(self, *events, lfa=False):
    """One SelfdriveD.step: the selfdriveState sent (read back from its bytes) and the onroadEvents names of the step."""
    self.events = events
    self.cs.buttonEvents = [{"type": "lkas", "pressed": True}] if lfa else []
    self.sd.pm.sent.clear()
    self.sd.step()
    ss = messaging.log_from_bytes(self.sd.pm.sent["selfdriveState"]).selfdriveState
    return ss, [EVENT_NAME[name] for name in self.sd.events.names]

  def steps(self, n, *events, **kwargs):
    return [self.step(*events, **kwargs) for _ in range(n)]


class UI(dict):
  """The UI's SubMaster as get_alert reads it: a selfdriveState that came this frame."""

  def __init__(self, ss):
    super().__init__(selfdriveState=ss)
    self.updated = {"selfdriveState": True}


@pytest.fixture
def korean(monkeypatch):
  """The Korean UI: the real app_ko.po (Multilang.setup reads it so), the UI started before this selfdriveState."""
  translations, _ = load_translations(TRANSLATIONS_DIR.joinpath("app_ko.po"))
  monkeypatch.setattr(multilang_module.multilang, "_translations", translations)
  monkeypatch.setattr(alert_renderer.ui_state, "received_since_started", lambda service: True)
  return translations


def shown(ss):
  """What the comma screen draws for this selfdriveState (alert_renderer.get_alert, as AlertRenderer._render)."""
  alert = alert_renderer.get_alert(UI(ss))
  return None if alert is None else (alert.alert_type, alert.text1, alert.text2)


def block_in(translations):
  block = EVENTS[EN.kovaSettingsNotApplied][ET.NO_ENTRY]
  return NO_ENTRY, translations[block.alert_text_1], translations[block.alert_text_2]


def test_the_two_failures_in_one_boot_then_set_and_lfa_refused_on_the_screen(reserved, korean):
  reserved.plan[KOVA_PARAMS_KEY] = ["silent"]  # 1. the save: KovaParams (the next revision, no pending) does not land
  reserved.plan[NATIVE_PARAM] = ["ok", "silent"]  # 2. the stock key lands new, then putting it back does not land
  logged = boot(reserved)
  # both failure points reached, in this order, in one boot
  assert [(key, action) for key, _, action in reserved.log] == [(NATIVE_PARAM, "ok"), (KOVA_PARAMS_KEY, "silent"), (NATIVE_PARAM, "silent")]
  assert [value for key, value, _ in reserved.log if key == NATIVE_PARAM] == [True, False]  # new, then back to old
  assert reserved.plan == {KOVA_PARAMS_KEY: [], NATIVE_PARAM: []}
  assert isinstance(logged, KovaParamsApplyFailed) and "half applied" in str(logged)
  # read again: mixed, the journal kept
  assert readers(reserved) == MIXED and journal(reserved).exists()
  assert store(reserved).apply_problem() == {"state": "mixed", "keys": [NATIVE_KEY]}

  sd = Selfdrived(reserved)
  assert sd.sd.settings_not_applied is True
  ss, names = sd.step()
  assert "kovaSettingsNotApplied" in names and not ss.engageable
  assert shown(ss) == (PERMANENT, KOREAN, "")  # the small text from the start
  sd.steps(10)

  # SET (released: the car events' buttonEnable): refused, the entry block with its sound
  ss, names = sd.step(EN.buttonEnable)
  assert not sd.sd.enabled and sd.sd.state_machine.state == State.disabled
  assert (ss.alertType, ss.alertSound) == (NO_ENTRY, AudibleAlert.refuse)
  assert shown(ss) == block_in(korean)
  rows = sd.steps(299)  # the block stays its 3 s, then the small text again
  assert all(row[0].alertType == NO_ENTRY for row in rows[:298]) and not sd.sd.enabled
  ss, _ = sd.steps(3)[-1]
  assert shown(ss) == (PERMANENT, KOREAN, "") and ss.alertSound == AudibleAlert.none

  # LFA: always-on lateral not on, the same entry block with its sound
  ss, names = sd.step(lfa=True)
  assert not sd.sd.always_lateral.engaged and not sd.sd.always_lateral.active
  assert "alwaysLateralEngaged" not in names
  assert (ss.alertType, ss.alertSound) == (NO_ENTRY, AudibleAlert.refuse)
  assert shown(ss) == block_in(korean)
  rows = sd.steps(50)
  assert not sd.sd.always_lateral.engaged and not sd.sd.enabled
  assert {row[0].alertType for row in rows} == {NO_ENTRY}


def test_the_same_comma_without_a_journal_engages_on_set_and_on_lfa(tmp_path, korean):
  """The harness itself: the same steps on a comma whose apply finished - SET engages, LFA turns always-on lateral on, no event."""
  p = comma(tmp_path)
  assert boot(p) is None and not journal(p).exists()
  sd = Selfdrived(p)
  assert sd.sd.settings_not_applied is False
  ss, names = sd.step()
  assert "kovaSettingsNotApplied" not in names and ss.engageable and shown(ss) is None
  sd.step(EN.buttonEnable)
  assert sd.sd.enabled and sd.sd.state_machine.state == State.enabled

  sd2 = Selfdrived(p)
  sd2.steps(5)
  ss, names = sd2.step(lfa=True)
  assert sd2.sd.always_lateral.engaged and "kovaSettingsNotApplied" not in names and ss.alertType != NO_ENTRY


@pytest.mark.parametrize("state", ["journalUnreadable", "unverified", "unfinished (the values agree)"])
def test_the_other_refused_states_refuse_set_and_lfa_too(reserved, monkeypatch, korean, state):
  setup = STATES[state][0]
  setup(reserved, monkeypatch)
  if state == "unverified":
    reserved.unreadable = {NATIVE_PARAM}
  sd = Selfdrived(reserved)
  reserved.unreadable = set()
  sd.steps(5)
  ss, _ = sd.step(EN.buttonEnable)
  assert not sd.sd.enabled and shown(ss) == block_in(korean)
  sd.steps(310)
  ss, _ = sd.step(lfa=True)
  assert not sd.sd.always_lateral.engaged and shown(ss) == block_in(korean)


# ***** always-on lateral: every way it turns on *****

def _refused(*names):
  events = Events()
  for name in names:
    events.add(name)
  return events


@pytest.mark.parametrize("refused", [False, True])
def test_the_cruise_engagement_does_not_arm_always_on_lateral(refused):
  """The cruise link (a cruise engagement arms always-on lateral): refused too - openpilot cannot engage in such a boot anyway (the entry
  block), this is the second lock. Without the event as before."""
  rt = AlwaysLateralRuntime(canfd_cp())
  sm, cs = LateralSM(), car.CarState.new_message(gearShifter="drive", vEgo=20.0)
  names = (EN.kovaSettingsNotApplied,) if refused else ()
  rt.update(cs, sm, _refused(*names), True)  # openpilot engaged in this step (the cruise engagement)
  assert rt.engaged is (not refused)
  rt.update(cs, sm, _refused(*names), False)  # cruise ended
  assert rt.engaged is (not refused) and rt.refused_press is False


@pytest.mark.parametrize("refused", [False, True])
def test_the_lfa_button_does_not_turn_it_on_and_says_so(refused):
  rt = AlwaysLateralRuntime(canfd_cp())
  sm, cs = LateralSM(), car.CarState.new_message(gearShifter="drive", vEgo=20.0)
  names = (EN.kovaSettingsNotApplied,) if refused else ()
  cs.buttonEvents = [{"type": "lkas", "pressed": True}]
  rt.update(cs, sm, _refused(*names), False)
  assert rt.engaged is (not refused) and rt.refused_press is refused
  cs.buttonEvents = []
  rt.update(cs, sm, _refused(*names), False)
  assert rt.refused_press is False  # only the step of the press


def test_another_entry_block_refuses_lfa_silently_as_before():
  """Only this event makes the LFA press show the block (a door, a belt or any other entry block refuse it as before, no alert)."""
  rt = AlwaysLateralRuntime(canfd_cp())
  sm, cs = LateralSM(), car.CarState.new_message(gearShifter="drive", vEgo=20.0)
  cs.buttonEvents = [{"type": "lkas", "pressed": True}]
  rt.update(cs, sm, _refused(EN.doorOpen), False)
  assert not rt.engaged and rt.refused_press is False


@pytest.mark.parametrize("refused", [False, True])
def test_the_can_main_does_not_turn_it_on(refused):
  """A Hyundai/Kia CAN car whose cruise MAIN is the steering switch (kova_canmain_1209): the driver MAIN press is refused too."""
  d = CanDrive(can_cp())
  names = (EN.kovaSettingsNotApplied,) if refused else ()
  d.step(*names, main_press=True)
  d.step(*names, n=4)
  d.cs.cruiseState.available = True
  d.step(*names, n=3)
  assert d.rt.engaged is (not refused)


# ***** what the screen draws *****

def test_korean_text_in_the_translations_and_in_the_ui_font():
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app_ko.po")
  assert {entry.msgid: entry.msgstr for entry in entries}[TEXT] == KOREAN
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app.pot")
  assert TEXT in {entry.msgid for entry in entries}
  assert alert_renderer.TRANSLATED_ALERT_EVENTS["kovaSettingsNotApplied"] == (TEXT,)
  # every letter the Korean screen draws for it is in the UI's Korean font (a subset: a letter it lacks draws as '?'). The words asked for
  # (설정 반영 실패 — 재부팅) have 반, 팅 and the long dash outside it: the same meaning in its letters, the stock word for reboot (재시작)
  from fontTools.ttLib import TTFont
  cmap = TTFont(KO_FONT).getBestCmap()
  for text in (KOREAN, UNAVAILABLE[1]):
    assert [ch for ch in text if not ch.isspace() and ord(ch) not in cmap] == []
  assert [ch for ch in "설정 반영 실패 — 재부팅" if not ch.isspace() and ord(ch) not in cmap] == ["반", "—", "팅"]
  # the English text needs no letter outside ASCII (the English fonts load ASCII and the .po letters)
  assert TEXT.isascii()


def test_english_ui_shows_the_english_text(monkeypatch):
  monkeypatch.setattr(multilang_module.multilang, "_translations", {})
  assert alert_renderer.alert_texts(PERMANENT, TEXT, "") == (TEXT, "")
  assert alert_renderer.alert_texts(NO_ENTRY, UNAVAILABLE[0], TEXT) == (UNAVAILABLE[0], TEXT)


@pytest.mark.parametrize("order", ["comma 3X", "comma four"])
def test_both_screens_translate_both_lines_of_the_block(korean, order):
  pair = (UNAVAILABLE[0], TEXT) if order == "comma 3X" else (TEXT, UNAVAILABLE[0])
  want = (UNAVAILABLE[1], KOREAN) if order == "comma 3X" else (KOREAN, UNAVAILABLE[1])
  assert alert_renderer.alert_texts(NO_ENTRY, *pair) == want


# ***** wiring *****

def test_selfdrived_reads_it_once_at_the_start_and_adds_it_before_the_automatic_engagement():
  addon = (OP / "kovapilot/addon/selfdrived.py").read_text()
  init = addon[addon.index("  def _kova_init(self)"):addon.index("  def _kova_dm_disabled(self)")]
  assert init.count("self.settings_not_applied = boot_settings_not_applied(self.params)") == 1
  before = addon[addon.index("  def _kova_before_state(self, CS)"):addon.index("  def _kova_settings_refused_press(self)")]
  assert before.index("self.events.add(EventName.kovaSettingsNotApplied)") < before.index("self.auto_engage.update(")
  stock = (OP / "selfdrive/selfdrived/selfdrived.py").read_text()
  assert "kovaSettingsNotApplied" not in stock and "settings_not_applied" not in stock  # the stock file: no new line
  assert stock.index("driver_enable, was_enabled = self._kova_before_state(CS)") < \
    stock.index("self.enabled, self.active = self.state_machine.update(self.events)")
