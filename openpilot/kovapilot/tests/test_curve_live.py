"""Curve and navigation turn slowdown applied while driving (kova_settingsapply_1203 B, janpoo 2026-12-03 21:50)."""
import time

from openpilot.common.params import Params
from openpilot.kovapilot.config.curve_slowdown_settings import CURVE_SETTING_POLL_NS, CurveSlowdownPreference
from openpilot.kovapilot.config.kova_params import CURVE_SLOWDOWN_KEY, NAV_TURN_SLOWDOWN_KEY, KovaParamsStore, ParamsKovaParamsBackend


def _store(tmp_path):
  params = Params(tmp_path.as_posix())
  store = KovaParamsStore(ParamsKovaParamsBackend(params))
  store.initialize_storage()
  return params, store


def _save(store, key, value):
  time.sleep(0.01)  # a new modification time
  store.update(key, value, store.document()["revision"], is_offroad=False)


def test_curve_change_waits_while_slowing_and_applies_after(tmp_path):
  params, store = _store(tmp_path)
  preference = CurveSlowdownPreference(params)
  assert preference.poll(None, 0) is None  # off, as saved
  _save(store, CURVE_SLOWDOWN_KEY, 1)
  now = CURVE_SETTING_POLL_NS
  assert preference.poll(None, now) is True  # driving, no curve now: at once
  _save(store, CURVE_SLOWDOWN_KEY, 0)
  now += CURVE_SETTING_POLL_NS
  assert preference.poll(None, now, busy=True) is None  # slowing for a curve now: not yet
  now += CURVE_SETTING_POLL_NS
  assert preference.poll(None, now, busy=True) is None
  now += CURVE_SETTING_POLL_NS
  assert preference.poll(None, now, busy=False) is False  # the curve is finished
  assert preference.enabled is False


def test_settings_read_only_when_their_file_changed(tmp_path):
  params, store = _store(tmp_path)
  preference = CurveSlowdownPreference(params, NAV_TURN_SLOWDOWN_KEY)
  now = 0
  for _ in range(5):
    preference.poll(None, now)
    now += CURVE_SETTING_POLL_NS
  assert preference.reads == 1  # the first look, then one stat each
  _save(store, NAV_TURN_SLOWDOWN_KEY, 1)
  assert preference.poll(None, now) is True and preference.reads == 2
