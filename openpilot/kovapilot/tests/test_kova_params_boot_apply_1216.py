"""Reserved values at boot: the readers that start after the hook see one bundle - all old or all new values
(kova_kovaweb_1216_fix1 고침 4 - 비서실장님 12/16 independent repro on f12d37019: when the KovaParams write failed, openpilot
longitudinal was 1 with always-on steering 0 and both still pending).

A reserved value kept in a stock Params key (openpilot longitudinal: AlphaLongitudinalEnabled, read by card) and the KovaParams
values (read by the KovaParams readers) are put in place by initialize_storage before manager starts any reader. Every case
reads what the readers read - Params.get_bool and KovaParamsStore values - and expects (old, old) or (new, new): a first write
failing (each write), a process stopping in the middle (each step; no exception handling runs) and the next boot, a check
failing in the middle, two failing boots. Putting back failing too is the unresolved case (until the next boot): the mix is
detected and shown (apply_problem, the kovaweb settings document, the error manager_init logs).
KOVA: 예약 반영 — 리더는 옛 묶음 또는 새 묶음만 · 쓰기 실패·중간 끊김·검사 실패·두 번 실패 · 되돌리기도 실패 = 미해결(표시).
"""
from copy import deepcopy

import pytest

from openpilot.kovapilot.config import kova_params
from openpilot.kovapilot.config.kova_params import (APPLIED, APPLY_JOURNAL, KOVA_PARAMS_KEY, KovaParamsApplyFailed, KovaParamsStore,
                                                   KovaParamsValidationError, ParamsKovaParamsBackend)
from openpilot.kovapilot.gateway.kovaweb.settings import WebSettings
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, PARAM as NATIVE_PARAM, NativeLongitudinal

ALWAYS_ON = "steering.always_on"
OLD, NEW = (False, 0), (True, 1)


class Stop(BaseException):
  """The process stops right there (power lost, killed): no exception handling of the hook runs."""


class Params:
  """Params as card and the store use it; plan[key] = what the next puts of key do: ok, fail, stop (before), stop after."""

  def __init__(self, root):
    self.root, self.values, self.plan = root, {}, {}

  def get_param_path(self, key=""):
    return str(self.root / "params" / "d" / key)

  def get(self, key, *args, **kwargs):
    return deepcopy(self.values.get(key))

  def put(self, key, value, block=False):
    action = self.plan[key].pop(0) if self.plan.get(key) else "ok"
    if action == "fail":
      raise OSError(f"cannot write {key}")
    if action == "stop":
      raise Stop(key)
    self.values[key] = deepcopy(value)
    if action == "stop after":
      raise Stop(key)

  def get_bool(self, key, *args, **kwargs):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value), block)


def store(params):
  return KovaParamsStore(ParamsKovaParamsBackend(params))


def readers(params):
  """What card (Params.get_bool AlphaLongitudinalEnabled) and a KovaParams reader (the store's values) see when they start."""
  return params.get_bool(NATIVE_PARAM), store(params).values()[ALWAYS_ON]


def boot(params):
  store(params).initialize_storage()  # manager_init, once per boot


def journal(params):
  return params.root / "params" / APPLY_JOURNAL


@pytest.fixture
def params(tmp_path):
  p = Params(tmp_path)
  (tmp_path / "params" / "d").mkdir(parents=True)
  s = store(p)
  s.initialize_storage()
  revision = s.web_state()["revision"]
  s.reserve(NATIVE_KEY, 1, revision, current=0)  # what kovaweb saves while driving: both for the next boot
  s.reserve(ALWAYS_ON, 1, revision + 1)
  assert readers(p) == OLD and s.pending() == {NATIVE_KEY: 1, ALWAYS_ON: 1}
  return p


def settled_new(params):
  assert readers(params) == NEW
  assert store(params).pending() == {} and not journal(params).exists() and store(params).apply_problem() is None


def test_a_clean_boot_puts_both_in_place(params):
  revision = store(params).web_state()["revision"]
  boot(params)
  settled_new(params)
  assert store(params).web_state()["revision"] == revision + 1 and APPLIED in params.values[KOVA_PARAMS_KEY]


@pytest.mark.parametrize("write", ["journal", NATIVE_PARAM, KOVA_PARAMS_KEY])
def test_a_first_write_failing_leaves_the_old_bundle_and_the_next_boot_applies(params, monkeypatch, write):
  if write == "journal":
    def broken(path, value):
      raise OSError("cannot write the journal")
    monkeypatch.setattr(kova_params, "_write_journal", broken)
  else:
    params.plan[write] = ["fail"]
  with pytest.raises((OSError, KovaParamsApplyFailed)):
    boot(params)
  assert readers(params) == OLD  # what the readers of this boot see
  assert store(params).pending() == {NATIVE_KEY: 1, ALWAYS_ON: 1} and not journal(params).exists()
  monkeypatch.undo()
  boot(params)
  settled_new(params)


def test_the_journal_not_removed_is_finished_at_the_next_boot(params, monkeypatch):
  def broken(path):
    raise OSError("cannot remove the journal")
  monkeypatch.setattr(kova_params, "_remove_journal", broken)
  boot(params)  # all written, only the journal stays
  assert readers(params) == NEW and journal(params).exists() and store(params).apply_problem() is None
  monkeypatch.undo()
  boot(params)
  settled_new(params)


def test_two_failing_boots_keep_the_old_bundle(params):
  for _ in range(2):
    params.plan[KOVA_PARAMS_KEY] = ["fail"]
    with pytest.raises(KovaParamsApplyFailed):
      boot(params)
    assert readers(params) == OLD and store(params).pending() == {NATIVE_KEY: 1, ALWAYS_ON: 1}
  boot(params)
  settled_new(params)


@pytest.mark.parametrize("step", ["while writing the journal", "before the stock key", "after the stock key", "after KovaParams"])
def test_a_process_stopping_in_the_middle_is_finished_by_the_next_boot(params, monkeypatch, step):
  if step == "while writing the journal":
    def stop(path, value):
      raise Stop("journal")
    monkeypatch.setattr(kova_params, "_write_journal", stop)
  else:
    params.plan[{"before the stock key": NATIVE_PARAM, "after the stock key": NATIVE_PARAM,
                 "after KovaParams": KOVA_PARAMS_KEY}[step]] = ["stop" if step == "before the stock key" else "stop after"]
  with pytest.raises(Stop):
    boot(params)
  monkeypatch.undo()
  boot(params)  # the next boot, before any reader
  settled_new(params)


def test_a_check_failing_in_the_middle_writes_nothing(params):
  state = params.values[KOVA_PARAMS_KEY]
  state["values"]["steering.lane_centering"] = "not a value"  # a stored value the check refuses
  before = deepcopy(state)
  with pytest.raises(KovaParamsValidationError):
    boot(params)
  assert params.get_bool(NATIVE_PARAM) is False and params.values[KOVA_PARAMS_KEY] == before  # nothing of the bundle written
  assert not journal(params).exists()


def test_unresolved_putting_back_failing_too_is_detected_and_shown(params):
  """Unresolved (D9): the KovaParams write fails and putting AlphaLongitudinalEnabled back fails as well - this boot's readers
  would see the new longitudinal beside the old KovaParams. It is detected (journal kept, apply_problem 'mixed'), shown (the
  kovaweb settings document) and raised for the log; the next boot finishes it."""
  params.plan[NATIVE_PARAM] = ["ok", "fail"]  # the new value lands, putting the old one back does not
  params.plan[KOVA_PARAMS_KEY] = ["fail"]
  with pytest.raises(KovaParamsApplyFailed, match="half applied"):
    boot(params)
  assert readers(params) == (True, 0)  # the mix
  assert journal(params).exists() and store(params).apply_problem() == {"state": "mixed", "keys": [NATIVE_KEY]}
  native = NativeLongitudinal(params, lambda: (True, params.get_bool(NATIVE_PARAM)), lambda: False)
  assert WebSettings(store(params), native=native).document()["reservedApply"] == {"state": "mixed", "keys": [NATIVE_KEY]}
  boot(params)  # the next boot finishes it before any reader
  settled_new(params)


def test_unresolved_then_cancelled_goes_back_to_the_old_value_at_the_next_boot(params):
  params.plan[NATIVE_PARAM] = ["ok", "fail"]
  params.plan[KOVA_PARAMS_KEY] = ["fail"]
  with pytest.raises(KovaParamsApplyFailed):
    boot(params)
  s = store(params)
  s.cancel_reserved(NATIVE_KEY, s.web_state()["revision"])  # the driver cancels both on kovaweb during that boot
  s.cancel_reserved(ALWAYS_ON, s.web_state()["revision"])
  boot(params)
  assert readers(params) == OLD and store(params).pending() == {} and not journal(params).exists()
  assert store(params).apply_problem() is None
