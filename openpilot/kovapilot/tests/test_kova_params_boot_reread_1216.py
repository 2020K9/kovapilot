"""Reserved values at boot, every write read back (kova_kovaweb_1216_fix3 [검토 고침 S1·S2·S3] - 비서실장님 12/16 19:47 independent
review of e56ef65ef: the stock Params.put returns without writing on an I/O error (common/params.cc gives -1, params_c.cc passes the
int on, params.py drops it - last_error only for a C++ exception), so the OSError fakes of fix1 were not the real contract. Their
repro: a KovaParams put that did not write left (longitudinal True, always-on 0) with the journal gone and apply_problem None (S1); a
KovaParams write that landed and then raised put only the stock key back - (False, 1), pending {} (S2); a journal that cannot be
read was hidden - apply_problem None (S3).)

This fake Params does what a real write can do, each by name: silent (not written, returns as if it were), after (written, then
an error), raise (not written, an error). Each of the five writes of the boot apply - the journal, the stock key
(AlphaLongitudinalEnabled, read by card), KovaParams (read by the KovaParams readers), putting the stock key back, removing the
journal - fails each way; what the readers then see (Params.get_bool and the store's values) is one bundle, old and old or new and
new, or the problem is shown (apply_problem not None) with the journal kept. The next boot finishes it. A journal that cannot be
read (empty, not JSON, a key missing) is a problem until a boot has put the reserved values in place forward and read them back.
KOVA: 예약 반영 쓰기 다섯 곳마다 실제 실패 셋(조용히 안 씀·쓴 뒤 오류·안 쓰고 오류) → 리더는 옛·옛/새·새, 아니면 문제 표시 + 일지 남김 ·
깨진 일지 셋 → 문제 표시 · 앞으로 끝낼 수 있으면 끝냄.
"""
import ast
import inspect
import json
import re
import textwrap
from copy import deepcopy
from pathlib import Path

import pytest

from openpilot.kovapilot.config import kova_params
from openpilot.kovapilot.config.kova_params import (APPLIED, APPLY_JOURNAL, KOVA_PARAMS_KEY, KovaParamsApplyFailed, KovaParamsStore,
                                                   KovaParamsValidationError, ParamsKovaParamsBackend)
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, PARAM as NATIVE_PARAM

ALWAYS_ON = "steering.always_on"
OLD, NEW, MIXED = (False, 0), (True, 1), (True, 0)
CONTRACTS = ("silent", "after", "raise")
WRITES = ("journal", "stock key", "KovaParams", "putting back", "journal removal")
STATIC = Path(kova_params.__file__).parent.parent / "gateway" / "kovaweb" / "static"
HANGUL = re.compile(r"[가-힣]")


class Params:
  """Params as card, the KovaParams readers and the store use it. plan[key] = what the next puts of key do: ok, or the three ways a
  real write goes wrong - silent (not written, returns: an I/O error), after (written, then an error), raise (not written, an error)."""

  def __init__(self, root):
    self.root, self.values, self.plan, self.unreadable = root, {}, {}, set()

  def get_param_path(self, key=""):
    return str(self.root / "params" / "d" / key)

  def get(self, key, *args, **kwargs):
    if key in self.unreadable:
      raise OSError(f"cannot read {key}")
    return deepcopy(self.values.get(key))

  def put(self, key, value, block=False):
    action = self.plan[key].pop(0) if self.plan.get(key) else "ok"
    if action == "silent":
      return None
    if action == "raise":
      raise OSError(f"cannot write {key}")
    self.values[key] = deepcopy(value)
    if action == "after":
      raise OSError(f"{key} written, then an error")

  def get_bool(self, key, *args, **kwargs):
    if key in self.unreadable:
      raise OSError(f"cannot read {key}")
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value), block)


def store(params):
  return KovaParamsStore(ParamsKovaParamsBackend(params))


def readers(params):
  """What card (Params.get_bool AlphaLongitudinalEnabled) and a KovaParams reader (the store's values) see when they start."""
  return params.get_bool(NATIVE_PARAM), store(params).values()[ALWAYS_ON]


def boot(params):
  """manager_init, once per boot: the error it logs (None: none)."""
  try:
    store(params).initialize_storage()
  except KovaParamsApplyFailed as exc:
    return exc
  return None


def journal(params):
  return params.root / "params" / APPLY_JOURNAL


def journal_fails(monkeypatch, name, contract):
  """The journal write (_write_journal) or removal (_remove_journal) going wrong one of the three ways."""
  real = getattr(kova_params, name)

  def broken(*args):
    if contract == "silent":
      return None
    if contract == "raise":
      raise OSError(f"{name}: cannot")
    real(*args)
    raise OSError(f"{name}: done, then an error")
  monkeypatch.setattr(kova_params, name, broken)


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


# (write, how) -> what the readers of that boot see, apply_problem's state (None: none), the journal still there, an error logged
EXPECTED = {
  ("journal", "silent"): (OLD, None, False, True),
  ("journal", "after"): (NEW, None, False, False),
  ("journal", "raise"): (OLD, None, False, True),
  ("stock key", "silent"): (OLD, None, False, True),
  ("stock key", "after"): (NEW, None, False, False),
  ("stock key", "raise"): (OLD, None, False, True),
  ("KovaParams", "silent"): (OLD, None, False, True),  # S1: before fix3 (True, 0), journal gone, problem None
  ("KovaParams", "after"): (NEW, None, False, False),  # S2: before fix3 (False, 1), pending {}, problem None
  ("KovaParams", "raise"): (OLD, None, False, True),
  ("putting back", "silent"): (MIXED, "mixed", True, True),  # the unresolved case (D9): shown, the journal kept
  ("putting back", "after"): (OLD, None, False, True),
  ("putting back", "raise"): (MIXED, "mixed", True, True),
  ("journal removal", "silent"): (NEW, None, True, False),  # finished (KovaParams names the journal): the next boot removes it
  ("journal removal", "after"): (NEW, None, False, False),
  ("journal removal", "raise"): (NEW, None, True, False),
}


@pytest.mark.parametrize("contract", CONTRACTS)
@pytest.mark.parametrize("write", WRITES)
def test_every_boot_write_failing_each_real_way_leaves_one_bundle_or_a_shown_problem(params, monkeypatch, write, contract):
  revision = store(params).web_state()["revision"]
  if write == "journal":
    journal_fails(monkeypatch, "_write_journal", contract)
  elif write == "stock key":
    params.plan[NATIVE_PARAM] = [contract]
  elif write == "KovaParams":
    params.plan[KOVA_PARAMS_KEY] = [contract]
  elif write == "putting back":
    params.plan[KOVA_PARAMS_KEY] = ["silent"]  # KovaParams does not land, so the stock key goes back - and that write fails
    params.plan[NATIVE_PARAM] = ["ok", contract]
  else:
    journal_fails(monkeypatch, "_remove_journal", contract)
  logged = boot(params)
  seen, problem = readers(params), store(params).apply_problem()
  # whatever happened: one bundle - or the problem is shown and the journal kept (the D9 blocking reads apply_problem)
  assert seen in (OLD, NEW) or (problem is not None and journal(params).exists()), (seen, problem)
  want_seen, want_problem, want_journal, want_logged = EXPECTED[(write, contract)]
  assert seen == want_seen
  assert (problem or {}).get("state") == want_problem, problem
  assert journal(params).exists() is want_journal
  assert (logged is not None) is want_logged, logged
  if seen == NEW:
    assert store(params).pending() == {} and store(params).web_state()["revision"] == revision + 1
  if seen == OLD:
    assert store(params).pending() == {NATIVE_KEY: 1, ALWAYS_ON: 1} and store(params).web_state()["revision"] == revision
  monkeypatch.undo()
  params.plan.clear()
  assert boot(params) is None  # the next boot, nothing failing: both new, before any reader
  settled_new(params)


def test_a_failed_apply_whose_journal_cannot_be_removed_is_shown_not_fine(params, monkeypatch):
  """Old and old read back, but the journal stays (its removal did nothing): not shown as fine - apply_problem 'unfinished'."""
  params.plan[KOVA_PARAMS_KEY] = ["silent"]
  journal_fails(monkeypatch, "_remove_journal", "silent")
  assert boot(params) is not None
  assert readers(params) == OLD and journal(params).exists()
  assert store(params).apply_problem() == {"state": "unfinished", "keys": []}
  monkeypatch.undo()
  assert boot(params) is None
  settled_new(params)


def test_putting_back_failing_then_the_next_write_also_silent_stays_shown(params):
  """Two boots on a store that keeps not writing: the mix is never shown as fine, and a boot that can write finishes it."""
  params.plan[KOVA_PARAMS_KEY] = ["silent"]
  params.plan[NATIVE_PARAM] = ["ok", "silent"]
  assert "half applied" in str(boot(params))
  params.plan[KOVA_PARAMS_KEY] = ["silent"]
  params.plan[NATIVE_PARAM] = ["silent", "silent"]
  assert boot(params) is not None
  assert readers(params) == MIXED and journal(params).exists()
  assert store(params).apply_problem() == {"state": "mixed", "keys": [NATIVE_KEY]}
  params.plan.clear()
  assert boot(params) is None
  settled_new(params)


BROKEN = {
  "empty file": "",
  "not JSON": "{broken",
  "a key missing": json.dumps({"stock": {NATIVE_KEY: {"old": 0, "new": 1}}}),  # no id
  "an old value missing": json.dumps({"id": "0011223344556677", "stock": {NATIVE_KEY: {"new": 1}}}),
}


@pytest.mark.parametrize("form", list(BROKEN))
def test_a_journal_that_cannot_be_read_is_a_problem_until_a_boot_finishes_it_forward(params, form):
  journal(params).write_text(BROKEN[form])
  assert store(params).apply_problem() == {"state": "journalUnreadable", "keys": []}  # S3: before fix3 None
  assert boot(params) is None  # the reserved values put in place forward and read back new: then it goes
  settled_new(params)


@pytest.mark.parametrize("form", list(BROKEN))
def test_a_journal_that_cannot_be_read_stays_when_the_boot_cannot_finish_forward(params, form):
  journal(params).write_text(BROKEN[form])
  params.plan[KOVA_PARAMS_KEY] = ["silent"]
  logged = boot(params)
  assert logged is not None and "cannot be read" in str(logged)
  assert readers(params) == OLD  # put back - but old and old does not count with the old values unknown
  assert journal(params).read_text() == BROKEN[form]  # not removed, not replaced
  assert store(params).apply_problem() == {"state": "journalUnreadable", "keys": []}
  assert boot(params) is None
  settled_new(params)


def test_a_journal_that_cannot_be_read_beside_a_mixed_boot_is_finished_forward(params):
  """The stock key already holds the new value (an earlier boot left the mix) and the journal cannot be read: forward."""
  params.values[NATIVE_PARAM] = True
  journal(params).write_text("{broken")
  assert readers(params) == MIXED and store(params).apply_problem()["state"] == "journalUnreadable"
  assert boot(params) is None
  settled_new(params)


def test_a_journal_that_cannot_be_read_and_kovaparams_that_cannot_be_decoded_stay_shown(params):
  journal(params).write_text("")
  params.values[KOVA_PARAMS_KEY] = {"schemaVersion": 99}
  with pytest.raises(KovaParamsValidationError):
    store(params).initialize_storage()
  assert journal(params).read_text() == ""
  assert ParamsKovaParamsBackend(params).journal_path() == journal(params)
  assert KovaParamsStore(ParamsKovaParamsBackend(params)).apply_problem() == {"state": "journalUnreadable", "keys": []}


def test_a_left_journal_with_stores_that_cannot_be_read_is_unverified(params):
  params.plan[KOVA_PARAMS_KEY] = ["silent"]
  params.plan[NATIVE_PARAM] = ["ok", "raise"]
  boot(params)  # the mix, the journal kept
  s = store(params)
  params.unreadable = {NATIVE_PARAM}  # card's key cannot be read
  assert s.apply_problem() == {"state": "unverified", "keys": []}
  params.unreadable = {KOVA_PARAMS_KEY}  # KovaParams cannot be read
  assert s.apply_problem() == {"state": "unverified", "keys": []}
  params.unreadable = set()
  assert s.apply_problem() == {"state": "mixed", "keys": [NATIVE_KEY]}


def test_no_journal_is_no_problem_whatever_kovaparams_holds(tmp_path):
  """Where no boot apply ever ran (replay, tests, PC): no journal - apply_problem None, also with KovaParams missing or odd."""
  p = Params(tmp_path)
  (tmp_path / "params" / "d").mkdir(parents=True)
  assert store(p).apply_problem() is None
  p.values[KOVA_PARAMS_KEY] = {"schemaVersion": 99}
  assert store(p).apply_problem() is None


def test_a_clean_boot_writes_each_key_once_and_reads_each_back(params):
  """Nothing failing: the same writes as before (journal, the stock key, KovaParams, the journal goes) - reading back adds none."""
  puts = []
  real = params.put

  def counted(key, value, block=False):
    puts.append(key)
    real(key, value, block)
  params.put = counted
  assert boot(params) is None
  assert puts == [NATIVE_PARAM, KOVA_PARAMS_KEY]
  assert APPLIED in params.values[KOVA_PARAMS_KEY]
  settled_new(params)


def test_every_apply_problem_reads_in_korean_on_kovaweb():
  """Every state apply_problem() gives - its own dict and the _problem() ones (fix3) - has its Korean line in kovaweb.js (the form of
  test_kovaweb_screen_text_1216); none says something was stopped (D9 A is not in yet: D13)."""
  states = set()
  for node in ast.walk(ast.parse(textwrap.dedent(inspect.getsource(KovaParamsStore.apply_problem)))):
    if isinstance(node, ast.Dict):
      for key, value in zip(node.keys, node.values, strict=True):
        if isinstance(key, ast.Constant) and key.value == "state":
          states |= {v.value for v in ((value.body, value.orelse) if isinstance(value, ast.IfExp) else (value,))}
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "_problem":
      states.add(node.args[0].value)
  assert states == {"unfinished", "mixed", "journalUnreadable", "unverified"}
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  block = re.search(r"const RESERVED_APPLY = \{(.*?)\};", js, re.S)
  lines = dict(re.findall(r'(\w+): "([^"]*)"', block.group(1)))
  assert states <= set(lines) and all(HANGUL.search(lines[s]) for s in states)
  assert not any("막" in lines[s] for s in states)
  assert 'state !== "unfinished" ? "error"' in js  # only the old values in effect is a warning, the rest an error
