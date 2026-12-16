"""kovaweb settings: two saves with one revision - the refused one (409) changes nothing, also outside KovaParams
(kova_kovaweb_1216_fix1 고침 3 - 비서실장님 12/16 independent repro on f12d37019: conflicting_auto_update_response=409 with
auto_update_value_changed_despite_409 True).

The automatic update branch checked the revision, saved DisableUpdates (and dropped a downloaded update) and moved the revision
as three separate steps. Now the check, the outside change and the next revision are one step under the store lock; the
downloaded update is dropped only once the revision is written; a failed outside change or revision write puts DisableUpdates
back with the revision unchanged. A second request is let in at fixed points of the first one (after its revision check, before
its outside change; after its outside change, before the revision) - for every branch of WebSettings.save and cancel: exactly
one wins (revision +1, once), the other is 409 and its DisableUpdates, UpdateAvailable, UpdaterFetchAvailable and overlay ready
file (everything auto_update.save touches) are not changed.
KOVA: 겹친 저장 — 진 요청(409) 곁일 0 · 이긴 요청만 · revision +1 한 번 · 곁일·revision 쓰기 실패면 되돌림.
"""
import threading
from copy import deepcopy
from pathlib import Path

import pytest

from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsRevisionConflict, KovaParamsStore
from openpilot.kovapilot.gateway.auto_update import KEY as AUTO_UPDATE_KEY, AutoUpdate
from openpilot.kovapilot.gateway.kovaweb.settings import WebSettings
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, PARAM as NATIVE_PARAM, NativeLongitudinal

OUTSIDE = ("DisableUpdates", "UpdateAvailable", "UpdaterFetchAvailable")  # the Params auto_update.save touches (+ the ready file)


class Params:
  def __init__(self):
    self.values = {"DisableUpdates": False, "UpdateAvailable": True, "UpdaterFetchAvailable": True}
    self.fail = set()

  def get(self, key, *args, **kwargs):
    return deepcopy(self.values.get(key))

  def put(self, key, value, block=False):
    if key in self.fail:
      raise OSError(f"cannot write {key}")
    self.values[key] = deepcopy(value)

  def get_bool(self, key, *args, **kwargs):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value))


class Backend:
  def __init__(self, params):
    self.params = params

  def get(self, key):
    return self.params.get(key)

  def put(self, key, value, block=False):
    self.params.put(key, value, block)


class ProbeLock:
  """The store's lock; tells when another thread has to wait for it (the second request reached the store)."""

  def __init__(self):
    self._lock = threading.RLock()
    self.progress = threading.Event()

  def __enter__(self):
    if not self._lock.acquire(blocking=False):
      self.progress.set()
      self._lock.acquire()
    return self

  def __exit__(self, *exc):
    self._lock.release()


class World:
  def __init__(self, tmp_path):
    self.params = Params()
    self.store = KovaParamsStore(Backend(self.params))
    self.store.initialize_storage()
    self.store._lock = ProbeLock()
    self.staging = tmp_path / "safe_staging"
    (self.staging / "finalized").mkdir(parents=True)
    self.ready = self.staging / "finalized" / ".overlay_consistent"
    self.ready.write_text("")
    self.native = NativeLongitudinal(self.params, lambda: (True, self.params.get_bool(NATIVE_PARAM)), lambda: False)
    self.web = WebSettings(self.store, native=self.native, auto_update=AutoUpdate(self.params, root=str(self.staging)))

  def outside(self):
    return tuple(self.params.get_bool(key) for key in OUTSIDE) + (self.ready.exists(),)

  def revision(self):
    return self.store.web_state()["revision"]


def _outside_after(world, start, value):
  """DisableUpdates, UpdateAvailable, UpdaterFetchAvailable, ready file after one accepted automatic update save of value."""
  return (True, False, False, False) if value == 0 else (False,) + start[1:]


def _race(world, first, second, at, hook):
  """first and second (callables -> 'immediate'/'reboot'/None, or 409) with the same revision; second is let in at the hook."""
  results, threads = {}, []

  def run(name, call):
    try:
      results[name] = call()
    except KovaParamsRevisionConflict:
      results[name] = 409
    finally:
      world.store._lock.progress.set()

  def let_in():
    thread = threading.Thread(target=run, args=("second", second))
    threads.append(thread)
    thread.start()
    world.store._lock.progress.wait()  # the second one waits for the store lock, or is done
  hook(at, let_in)
  run("first", first)
  for thread in threads:
    thread.join()
  return results


@pytest.mark.parametrize("at", ["after the revision check", "after the outside change"])
def test_auto_update_the_refused_save_changes_nothing_outside(tmp_path, monkeypatch, at):
  world = World(tmp_path)
  start, revision = world.outside(), world.revision()
  real_save, calls = AutoUpdate.save, []

  def hook(point, let_in):
    def save(self, value, expected_value=None, **kwargs):
      first = not calls
      calls.append(value)
      if first and point == "after the revision check":
        let_in()
      real_save(self, value, expected_value, **kwargs)
      if first and point == "after the outside change":
        let_in()
    monkeypatch.setattr(AutoUpdate, "save", save)
  results = _race(world, lambda: world.web.save(AUTO_UPDATE_KEY, 0, revision), lambda: world.web.save(AUTO_UPDATE_KEY, 1, revision),
                  at, hook)
  assert sorted(results.values(), key=str) == [409, "immediate"], results
  winner = 0 if results["first"] == "immediate" else 1
  assert world.revision() == revision + 1  # once
  assert world.outside() == _outside_after(world, start, winner)  # only the accepted save; the refused one changed nothing


@pytest.mark.parametrize("branch", ["immediate", "reboot", "openpilot longitudinal", "cancel"])
def test_other_branches_one_wins_and_the_refused_one_changes_nothing(tmp_path, monkeypatch, branch):
  world = World(tmp_path)
  key = {"immediate": "display.onroad_screen_mode", "reboot": "steering.always_on", "openpilot longitudinal": NATIVE_KEY,
         "cancel": "steering.always_on"}[branch]
  if branch == "cancel":
    world.web.save(key, 1, world.revision())
  revision, before = world.revision(), world.store.web_state()
  if branch == "cancel":
    first, second = (lambda: world.web.cancel(key, revision)), (lambda: world.web.save(key, 0, revision))
  else:
    first, second = (lambda: world.web.save(key, 1, revision)), (lambda: world.web.save("steering.lane_centering", 1, revision))
  real_put, calls = Backend.put, []

  def hook(point, let_in):
    def put(self, k, value, block=False):
      if k == KOVA_PARAMS_KEY and not calls:
        calls.append(k)
        let_in()  # the first one is writing its revision
      real_put(self, k, value, block)
    monkeypatch.setattr(Backend, "put", put)
  results = _race(world, first, second, "write", hook)
  assert results["second"] == 409 and results["first"] != 409, results
  after = world.store.web_state()
  assert after["revision"] == revision + 1
  assert after["values"]["steering.lane_centering"] == before["values"]["steering.lane_centering"]
  if branch == "cancel":
    assert after["pending"] == {}
  elif branch == "immediate":
    assert after["values"][key] == 1 and after["pending"] == before["pending"]
  else:
    assert after["pending"] == {**before["pending"], key: 1}
  assert world.params.get_bool(NATIVE_PARAM) is False  # openpilot longitudinal is only reserved


@pytest.mark.parametrize("fails", ["DisableUpdates", KOVA_PARAMS_KEY])
def test_a_failed_outside_change_or_revision_write_puts_it_back(tmp_path, fails):
  world = World(tmp_path)
  start, revision = world.outside(), world.revision()
  world.params.fail.add(fails)
  with pytest.raises(OSError):
    world.web.save(AUTO_UPDATE_KEY, 0, revision)
  world.params.fail.clear()
  assert world.revision() == revision and world.outside() == start  # nothing half done, the ready file kept
  assert world.web.save(AUTO_UPDATE_KEY, 0, revision) == "immediate"  # the same request again goes through
  assert world.revision() == revision + 1 and world.outside() == (True, False, False, False)


def test_an_accepted_save_moves_the_revision_once(tmp_path):
  world = World(tmp_path)
  revision = world.revision()
  assert world.web.save(AUTO_UPDATE_KEY, 0, revision) == "immediate"
  assert world.revision() == revision + 1 and world.outside() == (True, False, False, False)
  assert world.web.save(AUTO_UPDATE_KEY, 1, revision + 1) == "immediate"
  assert world.revision() == revision + 2 and world.outside()[0] is False
  assert Path(world.ready).exists() is False  # turning it on again does not bring a dropped update back
