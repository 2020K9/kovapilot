"""Automatic updates on or off from KovaLink (janpoo6427 2026-12-01).

The switch is the stock DisableUpdates param: read, saved, kept across a
restart; turning it off stops updated while it downloads and drops what was
downloaded (decision A), on again downloads; a change from KovaLink still runs
with it off; the status shows the downloaded version the next start runs.
"""

import asyncio
import os
import shutil
import subprocess
import sys
import threading
import time
from copy import deepcopy
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.kovapilot.config.kova_params import KovaParamsApplyPolicyError, KovaParamsRevisionConflict, KovaParamsStore
from openpilot.kovapilot.gateway import auto_update, link_switch
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.auto_update import KEY, AutoUpdate, link_change_allowed, staged_update
from openpilot.kovapilot.gateway.git_maintenance import GitRepository
import openpilot.system.manager.manager as manager
from openpilot.system.updated import updated

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ("-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid")


class MemoryBackend:
  def __init__(self):
    self.value = None

  def get(self, key):
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    self.value = deepcopy(value)


def git(directory, *args):
  return subprocess.check_output(["git", *FIXTURE, *args], cwd=directory, text=True).strip()


def write(path, text, mode=None):
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  if mode:
    path.chmod(mode)


class FakeParams:
  def __init__(self, **data):
    self.data = dict(data)
    self.writes = []

  def put(self, key, value, block=False):
    self.writes.append(key)
    self.data[key] = value

  put_bool = put

  def get(self, key, return_default=False):
    return self.data.get(key)

  def get_bool(self, key, block=False):
    return bool(self.data.get(key))

  def remove(self, key):
    self.data.pop(key, None)


@pytest.fixture
def r(tmp_path, monkeypatch):
  """origin main c1 -> c2. live runs c1; staging holds a finalized c2 copy marked ready (what updated leaves)."""
  origin = tmp_path / "origin"
  origin.mkdir()
  git(origin, "init", "-q", "-b", "main")
  commits = []
  for n in (1, 2):
    write(origin / "a.txt", f"{n}\n")
    git(origin, "add", ".")
    git(origin, "commit", "-qm", f"c{n}")
    commits.append(git(origin, "rev-parse", "HEAD"))
  live = tmp_path / "live"
  git(tmp_path, "clone", "-q", str(origin), str(live))
  git(live, "reset", "-q", "--hard", commits[0])
  staging = tmp_path / "staging"
  finalized = staging / "finalized"
  git(tmp_path, "clone", "-q", str(origin), str(finalized))
  write(finalized / ".overlay_consistent", "")
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(staging))
  monkeypatch.setattr(updated, "BASEDIR", str(live))
  monkeypatch.setattr(updated, "STAGING_ROOT", str(staging))
  monkeypatch.setattr(updated, "FINALIZED", str(finalized))
  monkeypatch.setattr(updated, "OVERLAY_INIT", live / ".overlay_init")
  monkeypatch.setattr(updated, "_off_params", None)
  return SimpleNamespace(tmp=tmp_path, origin=origin, live=live, staging=staging, finalized=finalized,
                         consistent=finalized / ".overlay_consistent", c1=commits[0], c2=commits[1])


# --- read, save, kept after a restart -------------------------------------------------------------------------------

def test_reads_the_stock_param_and_is_on_by_default():
  assert AutoUpdate(FakeParams()).setting()["value"] == 1  # no DisableUpdates yet: on, as before
  item = AutoUpdate(FakeParams(DisableUpdates=True)).setting()
  assert item["value"] == 0 and item["appliedValue"] == 0 and item["applyState"] == "applied"
  assert item["key"] == KEY and item["groupId"] == "software" and item["control"] == "switch"
  assert item["defaultValue"] == 1 and item["savePolicy"] == "anytime" and item["applyPolicy"] == "immediate"
  assert AutoUpdate(FakeParams()).setting(authorized=False)["access"] == "readOnly"
  assert "KovaLink" in item["description"]["ko"] and "버려" in item["description"]["ko"]


def test_saves_the_stock_param_and_turning_off_drops_the_ready_flag_at_once(r):
  params = FakeParams(UpdateAvailable=True, UpdaterFetchAvailable=True)
  switch = AutoUpdate(params)
  switch.save(0, 1)
  assert params.data["DisableUpdates"] is True and switch.enabled() is False
  # Not swapped in at the next start even if updated never runs again before it.
  assert not r.consistent.exists() and params.data["UpdateAvailable"] is False
  assert params.data["UpdaterFetchAvailable"] is False
  assert (r.live / "a.txt").read_text() == "1\n"  # the running folder is not touched
  write(r.consistent, "")
  switch.save(1)
  assert params.data["DisableUpdates"] is False and switch.enabled() is True
  assert r.consistent.exists()  # turning on drops nothing
  with pytest.raises(KovaParamsRevisionConflict):
    switch.save(0, 0)
  with pytest.raises(KovaParamsApplyPolicyError):
    switch.save(0, authorized=False)
  assert params.data["DisableUpdates"] is False


def test_kept_after_a_restart_and_an_existing_value_is_not_changed(monkeypatch):
  monkeypatch.setattr(manager, "save_bootlog", lambda: None)
  monkeypatch.setenv("PREPAREONLY", "1")
  with OpenpilotPrefix():
    params = Params()
    AutoUpdate(params).save(0)
    assert open(params.get_param_path("DisableUpdates")).read() == "1"
    manager.main()  # boot: manager_init clears its CLEAR_ON_* params
    assert AutoUpdate(Params()).enabled() is False
    AutoUpdate(Params()).save(1)
    manager.main()
    assert AutoUpdate(Params()).enabled() is True
    # A comma that already had updates off keeps them off: nothing writes the param at start.
    params.put_bool("DisableUpdates", True)
    manager.main()
    assert Params().get_bool("DisableUpdates") is True


def test_gateway_reads_and_saves_the_switch(r):
  params = FakeParams(UpdateAvailable=True)
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, auto_update=AutoUpdate(params, staged=lambda: None))

  async def check():
    async with TestClient(TestServer(app)) as client:
      document = await (await client.get("/v1/kova-params")).json()
      assert "software" in {group["id"] for group in document["groups"]}
      item = next(s for s in document["settings"] if s["key"] == KEY)
      # KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 'kovaweb A'): the link shows the switch (readOnly) and every
      # link save is refused (0c2388259 [전달 ②]) - DisableUpdates is never written and the update downloaded stays; kovaweb
      # saves it (test_kovaweb_settings_1216::test_auto_update_saves_now_and_moves_the_revision). KOVA: 링크 저장 거절·기기 그대로.
      assert item["value"] == 1 and item["access"] == "readOnly"
      response = await client.post("/v1/kova-params/update", json={"key": KEY, "value": 0, "expectedRevision": 0})
      assert response.status == 403
      item = next(s for s in (await (await client.get("/v1/kova-params")).json())["settings"] if s["key"] == KEY)
      assert item["value"] == 1 and "DisableUpdates" not in params.data and r.consistent.exists()
      response = await client.post("/v1/kova-params/update",
                                   json={"key": KEY, "value": 1, "expectedValue": 1, "expectedRevision": 0})
      assert response.status == 403 and "DisableUpdates" not in params.data
      response = await client.post("/v1/kova-params/update",
                                   json={"key": KEY, "value": 1, "expectedValue": 0, "expectedRevision": 0})
      assert response.status == 403 and "DisableUpdates" not in params.data
      response = await client.post("/v1/kova-params/update", json={"key": KEY, "value": 2, "expectedRevision": 0})
      assert response.status == 403
      response = await client.post("/v1/kova-params/update", json={"key": KEY, "value": 0, "expectedRevision": 7})
      assert response.status == 403 and "DisableUpdates" not in params.data

  asyncio.run(check())


# --- updated: stops while downloading, drops what was downloaded, downloads again when on -------------------------

def test_a_running_command_stops_within_a_second_when_turned_off(r, monkeypatch):
  params = FakeParams()
  monkeypatch.setattr(updated, "_off_params", params)
  marker = r.tmp / "child.pid"
  threading.Timer(0.5, lambda: params.put_bool("DisableUpdates", True)).start()
  start = time.monotonic()
  with pytest.raises(updated.UpdatesOff):
    updated.run(["sh", "-c", f"echo $$ > {marker}; sleep 60 & wait"])
  assert time.monotonic() - start < 3.0
  pid = int(marker.read_text())
  time.sleep(0.2)
  assert not Path(f"/proc/{pid}").exists() or "zombie" in Path(f"/proc/{pid}/status").read_text().lower()
  # Off: nothing is started any more; on: commands run as before.
  with pytest.raises(updated.UpdatesOff):
    updated.run(["true"])
  params.put_bool("DisableUpdates", False)
  assert updated.run(["echo", "ok"]) == "ok\n"
  with pytest.raises(subprocess.CalledProcessError):
    updated.run(["false"])


def test_finalize_is_not_marked_ready_when_turned_off(r, monkeypatch):
  merged = r.tmp / "merged"
  git(r.tmp, "clone", "-q", str(r.origin), str(merged))
  shutil.rmtree(r.finalized)
  monkeypatch.setattr(updated, "OVERLAY_MERGED", str(merged))
  params = FakeParams(DisableUpdates=True)
  monkeypatch.setattr(updated, "_off_params", params)
  monkeypatch.setattr(updated, "_last_copy_check", 0.0)
  with pytest.raises(updated.UpdatesOff):
    updated.finalize_update()
  assert not r.consistent.exists()
  params.put_bool("DisableUpdates", False)
  updated.finalize_update()
  assert r.consistent.exists()


def test_finalize_leaves_update_unready_when_boot_assets_fail(r, monkeypatch):
  merged = r.tmp / "merged"
  git(r.tmp, "clone", "-q", str(r.origin), str(merged))
  script = merged / "tools" / "ensure_boot_assets.py"
  script.parent.mkdir()
  script.write_text("raise SystemExit('bad boot asset')\n")
  monkeypatch.setattr(updated, "OVERLAY_MERGED", str(merged))
  monkeypatch.setattr(updated, "_off_params", None)
  with pytest.raises(subprocess.CalledProcessError, match="ensure_boot_assets.py"):
    updated.finalize_update()
  assert not r.consistent.exists()
  assert script.exists()


def test_the_wait_wakes_when_turned_on_or_off(monkeypatch):
  params = FakeParams()
  monkeypatch.setattr(updated, "_off_params", params)
  monkeypatch.setattr(updated, "OFF_POLL", 0.05)
  helper = object.__new__(updated.WaitTimeHelper)
  helper.ready_event = threading.Event()
  threading.Timer(0.2, lambda: params.put_bool("DisableUpdates", True)).start()
  start = time.monotonic()
  helper.sleep(30)
  assert time.monotonic() - start < 2.0
  threading.Timer(0.2, lambda: params.put_bool("DisableUpdates", False)).start()
  start = time.monotonic()
  helper.sleep(30)
  assert time.monotonic() - start < 2.0
  start = time.monotonic()
  helper.sleep(0.2)  # nothing changed: the whole wait
  assert 0.15 < time.monotonic() - start < 2.0


class Stop(Exception):
  pass


def run_updater(r, monkeypatch, params, fetch, on_sleep=lambda n, t: None, cycles=3):
  done, logs, sleeps = [], [], []
  monkeypatch.setattr(updated, "cloudlog", SimpleNamespace(
    info=lambda msg, *a, **k: logs.append(msg), warning=lambda msg, *a, **k: logs.append(msg),
    event=lambda msg, *a, **k: logs.append(msg),
    exception=lambda msg, *a, **k: pytest.fail(f"updated raised: {msg}")))
  monkeypatch.setattr(updated, "LOCK_FILE", str(r.tmp / "updated.lock"))
  monkeypatch.setattr(updated, "Params", lambda: params)
  monkeypatch.setattr(updated, "init_overlay", lambda: done.append("init"))
  monkeypatch.setattr(updated, "system_time_valid", lambda: True)
  monkeypatch.setattr(updated.Updater, "set_params", lambda self, *args: None)
  monkeypatch.setattr(updated.Updater, "check_for_update", lambda self: done.append("check"))
  monkeypatch.setattr(updated.Updater, "fetch_update", lambda self: (done.append("fetch"), fetch()))
  monkeypatch.setattr(updated, "write_time_to_param", lambda *args: None)

  def sleep(self, t):
    sleeps.append(t)
    on_sleep(len(sleeps), t)
    if len(sleeps) > cycles:
      raise Stop

  monkeypatch.setattr(updated.WaitTimeHelper, "sleep", sleep)
  monkeypatch.setattr(updated.WaitTimeHelper, "__init__", lambda self: setattr(self, "user_request", 0) or
                      setattr(self, "ready_event", SimpleNamespace(clear=lambda: None)))
  with pytest.raises(Stop):
    updated.main()
  assert updated._off_params is None  # not left set after updated ends
  return done, logs, sleeps


def test_turning_off_while_downloading_stops_it_and_drops_the_download(r, monkeypatch):
  params = FakeParams(UpdaterLastFetchTime=None, UpdateAvailable=True)
  write(r.live / ".overlay_init", "")

  def fetch():
    threading.Timer(0.3, lambda: params.put_bool("DisableUpdates", True)).start()
    updated.run(["sleep", "60"])  # git fetch that takes long

  start = time.monotonic()
  done, logs, sleeps = run_updater(r, monkeypatch, params, fetch, cycles=2)
  assert time.monotonic() - start < 5.0
  assert done == ["init", "init", "check", "fetch"]
  assert "automatic updates turned off, stopped updating" in logs
  assert logs.count("updates are disabled by the DisableUpdates param") == 1  # dropped once, then waits
  assert sleeps == [60, 600, 600]
  assert not r.consistent.exists() and not r.finalized.exists()
  assert params.data["UpdateAvailable"] is False and params.data["UpdaterFetchAvailable"] is False
  assert params.data["UpdaterState"] == "idle"
  assert (r.live / "a.txt").read_text() == "1\n" and git(r.live, "rev-parse", "HEAD") == r.c1
  assert not (r.live / ".overlay_init").exists()  # made again when turned on


def test_off_at_start_waits_instead_of_exiting_and_on_again_downloads(r, monkeypatch):
  params = FakeParams(UpdaterLastFetchTime=None, DisableUpdates=True)

  def on_sleep(n, t):
    if n == 2:
      params.put_bool("DisableUpdates", False)  # turned on from KovaLink

  done, logs, sleeps = run_updater(r, monkeypatch, params, lambda: write(r.consistent, ""), on_sleep, cycles=3)
  assert sleeps[:2] == [600, 600] and done[:1] == ["init"]
  assert done == ["init", "init", "check", "fetch"]
  assert r.consistent.exists()
  assert logs.count("updates are disabled by the DisableUpdates param") == 1


def test_drop_never_removes_the_running_folder(r, monkeypatch):
  params = FakeParams()
  shutil.rmtree(r.finalized)
  os.symlink(r.live, r.finalized)
  updated.drop_staged_update(params)
  assert (r.live / "a.txt").exists() and r.finalized.is_symlink()
  os.unlink(r.finalized)
  r.finalized.mkdir(parents=True)
  monkeypatch.setattr(updated, "BASEDIR", str(r.finalized / "inside"))
  updated.drop_staged_update(params)
  assert r.finalized.is_dir()


def launch(r, params_root):
  for relative in ("launch_chffrplus.sh", "launch_env.sh", "openpilot/kovapilot/gateway/link_switch.py"):
    target = r.live / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / relative, target)
  env_file = r.live / "launch_env.sh"
  env_file.write_text(env_file.read_text().replace('export STAGING_ROOT="/data/safe_staging"',
                                                   f'export STAGING_ROOT="{r.staging}"'))
  manager_dir = r.live / "openpilot" / "system" / "manager"
  write(manager_dir / "build.py", "#!/bin/sh\nexit 0\n", 0o755)
  write(manager_dir / "manager.py", "#!/bin/sh\necho manager >> \"$KOVA_TEST_LOG\"\nkill -TERM $PPID\n", 0o755)
  init = r.live / ".overlay_init"
  init.touch()
  future = init.stat().st_mtime + 3600
  os.utime(init, (future, future))  # an overlay prepared after the last change of .git
  stub = r.tmp / "bin"
  write(stub / "tmux", "#!/bin/sh\nexit 0\n", 0o755)
  if not (stub / "python3").exists():
    os.symlink(sys.executable, stub / "python3")
  env = {**os.environ, "PATH": f"{stub}:{os.environ['PATH']}", "KOVA_TEST_LOG": str(r.tmp / "launch.log"),
         "AGNOS_VERSION": "test", "PARAMS_ROOT": str(params_root)}
  env.pop("PYTHONPATH", None)
  return subprocess.run(["bash", str(r.live / "launch_chffrplus.sh")], cwd=r.live, env=env, capture_output=True,
                        text=True, timeout=120)


def test_launch_script_drops_instead_of_swapping_in_when_off(r):
  params_root = r.tmp / "params"
  write(params_root / "d" / "DisableUpdates", "1")
  result = launch(r, params_root)
  assert "Automatic updates are off, dropping the downloaded overlay update" in result.stdout, result.stdout + result.stderr
  assert "Valid overlay update found" not in result.stdout
  assert not r.consistent.exists() and r.finalized.is_dir()
  assert (r.live / "a.txt").read_text() == "1\n"
  assert not (r.staging / "old_openpilot").exists()


# --- a change from KovaLink with automatic updates off ---------------------------------------------------------------

def test_link_change_allowed_with_updates_off():
  def allowed(running=False, **data):
    return link_change_allowed(FakeParams(**data), is_updater_running=lambda: running)

  assert allowed(UpdaterState="idle") is True
  assert allowed(UpdaterState="downloading...") is False  # on: as before, wait for the download
  assert allowed() is False  # on and updated never said idle
  assert allowed(UpdaterState="idle", DisableUpdates=True) is True  # was blocked before 2026-12-01
  # Off, and updated was stopped mid-download (it stops when driving): the stale state does not block.
  assert allowed(UpdaterState="downloading...", DisableUpdates=True) is True
  assert allowed(DisableUpdates=True) is True
  assert allowed(True, UpdaterState="downloading...", DisableUpdates=True) is False  # still stopping
  assert link_change_allowed(FakeParams(UpdaterState="idle"), pc=True) is False


def test_updater_running_reads_the_process_names(tmp_path):
  write(tmp_path / "12" / "cmdline", "openpilot.system.updated.updated\0")
  write(tmp_path / "13" / "cmdline", "python\0-m\0openpilot.kovapilot.gateway\0")
  assert auto_update.updater_running(tmp_path) is True
  (tmp_path / "12" / "cmdline").unlink()
  assert auto_update.updater_running(tmp_path) is False


def test_a_change_runs_with_updates_off_and_drops_the_download(r):
  params = FakeParams(DisableUpdates=True, UpdaterState="downloading...", UpdateAvailable=True)
  repo = GitRepository(r.live, apply_allowed=partial(link_change_allowed, params, is_updater_running=lambda: False),
                       enqueue=lambda job: None, auto_update=lambda: not params.get_bool("DisableUpdates"))
  status = repo.status(True)
  assert status["mutationEnabled"] is True and status["mutationBlock"] is None and status["autoUpdate"] is False
  job = {"operation": "switch", "branch": "main", "commit": r.c2, "branchHead": r.c2,
         "beforeHead": r.c1, "beforeBranch": "main"}
  state = link_switch.switch(r.live, job, params=params)
  assert state["phase"] == "staged"
  assert git(r.live, "rev-parse", "HEAD") == r.c2
  assert not r.consistent.exists() and params.data["UpdateAvailable"] is False
  assert params.data["DisableUpdates"] is True  # the change leaves the switch as it was


# --- the downloaded version the next start runs ----------------------------------------------------------------------

def test_staged_update_reports_the_downloaded_version(r):
  params = FakeParams()
  staged = staged_update(params, pin=lambda: None, running=lambda: r.c1)
  assert staged == {"commit": r.c2, "branch": "main", "subject": "c2", "commitTime": staged["commitTime"],
                    "appliesOnRestart": True, "blockedBy": None, "sameAsRunning": False}
  assert staged["commitTime"].startswith("20")
  assert staged_update(params, running=lambda: r.c2)["sameAsRunning"] is True
  assert staged_update(params, pin=lambda: (r.c1, "main"))["blockedBy"] == "pinned"
  off = staged_update(FakeParams(DisableUpdates=True))
  assert off["appliesOnRestart"] is False and off["blockedBy"] == "autoUpdateOff"
  r.consistent.unlink()  # downloading or dropped: nothing ready
  assert staged_update(params) is None


def test_status_and_settings_show_the_downloaded_version(r):
  params = FakeParams()
  switch = AutoUpdate(params, staged=lambda: staged_update(params, running=lambda: r.c1))
  repo = GitRepository(r.live, auto_update=switch.enabled, staged_update=switch.staged)
  status = repo.status()
  assert status["autoUpdate"] is True and status["stagedUpdate"]["commit"] == r.c2
  assert switch.setting()["stagedUpdate"]["commit"] == r.c2
  switch.save(0)
  status = repo.status()
  assert status["autoUpdate"] is False and status["stagedUpdate"] is None
  assert GitRepository(r.live).status()["stagedUpdate"] is None  # without the providers: unknown
