"""An older commit picked from KovaLink stays (janpoo6427 2026-11-30, decision B).

Real Git repositories: picking a commit that is not the head of its branch pins
it, so the overlay updater neither downloads nor swaps in another version;
picking the head again lets it update; a change drops an overlay update that
was downloaded before it; a rollback restores the pin as it was.
"""

import os
import shutil
import subprocess
import sys
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.gateway import link_switch
from openpilot.kovapilot.gateway.git_maintenance import GitRepository
from openpilot.system.updated import updated

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ("-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid")


def git(directory, *args):
  return subprocess.check_output(["git", *FIXTURE, *args], cwd=directory, text=True).strip()


def write(path, text, mode=None):
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  if mode:
    path.chmod(mode)


@pytest.fixture
def r(tmp_path, monkeypatch):
  """origin main: c1 -> c2 -> c3 (head). live = clone on main at c3. A downloaded overlay update in staging."""
  origin = tmp_path / "origin"
  origin.mkdir()
  git(origin, "init", "-q", "-b", "main")
  commits = []
  for n in (1, 2, 3):
    write(origin / "a.txt", f"{n}\n")
    write(origin / "launch_chffrplus.sh", "kova_link_guard kova_link_pin\n")
    git(origin, "add", ".")
    git(origin, "commit", "-qm", f"c{n}")
    commits.append(git(origin, "rev-parse", "HEAD"))
  live = tmp_path / "live"
  git(tmp_path, "clone", "-q", str(origin), str(live))
  staging = tmp_path / "staging"
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(staging))
  ns = SimpleNamespace(tmp=tmp_path, origin=origin, live=live, staging=staging, c1=commits[0], c2=commits[1],
                       c3=commits[2])
  ns.consistent = staging / "finalized" / ".overlay_consistent"
  download(ns)
  return ns


def download(r):
  """What updated leaves after downloading: a finalized copy marked ready."""
  write(r.consistent, "")


class FakeParams:
  def __init__(self, **data):
    self.data = dict(data)

  def put(self, key, value, block=False):
    self.data[key] = value

  put_bool = put

  def get(self, key, return_default=False):
    return self.data.get(key)

  def get_bool(self, key, block=False):
    return bool(self.data.get(key))

  def remove(self, key):
    self.data.pop(key, None)


def change(r, operation, commit, head=None, branch="main", params=None):
  job = {"operation": operation, "branch": branch, "commit": commit, "branchHead": head or r.c3,
         "beforeHead": link_switch.checkout(r.live)[0], "beforeBranch": "main"}
  state = link_switch.switch(r.live, job, params=params)
  assert state["phase"] == "staged", state
  return state


class Stop(Exception):
  pass


def run_updater(r, monkeypatch, cycles=1):
  """updated's loop for ``cycles`` attempts after the first wait; returns what it did."""
  done = []
  logs = []
  params = FakeParams(UpdaterLastFetchTime=None)
  monkeypatch.setattr(updated, "cloudlog", SimpleNamespace(
    info=lambda msg, *a, **k: logs.append(msg), warning=lambda msg, *a, **k: logs.append(msg),
    event=lambda msg, *a, **k: logs.append(msg),
    exception=lambda msg, *a, **k: pytest.fail(f"updated raised: {msg}")))
  monkeypatch.setattr(updated, "BASEDIR", str(r.live))
  monkeypatch.setattr(updated, "FINALIZED", str(r.staging / "finalized"))
  monkeypatch.setattr(updated, "LOCK_FILE", str(r.tmp / "updated.lock"))
  monkeypatch.setattr(updated, "Params", lambda: params)
  monkeypatch.setattr(updated, "init_overlay", lambda: None)
  monkeypatch.setattr(updated, "system_time_valid", lambda: True)
  monkeypatch.setattr(updated.Updater, "set_params", lambda self, *args: None)
  monkeypatch.setattr(updated.Updater, "check_for_update", lambda self: done.append("check"))
  monkeypatch.setattr(updated.Updater, "fetch_update", lambda self: (done.append("fetch"), download(r)))
  monkeypatch.setattr(updated, "write_time_to_param", lambda *args: None)
  sleeps = []

  def sleep(self, t):
    sleeps.append(t)
    if len(sleeps) > cycles:
      raise Stop

  monkeypatch.setattr(updated.WaitTimeHelper, "sleep", sleep)
  monkeypatch.setattr(updated.WaitTimeHelper, "__init__", lambda self: setattr(self, "user_request", 0) or
                      setattr(self, "ready_event", SimpleNamespace(clear=lambda: None)))
  with pytest.raises(Stop):
    updated.main()
  return done, logs


def test_older_commit_is_pinned_and_the_updater_neither_downloads_nor_keeps_a_download(r, monkeypatch):
  params = FakeParams(UpdateAvailable=True)
  state = change(r, "reset", r.c1, params=params)
  assert state["pinned"] is True
  assert link_switch.read_pin(r.live) == (r.c1, "main")
  assert (link_switch.state_dir(r.live) / "pinned").read_text() == f"{r.c1} main\n"
  # The update downloaded before the change is not swapped in.
  assert not r.consistent.exists() and params.data["UpdateAvailable"] is False
  download(r)  # one that was finishing anyway
  done, logs = run_updater(r, monkeypatch, cycles=2)
  assert done == []
  assert logs.count(f"skipping update, pinned by KovaLink to main ({r.c1[:9]})") == 2
  assert not r.consistent.exists()
  assert link_switch.checkout(r.live) == (r.c1, "main")


def test_a_download_finishing_after_the_pin_is_not_marked_ready(r, monkeypatch):
  change(r, "reset", r.c2)
  merged = r.tmp / "merged"
  git(r.tmp, "clone", "-q", str(r.origin), str(merged))
  monkeypatch.setattr(updated, "BASEDIR", str(r.live))
  monkeypatch.setattr(updated, "OVERLAY_MERGED", str(merged))
  monkeypatch.setattr(updated, "FINALIZED", str(r.staging / "finalized"))
  updated.finalize_update()
  assert (r.staging / "finalized" / "a.txt").read_text() == "3\n"
  assert not r.consistent.exists()
  # Not pinned: the same download is marked ready (the overlay update as before).
  change(r, "switch", r.c3)
  updated.finalize_update()
  assert r.consistent.exists()


def test_picking_the_head_again_unpins_and_the_updater_downloads(r, monkeypatch):
  change(r, "reset", r.c1)
  download(r)
  state = change(r, "reset", r.c3)  # the head picked from the history
  assert state["pinned"] is False and link_switch.read_pin(r.live) is None
  assert not (link_switch.state_dir(r.live) / "pinned").exists()
  assert not r.consistent.exists()  # the change still drops what was downloaded before it
  assert run_updater(r, monkeypatch)[0] == ["check", "fetch"]
  assert r.consistent.exists()


def test_switch_and_a_head_that_moved_after_the_preview_do_not_pin(r):
  change(r, "reset", r.c1)
  assert change(r, "switch", r.c3)["pinned"] is False and link_switch.read_pin(r.live) is None
  # Previewed as the head; origin moved on before the change ran.
  change(r, "reset", r.c1)
  write(r.origin / "a.txt", "4\n")
  git(r.origin, "commit", "-qam", "c4")
  assert change(r, "reset", r.c3, head=r.c3)["pinned"] is False
  assert link_switch.read_pin(r.live) is None


def test_a_change_by_hand_ends_the_pin(r, monkeypatch):
  change(r, "reset", r.c1)
  git(r.live, "reset", "-q", "--hard", r.c2)
  assert link_switch.read_pin(r.live) is None
  assert run_updater(r, monkeypatch)[0] == ["check", "fetch"]


def test_unpinned_change_drops_a_downloaded_update(r):
  params = FakeParams(UpdateAvailable=True)
  git(r.live, "reset", "-q", "--hard", r.c2)
  assert change(r, "switch", r.c3, params=params)["pinned"] is False
  assert not r.consistent.exists() and params.data["UpdateAvailable"] is False


def test_rollback_restores_no_pin_when_it_ran_the_head(r):
  change(r, "reset", r.c1)
  directory = link_switch.state_dir(r.live)
  assert (directory / "previous_pin").read_text() == "-\n"
  download(r)
  assert link_switch.rollback(r.live, "buildFailed")
  assert link_switch.checkout(r.live) == (r.c3, "main")
  assert link_switch.read_pin(r.live) is None and not (directory / "pinned").exists()
  assert not (directory / "previous_pin").exists() and not r.consistent.exists()
  assert link_switch.read_state(r.live)["pinned"] is False


def test_rollback_restores_the_pin_it_had(r):
  change(r, "reset", r.c1)
  link_switch.installed(r.live)  # c1 came up: pinned and known to start
  assert not (link_switch.state_dir(r.live) / "previous_pin").exists()
  change(r, "switch", r.c3)
  assert link_switch.read_pin(r.live) is None
  assert (link_switch.state_dir(r.live) / "previous_pin").read_text() == f"{r.c1} main\n"
  # The guard copy alone (the launch script runs it with nothing built).
  guard = link_switch.state_dir(r.live) / "guard.py"
  env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
  result = subprocess.run([sys.executable, "-I", str(guard), "rollback", str(r.live), "startTimeout"], env=env,
                          capture_output=True, text=True)
  assert result.returncode == 0, result.stderr
  assert link_switch.checkout(r.live) == (r.c1, "main")
  assert link_switch.read_pin(r.live) == (r.c1, "main")
  assert subprocess.run([sys.executable, "-I", str(guard), "pinned", str(r.live)], env=env).returncode == 0


def test_failed_change_keeps_the_pin_it_had(r, monkeypatch):
  change(r, "reset", r.c1)
  link_switch.installed(r.live)
  real = link_switch.move_to
  calls = []

  def failing(repo, commit, branch):
    calls.append(commit)
    real(repo, commit, branch)
    if len(calls) == 1:
      raise subprocess.CalledProcessError(1, ["git", "lfs", "pull"])

  monkeypatch.setattr(link_switch, "move_to", failing)
  state = link_switch.switch(r.live, {"operation": "switch", "branch": "main", "commit": r.c3, "branchHead": r.c3})
  assert state["phase"] == "failed" and calls == [r.c3, r.c1]
  assert link_switch.read_pin(r.live) == (r.c1, "main")
  assert not (link_switch.state_dir(r.live) / "previous_pin").exists()


def test_gateway_reports_the_pin_and_what_a_plan_pins(r):
  repo = GitRepository(r.live, pin=partial(link_switch.read_pin, r.live))
  assert repo.status()["pinned"] is None
  plan = repo.plan("reset", "main", r.c1)
  assert plan["pins"] is True and plan["pinHonored"] is True
  assert repo.plan("reset", "main", r.c3)["pins"] is False
  assert repo.plan("switch", "main", None)["pins"] is False
  change(r, "reset", r.c1)
  assert repo.status()["pinned"] == {"commit": r.c1, "branch": "main"}


def test_launch_script_does_not_swap_in_an_update_while_pinned(r):
  for relative in ("launch_chffrplus.sh", "launch_env.sh", "openpilot/kovapilot/gateway/link_switch.py"):
    target = r.origin / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / relative, target)
  manager = r.origin / "openpilot" / "system" / "manager"
  write(manager / "build.py", "#!/bin/sh\nexit 0\n", 0o755)
  write(manager / "manager.py", "#!/bin/sh\necho manager $(git rev-parse HEAD) >> \"$KOVA_TEST_LOG\"\nkill -TERM $PPID\n",
        0o755)
  git(r.origin, "add", "-A")
  git(r.origin, "commit", "-qm", "launcher")
  pinned = git(r.origin, "rev-parse", "HEAD")
  write(r.origin / "a.txt", "newer\n")
  git(r.origin, "commit", "-qam", "newer")
  head = git(r.origin, "rev-parse", "HEAD")
  git(r.live, "fetch", "-q", "origin")
  state = change(r, "reset", pinned, head=head)
  assert state["pinned"] is True
  link_switch.installed(r.live)
  # An overlay prepared after the change (.overlay_init newer than .git).
  init = r.live / ".overlay_init"
  init.touch()
  future = init.stat().st_mtime + 3600
  os.utime(init, (future, future))
  stub = r.tmp / "bin"
  write(stub / "tmux", "#!/bin/sh\nexit 0\n", 0o755)
  os.symlink(sys.executable, stub / "python3")
  log = r.tmp / "launch.log"
  env = {**os.environ, "PATH": f"{stub}:{os.environ['PATH']}", "KOVA_TEST_LOG": str(log), "AGNOS_VERSION": "test"}
  env.pop("PYTHONPATH", None)
  result = subprocess.run(["bash", str(r.live / "launch_chffrplus.sh")], cwd=r.live, env=env, capture_output=True,
                          text=True, timeout=120)
  assert f"Pinned by KovaLink to {pinned}, not installing the overlay update" in result.stdout, result.stdout + result.stderr
  assert log.read_text().splitlines() == [f"manager {pinned}"]
  # The same launch without the pin goes on to look for the overlay update.
  link_switch._put_pin(link_switch.state_dir(r.live), None)
  log.unlink()
  result = subprocess.run(["bash", str(r.live / "launch_chffrplus.sh")], cwd=r.live, env=env, capture_output=True,
                          text=True, timeout=120)
  assert "Pinned by KovaLink" not in result.stdout
  assert log.read_text().splitlines() == [f"manager {pinned}"]
