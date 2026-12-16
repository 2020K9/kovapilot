"""KovaLink changes the comma's checkout in place (janpoo6427 2026-11-30).

Real Git repositories: a branch switch, an older commit of another branch in
one change, local edits removed (ignored build outputs and files outside the
checkout kept), a broken connection, a failure after the folder started to
change, a build failure and a start that does not come up going back to the
commit written before the change.
"""

import asyncio
import os
import shutil
import stat
import subprocess
import sys
import time
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import link_switch
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.git_maintenance import GitRepository

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ("-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid", "-c", "protocol.file.allow=always")


def git(directory, *args):
  return subprocess.check_output(["git", *FIXTURE, *args], cwd=directory, text=True).strip()


def write(path, text, mode=None):
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  if mode:
    path.chmod(mode)


@pytest.fixture(autouse=True)
def file_submodules(monkeypatch):
  # Submodules from local paths in the fixtures.
  monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
  monkeypatch.setenv("GIT_CONFIG_KEY_0", "protocol.file.allow")
  monkeypatch.setenv("GIT_CONFIG_VALUE_0", "always")


@pytest.fixture
def repos(tmp_path):
  """origin main: c1 (sub s1) -> c2 (sub s2); origin next: n1 -> n2 from c1. live = clone on main at c2."""
  sub = tmp_path / "sub"
  sub.mkdir()
  git(sub, "init", "-q", "-b", "main")
  write(sub / "s.txt", "s1\n")
  git(sub, "add", ".")
  git(sub, "commit", "-qm", "s1")
  s1 = git(sub, "rev-parse", "HEAD")
  write(sub / "s.txt", "s2\n")
  git(sub, "commit", "-qam", "s2")
  s2 = git(sub, "rev-parse", "HEAD")

  origin = tmp_path / "origin"
  origin.mkdir()
  git(origin, "init", "-q", "-b", "main")
  write(origin / ".gitignore", "*.so\n")
  write(origin / "a.txt", "1\n")
  write(origin / "launch_chffrplus.sh", "kova_link_guard\n")
  git(origin, "add", ".")
  git(origin, "submodule", "add", "-q", str(sub), "sub")
  git(origin, "-C", "sub", "checkout", "-q", s1)
  git(origin, "add", "sub")
  git(origin, "commit", "-qm", "c1")
  c1 = git(origin, "rev-parse", "HEAD")
  write(origin / "a.txt", "2\n")
  git(origin, "-C", "sub", "checkout", "-q", s2)
  git(origin, "commit", "-qam", "c2")
  c2 = git(origin, "rev-parse", "HEAD")
  git(origin, "checkout", "-q", "-b", "next", c1)
  git(origin, "submodule", "update", "-q")
  write(origin / "b.txt", "next 1\n")
  git(origin, "add", "b.txt")
  git(origin, "rm", "-q", "launch_chffrplus.sh")
  git(origin, "commit", "-qm", "n1")
  n1 = git(origin, "rev-parse", "HEAD")
  write(origin / "b.txt", "next 2\n")
  git(origin, "commit", "-qam", "n2")
  n2 = git(origin, "rev-parse", "HEAD")
  git(origin, "checkout", "-q", "main")
  git(origin, "submodule", "update", "-q")

  live = tmp_path / "live"
  git(tmp_path, "clone", "-q", "--recurse-submodules", str(origin), str(live))
  assert git(live, "rev-parse", "HEAD") == c2
  return SimpleNamespace(tmp=tmp_path, origin=origin, live=live, sub=sub, c1=c1, c2=c2, n1=n1, n2=n2, s1=s1, s2=s2)


def job(r, operation, branch, commit, head):
  return {"operation": operation, "branch": branch, "commit": commit, "branchHead": head,
          "beforeHead": r.c2, "beforeBranch": "main"}


class FakeParams:
  def __init__(self):
    self.data = {}

  def put(self, key, value, block=False):
    self.data[key] = value

  put_bool = put


def test_older_commit_of_another_branch_in_one_change(repos):
  r = repos
  params = FakeParams()
  state = link_switch.switch(r.live, job(r, "reset", "next", r.n1, r.n2), params=params)
  assert state["phase"] == "staged", state
  assert link_switch.checkout(r.live) == (r.n1, "next")
  assert git(r.live, "rev-parse", "--abbrev-ref", "@{upstream}") == "origin/next"
  assert (r.live / "b.txt").read_text() == "next 1\n" and (r.live / "a.txt").read_text() == "1\n"
  assert not (r.live / "launch_chffrplus.sh").exists()
  assert git(r.live / "sub", "rev-parse", "HEAD") == r.s1
  assert git(r.live, "status", "--porcelain") == ""
  # The commit it ran is one line; the guard is the code that made the change.
  directory = link_switch.state_dir(r.live)
  assert (directory / "previous").read_text() == f"{r.c2} main\n"
  assert (directory / "guard.py").read_bytes() == Path(link_switch.__file__).read_bytes()
  assert link_switch.read_state(r.live)["phase"] == "staged"
  assert params.data == {"UpdaterTargetBranch": "next", "UpdateAvailable": False}


def test_branch_switch_removes_local_edits_and_keeps_build_outputs(repos):
  r = repos
  outside = r.tmp / "params" / "d" / "KovaParams"
  write(outside, "kept\n")
  write(r.live / "a.txt", "edited on the comma\n")
  write(r.live / "new.txt", "new\n")
  write(r.live / "newdir" / "x.txt", "new\n")
  write(r.live / "build.so", "binary\n")
  write(r.live / "sub" / "s.txt", "edited submodule\n")
  write(r.live / "sub" / "junk.txt", "junk\n")
  state = link_switch.switch(r.live, job(r, "switch", "next", r.n2, r.n2))
  assert state["phase"] == "staged", state
  assert link_switch.checkout(r.live) == (r.n2, "next")
  assert git(r.live, "status", "--porcelain", "--ignore-submodules=none") == ""
  assert not (r.live / "new.txt").exists() and not (r.live / "newdir").exists()
  assert (r.live / "build.so").read_text() == "binary\n"  # ignored: kept
  assert (r.live / "sub" / "s.txt").read_text() == "s1\n" and not (r.live / "sub" / "junk.txt").exists()
  assert outside.read_text() == "kept\n"


def test_pull_of_the_same_branch_and_a_second_change_keep_the_first_previous(repos):
  r = repos
  git(r.live, "reset", "-q", "--hard", r.c1)
  git(r.live, "submodule", "update", "-q")
  first = link_switch.switch(r.live, {**job(r, "switch", "main", r.c2, r.c2), "beforeHead": r.c1})
  assert first["phase"] == "staged" and link_switch.checkout(r.live) == (r.c2, "main")
  second = link_switch.switch(r.live, job(r, "switch", "next", r.n2, r.n2))
  assert second["phase"] == "staged"
  # Still the commit that ran before the first change: the one known to start.
  assert link_switch.read_previous(r.live) == (r.c1, "main")


def test_broken_connection_leaves_the_folder_as_it_was(repos):
  r = repos
  write(r.live / "a.txt", "edited\n")
  git(r.live, "remote", "set-url", "origin", str(r.tmp / "missing"))
  state = link_switch.switch(r.live, job(r, "switch", "next", r.n2, r.n2))
  expected = {k: v for k, v in job(r, "switch", "next", r.n2, r.n2).items() if k != "branchHead"}
  assert state == {**expected, "phase": "failed", "reason": "fetchFailed"}
  assert link_switch.checkout(r.live) == (r.c2, "main")
  assert (r.live / "a.txt").read_text() == "edited\n"
  assert link_switch.read_previous(r.live) is None


def test_missing_submodule_commit_fails_before_the_folder_changes(repos):
  r = repos
  # origin far: a submodule commit the comma does not have, and its server is gone.
  write(r.sub / "s.txt", "s3\n")
  git(r.sub, "commit", "-qam", "s3")
  git(r.origin, "checkout", "-q", "-b", "far")
  git(r.origin, "-C", "sub", "fetch", "-q")
  git(r.origin, "-C", "sub", "checkout", "-q", "origin/main")
  git(r.origin, "commit", "-qam", "f1")
  f1 = git(r.origin, "rev-parse", "HEAD")
  git(r.origin, "checkout", "-q", "main")
  git(r.live, "-C", "sub", "remote", "set-url", "origin", str(r.tmp / "missing"))
  write(r.live / "a.txt", "edited\n")
  state = link_switch.switch(r.live, job(r, "switch", "far", f1, f1))
  assert state["phase"] == "failed" and state["reason"] == "submoduleFetchFailed"
  assert link_switch.checkout(r.live) == (r.c2, "main")
  assert (r.live / "a.txt").read_text() == "edited\n"
  assert link_switch.read_previous(r.live) is None


def test_failure_after_the_folder_changed_puts_the_previous_commit_back(repos, monkeypatch):
  r = repos
  real = link_switch.move_to
  calls = []

  def failing(repo, commit, branch):
    calls.append(commit)
    real(repo, commit, branch)
    if len(calls) == 1:
      raise subprocess.CalledProcessError(1, ["git", "lfs", "pull"])

  monkeypatch.setattr(link_switch, "move_to", failing)
  state = link_switch.switch(r.live, job(r, "switch", "next", r.n2, r.n2))
  assert calls == [r.n2, r.c2]
  assert state["phase"] == "failed" and state["reason"] == "switchFailed"
  assert link_switch.checkout(r.live) == (r.c2, "main")
  assert git(r.live / "sub", "rev-parse", "HEAD") == r.s2
  assert link_switch.read_previous(r.live) is None


def test_rollback_after_a_failed_build_goes_back_with_the_guard_alone(repos):
  r = repos
  assert link_switch.switch(r.live, job(r, "reset", "next", r.n1, r.n2))["phase"] == "staged"
  guard = link_switch.state_dir(r.live) / "guard.py"
  # The launch script runs the guard with nothing built: standard library only.
  env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
  assert subprocess.run([sys.executable, str(guard), "pending", str(r.live)], env=env).returncode == 0
  result = subprocess.run([sys.executable, "-I", str(guard), "rollback", str(r.live), "buildFailed"], env=env,
                          capture_output=True, text=True)
  assert result.returncode == 0, result.stderr
  assert link_switch.checkout(r.live) == (r.c2, "main")
  assert git(r.live / "sub", "rev-parse", "HEAD") == r.s2
  state = link_switch.read_state(r.live)
  assert state["phase"] == "rolledBack" and state["reason"] == "buildFailed"
  assert state["rolledBackFrom"] == r.n1 and state["commit"] == r.c2 and state["branch"] == "main"
  assert subprocess.run([sys.executable, str(guard), "pending", str(r.live)], env=env).returncode == 1


def launcher_commit(r, name, build_exit):
  """A commit with the real launch script and stub build/manager (the launch-script guard)."""
  for relative in ("launch_chffrplus.sh", "launch_env.sh", "openpilot/kovapilot/gateway/link_switch.py"):
    target = r.origin / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / relative, target)
  manager = r.origin / "openpilot" / "system" / "manager"
  write(manager / "build.py", f"#!/bin/sh\necho build {name} >> \"$KOVA_TEST_LOG\"\nexit {build_exit}\n", 0o755)
  # Record which commit manager started, then end the launch script.
  write(manager / "manager.py", "#!/bin/sh\necho manager $(git rev-parse HEAD) >> \"$KOVA_TEST_LOG\"\n" +
                                "kill -TERM $PPID\n", 0o755)
  git(r.origin, "add", "-A")
  git(r.origin, "commit", "-qm", name)
  return git(r.origin, "rev-parse", "HEAD")


def test_launch_script_goes_back_when_the_change_does_not_build(repos):
  r = repos
  good = launcher_commit(r, "good", 0)
  bad = launcher_commit(r, "bad", 1)
  git(r.live, "fetch", "-q", "origin")
  git(r.live, "reset", "-q", "--hard", good)
  state = link_switch.switch(r.live, {"operation": "switch", "branch": "main", "commit": bad, "branchHead": bad,
                                      "beforeHead": good, "beforeBranch": "main"})
  assert state["phase"] == "staged", state
  stub = r.tmp / "bin"
  write(stub / "tmux", "#!/bin/sh\nexit 0\n", 0o755)
  os.symlink(sys.executable, stub / "python3")
  log = r.tmp / "launch.log"
  env = {**os.environ, "PATH": f"{stub}:{os.environ['PATH']}", "KOVA_TEST_LOG": str(log), "AGNOS_VERSION": "test"}
  env.pop("PYTHONPATH", None)
  result = subprocess.run(["bash", str(r.live / "launch_chffrplus.sh")], cwd=r.live, env=env, capture_output=True,
                          text=True, timeout=120)
  assert log.read_text().splitlines() == ["build bad", "build good", f"manager {good}"], result.stdout + result.stderr
  assert link_switch.checkout(r.live) == (good, "main")
  state = link_switch.read_state(r.live)
  assert state["phase"] == "rolledBack" and state["reason"] == "buildFailed" and state["rolledBackFrom"] == bad
  assert link_switch.read_previous(r.live) is None


class Clock:
  def __init__(self):
    self.t = 0.

  def __call__(self):
    return self.t


def proc(name, running=True, exit_code=0, should=True):
  return SimpleNamespace(name=name, running=running, exitCode=exit_code, shouldBeRunning=should)


def test_watch_marks_installed_once_every_started_process_stays_up(repos):
  r = repos
  assert link_switch.switch(r.live, job(r, "switch", "next", r.n2, r.n2))["phase"] == "staged"
  clock = Clock()
  states = iter([None, ["ui"], [], [], [], [], [], [], [], [], [], [], [], []])

  def probe():
    clock.t += 1
    return next(states)

  # updated exits 0 with updates off: not a failure.
  assert link_switch.unhealthy([proc("ui"), proc("updated", running=False), proc("x", running=False, exit_code=1,
                                                                                    should=False)]) == []
  assert link_switch.watch(r.live, probe=probe, clock=clock, reboot=lambda: pytest.fail("no reboot"))
  assert link_switch.read_state(r.live)["phase"] == "installed"
  assert link_switch.read_previous(r.live) is None
  assert link_switch.checkout(r.live) == (r.n2, "next")


def test_watch_goes_back_after_three_minutes_but_not_while_driving(repos):
  r = repos
  assert link_switch.switch(r.live, job(r, "switch", "next", r.n2, r.n2))["phase"] == "staged"
  clock = Clock()

  def probe():
    clock.t += 1
    return link_switch.unhealthy([proc("ui", running=False, exit_code=-11), proc("pandad")])

  driving = iter([True, True, False])
  waits, reboots = [], []
  assert not link_switch.watch(r.live, probe=probe, clock=clock, sleep=waits.append, is_driving=lambda: next(driving),
                               reboot=lambda: reboots.append(link_switch.checkout(r.live)))
  assert clock.t == pytest.approx(link_switch.START_TIMEOUT)
  assert waits == [5, 5]
  assert reboots == [(r.c2, "main")]
  state = link_switch.read_state(r.live)
  assert state["phase"] == "rolledBack" and state["reason"] == "startTimeout" and state["detail"] == ["ui"]


def test_interrupted_change_is_reported(repos):
  r = repos
  link_switch.write_state(r.live, {**job(r, "switch", "next", r.n2, r.n2), "phase": "queued"})
  assert link_switch.current_state(r.live)["phase"] == "queued"  # just started
  state = link_switch.current_state(r.live, now=lambda: time.time() + 60)  # noqa: TID251
  assert state["phase"] == "failed" and state["reason"] == "interrupted"


def test_gateway_changes_another_branch_commit_while_driving(repos):
  r = repos
  write(r.live / "a.txt", "edited\n")
  repo = GitRepository(r.live, maintenance_state=partial(link_switch.current_state, r.live),
                       apply_allowed=lambda: True, parked=lambda: False, enqueue=partial(link_switch.spawn, r.live))

  async def run():
    app = create_app(KovaParamsStore(None), lambda: False, git=repo)
    async with TestClient(TestServer(app)) as client:
      status = await (await client.get("/v1/git/status")).json()
      # KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 'kovaweb A'): the link is never authorized for a change
      # (mutationEnabled false) and its plan/apply are refused (0c2388259 [전달 ②]) - nothing is queued, the live checkout,
      # its edit and the state file stay; kovaweb prepares a version outside the running folder (test_git_stage_1216).
      # KOVA: 링크 Git 바꾸기 거절 · 실행 폴더·고친 파일·상태 파일 그대로.
      assert status["mutationEnabled"] is False and status["parked"] is False and status["inPlace"] is True
      assert status["dirty"] is True and status["dirtyFiles"] == ["a.txt"] and status["dirtyCount"] == 1
      log = await (await client.get("/v1/git/log", params={"branch": "next"})).json()
      assert [entry["commit"] for entry in log["entries"]][:2] == [r.n2, r.n1]
      assert (await client.get("/v1/git/log", params={"branch": "missing"})).status == 400
      data = {"operation": "reset", "branch": "next", "commit": r.n1}
      plan = await (await client.post("/v1/git/plan", json=data)).json()
      assert plan["error"]["code"] == "link_read_only" and "guarded" not in plan and "beforeBranch" not in plan
      assert (await (await client.post("/v1/git/plan", json={"operation": "switch", "branch": "main"})).json())["error"]["code"] == "link_read_only"
      async with client.post("/v1/git/apply", json=dict(data, planDigest=plan.get("planDigest"))) as response:
        assert response.status == 403
        assert (await response.json())["error"]["code"] == "link_read_only"
      for _ in range(600):
        status = await (await client.get("/v1/git/status")).json()
        if (status["maintenance"] or {}).get("phase") != "queued":
          break
        await asyncio.sleep(0.1)
      assert status["maintenance"] is None
      assert status["head"] == r.c2 and status["branch"] == "main" and status["dirty"] is True

  asyncio.run(run())
  assert not (link_switch.state_dir(r.live) / "state.json").exists()
  assert link_switch.checkout(r.live) == (r.c2, "main")


def test_gateway_waits_for_an_idle_updater_and_one_change_at_a_time(repos):
  r = repos
  allowed = {"value": False}
  started = []
  repo = GitRepository(r.live, maintenance_state=partial(link_switch.current_state, r.live),
                       apply_allowed=lambda: allowed["value"], enqueue=started.append)
  assert repo.status(True)["mutationBlock"] == "updaterBusy"
  allowed["value"] = True
  link_switch.write_state(r.live, {**job(r, "switch", "next", r.n2, r.n2), "phase": "queued"})
  assert repo.status(True)["mutationEnabled"] is False
  link_switch.write_state(r.live, {**job(r, "switch", "next", r.n2, r.n2), "phase": "staged"})
  assert repo.status(True)["mutationEnabled"] is True  # a change waiting for a restart can be replaced


def test_launch_script_has_no_staged_link_path():
  text = (ROOT / "launch_chffrplus.sh").read_text()
  assert ".kova_link_update" not in text and "kova_link_guard" in text and "KOVA_LINK_BUILD_GUARD=1" in text
  assert stat.S_IMODE((ROOT / "openpilot/kovapilot/gateway/link_switch.py").stat().st_mode) & 0o100
