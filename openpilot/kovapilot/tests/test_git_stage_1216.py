"""Git outside the running folder (kova_kovaweb_1216 [전달 ③], janpoo 12/16 09:06 · plan 5) on real local repositories.

prepare at any vehicle state (no vehicle input exists) leaves every byte of the running folder as it was; a broken connection,
too little space, a failed integrity check, a cancel or an interrupted run leave the running version; only a checked
candidate is the next boot's; boot swaps it in; a failed build or start goes back to the previous folder exactly; a good start
removes the previous folder; nothing reboots except the guard's stock reboot after a failed start.
KOVA: 주행 중 준비 · 실행 트리 지문 같음 · 끊김/공간 부족/무결성 실패/취소/중단 · 부팅 바꿈·되돌림 모의(워커만, 실기기 미확인).
"""
import asyncio
import hashlib
import ipaddress
import os
import subprocess
from pathlib import Path

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.common.basedir import BASEDIR
from openpilot.kovapilot.gateway import git_stage, lan, link_switch
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.git import git_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity

ENV = {**os.environ, "GIT_TERMINAL_PROMPT": "0", "GIT_CONFIG_COUNT": "1", "GIT_CONFIG_KEY_0": "protocol.file.allow",
       "GIT_CONFIG_VALUE_0": "always"}


def g(cwd, *args):
  return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=cwd, check=True, capture_output=True,
                        text=True, env=ENV).stdout.strip()


def fingerprint(root: Path, skip=()) -> str:
  """Every file under the folder (also .git): path, mode and content; links by target. skip: relative folders left out."""
  h = hashlib.sha256()
  for base, dirs, files in os.walk(root):
    dirs.sort()
    dirs[:] = [d for d in dirs if str(Path(base, d).relative_to(root)) not in skip]
    for name in sorted(files):
      path = Path(base, name)
      st = path.lstat()
      h.update(f"{path.relative_to(root)}\0{st.st_mode}\0".encode())
      h.update(os.readlink(path).encode() if path.is_symlink() else path.read_bytes())
  return h.hexdigest()


class World:
  def __init__(self, tmp_path):
    self.tmp = tmp_path
    sub = tmp_path / "subwork"
    sub.mkdir()
    g(sub, "init", "-q", "-b", "master")
    (sub / "s.txt").write_text("s1\n")
    g(sub, "add", ".")
    g(sub, "commit", "-q", "-m", "s1")
    self.s1 = g(sub, "rev-parse", "HEAD")
    (sub / "s.txt").write_text("s2\n")
    g(sub, "commit", "-q", "-am", "s2")
    self.s2 = g(sub, "rev-parse", "HEAD")
    g(tmp_path, "clone", "-q", "--bare", str(sub), "sub.git")
    work = tmp_path / "work"
    work.mkdir()
    g(work, "init", "-q", "-b", "master")
    (work / "a.txt").write_text("a\n")
    for name in ("launch_chffrplus.sh", "launch_openpilot.sh"):  # fix1: this version's launch files (they call the guard)
      (work / name).write_bytes(Path(BASEDIR, name).read_bytes())
      (work / name).chmod(0o755)
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "m1")
    self.m1 = g(work, "rev-parse", "HEAD")
    g(work, "submodule", "add", "-q", str(tmp_path / "sub.git"), "sub")
    g(work / "sub", "checkout", "-q", self.s1)
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "m2")
    self.m2 = g(work, "rev-parse", "HEAD")
    (work / "b.txt").write_text("b\n")
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "m3")
    self.m3 = g(work, "rev-parse", "HEAD")
    g(work, "checkout", "-q", "-b", "dev")
    g(work / "sub", "checkout", "-q", self.s2)
    (work / "d.txt").write_text("d\n")
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "d1")
    self.d1 = g(work, "rev-parse", "HEAD")
    g(tmp_path, "clone", "-q", "--bare", str(work), "origin.git")
    g(tmp_path, "clone", "-q", "--branch", "master", str(tmp_path / "origin.git"), "running")
    self.running = tmp_path / "running"
    g(self.running, "submodule", "update", "-q", "--init")
    self.stage = tmp_path / "stage"
    self.before = fingerprint(self.running)

  def head(self, path):
    return g(path, "rev-parse", "HEAD")


@pytest.fixture
def world(tmp_path, monkeypatch):
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(tmp_path / "safe_staging"))
  monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
  monkeypatch.setenv("GIT_CONFIG_KEY_0", "protocol.file.allow")
  monkeypatch.setenv("GIT_CONFIG_VALUE_0", "always")
  return World(tmp_path)


def test_prepare_any_time_leaves_the_running_folder_and_makes_the_candidate(world):
  state = git_stage.prepare(world.running, {"branch": "dev", "commit": None}, r=world.stage)
  assert state["phase"] == "ready" and state["commit"] == world.d1 and state["pinned"] is False, state
  assert fingerprint(world.running) == world.before  # not one byte of the running folder (and its .git) changed
  candidate = world.stage / git_stage.NEXT
  assert world.head(candidate) == world.d1 and world.head(candidate / "sub") == world.s2
  assert g(candidate, "remote", "get-url", "origin") == str(world.tmp / "origin.git")
  assert git_stage.status(world.stage)["phase"] == "ready"
  assert not (world.stage / git_stage.TMP).exists()


def test_an_older_commit_is_pinned(world):
  state = git_stage.prepare(world.running, {"branch": "master", "commit": world.m2}, r=world.stage)
  assert state["phase"] == "ready" and state["commit"] == world.m2 and state["pinned"] is True
  assert world.head(world.stage / git_stage.NEXT / "sub") == world.s1  # from the running folder's own submodule
  assert fingerprint(world.running) == world.before


@pytest.mark.parametrize("case", ["no connection", "no space", "integrity", "not of that branch", "bad request"])
def test_failures_leave_the_running_version_and_no_candidate(world, case):
  kwargs = {}
  job = {"branch": "dev", "commit": None}
  if case == "no connection":
    g(world.running, "remote", "set-url", "origin", str(world.tmp / "gone.git"))
    world.before = fingerprint(world.running)
  elif case == "no space":
    kwargs["free"] = lambda path: 10
  elif case == "integrity":
    kwargs["tamper"] = lambda tmp: (tmp / "a.txt").write_text("changed\n")
  elif case == "not of that branch":
    job = {"branch": "master", "commit": world.d1}
  else:
    job = {"branch": "-x", "commit": None}
  state = git_stage.prepare(world.running, job, r=world.stage, **kwargs)
  want = {"no connection": "fetchFailed", "no space": "noSpace", "integrity": "integrityFailed", "not of that branch": "targetMissing",
          "bad request": "invalidTarget"}[case]
  assert (state["phase"], state["reason"]) == ("failed", want)
  assert fingerprint(world.running) == world.before
  assert not (world.stage / git_stage.NEXT).exists() and not (world.stage / git_stage.RECORD).exists()
  assert not (world.stage / git_stage.TMP).exists()
  assert git_stage.boot(world.running, r=world.stage) is False
  assert fingerprint(world.running) == world.before


def test_interrupted_and_cancelled(world):
  # a preparation whose process died: reported failed, its half checkout is cleaned by the next one
  (world.stage / git_stage.TMP).mkdir(parents=True)
  (world.stage / git_stage.TMP / "half").write_text("x")
  git_stage.write_state({"phase": "preparing", "pid": 999999, "branch": "dev"}, world.stage)
  assert git_stage.status(world.stage)["reason"] == "interrupted"
  assert git_stage.boot(world.running, r=world.stage) is False
  assert git_stage.prepare(world.running, {"branch": "dev", "commit": None}, r=world.stage)["phase"] == "ready"
  assert not (world.stage / git_stage.TMP).exists()
  # cancel a ready candidate: nothing for the next boot
  assert git_stage.cancel(world.stage)["phase"] == "cancelled"
  assert not (world.stage / git_stage.NEXT).exists() and git_stage.boot(world.running, r=world.stage) is False
  # a cancel asked while preparing stops it at its next step
  original = git_stage._check_cancel
  calls = []

  def cancel_on_second(r):
    calls.append(r)
    if len(calls) == 2:
      (r / "cancel").write_text("1\n")
    original(r)
  git_stage._check_cancel = cancel_on_second
  try:
    state = git_stage.prepare(world.running, {"branch": "dev", "commit": None}, r=world.stage)
  finally:
    git_stage._check_cancel = original
  assert state["phase"] == "cancelled" and not (world.stage / git_stage.NEXT).exists()
  assert fingerprint(world.running) == world.before


def _swapped(world):
  assert git_stage.prepare(world.running, {"branch": "dev", "commit": None}, r=world.stage)["phase"] == "ready"
  params_root = world.tmp / "params"
  (params_root / "d").mkdir(parents=True)
  assert git_stage.boot(world.running, r=world.stage, params_root=params_root) is True
  return params_root


def test_boot_swaps_once_and_a_failed_build_goes_back_exactly(world):
  params_root = _swapped(world)
  assert world.head(world.running) == world.d1
  assert fingerprint(world.stage / git_stage.PREVIOUS) == world.before  # the old folder, untouched, kept as the way back
  guard = link_switch.state_dir(world.running)
  assert (guard / "guard.py").read_bytes() == Path(git_stage.__file__).read_bytes()
  assert (guard / "link_switch.py").read_bytes() == Path(link_switch.__file__).read_bytes()
  assert link_switch.read_previous(world.running) == (world.m3, "master")
  assert (params_root / "d" / "UpdaterTargetBranch").read_text() == "dev"
  assert git_stage.status(world.stage)["phase"] == "swapped"
  assert git_stage.boot(world.running, r=world.stage) is False  # once
  # the launch script's 'did not build' path
  assert git_stage.rollback(world.running, "buildFailed") is True
  # back exactly; only its own KovaLink state file says what happened
  assert fingerprint(world.running, skip=(".git/kova_link",)) == world.before
  assert link_switch.read_state(world.running)["phase"] == "rolledBack"
  assert world.head(world.stage / git_stage.FAILED) == world.d1
  assert git_stage.status(world.stage)["phase"] == "rolledBack"


def test_a_start_that_does_not_come_up_goes_back_and_the_guard_reboots(world):
  _swapped(world)
  now, reboots = [0.0], []

  def clock():
    now[0] += 1.0
    return now[0]
  assert git_stage.watch(world.running, probe=lambda: ["controlsd"], clock=clock, sleep=lambda s: None, is_driving=lambda: False,
                         reboot=lambda: reboots.append(True)) is False
  assert reboots == [True]
  assert fingerprint(world.running, skip=(".git/kova_link",)) == world.before
  assert link_switch.read_state(world.running)["reason"] == "startTimeout"


def test_a_good_start_removes_the_previous_folder(world):
  _swapped(world)
  now, reboots = [0.0], []

  def clock():
    now[0] += 1.0
    return now[0]
  assert git_stage.watch(world.running, probe=list, clock=clock, sleep=lambda s: None, is_driving=lambda: False,
                         reboot=lambda: reboots.append(True)) is True
  assert reboots == [] and not (world.stage / git_stage.PREVIOUS).exists()
  assert git_stage.status(world.stage)["phase"] == "installed" and world.head(world.running) == world.d1
  assert not (link_switch.state_dir(world.running) / git_stage.SWAP).exists()


def test_an_older_commit_boots_pinned_so_the_updater_keeps_it(world):
  """Not the branch head: pinned in the new folder (updated.kova_link_pin / launch_chffrplus.sh read it), as link_switch did."""
  assert git_stage.prepare(world.running, {"branch": "master", "commit": world.m2}, r=world.stage)["pinned"] is True
  assert git_stage.boot(world.running, r=world.stage) is True
  assert world.head(world.running) == world.m2
  assert link_switch.read_pin(world.running) == (world.m2, "master")
  assert git_stage.rollback(world.running, "buildFailed") is True
  assert link_switch.read_pin(world.running) is None  # the previous folder had no pin


def test_a_new_preparation_waits_for_the_last_swap(world):
  _swapped(world)
  state = git_stage.prepare(world.running, {"branch": "master", "commit": None}, r=world.stage)
  assert (state["phase"], state["reason"]) == ("failed", "previousPending")


def test_the_launch_script_puts_it_in_place_before_anything_runs():
  text = Path(BASEDIR, "launch_chffrplus.sh").read_text()
  hook = text.index('git_stage.py" boot "$DIR"')
  assert hook < text.index("overlay_consistent") < text.index("kova_link_guard=") < text.index("./manager.py")
  assert 'exec "$DIR/launch_chffrplus.sh"' in text[hook:hook + 400]
  source = Path(git_stage.__file__).read_text()
  assert "reboot" not in source.split("def prepare", 1)[1].split("def cancel", 1)[0]  # preparing never reboots


def test_kovaweb_git_part(world, tmp_path, monkeypatch):
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  spawned = []

  def spawn(repo, job, r=None):
    spawned.append(job)
    return git_stage.prepare(repo, job, r=r)
  app = create_web_app(access, sessions, parts=[git_part(world.running, stage_root=world.stage, spawn=spawn,
                                                         ls_remote=lambda: [{"name": "dev", "commit": world.d1}])])

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    headers = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async with client.get("/api/git", headers=headers) as r:
          doc = await r.json()
          assert doc["current"] == {"commit": world.m3, "branch": "master", "pinned": False}
          assert doc["branches"] == [{"name": "dev", "commit": world.d1}] and doc["stage"]["phase"] == "none"
        for bad in ({"branch": "dev", "commit": "x"}, {"branch": "../x"}, {"branch": "dev", "extra": 1}, {}):
          async with client.post("/api/git/prepare", headers=headers, json=bad) as r:
            assert r.status == 400, bad
        async with client.post("/api/git/prepare", headers=headers, json={"branch": "dev", "commit": None}) as r:
          assert r.status == 200 and (await r.json())["stage"]["phase"] == "ready"
        async with client.post("/api/git/cancel", headers=headers, json={}) as r:
          assert (await r.json())["stage"]["phase"] == "cancelled"
    finally:
      await runner.cleanup()
  asyncio.run(check())
  assert spawned == [{"branch": "dev", "commit": None}]
  assert fingerprint(world.running) == world.before
