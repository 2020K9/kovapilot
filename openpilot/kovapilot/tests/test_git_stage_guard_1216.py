"""kovaweb Git: only a version that goes back by itself is a candidate, and boot swaps in only the candidate it checked again
(kova_kovaweb_1216_fix1 - 비서실장님 12/16 18:2x review of f12d37019; plan out/comma-settings-web/PLAN.md 5 '무결성·공간·완료 확인
뒤에만 다음 부팅 후보 … 부팅 실패 시 정상 버전 복구').

fix 1 (guard support): after the swap only the new version's launch_chffrplus.sh can call the KovaLink guard (mark · build guard
and rollback · watch, before ./manager.py), reached from launch_openpilot.sh. A version without it fails prepare guardUnsupported
(no candidate) and is not swapped in at boot either (a candidate an older prepare made).
fix 2 (boot checks again): under the stage lock, right before the swap, the same check as the end of prepare - HEAD, tree, every
tracked file's content hashed again (not its stat data), no untracked or ignored file, every submodule the same at its gitlink,
guard support. A failure, a git error or timeout, or a busy lock leave the running folder exactly as it was.
KOVA: 보호 코드 없는 판 거절 · 부팅 직전 다시 검사·잠금 · 실패면 실행 판 그대로 (워커 모의만, 실기기 미확인).
"""
import fcntl
import hashlib
import os
import re
import subprocess
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.kovapilot.gateway import git_stage

ENV = {**os.environ, "GIT_TERMINAL_PROMPT": "0", "GIT_CONFIG_COUNT": "1", "GIT_CONFIG_KEY_0": "protocol.file.allow",
       "GIT_CONFIG_VALUE_0": "always"}
NOLFS = ("-c", "filter.lfs.process=", "-c", "filter.lfs.clean=", "-c", "filter.lfs.smudge=", "-c", "filter.lfs.required=false")
LAUNCH, OPENPILOT_LAUNCH = "launch_chffrplus.sh", "launch_openpilot.sh"
STOCK_LAUNCH = "#!/bin/sh\nexit 0\n"  # a version without the protection code (비서실장님's scene)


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


def real_launch(folder: Path) -> None:
  """This version's own launch files (they call the guard)."""
  for name in (LAUNCH, OPENPILOT_LAUNCH):
    (folder / name).write_bytes(Path(BASEDIR, name).read_bytes())
    (folder / name).chmod(0o755)


class World:
  """origin: master (guarded) · dev (guarded, submodule moved) · stock (launch exits 0) · elsewhere (launch_openpilot.sh runs
  another script) · nolaunch (no launch_openpilot.sh). running = master."""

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
    (work / ".gitignore").write_text("*.log\n")
    real_launch(work)
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "m1")
    g(work, "submodule", "add", "-q", str(tmp_path / "sub.git"), "sub")
    g(work / "sub", "checkout", "-q", self.s1)
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "m2")
    (work / "b.txt").write_text("b\n")
    g(work, "add", ".")
    g(work, "commit", "-q", "-m", "m3")
    self.m3 = g(work, "rev-parse", "HEAD")
    for branch, name, text in (("stock", LAUNCH, STOCK_LAUNCH), ("elsewhere", OPENPILOT_LAUNCH, "#!/usr/bin/env bash\n\nexec ./launch_stock.sh\n"),
                               ("nolaunch", OPENPILOT_LAUNCH, None)):
      g(work, "checkout", "-q", "-b", branch, self.m3)
      if text is None:
        g(work, "rm", "-q", name)
      else:
        (work / name).write_text(text)
      g(work, "commit", "-q", "-m", branch, "--", name)
    g(work, "checkout", "-q", "master")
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

  def ready(self, branch="dev"):
    state = git_stage.prepare(self.running, {"branch": branch, "commit": None}, r=self.stage)
    assert state["phase"] == "ready", state
    return state


@pytest.fixture
def world(tmp_path, monkeypatch):
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(tmp_path / "safe_staging"))
  monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
  monkeypatch.setenv("GIT_CONFIG_KEY_0", "protocol.file.allow")
  monkeypatch.setenv("GIT_CONFIG_VALUE_0", "always")
  return World(tmp_path)


def refused(world, reason, detail=None, path=None):
  """boot did not swap: the running folder as it was, the candidate not looked at again (kept as failed/), the reason kept."""
  assert fingerprint(world.running) == world.before
  state = git_stage.read_state(world.stage)
  assert (state["phase"], state["reason"], state.get("detail"), state.get("path")) == ("failed", reason, detail, path), state
  assert state["checkedAt"] == "boot"
  assert not (world.stage / git_stage.RECORD).exists() and not (world.stage / git_stage.NEXT).exists()
  assert (world.stage / git_stage.FAILED).is_dir()
  assert git_stage.boot(world.running, r=world.stage) is False
  assert fingerprint(world.running) == world.before


# ---- fix 1: guard support ----

@pytest.mark.parametrize("branch, gap", [("stock", "launch_chffrplus.sh:dir"), ("elsewhere", "launch_openpilot.sh:chain"),
                                         ("nolaunch", "launch_openpilot.sh:missing")])
def test_a_version_that_cannot_go_back_by_itself_is_not_prepared(world, branch, gap):
  state = git_stage.prepare(world.running, {"branch": branch, "commit": None}, r=world.stage)
  assert (state["phase"], state["reason"], state.get("detail")) == ("failed", "guardUnsupported", gap), state
  assert not (world.stage / git_stage.NEXT).exists() and not (world.stage / git_stage.RECORD).exists()
  assert not (world.stage / git_stage.TMP).exists()
  assert fingerprint(world.running) == world.before
  assert git_stage.boot(world.running, r=world.stage) is False
  assert fingerprint(world.running) == world.before


def test_a_guarded_version_is_prepared_and_swapped_in(world):
  world.ready("dev")
  assert git_stage.boot(world.running, r=world.stage) is True
  assert world.head(world.running) == world.d1 and world.head(world.running / "sub") == world.s2
  assert git_stage.status(world.stage)["phase"] == "swapped"


def test_a_candidate_an_older_prepare_made_without_the_guard_is_not_swapped_in(world, monkeypatch):
  # the prepare of f12d37019 did not look at the guard: a ready candidate of the stock-like version
  monkeypatch.setattr(git_stage, "guard_gap", lambda folder: None, raising=False)
  world.ready("stock")
  monkeypatch.undo()
  assert git_stage.boot(world.running, r=world.stage) is False
  refused(world, "guardUnsupported", "launch_chffrplus.sh:dir")


@pytest.mark.parametrize("change, gap", [
  (None, None),
  ("comment out the watch", "launch_chffrplus.sh:guardBlock"),
  ("manager before the guard", "launch_chffrplus.sh:order"),
  ("not executable", "launch_chffrplus.sh:notExecutable"),
  ("launch_openpilot.sh links to it", None),
  ("launch_openpilot.sh links elsewhere", "launch_openpilot.sh:chain"),
])
def test_guard_gap_reads_the_two_launch_scripts(tmp_path, change, gap):
  folder = tmp_path / "version"
  folder.mkdir()
  real_launch(folder)
  launch = folder / LAUNCH
  text = launch.read_text()
  if change == "comment out the watch":
    launch.write_text(text.replace('    setsid python3 "$kova_link_guard" watch', '    # setsid python3 "$kova_link_guard" watch'))
  elif change == "manager before the guard":
    launch.write_text(text.replace("function launch {\n", "function launch {\n  ./manager.py\n", 1))
  elif change == "not executable":
    launch.chmod(0o644)
  elif change is not None:
    (folder / OPENPILOT_LAUNCH).unlink()
    if change.endswith("elsewhere"):
      (folder / "launch_stock.sh").write_text(STOCK_LAUNCH)
      (folder / "launch_stock.sh").chmod(0o755)
    (folder / OPENPILOT_LAUNCH).symlink_to("launch_stock.sh" if change.endswith("elsewhere") else LAUNCH)
  assert git_stage.guard_gap(folder) == gap


def test_every_stage_reason_reads_in_korean_on_kovaweb():
  js = (Path(git_stage.__file__).parent / "kovaweb" / "static" / "kovaweb.js").read_text()
  block = re.search(r"const STAGE_REASON = \{(.*?)\};", js, re.S).group(1)
  assert set(git_stage.REASONS) <= set(re.findall(r"(\w+):", block))
  assert "보호 코드가 없어 준비하지 않았습니다" in block


# ---- fix 2: boot checks the candidate again ----

def _same_size_and_times(path: Path, text: str) -> None:
  st = path.stat()
  assert len(text.encode()) == st.st_size
  path.write_text(text)
  os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns))


@pytest.mark.parametrize("case, detail, path", [
  ("tracked file changed", "trackedContent", "a.txt"),
  ("content only, same size and times", "trackedContent", "a.txt"),
  ("tracked file removed", "trackedContent", "d.txt"),
  ("file added", "untrackedFile", "new.txt"),
  ("ignored file", "ignoredFile", "x.log"),
  ("submodule file changed", "trackedContent", "sub/s.txt"),
  ("submodule file added", "untrackedFile", "sub/extra.txt"),
  ("submodule head moved", "submoduleHead", "sub"),
  ("head moved", "head", None),
])
def test_boot_checks_the_candidate_again_and_a_change_leaves_the_running_version(world, case, detail, path):
  world.ready("dev")
  candidate = world.stage / git_stage.NEXT
  if case == "tracked file changed":
    (candidate / "a.txt").write_text("CHANGED AFTER PREPARE\n")
  elif case == "content only, same size and times":
    _same_size_and_times(candidate / "a.txt", "z\n")
  elif case == "tracked file removed":
    (candidate / "d.txt").unlink()
  elif case == "file added":
    (candidate / "new.txt").write_text("new\n")
  elif case == "ignored file":
    (candidate / "x.log").write_text("log\n")
  elif case == "submodule file changed":
    (candidate / "sub" / "s.txt").write_text("S2\n")
  elif case == "submodule file added":
    (candidate / "sub" / "extra.txt").write_text("extra\n")
  elif case == "submodule head moved":
    g(candidate / "sub", "checkout", "-q", world.s1)
  else:
    g(candidate, "checkout", "-q", "--detach", world.m3)
  assert git_stage.boot(world.running, r=world.stage) is False
  refused(world, "integrityFailed", detail, path)


def test_a_busy_stage_lock_keeps_the_candidate_for_the_next_boot(world):
  world.ready("dev")
  with open(world.stage / "lock", "a") as held:
    fcntl.flock(held, fcntl.LOCK_EX)  # a preparation (or a cancel) holds the stage
    assert git_stage.boot(world.running, r=world.stage) is False
    assert fingerprint(world.running) == world.before
    assert (world.stage / git_stage.RECORD).exists() and (world.stage / git_stage.NEXT).is_dir()
    state = git_stage.read_state(world.stage)
    assert state["phase"] == "ready" and "bootDeferred" not in state, state  # busy non-owner writes nothing
  assert git_stage.boot(world.running, r=world.stage) is True  # the next boot takes it
  assert world.head(world.running) == world.d1


@pytest.mark.parametrize("failure, detail", [(subprocess.CalledProcessError(128, ["git", "update-index"]), "gitError"),
                                             (subprocess.TimeoutExpired(["git", "update-index"], 1), "timeout")])
def test_a_git_error_or_timeout_in_the_check_leaves_the_running_version(world, monkeypatch, failure, detail):
  world.ready("dev")
  real = git_stage.git

  def broken(repo, *args, **kwargs):
    if "ls-tree" in args:  # raw committed tree read in the content check
      raise failure
    return real(repo, *args, **kwargs)
  monkeypatch.setattr(git_stage, "git", broken)
  assert git_stage.boot(world.running, r=world.stage) is False
  monkeypatch.undo()
  refused(world, "integrityFailed", detail)


def test_without_the_running_commit_the_guard_has_no_way_back_so_nothing_is_swapped(world, monkeypatch):
  world.ready("dev")

  def unreadable(repo):
    raise subprocess.CalledProcessError(128, ["git", "rev-parse", "HEAD"])
  monkeypatch.setattr(git_stage.link_switch, "checkout", unreadable)
  assert git_stage.boot(world.running, r=world.stage) is False
  monkeypatch.undo()
  refused(world, "integrityFailed", "runningHead")


@pytest.mark.parametrize("case, detail, path", [("file added", "untrackedFile", "new.txt"), ("ignored file", "ignoredFile", "x.log"),
                                                ("submodule file changed", "trackedContent", "sub/s.txt")])
def test_prepare_ends_with_the_same_check(world, case, detail, path):
  def tamper(tmp):
    if case == "file added":
      (tmp / "new.txt").write_text("new\n")
    elif case == "ignored file":
      (tmp / "x.log").write_text("log\n")
    else:
      (tmp / "sub" / "s.txt").write_text("S2\n")
  state = git_stage.prepare(world.running, {"branch": "dev", "commit": None}, r=world.stage, tamper=tamper)
  assert (state["phase"], state["reason"], state.get("detail"), state.get("path")) == ("failed", "integrityFailed", detail, path)
  assert not (world.stage / git_stage.NEXT).exists() and not (world.stage / git_stage.RECORD).exists()
  assert not (world.stage / git_stage.TMP).exists()
  assert fingerprint(world.running) == world.before
  assert git_stage.boot(world.running, r=world.stage) is False


def test_lfs_files_are_checked_by_their_content_without_running_a_filter(tmp_path):
  """A pointer as checked out, or the real bytes of its sha256 (pulled), is the commit's; other bytes of the same size are not.
  A raw file under an lfs attribute (like openpilot's qrcode_*.npz) is hashed as it is."""
  repo = tmp_path / "version"
  repo.mkdir()
  g(repo, "init", "-q", "-b", "master")
  (repo / ".gitattributes").write_text("*.bin filter=lfs diff=lfs merge=lfs -text\n*.npz filter=lfs diff=lfs merge=lfs -text\n")
  content = b"model bytes\n" * 200
  digest = hashlib.sha256(content).hexdigest()
  pointer = f"version https://git-lfs.github.com/spec/v1\noid sha256:{digest}\nsize {len(content)}\n".encode()
  (repo / "model.bin").write_bytes(pointer)
  (repo / "raw.npz").write_bytes(b"\x93NUMPY raw bytes in the commit")
  real_launch(repo)
  g(repo, *NOLFS, "add", ".")
  g(repo, *NOLFS, "commit", "-q", "-m", "v")
  commit, tree = g(repo, "rev-parse", "HEAD"), g(repo, "rev-parse", "HEAD^{tree}")
  scratch = tmp_path / "scratch"
  scratch.mkdir()
  git_stage.check_candidate(repo, commit, tree, scratch=scratch)  # the pointer as checked out
  (repo / "model.bin").write_bytes(content)
  git_stage.check_candidate(repo, commit, tree, scratch=scratch)  # pulled: the bytes of the pointer's sha256
  (repo / "model.bin").write_bytes(b"X" + content[1:])
  with pytest.raises(git_stage.StageFailed) as failed:
    git_stage.check_candidate(repo, commit, tree, scratch=scratch)
  assert (failed.value.reason, failed.value.detail, failed.value.path) == ("integrityFailed", "lfsContent", "model.bin")
  assert sorted(p.name for p in scratch.iterdir()) == []  # its temporary index is gone
