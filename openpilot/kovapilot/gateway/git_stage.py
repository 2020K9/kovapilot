#!/usr/bin/env python3
"""Prepare a Git change outside the running folder, for the next boot (kova_kovaweb_1216 [전달 ③], janpoo 12/16 09:06 'git의
경우는 교체 후 재부팅해야 적용되니, 이것도 주행중에 가능하게 해도되' · 09:16 plan 5).

kovaweb picks an allowed remote branch (origin) and a revision of it; this file:
- prepare (its own low-priority process, any vehicle state): a new checkout in STAGE_ROOT (on /data, outside the running folder):
  a local clone of the running repository (hard links, the running folder is only read), the picked branch fetched from origin,
  the revision checked out, its submodules (from the running ones when they have the commit, else from their origin) and LFS
  files. Then integrity (HEAD = the commit, its tree, a clean status, every submodule at its gitlink) and space - and only then
  it becomes the next boot's candidate (STAGE_ROOT/next + next.json, written last). A version whose own launch scripts do not
  call the guard (guard_gap) is not prepared at all (guardUnsupported): after a swap nothing else could bring the previous
  folder back. Nothing of the running folder or of a running process changes, nothing restarts or reboots. A broken
  connection, too little space, a failed check or a cancel leaves the running version as it is (the half-made checkout is
  removed).
- boot (launch_chffrplus.sh, before anything runs from the folder, the same moment and the same two renames as the stock
  overlay update): the running folder becomes STAGE_ROOT/previous and the candidate the folder; the KovaLink guard of
  link_switch.py (build, then openpilot up within three minutes) watches it, with this file as its guard (kova_link/guard.py).
  A candidate whose version does not call the guard (one an older prepare made) is not swapped in (failed/).
- rollback (the guard, when the new version does not build or come up): the previous folder is put back as it was, the new one
  goes to STAGE_ROOT/failed; the stock reboot of the guard follows (link_switch.watch). After a good start the previous folder is
  removed.
Standard library only (it runs before the build, and as the guard copy next to link_switch.py).
KOVA: 실행 중 폴더 밖에 준비 → 무결성·공간·완료 뒤에만 다음 부팅 후보 · 주행 중 준비 됨 · 실행 트리·프로세스 손 0·자동 재부팅 0 ·
끊김·공간 부족·무결성 실패 → 지금 판 그대로 · 새 판이 안 켜지면 직전 폴더로.
KOVA kova_kovaweb_1216_fix1 (비서실장님 12/16 검토): 되돌림 보호 코드(guard)를 안 부르는 판은 준비 0 · 부팅 때도 안 바꿈.
"""
import contextlib
import fcntl
import importlib.util
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import threading
import time
from pathlib import Path


def _link_switch():
  here = Path(__file__).resolve().parent
  if here.name != "kova_link":
    try:
      from openpilot.kovapilot.gateway import link_switch as module
      return module
    except ImportError:
      pass
  # the guard copy (kova_link/guard.py next to kova_link/link_switch.py) or a run before PYTHONPATH is set
  spec = importlib.util.spec_from_file_location("kova_stage_link_switch", here / "link_switch.py")
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


link_switch = _link_switch()

ROOT_ENV = "KOVA_STAGE_ROOT"
DEFAULT_ROOT = "/data/kova_stage"
NEXT, TMP, PREVIOUS, FAILED = "next", "candidate.tmp", "previous", "failed"
RECORD, STATE, SWAP = "next.json", "state.json", "stage_swap.json"
MARGIN = 1 << 30  # free space kept besides the size of the running folder
PHASES = ("preparing", "ready", "failed", "cancelled", "swapped", "installed", "rolledBack")
# every reason a stage state carries (kovaweb.js STAGE_REASON has its Korean line)
REASONS = ("busy", "invalidTarget", "previousPending", "noSpace", "fetchFailed", "targetMissing", "guardUnsupported",
           "submoduleFetchFailed", "lfsFailed", "integrityFailed", "cancelled", "prepareFailed", "interrupted", "candidateMissing",
           "swapFailed", "buildFailed", "startTimeout", "rollback")
ALLOW_LOCAL = ("-c", "protocol.file.allow=always")  # submodules cloned from the running folder's own ones

# Guard support (guard_gap): the KovaLink guard block of launch_chffrplus.sh (85e0b8cbd L117~145), these steps in this order,
# all before ./manager.py; launch_openpilot.sh (what the comma starts) runs launch_chffrplus.sh.
LAUNCH, OPENPILOT_LAUNCH = "launch_chffrplus.sh", "launch_openpilot.sh"
GUARD_STEPS = tuple((name, re.compile(pattern)) for name, pattern in (
  ("dir", r'kova_link_dir="\$\(git -C "\$DIR" rev-parse --absolute-git-dir\b[^)]*\)/kova_link"'),
  ("armed", r'\[ -f "\$kova_link_dir/previous" \]'),
  ("guard", r'kova_link_guard="\$kova_link_dir/guard\.py"'),
  ("mark", r'python3 "\$kova_link_guard" mark "\$DIR"'),
  ("build", r'KOVA_LINK_BUILD_GUARD=1 \./build\.py'),
  ("rollback", r'python3 "\$kova_link_guard" rollback "\$DIR" buildFailed'),
  ("watch", r'setsid python3 "\$kova_link_guard" watch "\$DIR"'),
))
MANAGER = re.compile(r"(?:^|[\s;&|(])\./manager\.py\b")
CHAIN = re.compile(r'^(?:exec\s+)?(?:"?\$\{?DIR\}?"?/|\./)launch_chffrplus\.sh\b')


class StageFailed(RuntimeError):
  def __init__(self, reason, detail=None, path=None):
    super().__init__(reason if detail is None else f"{reason}: {detail}")
    self.reason, self.detail, self.path = reason, detail, path

  def fields(self) -> dict:
    return {"reason": self.reason, **({"detail": self.detail} if self.detail else {}), **({"path": self.path} if self.path else {})}


def root() -> Path:
  return Path(os.getenv(ROOT_ENV, DEFAULT_ROOT))


def git(repo, *args, timeout=link_switch.STEP_TIMEOUT, check=True):
  return link_switch.git(repo, *args, timeout=timeout, check=check)


def _write_json(path: Path, value) -> None:
  link_switch._write(path, json.dumps(value, sort_keys=True))


def _read_json(path: Path):
  try:
    value = json.loads(path.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return None
  return value if isinstance(value, dict) else None


def write_state(state, r=None) -> None:
  r = r or root()
  r.mkdir(parents=True, exist_ok=True)
  _write_json(r / STATE, {**state, "time": int(time.time())})  # noqa: TID251 (the state outlives a reboot)


def read_state(r=None):
  return _read_json((r or root()) / STATE)


def _remove(path: Path) -> None:
  if path.is_symlink():
    path.unlink()
  elif path.exists():
    shutil.rmtree(path, ignore_errors=True)


def _locked(r: Path) -> bool:
  try:
    with open(r / "lock", "a") as lock:
      try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      except OSError:
        return True
      fcntl.flock(lock, fcntl.LOCK_UN)
  except OSError:
    pass
  return False


def status(r=None) -> dict:
  """The stage state for kovaweb; a preparation whose process is gone is reported as failed (interrupted)."""
  r = r or root()
  state = read_state(r) or {"phase": "none"}
  if state.get("phase") == "preparing" and not _locked(r):
    state = {**{k: v for k, v in state.items() if k != "pid"}, "phase": "failed", "reason": "interrupted"}
  if state.get("phase") == "ready" and (_read_json(r / RECORD) is None or not (r / NEXT).is_dir()):
    state = {**state, "phase": "failed", "reason": "candidateMissing"}
  return state


def disk_free(path: Path) -> int:
  return shutil.disk_usage(path).free


def folder_size(repo) -> int:
  """Bytes of every file under the running folder (its checkout, .git, submodules, LFS and build outputs): what a new
  version may take beside it."""
  total = 0
  for base, _dirs, files in os.walk(repo):
    for name in files:
      with contextlib.suppress(OSError):
        total += os.lstat(os.path.join(base, name)).st_size
  return total


def _check_cancel(r: Path) -> None:
  if (r / "cancel").exists():
    raise StageFailed("cancelled")


def _submodules(repo: Path, tmp: Path, commit: str) -> None:
  gitlinks = link_switch.submodules(tmp, commit)
  if not gitlinks:
    return
  names = {}
  listed = git(tmp, "config", "-f", ".gitmodules", "--get-regexp", r"^submodule\..*\.path$", check=False)
  for line in listed.splitlines():
    key, _, path = line.partition(" ")
    names[path] = key[len("submodule."):-len(".path")]
  git(tmp, "submodule", "init")
  for path in gitlinks:
    source = Path(repo, path)
    if path in names and (source / ".git").exists():
      git(tmp, "config", f"submodule.{names[path]}.url", str(source))  # the running folder's own copy first (no download)
  try:
    git(tmp, *ALLOW_LOCAL, "submodule", "update", "--recursive", "--force", timeout=link_switch.FETCH_TIMEOUT)
  except (subprocess.SubprocessError, OSError):
    try:
      git(tmp, "submodule", "sync", "--recursive")
      git(tmp, "submodule", "update", "--init", "--recursive", "--force", timeout=link_switch.FETCH_TIMEOUT)
    except (subprocess.SubprocessError, OSError) as exc:
      raise StageFailed("submoduleFetchFailed") from exc
  git(tmp, "submodule", "sync", "--recursive")  # their origin URLs again


def _link_tree(source: Path, target: Path) -> None:
  for base, _, files in os.walk(source):
    rel = Path(base).relative_to(source)
    (target / rel).mkdir(parents=True, exist_ok=True)
    for name in files:
      dst = target / rel / name
      if not dst.exists():
        try:
          os.link(Path(base, name), dst)
        except OSError:
          shutil.copy2(Path(base, name), dst)


def _lfs(repo: Path, tmp: Path) -> None:
  if not git(tmp, "ls-files", ":(attr:filter=lfs)").strip():
    return
  source = Path(git(repo, "rev-parse", "--absolute-git-dir").strip()) / "lfs" / "objects"
  if source.is_dir():
    _link_tree(source, Path(git(tmp, "rev-parse", "--absolute-git-dir").strip()) / "lfs" / "objects")
  lfs = Path(tmp, "tools", "lfs.sh")
  try:
    subprocess.run([str(lfs), "pull"] if lfs.is_file() else ["git", "lfs", "pull"], cwd=tmp, check=True, capture_output=True,
                   timeout=link_switch.LFS_TIMEOUT)
  except (subprocess.SubprocessError, OSError) as exc:
    raise StageFailed("lfsFailed") from exc


def _script(folder: Path, name: str):
  """(lines without comments or blanks, runs) of a script of the version; None when it is not a file inside the folder."""
  try:
    top = folder.resolve(strict=True)
    real = (folder / name).resolve(strict=True)
    if os.path.commonpath([str(real), str(top)]) != str(top) or not real.is_file():
      return None
    text = real.read_text(encoding="utf-8", errors="replace")
    runs = bool(real.stat().st_mode & stat.S_IXUSR)
  except (OSError, ValueError, RuntimeError):
    return None
  return [line for line in (raw.strip() for raw in text.splitlines()) if line and not line.startswith("#")], runs


def guard_gap(folder):
  """What keeps the version in folder from going back by itself when, after a swap, it does not build or come up; None: it
  goes back (rollback support). prepare and boot both ask this one function.

  After the swap nothing of the running version runs any more: only the new version's launch_chffrplus.sh can call the guard
  boot leaves in its .git/kova_link (guard.py = this file, armed by the 'previous' file there). So that script must, in this
  order and before ./manager.py: find kova_link_dir, arm on its 'previous' file, take guard.py, mark, build under
  KOVA_LINK_BUILD_GUARD=1 with a rollback when it fails (buildFailed), start the watch (setsid) - the block of 85e0b8cbd L117~145
  - and launch_openpilot.sh (what the comma starts) must run it; both executable.
  A text check of the two scripts (comment lines left out); it does not run them. Not seen: a script that exits or hangs
  before the block, keeps it in a branch that never runs or in a line that only echoes it, a launch_openpilot.sh that runs
  something else first, and whether the running version's guard works with the new version's files (watch imports its
  messaging). What it stops are versions without the protection code - stock openpilot, branches from before it - not a
  version made to look like one.
  KOVA: 되돌림 지원 = 새 판 launch 가 guard 덩이를 ./manager.py 앞에서 부름(글자 검사 — 앞에서 exit 하는 스크립트 등은 못 봄).
  """
  folder = Path(folder)
  launch = _script(folder, LAUNCH)
  if launch is None:
    return f"{LAUNCH}:missing"
  lines, runs = launch
  if not runs:
    return f"{LAUNCH}:notExecutable"
  at = -1
  for name, pattern in GUARD_STEPS:
    at = next((i for i in range(at + 1, len(lines)) if pattern.search(lines[i])), None)
    if at is None:
      return f"{LAUNCH}:{name}"
  manager = next((i for i, line in enumerate(lines) if MANAGER.search(line)), None)
  if manager is None:
    return f"{LAUNCH}:manager"
  if manager < at:
    return f"{LAUNCH}:order"
  start = _script(folder, OPENPILOT_LAUNCH)
  if start is None:
    return f"{OPENPILOT_LAUNCH}:missing"
  with contextlib.suppress(OSError, RuntimeError):
    if (folder / OPENPILOT_LAUNCH).resolve() == (folder / LAUNCH).resolve():
      return None  # a link to launch_chffrplus.sh
  lines, runs = start
  if not runs:
    return f"{OPENPILOT_LAUNCH}:notExecutable"
  if not any(CHAIN.search(line) for line in lines):
    return f"{OPENPILOT_LAUNCH}:chain"
  return None


def verify(tmp: Path, commit: str) -> str:
  """Integrity of a prepared checkout; its tree id. HEAD is the commit, the tree is the commit's, every tree object reads, the
  checkout has no change, every submodule is at its gitlink."""
  try:
    head = git(tmp, "rev-parse", "HEAD").strip()
    tree = git(tmp, "rev-parse", "HEAD^{tree}").strip()
    if head != commit or tree != git(tmp, "rev-parse", f"{commit}^{{tree}}").strip():
      raise StageFailed("integrityFailed")
    git(tmp, "ls-tree", "-r", "-t", "--full-tree", tree)
    if git(tmp, "status", "--porcelain", "--ignore-submodules=none", "--untracked-files=no").strip():
      raise StageFailed("integrityFailed")
    for line in git(tmp, "submodule", "status", "--recursive").splitlines():
      if line[:1] in ("+", "-", "U"):
        raise StageFailed("integrityFailed")
  except (subprocess.SubprocessError, OSError) as exc:
    raise StageFailed("integrityFailed") from exc
  return tree


def _drop_stock_update(params) -> None:
  # the downloaded stock overlay update is not swapped in instead (as link_switch does before a change)
  link_switch.drop_staged_update(params)


def prepare(repo, job, *, r=None, free=disk_free, size=folder_size, params=None, tamper=None) -> dict:
  """Make the candidate of job {branch, commit or None (the branch head)}. Returns the final state."""
  repo, r = Path(repo), Path(r or root())
  r.mkdir(parents=True, exist_ok=True)
  branch, commit = job.get("branch"), job.get("commit")
  keep = {"branch": branch, "commit": commit}
  with open(r / "lock", "a") as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
      return {"phase": "failed", "reason": "busy", **keep}
    write_state({"phase": "preparing", "pid": os.getpid(), **keep}, r)
    (r / "cancel").unlink(missing_ok=True)
    tmp = r / TMP
    try:
      if not isinstance(branch, str) or not branch or branch.startswith("-"):
        raise StageFailed("invalidTarget")
      git(repo, "check-ref-format", "--branch", branch)
      if commit is not None and not (isinstance(commit, str) and link_switch.SHA.fullmatch(commit)):
        raise StageFailed("invalidTarget")
      if (r / PREVIOUS).exists():
        raise StageFailed("previousPending")  # the last swap is not confirmed yet: its previous folder is the way back
      _remove(tmp)
      _remove(r / FAILED)
      if free(r) < size(repo) + MARGIN:
        raise StageFailed("noSpace")
      (r / RECORD).unlink(missing_ok=True)  # a new choice replaces an older candidate (the record goes first)
      _remove(r / NEXT)
      url = git(repo, "remote", "get-url", "origin").strip()
      _check_cancel(r)
      git(r, "clone", "--quiet", "--no-checkout", str(repo), str(tmp))
      git(tmp, "remote", "set-url", "origin", url)
      _check_cancel(r)
      try:
        git(tmp, "fetch", "--no-tags", "--no-recurse-submodules", "origin", f"+refs/heads/{branch}:refs/remotes/origin/{branch}",
            timeout=link_switch.FETCH_TIMEOUT)
      except (subprocess.SubprocessError, OSError) as exc:
        raise StageFailed("fetchFailed") from exc
      head = git(tmp, "rev-parse", "--verify", "--quiet", f"refs/remotes/origin/{branch}^{{commit}}", check=False).strip()
      target = commit or head
      if not head or subprocess.run(["git", "merge-base", "--is-ancestor", target, head], cwd=tmp, capture_output=True).returncode:
        raise StageFailed("targetMissing")
      _check_cancel(r)
      git(tmp, *link_switch.NOLFS, "checkout", "--quiet", "--force", "--no-recurse-submodules", "-B", branch, target)
      git(tmp, "branch", "--set-upstream-to", f"origin/{branch}", check=False)
      gap = guard_gap(tmp)
      if gap is not None:  # it could not go back by itself after a swap: not prepared (nothing more is downloaded)
        raise StageFailed("guardUnsupported", gap)
      _submodules(repo, tmp, target)
      _check_cancel(r)
      _lfs(repo, tmp)
      if tamper is not None:
        tamper(tmp)  # tests only: a broken checkout
      tree = verify(tmp, target)
      if free(r) < MARGIN:
        raise StageFailed("noSpace")
      _check_cancel(r)
      os.replace(tmp, r / NEXT)
      record = {"commit": target, "branch": branch, "tree": tree, "branchHead": head, "pinned": target != head,
                "beforeHead": link_switch.checkout(repo)[0]}
      _write_json(r / RECORD, record)  # last: only now is it the next boot's candidate
      os.sync()
      _drop_stock_update(params)
      state = {"phase": "ready", **record}
    except StageFailed as exc:
      _remove(tmp)
      state = {"phase": "cancelled" if exc.reason == "cancelled" else "failed", **exc.fields(), **keep}
    except (subprocess.SubprocessError, OSError, ValueError):
      _remove(tmp)
      state = {"phase": "failed", "reason": "prepareFailed", **keep}
    finally:
      (r / "cancel").unlink(missing_ok=True)
    write_state(state, r)
    return state


def cancel(r=None) -> dict:
  """A preparation stops at its next step; a ready candidate goes (the record first, so a boot never takes half of it)."""
  r = Path(r or root())
  if _locked(r):
    (r / "cancel").write_text("1\n", encoding="ascii")
    return {**(read_state(r) or {}), "cancelRequested": True}
  (r / RECORD).unlink(missing_ok=True)
  _remove(r / NEXT)
  state = {**{k: v for k, v in (read_state(r) or {}).items() if k in ("branch", "commit")}, "phase": "cancelled"}
  write_state(state, r)
  return state


def spawn(repo, job, *, python=sys.executable, r=None):
  """Start prepare in its own low-priority process (it outlives a gateway restart); no vehicle state is asked."""
  r = Path(r or root())
  r.mkdir(parents=True, exist_ok=True)
  if _locked(r):
    return None
  prefix = ["nice", "-n", "19"]
  if shutil.which("ionice"):
    prefix += ["ionice", "-c", "3"]
  write_state({"phase": "preparing", "branch": job.get("branch"), "commit": job.get("commit")}, r)
  env = {**os.environ, "GIT_TERMINAL_PROMPT": "0", ROOT_ENV: str(r)}
  with open(r / "prepare.log", "ab") as log:
    proc = subprocess.Popen([*prefix, python, str(Path(__file__).resolve()), "prepare", str(repo), json.dumps(job)],
                            cwd=str(r), stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                            env=env)
  threading.Thread(target=proc.wait, daemon=True).start()  # no zombie in the gateway
  return proc


def _put_param(params_root, key: str, value: str) -> None:
  directory = Path(params_root or os.getenv("PARAMS_ROOT", "/data/params"), "d")
  if directory.is_dir():
    with contextlib.suppress(OSError):
      link_switch._write(directory / key, value)


def _refuse(r: Path, record: dict, exc: StageFailed) -> None:
  """boot does not take the candidate: its record goes (not looked at again on every boot), its folder is kept as failed/ (the
  next preparation removes it), the reason stays in the state; the running version starts as it is."""
  (r / RECORD).unlink(missing_ok=True)
  with contextlib.suppress(OSError):
    _remove(r / FAILED)
    os.replace(r / NEXT, r / FAILED)
  write_state({"phase": "failed", **exc.fields(), "branch": record.get("branch"), "commit": record.get("commit"),
               "checkedAt": "boot"}, r)


def boot(repo, *, r=None, params_root=None) -> bool:
  """Put a ready candidate in place of the running folder (before anything runs from it). True: swapped (the launch script
  starts again from the new folder)."""
  repo, r = Path(repo), Path(r or root())
  record, candidate = _read_json(r / RECORD), r / NEXT
  if record is None or not candidate.is_dir():
    return False
  try:
    head = git(candidate, "rev-parse", "HEAD").strip()
    tree = git(candidate, "rev-parse", "HEAD^{tree}").strip()
  except (subprocess.SubprocessError, OSError):
    head = tree = None
  if head != record.get("commit") or tree != record.get("tree"):
    (r / RECORD).unlink(missing_ok=True)
    write_state({"phase": "failed", "reason": "integrityFailed", "branch": record.get("branch"), "commit": record.get("commit")}, r)
    return False
  gap = guard_gap(candidate)
  if gap is not None:  # a candidate an older prepare made of a version without the guard: it could not go back by itself
    _refuse(r, record, StageFailed("guardUnsupported", gap))
    return False
  if (r / PREVIOUS).exists():
    write_state({"phase": "failed", "reason": "previousPending", "branch": record.get("branch"), "commit": record.get("commit")}, r)
    return False
  try:
    before = link_switch.checkout(repo)
  except (subprocess.SubprocessError, OSError):
    before = (None, None)
  before_pin = link_switch.read_pin(repo)
  # the guard sources of the running version, read before its folder moves
  guard_sources = {"guard.py": Path(__file__).read_bytes(), "link_switch.py": Path(link_switch.__file__).read_bytes()}
  os.replace(repo, r / PREVIOUS)
  try:
    os.replace(candidate, repo)
  except OSError:
    os.replace(r / PREVIOUS, repo)
    write_state({"phase": "failed", "reason": "swapFailed", "branch": record.get("branch"), "commit": record.get("commit")}, r)
    return False
  (r / RECORD).unlink(missing_ok=True)
  directory = link_switch.state_dir(repo)
  directory.mkdir(parents=True, exist_ok=True)
  for name, data in guard_sources.items():
    (directory / name).write_bytes(data)
  if before[0] is not None:
    link_switch._write(directory / "previous", link_switch._line(before))
  link_switch._write(directory / link_switch.PREVIOUS_PIN, link_switch._line(before_pin))
  link_switch._put_pin(directory, (record["commit"], record["branch"]) if record.get("pinned") else None)
  _write_json(directory / SWAP, {"previousDir": str(r / PREVIOUS), "before": list(before), "commit": record["commit"],
                                 "branch": record["branch"]})
  _put_param(params_root, "UpdaterTargetBranch", record["branch"])
  link_switch.write_state(repo, {"operation": "stage", "branch": record["branch"], "commit": record["commit"],
                                 "beforeHead": before[0], "beforeBranch": before[1], "phase": "staged"})
  write_state({"phase": "swapped", "branch": record["branch"], "commit": record["commit"], "beforeHead": before[0]}, r)
  os.sync()
  return True


def rollback(repo, reason, *, params=None) -> bool:
  """The guard's way back: the previous folder of a stage swap as it was; otherwise link_switch's in-place rollback."""
  repo = Path(repo)
  try:
    directory = link_switch.state_dir(repo)
  except (subprocess.SubprocessError, OSError):
    directory = None
  swap = _read_json(directory / SWAP) if directory is not None else None
  previous = Path(swap["previousDir"]) if swap and isinstance(swap.get("previousDir"), str) else None
  if previous is None or not previous.is_dir():
    return link_switch.rollback(repo, reason, params=params)
  r = previous.parent
  try:
    failed_commit = link_switch.checkout(repo)[0]
  except (subprocess.SubprocessError, OSError):
    failed_commit = None
  _remove(r / FAILED)
  os.replace(repo, r / FAILED)
  os.replace(previous, repo)
  link_switch.drop_staged_update(params)
  before = swap.get("before") or [None, None]
  if before[1]:
    _put_param(None, "UpdaterTargetBranch", before[1])
  # the restored folder's own KovaLink state says what happened (link_switch.watch adds its detail to it); nothing else of it
  # is written
  link_switch.write_state(repo, {"operation": "stage", "phase": "rolledBack", "reason": reason, "rolledBackFrom": failed_commit,
                                 "commit": before[0], "branch": before[1]})
  write_state({"phase": "rolledBack", "reason": reason, "rolledBackFrom": failed_commit, "commit": before[0], "branch": before[1]}, r)
  os.sync()
  return True


def installed(repo) -> None:
  """After a good start of a swapped version: the previous folder is not needed any more."""
  repo = Path(repo)
  directory = link_switch.state_dir(repo)
  swap = _read_json(directory / SWAP)
  if swap is None:
    return
  previous = Path(swap.get("previousDir", ""))
  (directory / SWAP).unlink(missing_ok=True)
  if previous.name == PREVIOUS and previous.is_dir():
    _remove(previous)
  write_state({"phase": "installed", "commit": swap.get("commit"), "branch": swap.get("branch")}, previous.parent)


def watch(repo, **kwargs) -> bool:
  return link_switch.watch(repo, rollback_fn=rollback, on_installed=installed, **kwargs)


def main(argv) -> int:
  if len(argv) < 3:
    print("usage: git_stage.py boot|prepare|mark|rollback|watch|pending|pinned REPO [ARG]", file=sys.stderr)
    return 2
  command, repo = argv[1], argv[2]
  if command == "boot":
    try:
      return 0 if boot(repo) else 1
    except Exception as exc:  # never stop the launch script: it starts the running version as it is
      print(f"kova stage boot: {exc}", file=sys.stderr)
      return 1
  if command == "prepare":
    return 0 if prepare(repo, json.loads(argv[3]))["phase"] == "ready" else 1
  if command == "rollback":
    return 0 if rollback(repo, argv[3] if len(argv) > 3 else "rollback", params=link_switch._params()) else 1
  if command == "watch":
    return 0 if watch(repo, params=link_switch._params()) else 1
  if command in ("mark", "pending", "pinned"):
    return link_switch.main([argv[0], *argv[1:]])
  return 2


if __name__ == "__main__":
  sys.exit(main(sys.argv))
