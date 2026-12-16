#!/usr/bin/env python3
"""Change the comma's checkout in place from KovaLink (janpoo6427 2026-11-30).

Nothing is downloaded beside the checkout and nothing is backed up. In the
running folder (/data/openpilot): fetch at low priority, check out the picked
commit of the picked branch with ``reset --hard``, put the submodules on the
commits it records, fetch its LFS files, and remove local edits and new files
(build outputs that Git ignores, /data/params and /data/media stay). It runs
at any vehicle state; the comma runs the new files after its next restart.

- A fetch that fails leaves the folder as it was.
- A failure after the folder started changing puts the previous commit back.
- Before the folder changes, the commit it ran is written as one line
  (``<git dir>/kova_link/previous``). On the next start the launch script
  builds the new commit and watches openpilot come up; when the build fails or
  openpilot is not up within three minutes it goes back to that commit
  (``rollback``) and starts again.
- A commit that is not the head of its origin branch is pinned
  (``<git dir>/kova_link/pinned``, janpoo6427 2026-11-30 decision B): the
  overlay updater neither downloads nor swaps in another version until
  KovaLink picks the head again. A change also drops an overlay update that
  was already downloaded, pinned or not. Going back restores the pin as it was
  before the change (``previous_pin``).

Standard library only: the launch script runs ``rollback`` before anything is
built, and a switch keeps running while the files under it change.
"""

import contextlib
import fcntl
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

STATE_DIR = "kova_link"
# Phases of the state file. queued: changing the folder now. staged: changed,
# a restart runs it. verifying: started after a change, being checked.
# installed: it came up. failed: not changed (or put back). rolledBack: it did
# not come up and the previous commit is back.
ACTIVE_PHASES = ("queued", "verifying")
FETCH_TIMEOUT = 15 * 60
LFS_TIMEOUT = 30 * 60
STEP_TIMEOUT = 10 * 60
START_TIMEOUT = 180.0
HEALTHY_FOR = 10.0
DRIVING = ("selfdrive.modeld.modeld", "selfdrive.car.card", "selfdrive.controls.controlsd")
# Run the checked-out files without the installed LFS client; the new
# checkout's own client fetches its LFS files afterwards (as the updater did).
NOLFS = ("-c", "filter.lfs.process=", "-c", "filter.lfs.required=false", "-c", "core.hooksPath=/dev/null")
SHA = re.compile(r"[0-9a-f]{40}")
PIN = "pinned"
PREVIOUS_PIN = "previous_pin"


class SwitchFailed(RuntimeError):
  def __init__(self, reason):
    super().__init__(reason)
    self.reason = reason


def git(repo, *args, timeout=STEP_TIMEOUT, check=True):
  return subprocess.run(
    ["git", *args], cwd=repo, capture_output=True, text=True, encoding="utf-8", errors="replace",
    timeout=timeout, check=check, env={**os.environ, "GIT_TERMINAL_PROMPT": "0"},
  ).stdout


def state_dir(repo) -> Path:
  return Path(git(repo, "rev-parse", "--absolute-git-dir").strip()) / STATE_DIR


def _write(path: Path, text: str) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_name(f".{path.name}.tmp")
  with open(tmp, "w", encoding="utf-8") as f:
    f.write(text)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)


def read_state(repo):
  try:
    state = json.loads((state_dir(repo) / "state.json").read_text(encoding="utf-8"))
  except (OSError, ValueError, subprocess.SubprocessError):
    return None
  return state if isinstance(state, dict) else None


def write_state(repo, state) -> None:
  # Wall clock: the state outlives a restart.
  _write(state_dir(repo) / "state.json", json.dumps({**state, "time": int(time.time())}, sort_keys=True))  # noqa: TID251


def _read_line(path: Path):
  """(commit, branch or None) of a ``<commit> <branch or ->`` line, or None."""
  try:
    fields = path.read_text(encoding="utf-8").split()
  except OSError:
    return None
  if not fields or not SHA.fullmatch(fields[0]):
    return None
  return fields[0], (fields[1] if len(fields) > 1 and fields[1] != "-" else None)


def _line(pin) -> str:
  return f"{pin[0]} {pin[1] or '-'}\n" if pin else "-\n"


def read_previous(repo):
  """(commit, branch or None) written before the last change, or None."""
  try:
    return _read_line(state_dir(repo) / "previous")
  except subprocess.SubprocessError:
    return None


def read_pin(repo):
  """(commit, branch) KovaLink pinned the folder to, or None.

  Only while the folder runs that commit: a change by hand (SSH) ends the pin.
  """
  try:
    pin = _read_line(state_dir(repo) / PIN)
    if pin is None:
      return None
    head = git(repo, "rev-parse", "HEAD", check=False).strip()
  except (OSError, subprocess.SubprocessError):
    return None
  return pin if head == pin[0] else None


def _put_pin(directory: Path, pin) -> None:
  if pin:
    _write(directory / PIN, _line(pin))
  else:
    (directory / PIN).unlink(missing_ok=True)


def drop_staged_update(params=None) -> None:
  """An overlay update downloaded before a change from KovaLink is not swapped in at the next start."""
  root = os.getenv("UPDATER_STAGING_ROOT", "/data/safe_staging")
  with contextlib.suppress(OSError):
    Path(root, "finalized", ".overlay_consistent").unlink(missing_ok=True)
    os.sync()
  if params is not None:
    with contextlib.suppress(Exception):
      params.put_bool("UpdateAvailable", False, block=True)


def checkout(repo):
  branch = git(repo, "symbolic-ref", "--quiet", "--short", "HEAD", check=False).strip() or None
  return git(repo, "rev-parse", "HEAD").strip(), branch


def driving() -> bool:
  """openpilot drives: modeld, card or controlsd runs (the IsOnroad param is not kept on every comma)."""
  for proc in Path("/proc").glob("[0-9]*"):
    try:
      args = (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
      continue
    if int(proc.name) != os.getpid() and any(name in args for name in DRIVING):
      return True
  return False


def running(repo) -> bool:
  """A switch holds the lock now."""
  try:
    with open(state_dir(repo) / "lock", "a") as lock:
      try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      except OSError:
        return True
      fcntl.flock(lock, fcntl.LOCK_UN)
  except (OSError, subprocess.SubprocessError):
    pass
  return False


def current_state(repo, *, now=time.time):  # noqa: TID251 (compared with the saved wall clock)
  """The state file; a change whose process is gone is reported as failed."""
  state = read_state(repo)
  if (state is not None and state.get("phase") == "queued" and not running(repo) and
      now() - state.get("time", 0) > 30):
    state = {**{k: v for k, v in state.items() if k != "pid"}, "phase": "failed", "reason": "interrupted"}
    with contextlib.suppress(OSError, subprocess.SubprocessError):
      write_state(repo, state)
  return state


def submodules(repo, commit):
  """{path: commit} of the gitlinks the commit records."""
  found = {}
  for line in git(repo, "ls-tree", "-r", "-z", commit).split("\0"):
    if line.startswith("160000 commit "):
      meta, path = line.split("\t", 1)
      found[path] = meta.split()[2]
  return found


def _has_commit(path, commit) -> bool:
  return subprocess.run(["git", "cat-file", "-e", f"{commit}^{{commit}}"], cwd=path, capture_output=True).returncode == 0


def prefetch_submodules(repo, commit) -> None:
  """Fetch the submodule commits first, so a broken connection leaves the folder as it was."""
  for path, sub in submodules(repo, commit).items():
    directory = Path(repo, path)
    if not (directory / ".git").exists() or _has_commit(directory, sub):
      continue  # a new submodule is cloned by submodule update
    for refspec in ((), (sub,)):
      with contextlib.suppress(subprocess.SubprocessError, OSError):
        git(directory, "fetch", "--no-tags", "--no-recurse-submodules", "origin", *refspec, timeout=FETCH_TIMEOUT)
      if _has_commit(directory, sub):
        break
    else:
      raise SwitchFailed("submoduleFetchFailed")


def move_to(repo, commit, branch) -> None:
  """Make the folder exactly ``commit`` (on ``branch``), its submodules and its LFS files."""
  if branch:
    git(repo, *NOLFS, "checkout", "--force", "--no-recurse-submodules", "-B", branch, commit)
    git(repo, "branch", "--set-upstream-to", f"origin/{branch}", check=False)
  else:
    git(repo, *NOLFS, "checkout", "--force", "--no-recurse-submodules", "--detach", commit)
  git(repo, *NOLFS, "reset", "--hard", commit)
  git(repo, "clean", "-fd")
  git(repo, "submodule", "sync", "--recursive")
  git(repo, "submodule", "update", "--init", "--recursive", "--force", timeout=FETCH_TIMEOUT)
  git(repo, "submodule", "foreach", "--recursive", "git reset --hard && git clean -fd")
  if git(repo, "ls-files", ":(attr:filter=lfs)"):
    lfs = Path(repo, "tools", "lfs.sh")
    subprocess.run([str(lfs), "pull"] if lfs.is_file() else ["git", "lfs", "pull"], cwd=repo, check=True,
                   capture_output=True, timeout=LFS_TIMEOUT)
  if checkout(repo) != (commit, branch):
    raise SwitchFailed("checkoutMismatch")


def _set_target_branch(params, branch) -> None:
  # The overlay updater stages its target branch until the next manager
  # start; keep it on the one the folder now runs so it does not bring the
  # previous branch back.
  if params is not None and branch:
    with contextlib.suppress(Exception):
      params.put("UpdaterTargetBranch", branch, block=True)
      params.put_bool("UpdateAvailable", False, block=True)


def switch(repo, job, *, params=None, guard_source=__file__) -> dict:
  """Change the folder to job's branch/commit. Returns the final state."""
  directory = state_dir(repo)
  directory.mkdir(parents=True, exist_ok=True)
  with open(directory / "lock", "a") as lock:
    # Waits out a status read that checks the lock (running()).
    fcntl.flock(lock, fcntl.LOCK_EX)
    keep = {key: job[key] for key in ("operation", "branch", "commit", "beforeHead", "beforeBranch") if key in job}
    branch, commit = job["branch"], job["commit"]
    write_state(repo, {**keep, "phase": "queued", "pid": os.getpid()})
    wrote_previous = False
    try:
      git(repo, "check-ref-format", "--branch", branch)
      if not SHA.fullmatch(commit):
        raise SwitchFailed("invalidTarget")
      try:
        git(repo, "fetch", "--no-tags", "--no-recurse-submodules", "--no-write-fetch-head", "origin",
            f"+refs/heads/{branch}:refs/remotes/origin/{branch}", timeout=FETCH_TIMEOUT)
      except (subprocess.SubprocessError, OSError) as exc:
        raise SwitchFailed("fetchFailed") from exc
      head = git(repo, "rev-parse", "--verify", "--quiet", f"refs/remotes/origin/{branch}^{{commit}}", check=False).strip()
      if not head or subprocess.run(["git", "merge-base", "--is-ancestor", commit, head], cwd=repo).returncode != 0:
        raise SwitchFailed("targetMissing")
      prefetch_submodules(repo, commit)
      before = checkout(repo)
      before_pin = read_pin(repo)
      # Not the head of its branch: pinned until KovaLink picks the head again (decision B).
      pin = None if job.get("operation") == "switch" or commit in (head, job.get("branchHead")) else (commit, branch)
      if not (directory / "previous").is_file():
        # The commit that ran before the first change since the last good start.
        if Path(guard_source).is_file():
          shutil.copyfile(guard_source, directory / "guard.py")
        _write(directory / PREVIOUS_PIN, _line(before_pin))
        _write(directory / "previous", _line(before))
        wrote_previous = True
      drop_staged_update(params)
      _put_pin(directory, pin)
      try:
        move_to(repo, commit, branch)
      except (SwitchFailed, subprocess.SubprocessError, OSError) as exc:
        reason = exc.reason if isinstance(exc, SwitchFailed) else "switchFailed"
        _put_pin(directory, before_pin)
        try:
          move_to(repo, *before)
        except (SwitchFailed, subprocess.SubprocessError, OSError):
          raise SwitchFailed("restoreFailed") from exc
        if wrote_previous:
          (directory / "previous").unlink(missing_ok=True)
          (directory / PREVIOUS_PIN).unlink(missing_ok=True)
        raise SwitchFailed(reason) from exc
      _set_target_branch(params, branch)
      state = {**keep, "phase": "staged", "pinned": pin is not None}
    except SwitchFailed as exc:
      state = {**keep, "phase": "failed", "reason": exc.reason}
    except (subprocess.SubprocessError, OSError, ValueError):
      state = {**keep, "phase": "failed", "reason": "switchFailed"}
    write_state(repo, state)
    return state


def rollback(repo, reason, *, params=None) -> bool:
  """Back to the line written before the change (the launch script and watch call this)."""
  previous = read_previous(repo)
  if previous is None:
    return False
  state = read_state(repo) or {}
  failed = checkout(repo)
  directory = state_dir(repo)
  # The pin as it was before the change (no line: none, as before pins existed).
  before_pin = _read_line(directory / PREVIOUS_PIN)
  drop_staged_update(params)
  _put_pin(directory, before_pin)
  try:
    move_to(repo, *previous)
  except (SwitchFailed, subprocess.SubprocessError, OSError):
    write_state(repo, {**state, "phase": "failed", "reason": "rollbackFailed", "failedReason": reason})
    return False
  (directory / "previous").unlink(missing_ok=True)
  (directory / PREVIOUS_PIN).unlink(missing_ok=True)
  _set_target_branch(params, previous[1])
  write_state(repo, {**{k: v for k, v in state.items() if k not in ("pid", "reason", "detail")},
                     "phase": "rolledBack", "reason": reason, "rolledBackFrom": failed[0],
                     "commit": previous[0], "branch": previous[1] or state.get("branch"),
                     "pinned": before_pin is not None})
  return True


def mark(repo, phase) -> None:
  state = read_state(repo) or {}
  write_state(repo, {**{k: v for k, v in state.items() if k not in ("pid", "reason")}, "phase": phase})


def installed(repo) -> None:
  mark(repo, "installed")
  (state_dir(repo) / "previous").unlink(missing_ok=True)
  (state_dir(repo) / PREVIOUS_PIN).unlink(missing_ok=True)


def unhealthy(processes):
  """Names of processes manager started that died with an error."""
  return sorted(p.name for p in processes if p.shouldBeRunning and not p.running and p.exitCode != 0)


def manager_probe():
  from openpilot.cereal import messaging
  sm = messaging.SubMaster(["managerState"])

  def probe():
    sm.update(1000)
    return unhealthy(sm["managerState"].processes) if sm.seen["managerState"] and sm.updated["managerState"] else None
  return probe


def watch(repo, *, timeout=START_TIMEOUT, probe=None, clock=time.monotonic, sleep=time.sleep,
          is_driving=driving, reboot=None, params=None, rollback_fn=None, on_installed=None) -> bool:
  """True when openpilot came up (all started processes alive for HEALTHY_FOR s) within timeout.

  KOVA kova_kovaweb_1216: rollback_fn / on_installed are git_stage.py's for a version kovaweb prepared outside the folder
  (its way back is the previous folder); None keeps this file's in-place rollback."""
  deadline = clock() + timeout
  healthy_since = last_seen = None
  last = ["managerState"]
  try:
    probe = probe or manager_probe()
  except Exception:
    probe = None
  while probe is not None and clock() < deadline:
    try:
      bad = probe()
    except Exception:
      bad = None
    now = clock()
    if bad is None:  # no managerState this second
      if last_seen is None or now - last_seen > 3:
        healthy_since = None
      continue
    last_seen = now
    if bad:
      last, healthy_since = bad, None
      continue
    if healthy_since is None:
      healthy_since = now
    if now - healthy_since >= HEALTHY_FOR:
      installed(repo)
      if on_installed is not None:
        on_installed(repo)
      return True
  # Not up: wait until it does not drive, then go back and start again.
  state = read_state(repo) or {}
  write_state(repo, {**{k: v for k, v in state.items() if k != "pid"}, "phase": "verifying", "detail": last})
  while is_driving():
    sleep(5)
  if (rollback_fn or rollback)(repo, "startTimeout", params=params):
    state = read_state(repo) or {}
    write_state(repo, {**state, "detail": last})
    (reboot or (lambda: subprocess.run(["sudo", "reboot"], check=False)))()
  return False


def spawn(repo, job, *, python=sys.executable):
  """Start a switch in its own low-priority process (it outlives a gateway restart)."""
  directory = state_dir(repo)
  directory.mkdir(parents=True, exist_ok=True)
  prefix = ["nice", "-n", "19"]
  if shutil.which("ionice"):
    prefix += ["ionice", "-c", "3"]
  # Seen as running before the child takes the lock.
  write_state(repo, {**{k: job[k] for k in ("operation", "branch", "commit", "beforeHead", "beforeBranch") if k in job},
                     "phase": "queued"})
  with open(directory / "switch.log", "ab") as log:
    proc = subprocess.Popen([*prefix, python, str(Path(__file__).resolve()), "switch", str(repo), json.dumps(job)],
                            cwd=repo, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True, env={**os.environ, "GIT_TERMINAL_PROMPT": "0"})
  threading.Thread(target=proc.wait, daemon=True).start()  # no zombie in the gateway
  return proc


def _params():
  try:
    from openpilot.common.params import Params
    return Params()
  except Exception:
    return None


def main(argv) -> int:
  if len(argv) < 3:
    print("usage: link_switch.py switch|rollback|mark|watch|pending|pinned REPO [ARG]", file=sys.stderr)
    return 2
  command, repo = argv[1], argv[2]
  if command == "pending":
    return 0 if read_previous(repo) is not None else 1
  if command == "pinned":
    return 0 if read_pin(repo) is not None else 1
  if command == "switch":
    params = _params()  # loaded before the files under it change
    return 0 if switch(repo, json.loads(argv[3]), params=params)["phase"] == "staged" else 1
  if command == "rollback":
    return 0 if rollback(repo, argv[3] if len(argv) > 3 else "rollback", params=_params()) else 1
  if command == "mark":
    mark(repo, argv[3])
    return 0
  if command == "watch":
    return 0 if watch(repo, params=_params()) else 1
  return 2


if __name__ == "__main__":
  sys.exit(main(sys.argv))
