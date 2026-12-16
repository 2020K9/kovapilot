#!/usr/bin/env python3
"""Prepare a Git change outside the running folder, for the next boot (kova_kovaweb_1216 [전달 ③], janpoo 12/16 09:06 'git의
경우는 교체 후 재부팅해야 적용되니, 이것도 주행중에 가능하게 해도되' · 09:16 plan 5).

kovaweb picks an allowed remote branch (origin) and a revision of it; this file:
- prepare (its own low-priority process, any vehicle state): a new checkout in STAGE_ROOT (on /data, outside the running folder):
  a local clone of the running repository (hard links, the running folder is only read), the picked branch fetched from origin,
  the revision checked out, its submodules (from the running ones when they have the commit, else from their origin) and LFS
  files. Then the candidate check (check_candidate: HEAD = the commit, its tree, every tracked file's content, no untracked or
  ignored file, every submodule the same at its gitlink, and the version's own launch scripts call the guard - guard_gap) and
  space - and only then it becomes the next boot's candidate (STAGE_ROOT/next + next.json, written last). A version whose launch
  does not call the guard is not prepared at all (guardUnsupported): after a swap nothing else could bring the previous folder
  back. Nothing of the running folder or of a running process changes, nothing restarts or reboots. A broken connection, too
  little space, a failed check or a cancel leaves the running version as it is (the half-made checkout is removed).
- boot (launch_chffrplus.sh, before anything runs from the folder, the same moment and the same two renames as the stock
  overlay update): holding the stage lock, the same candidate check again right before the swap (a candidate changed after
  prepare, or one an older prepare made without the guard, is not swapped in: failed/, the running version starts as it is);
  then the running folder becomes STAGE_ROOT/previous and the candidate the folder; the KovaLink guard of link_switch.py (build,
  then openpilot up within three minutes) watches it, with this file as its guard (kova_link/guard.py).
- rollback (the guard, when the new version does not build or come up): the previous folder is put back as it was, the new one
  goes to STAGE_ROOT/failed; the stock reboot of the guard follows (link_switch.watch). After a good start the previous folder is
  removed.
Standard library only (it runs before the build, and as the guard copy next to link_switch.py).
KOVA: 실행 중 폴더 밖에 준비 → 무결성·공간·완료 뒤에만 다음 부팅 후보 · 주행 중 준비 됨 · 실행 트리·프로세스 손 0·자동 재부팅 0 ·
끊김·공간 부족·무결성 실패 → 지금 판 그대로 · 새 판이 안 켜지면 직전 폴더로.
KOVA kova_kovaweb_1216_fix1 (비서실장님 12/16 검토): 되돌림 보호 코드(guard)를 안 부르는 판은 준비 0 · 부팅 직전 잠금 쥐고 같은 검사
다시(내용 해시·더한/무시 파일·서브모듈) → 어긋나면 안 바꿈.
"""
import contextlib
import errno
import fcntl
import hashlib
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
import uuid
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

# The candidate check (check_candidate) as a whole: a longer one fails (the running version stays).
CHECK_TIMEOUT = 5 * 60
# It runs no program of the candidate: no LFS client or other clean filter, no hook, no fsmonitor; no cached untracked list.
CHECK_CONFIG = ("-c", "filter.lfs.process=", "-c", "filter.lfs.clean=", "-c", "filter.lfs.smudge=", "-c", "filter.lfs.required=false",
                "-c", "core.hooksPath=/dev/null", "-c", "core.fsmonitor=false", "-c", "core.untrackedCache=false")
CHECK_ENV = {"GIT_NO_REPLACE_OBJECTS": "1", "GIT_OPTIONAL_LOCKS": "0"}
POINTER_MAX = 1024
LFS_POINTER = re.compile(rb"\Aversion https://git-lfs\.github\.com/spec/v1\noid sha256:([0-9a-f]{64})\nsize ([0-9]+)\n\Z")

# Guard support (guard_gap): the KovaLink guard block of launch_chffrplus.sh (85e0b8cbd L117~145), these steps in this order,
# all before ./manager.py; launch_openpilot.sh (what the comma starts) runs launch_chffrplus.sh.
LAUNCH, OPENPILOT_LAUNCH = "launch_chffrplus.sh", "launch_openpilot.sh"
# Byte-for-byte known guard; not a general shell control-flow proof.
GUARD_DIR = b'  kova_link_dir="$(git -C "$DIR" rev-parse --absolute-git-dir 2>/dev/null)/kova_link"\n'
GUARD_BLOCK = b'''  local kova_link_guard=""
  if [ -f "$kova_link_dir/previous" ]; then
    kova_link_guard="$kova_link_dir/guard.py"
    [ -f "$kova_link_guard" ] || kova_link_guard="$DIR/openpilot/kovapilot/gateway/link_switch.py"
    python3 "$kova_link_guard" mark "$DIR" verifying || echo "Could not mark the KovaLink change"
  fi

  # start manager
  cd openpilot/system/manager
  if [ ! -f "$DIR/prebuilt" ]; then
    if [ -n "$kova_link_guard" ]; then
      if ! KOVA_LINK_BUILD_GUARD=1 ./build.py; then
        echo "The KovaLink change did not build, going back to the previous commit"
        if python3 "$kova_link_guard" rollback "$DIR" buildFailed; then
          cd "$DIR" && exec "$DIR/launch_chffrplus.sh"
        fi
        ./build.py
      fi
    else
      ./build.py
    fi
  fi
  if [ -n "$kova_link_guard" ]; then
    setsid python3 "$kova_link_guard" watch "$DIR" > /tmp/kova_link_watch.log 2>&1 < /dev/null &
  fi
'''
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


def git(repo, *args, timeout=link_switch.STEP_TIMEOUT, check=True, env=None, stdin=None, raw=False):
  """git in repo: its text output; raw (bytes) with env (added to the environment) and stdin for the candidate check."""
  if env is None and stdin is None and not raw:
    return link_switch.git(repo, *args, timeout=timeout, check=check)
  out = subprocess.run(["git", *args], cwd=repo, input=stdin, capture_output=True, timeout=timeout, check=check,
                       env={**os.environ, "GIT_TERMINAL_PROMPT": "0", **(env or {})}).stdout
  return out if raw else out.decode("utf-8", "replace")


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


@contextlib.contextmanager
def _request_lock(r):
  # Lock order: stage lock (if owned), then request lock. A busy cancel never
  # waits for the stage lock while holding this gate.
  with open(r / "cancel.lock", "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    yield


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


# Only this separately selected optional eGPU model is excluded by the committed
# CI/release policy. Never accept candidate .lfsconfig fetchexclude=* as readiness.
LFS_OPTIONAL = "openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl"


def _lfs_exclude(repo: Path) -> str:
  # The running checkout, not the candidate, owns the policy. lfs.py reads Git
  # config (not .lfsconfig); retain its narrow optional-model exclusion only.
  value = git(repo, "config", "--get", "lfs.fetchexclude", check=False).strip()
  return LFS_OPTIONAL if LFS_OPTIONAL in [p.strip().lstrip("/") for p in value.split(",")] else ""


# Run the trusted running client in isolated Python, with the candidate as cwd.
# Preserve its HF source/custom buckets, cache, download validation and materializer.
# Its install/filter migration is not needed for staging; its final stat refresh
# is also omitted because that could run candidate-defined clean filters.
LFS_PULL = r'''
import runpy, sys
module = runpy.run_path(sys.argv[1], run_name="kova_trusted_lfs")
globals_ = module["pull"].__globals__
git = globals_["git"]
def safe_git(*args, **kwargs):
  if "update-index" in args and any(a in ("--refresh", "--really-refresh") for a in args):
    return b""
  return git("-c", "core.hooksPath=/dev/null", "-c", "core.fsmonitor=false", *args, **kwargs)
globals_["git"] = safe_git
globals_["install"] = lambda: None
try:
  module["pull"](sys.argv[2])
except OSError as exc:
  import errno
  if exc.errno == errno.ENOSPC:
    sys.exit(73)
  raise
'''


def _lfs(repo: Path, tmp: Path) -> str:
  # Discover pointers from committed objects, not attribute/config selection.
  deadline = time.monotonic() + CHECK_TIMEOUT
  blobs = {}
  for entry in filter(None, _check_git(tmp, deadline, "ls-tree", "-rz", "HEAD").split(b"\0")):
    meta, path = entry.split(b"\t", 1)
    mode, _, oid = meta.split()
    if mode in (b"100644", b"100755"):
      blobs.setdefault(oid, []).append((path, mode))
  exclude = _lfs_exclude(repo)
  pointers = _lfs_pointers(tmp, blobs, deadline)
  if not pointers:
    return exclude
  client = repo / "lfs.py"
  if not client.is_file() or client.is_symlink() or client.resolve().is_relative_to(tmp.resolve()):
    raise StageFailed("lfsFailed", "trustedClientMissing")
  source = Path(git(repo, "rev-parse", "--absolute-git-dir").strip()) / "lfs" / "objects"
  required = {oid: size for name, (_, oid, size, _) in pointers.items() if os.fsdecode(name) != exclude}
  materialized = sum(size for name, (_, _, size, _) in pointers.items() if os.fsdecode(name) != exclude)
  # All unique objects (cache copies OR downloads) coexist with their payload files.
  if disk_free(tmp) < sum(required.values()) + materialized + MARGIN:
    raise StageFailed("noSpace")
  if source.is_dir():
    # Copy, not hardlink: the trusted client's cache touch must not mutate running metadata.
    destination = Path(git(tmp, "rev-parse", "--absolute-git-dir").strip()) / "lfs" / "objects"
    # Excluded-only objects need no copy; shared required OIDs still do.
    copies = []
    for oid, size in required.items():
      relative = Path(oid[:2], oid[2:4], oid)
      cached = source / relative
      if cached.is_file() and not cached.is_symlink() and cached.stat().st_size == size:
        copies.append((cached, destination / relative, size))
    for cached, target, _ in copies:
      try:
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(cached, target)
      except OSError as exc:
        if exc.errno == errno.ENOSPC:
          raise StageFailed("noSpace") from exc
        raise
  try:
    subprocess.run([sys.executable, "-I", "-c", LFS_PULL, str(client.resolve()), exclude], cwd=tmp,
                   check=True, capture_output=True, env={**os.environ, "GIT_TERMINAL_PROMPT": "0",
                   "GIT_NO_REPLACE_OBJECTS": "1"}, timeout=link_switch.LFS_TIMEOUT)
  except (subprocess.SubprocessError, OSError) as exc:
    if (isinstance(exc, OSError) and exc.errno == errno.ENOSPC) or (isinstance(exc, subprocess.CalledProcessError) and exc.returncode == 73):
      raise StageFailed("noSpace") from exc
    raise StageFailed("lfsFailed", "trustedClientFailed") from exc
  return exclude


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

  Require the known directory assignment and complete mark/build/rollback/watch block byte-for-byte,
  before manager, plus the executable launch chain. This rejects inverted build conditions and
  changed guard bodies. It is not a shell parser: unreachable outer branches, heredocs or an
  earlier exit can still hide an exact block. No candidate script is executed by this check.
  """
  folder = Path(folder)
  launch = _script(folder, LAUNCH)
  if launch is None:
    return f"{LAUNCH}:missing"
  lines, runs = launch
  if not runs:
    return f"{LAUNCH}:notExecutable"
  raw = (folder / LAUNCH).read_bytes()
  at = raw.find(GUARD_BLOCK)
  if raw.count(GUARD_DIR) != 1:
    return f"{LAUNCH}:dir"
  if at < 0 or raw.count(GUARD_BLOCK) != 1:
    return f"{LAUNCH}:guardBlock"
  if raw.index(GUARD_DIR) >= at:
    return f"{LAUNCH}:order"
  manager = next((i for i, line in enumerate(lines) if MANAGER.search(line)), None)
  if manager is None:
    return f"{LAUNCH}:manager"
  if any(MANAGER.search(line.strip()) for line in raw[:at].decode("utf-8", "replace").splitlines()
         if not line.lstrip().startswith("#")):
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


def _check_git(folder: Path, deadline: float, *args, stdin=None) -> bytes:
  left = deadline - time.monotonic()
  if left <= 0:
    raise subprocess.TimeoutExpired(["git", *args], CHECK_TIMEOUT)
  return git(folder, *CHECK_CONFIG, *args, timeout=left, env=CHECK_ENV, stdin=stdin, raw=True)


def _lfs_pointers(folder: Path, blobs: dict, deadline: float) -> dict:
  """{path: (mode, sha256, size, pointer bytes)} of the blobs that are LFS pointers."""
  if not blobs:
    return {}
  sizes = _check_git(folder, deadline, "cat-file", "--batch-check=%(objectname) %(objectsize)", stdin=b"\n".join(blobs) + b"\n")
  small = [parts[0] for parts in (line.split() for line in sizes.splitlines())
           if len(parts) == 2 and parts[1].isdigit() and int(parts[1]) <= POINTER_MAX]
  found = {}
  if small:
    data, at = _check_git(folder, deadline, "cat-file", "--batch", stdin=b"\n".join(small) + b"\n"), 0
    for oid in small:
      end = data.index(b"\n", at)
      size = int(data[at:end].split()[2])
      body, at = data[end + 1:end + 1 + size], end + 2 + size
      if (match := LFS_POINTER.match(body)) is not None:
        for path, mode in blobs[oid]:
          found[path] = (mode, match[1].decode(), int(match[2]), body)
  return found


def _raw_file(path: Path, st, deadline: float, *, algorithm="sha1", blob=True) -> str:
  """Hash actual bytes, never Git's attribute/filter-normalized view; refuse symlink opens."""
  digest = hashlib.new(algorithm)
  if blob:
    digest.update(f"blob {st.st_size}\0".encode("ascii"))
  with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK), "rb") as f:
    before = os.fstat(f.fileno())
    if not stat.S_ISREG(before.st_mode) or (before.st_dev, before.st_ino, before.st_size, before.st_mode) != (
        st.st_dev, st.st_ino, st.st_size, st.st_mode):
      raise ValueError("file changed while opening")
    for chunk in iter(lambda: f.read(1 << 20), b""):
      digest.update(chunk)
      if time.monotonic() > deadline:
        raise subprocess.TimeoutExpired(["raw-hash", str(path)], CHECK_TIMEOUT)
    after = os.fstat(f.fileno())
    if (before.st_size, before.st_mtime_ns, before.st_ctime_ns) != (after.st_size, after.st_mtime_ns, after.st_ctime_ns):
      raise ValueError("file changed while hashing")
  return digest.hexdigest()


def _check_files(folder: Path, commit: str, prefix: str, deadline: float, required_lfs=None) -> None:
  """Raw committed objects versus lstat/readlink/streamed bytes; no refresh/status/clean filters."""
  entries, blobs, gitlinks, directories = {}, {}, {}, set()
  for entry in filter(None, _check_git(folder, deadline, "ls-tree", "-rz", commit).split(b"\0")):
    meta, path = entry.split(b"\t", 1)
    mode, _kind, oid = meta.split()
    name = os.fsdecode(path)
    parts = Path(name).parts
    if not parts or Path(name).is_absolute() or any(p in ("..", ".git") for p in parts):
      raise StageFailed("integrityFailed", "trackedType", prefix + name)
    directories.update(str(parent) for parent in Path(name).parents if str(parent) != ".")
    entries[name] = (mode, oid)
    if mode == b"160000":
      gitlinks[name] = oid.decode()
    elif mode in (b"100644", b"100755"):
      blobs.setdefault(oid, []).append((path, mode))
    elif mode != b"120000":
      raise StageFailed("integrityFailed", "trackedType", prefix + name)
  for name in sorted(directories):
    try:
      good = stat.S_ISDIR(os.lstat(folder / name).st_mode)
    except FileNotFoundError:
      good = False
    if not good:
      raise StageFailed("integrityFailed", "trackedType", prefix + name)
  pointers = _lfs_pointers(folder, blobs, deadline)
  for name, (mode, oid) in sorted(entries.items()):
    path = folder / name
    try:
      st = path.lstat()
    except FileNotFoundError as exc:
      raise StageFailed("integrityFailed", "submoduleMissing" if name in gitlinks else "trackedContent", prefix + name) from exc
    if name in gitlinks:
      if not stat.S_ISDIR(st.st_mode):
        raise StageFailed("integrityFailed", "submoduleMissing", prefix + name)
      continue
    if mode == b"120000":
      if not stat.S_ISLNK(st.st_mode):
        raise StageFailed("integrityFailed", "trackedType", prefix + name)
      body = os.readlink(os.fsencode(path))
      actual = hashlib.sha1(f"blob {len(body)}\0".encode() + body).hexdigest()
      if actual != oid.decode():
        raise StageFailed("integrityFailed", "symlinkContent", prefix + name)
      continue
    if not stat.S_ISREG(st.st_mode):
      raise StageFailed("integrityFailed", "trackedType", prefix + name)
    if bool(st.st_mode & stat.S_IXUSR) != (mode == b"100755"):
      raise StageFailed("integrityFailed", "trackedMode", prefix + name)
    pointer = pointers.get(os.fsencode(name))
    if pointer is None:
      if _raw_file(path, st, deadline) != oid.decode():
        raise StageFailed("integrityFailed", "trackedContent", prefix + name)
    else:
      _, digest, size, body = pointer
      if st.st_size == len(body) and _raw_file(path, st, deadline) == oid.decode():
        if required_lfs is not None and prefix + name != required_lfs:
          raise StageFailed("lfsFailed", "payloadMissing", prefix + name)
        continue
      if st.st_size != size or _raw_file(path, st, deadline, algorithm="sha256", blob=False) != digest:
        raise StageFailed("integrityFailed", "lfsContent", prefix + name)
  # Physical walk cannot hide extras through Git's attributes or index flags.
  # Ignore rules only label an already rejected extra.
  def walk_error(exc):
    raise exc

  for base, dirs, files in os.walk(folder, followlinks=False, onerror=walk_error):
    rel = Path(base).relative_to(folder)
    for leaf in sorted(dirs + files):
      name = str(rel / leaf)
      if name == ".git" or name in gitlinks:
        if leaf in dirs:
          dirs.remove(leaf)
        continue
      if name not in entries and name not in directories:
        ignored = git(folder, *CHECK_CONFIG, "check-ignore", "--no-index", "-z", "--stdin", stdin=os.fsencode(name) + b"\0",
                      raw=True, env=CHECK_ENV, check=False, timeout=max(0.001, deadline - time.monotonic()))
        raise StageFailed("integrityFailed", "ignoredFile" if ignored else "untrackedFile", prefix + name)
    if time.monotonic() > deadline:
      raise subprocess.TimeoutExpired(["walk", str(folder)], CHECK_TIMEOUT)
  for name, sub_commit in sorted(gitlinks.items()):
    sub = folder / name
    if not (sub / ".git").exists():
      raise StageFailed("integrityFailed", "submoduleMissing", prefix + name)
    if _check_git(sub, deadline, "rev-parse", "--verify", "HEAD").decode().strip() != sub_commit:
      raise StageFailed("integrityFailed", "submoduleHead", prefix + name)
    _check_files(sub, sub_commit, f"{prefix}{name}/", deadline, required_lfs)


def check_candidate(folder, commit, tree, *, scratch, required_lfs=None) -> None:
  """The candidate check - the same at the end of prepare and right before boot swaps it in. Raises StageFailed: integrityFailed
  (detail: head, tree, trackedContent, trackedMode, trackedType, symlinkContent, untrackedFile, ignoredFile, lfsContent,
  submoduleMissing, submoduleHead, gitError, timeout; path), lfsFailed (payloadMissing; path) or guardUnsupported (detail: guard_gap). Nothing in the folder
  is written; Git only reads objects/refs and labels rejected extras, never filters, hooks or fsmonitor/replace refs.
  - HEAD is the commit and its tree the recorded one;
  - every tracked file's raw Git blob hash, lstat type/executable bit and symlink target match the tree;
    no attribute, filter or core.filemode setting participates. LFS accepts the pointer or its sha256 payload;
  - no untracked and no ignored file (prepare itself leaves none - measured on a full-size candidate, kova_kovaweb_1216_fix1);
  - every submodule (recursively) checked out at its gitlink, checked the same way;
  - guard_gap(folder) is None.
  A git error, or more than CHECK_TIMEOUT for all of it, fails it as well. This is completed-candidate
  integrity, not a prepare sandbox: submodule checkout has separate Git execution/settings.
  required_lfs=None permits raw pointers for integrity-only callers; prepare/boot pass the trusted
  narrow exclusion and require all other pointers to have materialized payloads."""
  folder = Path(folder)
  deadline = time.monotonic() + CHECK_TIMEOUT
  try:
    if not (isinstance(commit, str) and link_switch.SHA.fullmatch(commit)) or not isinstance(tree, str):
      raise StageFailed("integrityFailed", "head")
    if _check_git(folder, deadline, "rev-parse", "--verify", "HEAD").decode().strip() != commit:
      raise StageFailed("integrityFailed", "head")
    if _check_git(folder, deadline, "rev-parse", "--verify", "HEAD^{tree}").decode().strip() != tree:
      raise StageFailed("integrityFailed", "tree")
    _check_files(folder, commit, "", deadline, required_lfs)
  except StageFailed:
    raise
  except subprocess.TimeoutExpired as exc:
    raise StageFailed("integrityFailed", "timeout") from exc
  except (subprocess.SubprocessError, OSError, ValueError, IndexError) as exc:
    raise StageFailed("integrityFailed", "gitError") from exc
  gap = guard_gap(folder)
  if gap is not None:
    raise StageFailed("guardUnsupported", gap)


def _drop_stock_update(params) -> None:
  # the downloaded stock overlay update is not swapped in instead (as link_switch does before a change)
  link_switch.drop_staged_update(params)


def prepare(repo, job, *, r=None, free=disk_free, size=folder_size, params=None, tamper=None, _lock_fd=None) -> dict:
  """Make the candidate of job {branch, commit or None (the branch head)}. Returns the final state."""
  repo, r = Path(repo), Path(r or root())
  r.mkdir(parents=True, exist_ok=True)
  branch, commit = job.get("branch"), job.get("commit")
  keep = {"branch": branch, "commit": commit}
  # Spawn transfers the same locked open-file description: no admission gap.
  with (os.fdopen(_lock_fd, "a") if _lock_fd is not None else open(r / "lock", "a")) as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
      return {"phase": "failed", "reason": "busy", **keep}
    with _request_lock(r):
      admitted = read_state(r) or {}
      keep["jobId"] = admitted.get("jobId") if _lock_fd is not None else uuid.uuid4().hex
      if (r / "cancel").exists():
        # Never erase a request acknowledged while this owner entered the gate.
        (r / "cancel").unlink()
        (r / RECORD).unlink(missing_ok=True)
        _remove(r / NEXT)
        state = {"phase": "cancelled", "reason": "cancelled", **keep}
        write_state(state, r)
        return state
      write_state({"phase": "preparing", "pid": os.getpid(), **keep}, r)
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
      lfs_exclude = _lfs(repo, tmp)
      if tamper is not None:
        tamper(tmp)  # tests only: a broken checkout
      tree = git(tmp, "rev-parse", "--verify", f"{target}^{{tree}}").strip()
      check_candidate(tmp, target, tree, scratch=r, required_lfs=lfs_exclude)  # the check boot makes again right before the swap
      if free(r) < MARGIN:
        raise StageFailed("noSpace")
      with _request_lock(r):
        _check_cancel(r)
        os.replace(tmp, r / NEXT)
        record = {"commit": target, "branch": branch, "tree": tree, "branchHead": head, "pinned": target != head,
                  "beforeHead": link_switch.checkout(repo)[0], "jobId": keep["jobId"]}
        _write_json(r / RECORD, record)  # last: only now is it the next boot's candidate
        os.sync()
        _drop_stock_update(params)
        state = {"phase": "ready", **record}
        write_state(state, r)
        return state
    except StageFailed as exc:
      _remove(tmp)
      state = {"phase": "cancelled" if exc.reason == "cancelled" else "failed", **exc.fields(), **keep}
    except (subprocess.SubprocessError, OSError, ValueError) as exc:
      _remove(tmp)
      state = {"phase": "failed", "reason": "noSpace" if isinstance(exc, OSError) and exc.errno == errno.ENOSPC else "prepareFailed", **keep}
    with _request_lock(r):
      (r / "cancel").unlink(missing_ok=True)
      write_state(state, r)
    return state


def cancel(r=None) -> dict:
  """Serialize every destructive/state mutation with boot/prepare; only a request may bypass the lock."""
  r = Path(r or root())
  r.mkdir(parents=True, exist_ok=True)
  with open(r / "lock", "a") as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      with _request_lock(r):
        state = read_state(r) or {}
        if state.get("phase") == "preparing":
          (r / "cancel").write_text("1\n", encoding="ascii")
          return {**state, "cancelRequested": True}
        return {**state, "cancelDeferred": "busy"}
    with _request_lock(r):
      (r / RECORD).unlink(missing_ok=True)
      _remove(r / NEXT)
      (r / "cancel").unlink(missing_ok=True)
      state = {**{k: v for k, v in (read_state(r) or {}).items() if k in ("branch", "commit")}, "phase": "cancelled"}
      write_state(state, r)
      return state


def spawn(repo, job, *, python=sys.executable, r=None):
  """Start prepare in its own low-priority process (it outlives a gateway restart); no vehicle state is asked."""
  r = Path(r or root())
  r.mkdir(parents=True, exist_ok=True)
  # Parent admits the job under the stage lock; pass_fds preserves ownership
  # through nice/ionice and Python startup. Only this owner publishes preparing.
  lock = open(r / "lock", "a")
  try:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return None
    with _request_lock(r):
      # A pre-admission request accepted against stale preparing state remains
      # authoritative too; the child consumes it instead of clearing it here.
      job_id = uuid.uuid4().hex
      write_state({"phase": "preparing", "jobId": job_id, "branch": job.get("branch"), "commit": job.get("commit")}, r)
    prefix = ["nice", "-n", "19"]
    if shutil.which("ionice"):
      prefix += ["ionice", "-c", "3"]
    env = {**os.environ, "GIT_TERMINAL_PROMPT": "0", ROOT_ENV: str(r)}
    with open(r / "prepare.log", "ab") as log:
      try:
        proc = subprocess.Popen([*prefix, python, str(Path(__file__).resolve()), "prepare", str(repo), json.dumps(job), str(lock.fileno())],
                                cwd=str(r), stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                env=env, pass_fds=(lock.fileno(),))
      except OSError:
        with _request_lock(r):
          write_state({"phase": "failed", "reason": "prepareFailed", "jobId": job_id}, r)
        raise
    threading.Thread(target=proc.wait, daemon=True).start()
    return proc
  finally:
    # LOCK_UN here would unlock the child's shared open-file description too.
    lock.close()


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
  starts again from the new folder).
  KOVA kova_kovaweb_1216_fix1: the stage lock (prepare's) is held from the check to the renames - a busy lock leaves the
  candidate for the next boot without writing state; the candidate check of prepare is made again right before the swap
  (check_candidate: a candidate changed after prepare, or one an older prepare made of a version without the guard, is not
  swapped in), and the running commit must read (the guard's way back is written from it)."""
  repo, r = Path(repo), Path(r or root())
  if _read_json(r / RECORD) is None or not (r / NEXT).is_dir():
    return False
  with open(r / "lock", "a") as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
      # A non-owner must not overwrite a newer prepare/cancel/rollback state.
      return False
    return _swap(repo, r, params_root)


def _swap(repo: Path, r: Path, params_root) -> bool:
  record, candidate = _read_json(r / RECORD), r / NEXT
  if record is None or not candidate.is_dir():
    return False
  try:
    check_candidate(candidate, record.get("commit"), record.get("tree"), scratch=r, required_lfs=_lfs_exclude(repo))
    try:
      before = link_switch.checkout(repo)
    except (subprocess.SubprocessError, OSError) as exc:
      raise StageFailed("integrityFailed", "runningHead") from exc
  except StageFailed as exc:
    _refuse(r, record, exc)
    return False
  if (r / PREVIOUS).exists():
    write_state({"phase": "failed", "reason": "previousPending", "branch": record.get("branch"), "commit": record.get("commit")}, r)
    return False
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
  link_switch._write(directory / "previous", link_switch._line(before))  # arms the guard of the new launch_chffrplus.sh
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
  with open(r / "lock", "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    if not previous.is_dir() or _read_json(directory / SWAP) != swap:
      return False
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
  if previous.name != PREVIOUS or not previous.parent.is_dir():
    return
  with open(previous.parent / "lock", "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    if _read_json(directory / SWAP) != swap:
      return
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
    return 0 if prepare(repo, json.loads(argv[3]), _lock_fd=int(argv[4]) if len(argv) > 4 else None)["phase"] == "ready" else 1
  if command == "rollback":
    return 0 if rollback(repo, argv[3] if len(argv) > 3 else "rollback", params=link_switch._params()) else 1
  if command == "watch":
    return 0 if watch(repo, params=link_switch._params()) else 1
  if command in ("mark", "pending", "pinned"):
    return link_switch.main([argv[0], *argv[1:]])
  return 2


if __name__ == "__main__":
  sys.exit(main(sys.argv))
