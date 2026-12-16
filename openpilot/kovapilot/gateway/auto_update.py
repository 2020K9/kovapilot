"""Automatic updates on or off from KovaLink (janpoo6427 2026-12-01).

The switch is the stock ``DisableUpdates`` param (on = 0, the default; a value
already on the comma is kept). Turning it off drops an overlay update that was
already downloaded (decision A): the ready flag goes at once here, updated
removes the finalized copy and stops a download, and the launch script does
not swap one in. A change of branch or commit from KovaLink still works with
automatic updates off.
"""

import contextlib
import os
import subprocess
from pathlib import Path

from openpilot.kovapilot.config.kova_params import (WEB_ONLY_FIELDS, KovaParamsApplyPolicyError, KovaParamsRevisionConflict,
                                                   KovaParamsValidationError, bundled_setting, put_verified)

KEY = "software.auto_update"
PARAM = "DisableUpdates"
UPDATER_MODULE = "openpilot.system.updated.updated"
GIT_TIMEOUT = 2.0


def staging_root() -> str:
  return os.getenv("UPDATER_STAGING_ROOT", "/data/safe_staging")


def updater_running(proc_root="/proc") -> bool:
  """updated runs now (manager names the process after its module)."""
  for proc in Path(proc_root).glob("[0-9]*"):
    try:
      if UPDATER_MODULE in (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace"):
        return True
    except OSError:
      continue
  return False


def link_change_allowed(params, *, pc=False, is_updater_running=updater_running) -> bool:
  """A change from KovaLink may start: updated idle, or automatic updates off and updated not running.

  With updates off, updated downloads nothing; a state left by an updated that
  was stopped while downloading (it stops when driving) does not block it.
  """
  if pc:
    return False
  if params.get("UpdaterState") == "idle":
    return True
  return params.get_bool(PARAM) and not is_updater_running()


def _git(directory, *args):
  return subprocess.run(["git", "--no-optional-locks", "-c", "core.fsmonitor=false", *args], cwd=directory,
                        capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=GIT_TIMEOUT,
                        check=False, env={**os.environ, "GIT_TERMINAL_PROMPT": "0"}).stdout.strip()


def staged_update(params, *, root=None, pin=lambda: None, running=lambda: None):
  """The overlay update ready to be swapped in at the next start, or None.

  ``appliesOnRestart`` false with ``blockedBy`` ``pinned`` (KovaLink pinned an
  older commit) or ``autoUpdateOff``. ``sameAsRunning``: the comma already runs
  that commit.
  """
  finalized = Path(root or staging_root(), "finalized")
  if not (finalized / ".overlay_consistent").is_file():
    return None
  commit = branch = subject = commit_time = None
  try:
    line = _git(finalized, "log", "-1", "--format=%H%x00%cI%x00%s")
    if line.count("\0") == 2:
      commit, commit_time, subject = line.split("\0")
    branch = _git(finalized, "symbolic-ref", "--quiet", "--short", "HEAD") or None
  except (OSError, subprocess.SubprocessError):
    pass
  blocked = "pinned" if pin() is not None else "autoUpdateOff" if params.get_bool(PARAM) else None
  try:
    current = running()
  except (OSError, subprocess.SubprocessError):
    current = None
  return {
    "commit": commit or None, "branch": branch, "subject": (subject or "")[:256] or None, "commitTime": commit_time or None,
    "appliesOnRestart": blocked is None, "blockedBy": blocked,
    "sameAsRunning": bool(commit) and commit == current,
  }


def drop_staged_update(params, root=None) -> None:
  """The stock ready flag goes; UpdateAvailable and UpdaterFetchAvailable false (as link_switch does before a change)."""
  with contextlib.suppress(OSError):
    Path(root or staging_root(), "finalized", ".overlay_consistent").unlink(missing_ok=True)
    os.sync()
  for key in ("UpdateAvailable", "UpdaterFetchAvailable"):
    with contextlib.suppress(Exception):
      params.put_bool(key, False, block=True)


class AutoUpdate:
  def __init__(self, params, *, staged=lambda: None, root=None):
    self.params = params
    self.staged = staged
    self.root = root

  def enabled(self) -> bool:
    return not self.params.get_bool(PARAM)

  def setting(self, authorized=True) -> dict:
    # the name, values and description are the definition's (kova_params.json, kova_settingsfix_1204); kept in the stock
    # Params DisableUpdates inverted (its storage), read and written here
    value = int(self.enabled())
    item = bundled_setting(KEY)
    for field in WEB_ONLY_FIELDS:  # KOVA kova_kovaweb_1216: KovaLink's document stays as it was
      item.pop(field, None)
    item.update(value=value, appliedValue=value, applyState="applied", access="readWrite" if authorized else "readOnly",
                applyStatus="available")
    # Downloaded and run from the next start (null: none); same as GET /v1/git/status.
    item["stagedUpdate"] = self.staged()
    return item

  def save(self, value: int, expected_value: int | None = None, *, authorized=True, drop_staged=True) -> None:
    """KOVA kova_kovaweb_1216_fix1: drop_staged False leaves the downloaded update to drop_staged() (kovaweb drops it once the
    revision is written, so a refused or failed save never drops it).
    KOVA kova_kovaweb_1216_fix3 ([검토 고침 S4], 비서실장님 12/16 20:0x 재현 — a DisableUpdates write that returned without writing
    answered 'immediate' and dropped the downloaded update with automatic updates still on): DisableUpdates is read back the way
    updated reads it (Params.get_bool) before anything else; one that does not read back raises KovaParamsWriteFailed and nothing
    is dropped. KOVA: DisableUpdates 를 다시 읽어 기대값일 때만 그다음(받아 둔 업데이트 버리기)."""
    if not authorized:
      raise KovaParamsApplyPolicyError("automatic updates are changed by the registered phone")
    if type(value) is not int or value not in (0, 1) or (expected_value is not None and
                                                         (type(expected_value) is not int or expected_value not in (0, 1))):
      raise KovaParamsValidationError("expected integer values 0 or 1")
    if expected_value is not None and int(self.enabled()) != expected_value:
      raise KovaParamsRevisionConflict("automatic update preference changed")
    put_verified(lambda: self.params.put_bool(PARAM, value == 0, block=True), lambda: self.params.get_bool(PARAM), value == 0, PARAM)
    if value == 0 and drop_staged:
      self.drop_staged()

  def drop_staged(self) -> None:
    """The downloaded overlay update goes (automatic updates turned off): its ready file, UpdateAvailable, UpdaterFetchAvailable."""
    drop_staged_update(self.params, self.root)
