"""Refresh remote refs, preview changes to the device checkout, and start a change.

A change runs in place (janpoo6427 2026-11-30): gateway/link_switch.py fetches
at low priority, resets the folder to the picked commit, puts the submodules
and LFS files in place and removes local edits, at any vehicle state. The comma
runs it after a restart; the launch script goes back to the previous commit
when it does not build or come up.
"""

from functools import partial
import hashlib
import json
import os
import re
import subprocess
from time import monotonic

from openpilot.kovapilot.config.git_update_request import ACTIVE_PHASES, PLAN_FIELDS, describe_request


# Leave headroom before the existing Link client's eight-second timeout.
PREVIEW_TIMEOUT = 7.0
FETCH_TIMEOUT = 4.5
DIRTY_NAMES = 20
# The launch script of a commit that goes back by itself when it does not
# build or come up after a change.
GUARD_MARK = "kova_link_guard"
# The launch script of a commit that keeps a pin from KovaLink (an older commit
# is not replaced by the overlay update, janpoo6427 2026-11-30 decision B).
PIN_MARK = "kova_link_pin"


class GitFetchError(OSError):
  pass


class GitPlanChanged(ValueError):
  pass


class GitApplyBlocked(ValueError):
  pass


class GitMutationDisabled(GitApplyBlocked):
  """This client is not authorized or the updater is busy."""


class GitRepository:
  def __init__(self, path, updater_state=lambda: None, *, maintenance_state=lambda: None,
               apply_allowed=lambda: False, parked=lambda: False, enqueue=None, pin=lambda: None,
               auto_update=lambda: None, staged_update=lambda: None):
    self.path = path
    self.updater_state = updater_state
    self.maintenance_state = maintenance_state
    # (commit, branch) the folder is pinned to, or None (link_switch.read_pin).
    self.pin = pin
    # Updater idle (with automatic updates off: not downloading, janpoo6427
    # 2026-12-01); no vehicle condition (janpoo6427 2026-11-30).
    self.apply_allowed = apply_allowed
    # Automatic updates on (True), off (False) or unknown (None), and the
    # downloaded update the next start runs (auto_update.staged_update).
    self.auto_update = auto_update
    self.staged_update = staged_update
    # Stopped in Park with openpilot released, or offroad: the app asks to
    # restart only then (janpoo6427 2026-11-30, decision 1 A).
    self.parked = parked
    self.enqueue = enqueue

  def pending(self):
    state = describe_request(self.maintenance_state())
    return state is not None and state["phase"] in ACTIVE_PHASES

  def can_apply(self, authorized):
    return authorized and self.enqueue is not None and not self.pending() and self.apply_allowed()

  def run(self, *args, check=True, timeout=3, deadline=None):
    if deadline is not None:
      timeout = min(timeout, deadline - monotonic())
      if timeout <= 0:
        raise TimeoutError("Git preview reached its deadline")
    return subprocess.run(
      ["git", "--no-optional-locks", "--no-pager", "-c", "core.fsmonitor=false", *args],
      cwd=self.path, capture_output=True, text=True, encoding="utf-8", errors="replace",
      timeout=timeout, check=check, env={**os.environ, "GIT_TERMINAL_PROMPT": "0"},
    ).stdout

  def _head(self, run):
    return {
      "branch": run("symbolic-ref", "--quiet", "--short", "HEAD", check=False).strip() or None,
      "head": run("rev-parse", "HEAD").strip(),
    }

  def _worktree(self, run):
    try:
      changes = run("status", "--porcelain=v1", "-z", "--untracked-files=normal", "--ignore-submodules=none")
    except (OSError, subprocess.SubprocessError):
      # Older clients treat dirty as a boolean. Keep a conservative value.
      return {"dirty": True, "dirtyKnown": False}
    # Entries are "XY path", a rename adds its source as the next entry.
    names, entries = [], changes.split("\0")
    index = 0
    while index < len(entries):
      entry = entries[index]
      index += 1
      if len(entry) > 3:
        names.append(entry[3:])
        if entry[0] in "RC":
          index += 1
    return {"dirty": bool(names), "dirtyCount": len(names), "dirtyFiles": names[:DIRTY_NAMES]}

  def status(self, authorized=False):
    pending = describe_request(self.maintenance_state())
    enabled = self.can_apply(authorized)
    pin = self.pin()
    return {
      **self._head(self.run),
      "upstream": self.run("rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{upstream}", check=False).strip() or None,
      "updaterState": self.updater_state(),
      "mutationEnabled": enabled,
      "mutationBlock": None if enabled or self.enqueue is None else ("updaterBusy" if authorized else "authorization"),
      # Same rule as any other change now; kept for apps from 2026-11-28.
      "pullEnabled": enabled,
      "inPlace": True,
      "parked": bool(self.parked()),
      # An older commit picked from KovaLink: no automatic update until the head is picked again.
      "pinned": {"commit": pin[0], "branch": pin[1]} if pin else None,
      # janpoo6427 2026-12-01: automatic updates (DisableUpdates) and the
      # downloaded version the next start runs, or null.
      "autoUpdate": self.auto_update(),
      "stagedUpdate": self.staged_update(),
      "maintenance": pending,
      **({"dirty": True, "dirtyKnown": False} if self.pending() else self._worktree(self.run)),
    }

  def _fetch_origin(self, run):
    try:
      run("fetch", "--atomic", "--prune", "--no-tags", "--no-recurse-submodules", "--no-auto-maintenance",
          "--no-write-fetch-head", "--refmap=", "origin", "+refs/heads/*:refs/remotes/origin/*", timeout=FETCH_TIMEOUT)
    except (OSError, subprocess.SubprocessError) as exc:
      raise GitFetchError("could not refresh origin") from exc

  def branches(self, fetch=True):
    """fetch False (KOVA kova_kovaweb_1216, KovaLink reads only): the origin branches as last fetched, nothing written."""
    return self._fresh_branches(partial(self.run, deadline=monotonic() + PREVIEW_TIMEOUT), fetch=fetch)

  def _fresh_branches(self, run, fetch=True):
    if fetch and not self.pending():
      self._fetch_origin(run)
    refs = run("for-each-ref", "--count=256", "--format=%(refname:lstrip=3)%09%(objectname)%09%(symref)", "refs/remotes/origin/")
    return [{"name": name, "commit": commit} for name, commit, symbolic in (line.split("\t") for line in refs.splitlines())
            if not symbolic]

  def log(self, limit, offset, branch=None):
    """History of HEAD, or of the fetched origin ``branch`` (to pick an older commit of another branch)."""
    if branch is None:
      ref = "HEAD"
    else:
      if not isinstance(branch, str) or not branch or branch.startswith("-"):
        raise ValueError("invalid branch")
      self.run("check-ref-format", "--branch", branch)
      ref = f"refs/remotes/origin/{branch}"
      if not self.run("rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}", check=False).strip():
        raise ValueError("branch must be an observed origin branch")
    rows = self.run("log", f"--max-count={limit + 1}", f"--skip={offset}", "--format=%H%x00%P%x00%aI%x00%s", ref, "--")
    entries = []
    for row in rows.split("\n"):
      if row:
        commit, parents, timestamp, subject = row.split("\0", 3)
        entries.append({"commit": commit, "parents": parents.split(), "authorTime": timestamp, "subject": subject[:256]})
    return {"entries": entries[:limit], "nextCursor": offset + limit if len(entries) > limit else None}

  def plan(self, operation, branch, commit, authorized=False):
    switch = operation == "switch" and commit is None
    reset = operation == "reset" and isinstance(commit, str) and re.fullmatch(r"[0-9a-f]{40}", commit)
    if not isinstance(branch, str) or not branch or not (switch or reset):
      raise ValueError("invalid switch/reset request")

    run = partial(self.run, deadline=monotonic() + PREVIEW_TIMEOUT)
    branch_heads = {row["name"]: row["commit"] for row in self._fresh_branches(run)}
    if branch not in branch_heads:
      raise ValueError("branch must be an observed origin branch")
    branch_head = branch_heads[branch]
    if switch:
      commit = branch_head
    else:
      if run("cat-file", "-t", commit, check=False).strip() != "commit":
        raise ValueError("invalid reset commit")
      if run("merge-base", commit, branch_head, check=False).strip() != commit:
        raise ValueError("commit is outside the selected origin history")

    current = self._head(run)
    changed = run("diff", "--name-only", "-z", "--no-ext-diff", current["head"], commit, "--")
    launcher = run("cat-file", "-p", f"{commit}:launch_chffrplus.sh", check=False)
    plan = {"operation": operation, "branch": branch, "commit": commit, "branchHead": branch_head,
            "beforeHead": current["head"], "beforeBranch": current["branch"],
            "requiresRestart": True, "mutationEnabled": self.can_apply(authorized), "inPlace": True,
            # False: that commit does not go back by itself when it does not
            # come up, and has no in-place change from KovaLink.
            "guarded": GUARD_MARK in launcher,
            # True: not the head of the branch, so the automatic update stops
            # until the head is picked again; pinHonored false: that commit's
            # own updater does not know the pin and updates it.
            "pins": not switch and commit != branch_head,
            "pinHonored": PIN_MARK in launcher,
            **({"dirty": True, "dirtyKnown": False} if self.pending() else self._worktree(run))}
    plan["changedFileCount"] = changed.count("\0")
    plan["planDigest"] = hashlib.sha256(json.dumps(plan, sort_keys=True).encode()).hexdigest()
    return plan

  def apply(self, operation, branch, commit, digest):
    if not self.can_apply(True):
      raise GitMutationDisabled("maintenance needs an idle updater")
    plan = self.plan(operation, branch, commit, authorized=True)
    if plan["planDigest"] != digest:
      raise GitPlanChanged("Git preview changed")
    # Local edits and new files are removed and another branch's commit is
    # reached in one change (janpoo6427 2026-11-30); no backup.
    if not self.can_apply(True):
      raise GitApplyBlocked("maintenance needs an idle updater")
    job = {**{key: plan[key] for key in PLAN_FIELDS}, "phase": "queued"}
    self.enqueue(job)
    return {"maintenance": describe_request(job)}
