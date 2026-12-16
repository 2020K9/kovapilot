"""kovaweb browser sessions (kova_kovaweb_1216, janpoo 12/16 09:01 '소유자 등록부터 … 콤마에 옮겨진 별도의 설정 웹페이지에서').

A session is a random 32-byte secret in an HttpOnly, SameSite=Strict, Secure cookie. The comma keeps only its SHA-256, in
a file next to the owner registry (0600, the gateway user's own, no symlink, replaced atomically like owner_registry.py).
A session ends at its expiry (SESSION_SECONDS after the comma-screen code), on logout, or when the owner is registered
again from the comma screen (recovery, D2): then every KovaLink owner token and every web session go at once.
A KovaLink bearer token is never a web session, and a web session is never a KovaLink token.
KOVA: 웹 세션 = 쿠키 비밀값(기기엔 SHA-256 만), 만료·로그아웃·분실 복구 재등록 때 끝.
"""
from __future__ import annotations

import fcntl
import hashlib
import hmac
import json
import os
import re
import secrets
import stat
import tempfile
import threading
import time
from contextlib import suppress
from pathlib import Path

from openpilot.kovapilot.gateway.auth_generation import GENERATION_FILE, AuthGeneration, written_generation

SESSIONS_FILE = "kovaweb_sessions.json"
COOKIE = "kovaweb"
SESSION_SECONDS = 30 * 24 * 3600
MAX_SESSIONS = 8
CSRF_CONTEXT = b"kovaweb-csrf-v1"
SECRET = re.compile(r"[0-9a-f]{64}")
IDENT = re.compile(r"[0-9a-f]{16}")


def _digest(secret: str) -> str:
  return hashlib.sha256(secret.encode("ascii")).hexdigest()


def csrf_token(secret: str) -> str:
  """The page's CSRF token: derived from the cookie secret, so a page of another site that cannot read it cannot send it."""
  return hmac.new(secret.encode("ascii"), CSRF_CONTEXT, hashlib.sha256).hexdigest()


class WebSessions:
  """path None: kept in memory only (a gateway without an identity folder)."""

  def __init__(self, path: Path | None, *, clock=time.time, new_secret=lambda: secrets.token_hex(32),  # noqa: TID251 (expiry outlives a restart)
               generation: AuthGeneration | None = None):
    self.path = path
    self.clock = clock
    self.new_secret = new_secret
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A3]: a session counts in the security generation it was made in only (no field: 0);
    # the gateway hands the one of its KovaLink tokens (LanAccess.generation - the same file next to the owner registry)
    self.generation = generation if generation is not None else AuthGeneration(
      path.parent / GENERATION_FILE if path is not None else None)
    self._memory: dict[str, dict] = {}
    self._lock = threading.RLock()

  # -- storage (owner_registry.py rules) --
  def _read(self) -> dict[str, dict]:
    if self.path is None:
      return {k: dict(v) for k, v in self._memory.items()}
    try:
      fd = os.open(self.path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
      return {}
    with os.fdopen(fd, encoding="ascii") as f:
      st = os.fstat(f.fileno())
      if not stat.S_ISREG(st.st_mode) or st.st_uid != os.geteuid() or st.st_mode & 0o077:
        raise ValueError("unsafe session record")
      doc = json.loads(f.read() or "{}")
    if not isinstance(doc, dict) or doc.get("version") != 1 or not isinstance(doc.get("sessions"), dict):
      raise ValueError("invalid session record")
    sessions = doc["sessions"]
    for ident, entry in sessions.items():
      if (not IDENT.fullmatch(ident) or not isinstance(entry, dict) or not isinstance(entry.get("digest"), str) or
          not SECRET.fullmatch(entry["digest"]) or type(entry.get("created")) is not int or type(entry.get("expires")) is not int or
          not isinstance(entry.get("label"), str) or ("generation" in entry and type(entry["generation"]) is not int)):
        raise ValueError("invalid session entry")
    return sessions

  def _update(self, change) -> None:
    with self._lock:
      if self.path is None:
        sessions = self._read()
        change(sessions)
        self._memory = sessions
        return
      self.path.parent.mkdir(parents=True, exist_ok=True)
      directory = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
      try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        try:
          sessions = self._read()
        except (ValueError, OSError):
          sessions = {}  # an unreadable record authorizes nobody; the next write starts it again
        change(sessions)
        fd, name = tempfile.mkstemp(dir=self.path.parent, prefix=".kovaweb.")
        try:
          with os.fdopen(fd, "w", encoding="ascii") as f:
            json.dump({"version": 1, "sessions": sessions}, f)
            f.flush()
            os.fsync(f.fileno())
          os.replace(name, self.path)
          os.fsync(directory)
        finally:
          with suppress(FileNotFoundError):
            os.unlink(name)
      finally:
        os.close(directory)

  # -- sessions --
  def _live(self, sessions: dict[str, dict], now: int) -> dict[str, dict]:
    return {k: v for k, v in sessions.items() if v["expires"] > now}

  def create(self, label: str = "", *, replace_all: bool = False, expected_generation: int | None = None) -> str:
    """A new session; replace_all (recovery): every other session goes in the same write. It is made in the current generation
    (unreadable: GenerationUnreadable, a ValueError - no session); sessions of other generations are dropped from the record.
    KOVA kova_kovaweb_1216_fix3 [인증 고침 A6]: expected_generation - the generation the login was authorized in (the screen code
    checked in it, or the recovery's own new one): compared and written under the record's folder lock, GenerationChanged when
    a recovery came in between (no session)."""
    secret = self.new_secret()
    if not SECRET.fullmatch(secret):
      raise ValueError("session secret must be 64 hex")
    now = int(self.clock())
    label = "".join(ch for ch in label if ch.isprintable())[:60]

    def add(sessions):
      generation = written_generation(self.generation, expected_generation)
      live = {} if replace_all else {k: v for k, v in self._live(sessions, now).items() if v.get("generation", 0) == generation}
      while len(live) >= MAX_SESSIONS:
        live.pop(min(live, key=lambda k: live[k]["created"]))
      ident = secrets.token_hex(8)
      live[ident] = {"digest": _digest(secret), "created": now, "expires": now + SESSION_SECONDS, "label": label,
                     "generation": generation}
      sessions.clear()
      sessions.update(live)
    self._update(add)
    return secret

  def lookup(self, secret: str | None) -> str | None:
    """The session id of a live session of the current generation, else None (unreadable records or generation: None)."""
    if not isinstance(secret, str) or not SECRET.fullmatch(secret):
      return None
    try:
      sessions = self._read()
      generation = self.generation.current()
    except (ValueError, OSError):
      return None
    digest = _digest(secret)
    now = int(self.clock())
    for ident, entry in sessions.items():
      if hmac.compare_digest(entry["digest"], digest) and entry["expires"] > now and entry.get("generation", 0) == generation:
        return ident
    return None

  def revoke(self, secret: str) -> None:
    digest = _digest(secret) if isinstance(secret, str) else ""
    self._update(lambda sessions: [sessions.pop(k) for k in [k for k, v in sessions.items() if v["digest"] == digest]])

  def clear(self) -> None:
    self._update(lambda sessions: sessions.clear())

  def count(self) -> int:
    try:
      generation = self.generation.current()
      return sum(v.get("generation", 0) == generation for v in self._live(self._read(), int(self.clock())).values())
    except (ValueError, OSError):
      return 0

  @staticmethod
  def check_csrf(secret: str, token: str | None) -> bool:
    return isinstance(token, str) and hmac.compare_digest(csrf_token(secret), token)
