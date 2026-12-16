"""One security generation for every credential the comma gives a phone (kova_kovaweb_1216_fix2 [인증 고침 A3], 비서실장님 12/16
18:4x 코드 검토 — 분실 복구가 중간에 실패해도 닫힌 쪽).

KovaLink owner tokens, KovaLink read tokens (kovaweb '앱 연결', A1) and kovaweb sessions each keep the generation they were made
in and count only while it is the current one. kovaweb's recovery (a lost phone) moves the generation on first, in one atomic
write: from that moment every older token and session fails, whatever happens to the cleanup after it (the registries emptied,
the new session written). When that first write fails, nothing changed.
- No file: generation 0 - every record made before this file existed is generation 0.
- A file that cannot be trusted (not a regular file of the gateway user with mode 0600, a symlink, not the expected JSON)
  authorizes nothing (GenerationUnreadable) until a recovery writes a new one, above any counted value.
- The file is next to the owner registry (the identity folder), replaced atomically like owner_registry.py.
KOVA: 보안 세대 하나 — 링크 주인·읽기 토큰·웹 세션은 만든 때의 세대를 갖고 지금 세대일 때만 통함 · 분실 복구는 세대를 먼저 한 번에 올림.
"""
from __future__ import annotations

import fcntl
import json
import os
import stat
import tempfile
import threading
import time
from contextlib import suppress
from pathlib import Path

GENERATION_FILE = "kova_auth_generation.json"


class GenerationUnreadable(ValueError):
  """The generation file is there but cannot be trusted: nothing is authorized."""


class GenerationChanged(ValueError):
  """KOVA kova_kovaweb_1216_fix3 [인증 고침 A6] (비서실장님 12/16 21:00 재현 — 앱 코드 확인과 등록 사이에 복구가 끼면 복구 전 코드로 만든 읽기
  토큰이 새 세대로 저장돼 복구 뒤에도 통함): a credential authorized in one generation reaches its record after the generation moved on (a
  recovery came in between) - nothing is written. The record compares and writes under its folder lock, the lock bump() takes,
  so either the entry is written first (and the bump ends it) or the bump is first (and the entry is refused).
  KOVA: 인가한 세대와 쓸 때 세대가 다르면 쓰지 않음(등록부 폴더 자물쇠 안에서 비교+기록)."""


def written_generation(generation: AuthGeneration, expected: int | None) -> int:
  """KOVA kova_kovaweb_1216_fix3 [인증 고침 A6]: the generation a record entry is written with - expected (the generation the
  credential was authorized in) when it is still the current one, else GenerationChanged; None: the current one (as before).
  The caller holds the folder lock of its record (the one bump() takes)."""
  current = generation.current()
  if expected is not None and current != expected:
    raise GenerationChanged(f"authorized in generation {expected}, now {current}")
  return current


class AuthGeneration:
  """path None: kept in memory only (a gateway without an identity folder)."""

  def __init__(self, path: Path | None, *, clock=time.time):  # noqa: TID251 (a value above any counted one, see bump)
    self.path = path
    self.clock = clock
    self._memory = 0
    self._lock = threading.Lock()

  def current(self) -> int:
    if self.path is None:
      return self._memory
    try:
      fd = os.open(self.path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
      return 0
    except OSError as exc:
      raise GenerationUnreadable("the generation file cannot be opened") from exc
    try:
      with os.fdopen(fd, encoding="ascii") as f:
        st = os.fstat(f.fileno())
        if not stat.S_ISREG(st.st_mode) or st.st_uid != os.geteuid() or st.st_mode & 0o077:
          raise GenerationUnreadable("unsafe generation file")
        doc = json.loads(f.read())
    except GenerationUnreadable:
      raise
    except (OSError, ValueError) as exc:
      raise GenerationUnreadable("invalid generation file") from exc
    generation = doc.get("generation") if isinstance(doc, dict) and doc.get("version") == 1 else None
    if type(generation) is not int or generation < 0:
      raise GenerationUnreadable("invalid generation file")
    return generation

  def bump(self) -> int:
    """Write the next generation at once (temporary file, fsync, rename, folder fsync) and return it. An unreadable file is
    replaced by a value above any counted one (seconds since 1970), so no older record matches it. OSError: not written -
    nothing changed."""
    with self._lock:
      if self.path is None:
        self._memory += 1
        return self._memory
      directory = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
      try:
        fcntl.flock(directory, fcntl.LOCK_EX)  # the owner registry and the web sessions lock the same folder
        try:
          new = self.current() + 1
        except GenerationUnreadable:
          new = int(self.clock()) + 1
        fd, name = tempfile.mkstemp(dir=self.path.parent, prefix=".generation.")
        try:
          with os.fdopen(fd, "w", encoding="ascii") as f:
            json.dump({"version": 1, "generation": new}, f)
            f.flush()
            os.fsync(f.fileno())
          os.replace(name, self.path)
          os.fsync(directory)
        finally:
          with suppress(FileNotFoundError):
            os.unlink(name)
      finally:
        os.close(directory)
      return new
