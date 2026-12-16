"""Register the owner phone of an automatic Wi-Fi Gateway with a code shown on the comma."""

from __future__ import annotations

import hmac
import math
import secrets
import threading
import time
from collections.abc import Callable

from openpilot.kovapilot.gateway.lan import LanAccess
from openpilot.kovapilot.gateway.pairing_stop import OFFROAD_ALERT


CODE_SECONDS = 120
MAX_ATTEMPTS = 5
MIN_START_INTERVAL = 3.0
# KOVA kova_kovaweb_1216_move (janpoo 12/16 18:28 order 3, the guidance text): the code is typed on kovaweb, the comma settings
# web page in the phone browser, so the comma says so (the same text is declared in alerts_offroad.json; 1.0 shows offroad
# alert texts as they are, none of them is translated). KOVA: 콤마 화면 코드 안내 글을 kovaweb 으로.
ALERT_TEXT = "kovaweb code: %1. Enter it on kovaweb in the phone browser within 2 minutes."


def show_pairing_code(params, code: str | None, *, local_deadline=False) -> None:
  """Show the code as an offroad alert on the comma screen, or take it down."""
  if code is None:
    params.remove(OFFROAD_ALERT)
  else:
    alert = {"text": ALERT_TEXT, "severity": 0, "extra": code}
    if local_deadline:
      alert["deadlineNs"] = time.monotonic_ns() + CODE_SECONDS * 1_000_000_000
    params.put(OFFROAD_ALERT, alert, block=True)


class PairingBlocked(Exception):
  """Pairing needs the automatic Wi-Fi mode while safely stopped or offroad."""


class PairingBusy(Exception):
  """A code was requested moments ago."""


class PairingExpired(Exception):
  """There is no live code (never started, timed out or too many tries)."""


class PairingCodeInvalid(Exception):
  def __init__(self, remaining: int):
    super().__init__(remaining)
    self.remaining = remaining


class OwnerPairing:
  """One live code at a time. The code only appears on the comma screen."""

  def __init__(self, access: LanAccess, allowed: Callable[[], bool], show_code: Callable[[str | None], None], *,
               clock: Callable[[], float] = time.monotonic, new_code: Callable[[], str] | None = None,
               new_token: Callable[[], str] | None = None):
    self.lock = threading.RLock()
    self.access = access
    self.allowed = allowed
    self.show_code = show_code
    self.clock = clock
    self.new_code = new_code or (lambda: f"{secrets.randbelow(10 ** 6):06d}")
    self.new_token = new_token or (lambda: secrets.token_hex(32))
    self.code: str | None = None
    self.expires = 0.0
    self.attempts = 0
    self.started = -math.inf

  @property
  def available(self) -> bool:
    return self.access.token_digest is None

  def _clear(self) -> None:
    if self.code is not None:
      self.code = None
      try:
        self.show_code(None)
      except OSError:
        pass  # The alert clears on the next manager start.

  def cancel(self):
    with self.lock:
      self._clear()

  def expire(self) -> None:
    with self.lock:
      if self.code is not None and (self.clock() >= self.expires or not self.allowed()):
        self._clear()

  def start(self) -> int:
    with self.lock:
      return self._start()

  def _start(self) -> int:
    if not self.available or not self.allowed():
      self._clear()
      raise PairingBlocked
    now = self.clock()
    if now - self.started < MIN_START_INTERVAL:
      raise PairingBusy
    self.started = now
    self.code = self.new_code()
    self.expires = now + CODE_SECONDS
    self.attempts = 0
    try:
      self.show_code(self.code)
    except BaseException:
      self._clear()
      raise
    return CODE_SECONDS

  def confirm(self, code: str, previous: bytes | None = None) -> str:
    with self.lock:
      return self._confirm(code, previous)

  def _check(self, code: str) -> None:
    """The code checks of a confirmation: right state, a live code, attempts left; a right code is used up by the caller."""
    if not self.available or not self.allowed():
      self._clear()
      raise PairingBlocked
    self.expire()
    if self.code is None:
      raise PairingExpired
    self.attempts += 1
    if not hmac.compare_digest(code.encode("ascii"), self.code.encode("ascii")):
      remaining = MAX_ATTEMPTS - self.attempts
      if remaining <= 0:
        self._clear()
        raise PairingExpired
      raise PairingCodeInvalid(remaining)

  def verify(self, code: str) -> None:
    """KOVA kova_kovaweb_1216: kovaweb's login with the code on the comma screen - the same checks as confirm(), the same
    expiry and attempts, and the code is used up; no KovaLink token is made (the page gets a web session instead).
    KOVA: 웹 로그인 = 같은 코드 검사(만료·시도 제한 그대로), 링크 토큰은 안 만듦."""
    with self.lock:
      self._check(code)
      self._clear()

  def _confirm(self, code: str, previous: bytes | None) -> str:
    self._check(code)
    token = self.new_token()
    self.access.set_owner(token, replace=False, previous=previous)
    self._clear()
    return token
