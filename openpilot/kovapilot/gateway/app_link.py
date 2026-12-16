"""KovaLink's read-only token for the VPN (kova_kovaweb_1216_fix2 [인증 고침 A1], 비서실장님 12/16 18:4x 코드 검토 · D10 A = 장푸님
12/16 18:46:35 글 1582695428598800418 'kovaweb 로그인 → 앱 연결 → 같은 Wi-Fi에서 KovaLink에 2분 유효 일회용 6자리 코드 입력 → 콤마가 앱에
읽기 전용 토큰 직접 발급. 관리자 세션 공유·앱 쓰기 권한 없음').

kovaweb moved the owner registration to the web, so a new or recovered KovaLink had no way to get a token for the VPN reads
(the comma answers them with a token only). Now:
- a phone logged in to kovaweb presses '앱 연결': the comma makes a one-time code - 6 digits, 2 minutes, 5 tries, 3 seconds
  between codes (owner_pairing's rules) - shown on that page only (kovaweb/app_link.py);
- KovaLink, on the comma's Wi-Fi, sends the code to the link API (POST /v1/app-link/confirm, gateway/app.py): the comma makes a
  new random token and answers it to the app only - it never passes kovaweb's page, URLs or storage; the web session is never
  shared and gives no token;
- the comma keeps its SHA-256 only, in the owner registry's form next to it (owner_registry.READER_FILE: 0600, atomic, with the
  security generation, gateway/auth_generation.py);
- the token reads only: LanAccess.can_read takes it (the VPN listener, the VPN state GET, /v1/vpn/device, a reading
  connection's revocation check), is_owner never does - every KovaLink write stays 403 (app.LINK_WRITES) and what only an owner
  could read before stays the owner's;
- it ends with kovaweb's recovery (the generation moves on; a code made before is refused too) and with '앱 연결 지우기' (every
  read token).
KOVA: 앱 읽기 토큰 = 웹 로그인 → 일회용 코드(웹 화면) → 같은 Wi-Fi 에서 앱이 콤마에 보내 받음 · 토큰은 콤마→앱만 · 쓰기 0 · 복구·지우기로 끝.
"""
from __future__ import annotations

import hmac
import math
import secrets
import threading
import time
from collections.abc import Callable

from openpilot.kovapilot.gateway.auth_generation import GenerationChanged
from openpilot.kovapilot.gateway.owner_pairing import CODE_SECONDS, MAX_ATTEMPTS, MIN_START_INTERVAL


class AppLinkUnavailable(Exception):
  """No read tokens on this comma (a provisioned bearer token, or no identity folder)."""


class AppLinkBusy(Exception):
  """A code was made moments ago."""


class AppLinkExpired(Exception):
  """There is no live code (never made, timed out, used, too many tries, or made before a recovery)."""


class AppLinkCodeInvalid(Exception):
  def __init__(self, remaining: int):
    super().__init__(remaining)
    self.remaining = remaining


class AppLink:
  """One live code at a time; it shows on kovaweb only (never on the comma screen)."""

  def __init__(self, access, *, clock: Callable[[], float] = time.monotonic, new_code: Callable[[], str] | None = None,
               new_token: Callable[[], str] | None = None):
    self.lock = threading.RLock()
    self.access = access
    self.clock = clock
    self.new_code = new_code or (lambda: f"{secrets.randbelow(10 ** 6):06d}")
    self.new_token = new_token or (lambda: secrets.token_hex(32))
    self.code: str | None = None
    self.expires = 0.0
    self.attempts = 0
    self.started = -math.inf
    self.generation: int | None = None

  @property
  def available(self) -> bool:
    return self.access.token_digest is None and getattr(self.access, "readers", None) is not None

  def start(self) -> tuple[str, int]:
    """A new code for the logged-in page: (code, seconds). GenerationUnreadable (a ValueError): none."""
    with self.lock:
      if not self.available:
        raise AppLinkUnavailable
      now = self.clock()
      if now - self.started < MIN_START_INTERVAL:
        raise AppLinkBusy
      generation = self.access.generation.current()
      self.started = now
      self.code = self.new_code()
      self.expires = now + CODE_SECONDS
      self.attempts = 0
      self.generation = generation
      return self.code, CODE_SECONDS

  def cancel(self) -> None:
    with self.lock:
      self.code = None

  def seconds_left(self) -> int | None:
    with self.lock:
      if self.code is None or self.clock() >= self.expires:
        return None
      return max(0, math.ceil(self.expires - self.clock()))

  def confirm(self, code: str, label: str = "") -> str:
    """KovaLink's code: the new read token (64 hex). A right code is used up even when the token cannot be saved (OSError or
    ValueError from the registry: the caller answers 503 and the page makes a new code)."""
    with self.lock:
      if not self.available:
        raise AppLinkUnavailable
      if self.code is not None and self.clock() >= self.expires:
        self.code = None
      if self.code is not None:
        try:
          same = self.access.generation.current() == self.generation
        except ValueError:
          same = False
        if not same:
          self.code = None  # made before a recovery: from a login that has ended
      if self.code is None:
        raise AppLinkExpired
      self.attempts += 1
      if not hmac.compare_digest(code.encode("ascii"), self.code.encode("ascii")):
        remaining = MAX_ATTEMPTS - self.attempts
        if remaining <= 0:
          self.code = None
          raise AppLinkExpired
        raise AppLinkCodeInvalid(remaining)
      self.code = None
      token = self.new_token()
      # KOVA kova_kovaweb_1216_fix3 [인증 고침 A6] (비서실장님 12/16 21:00 재현): the code's generation goes to the record and is
      # compared and written under its folder lock - a recovery between the check above and the write refuses it (no token)
      try:
        self.access.add_reader(token, label, expected_generation=self.generation)
      except GenerationChanged:
        raise AppLinkExpired from None
      return token

  def connected(self) -> int:
    """KovaLinks holding a read token of this generation."""
    return len(self.access.reader_secrets) if self.available else 0

  def clear(self) -> None:
    """'앱 연결 지우기': every read token (and a live code) goes."""
    with self.lock:
      self.code = None
      if self.available:
        self.access.readers.clear()
