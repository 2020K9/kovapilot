"""kovaweb owner registration (kova_kovaweb_1216, janpoo 12/16 09:01 · 09:06 '소유자 등록과 vpn의 경우는 필요한 경우 다시 등록하게
되어도 괜찮아').

The same one-time code on the comma screen as before (owner_pairing.OwnerPairing: 6 digits, 2 minutes, 5 tries, one live code,
shown only stopped or offroad - D1 B, pairing_stop.CODE_WHILE_MOVING), typed on this page from a phone on the comma's Wi-Fi (no
VPN needed). A right code gives this browser a web session:
- mode "add": next to every other owner, as KovaLink owners were added (D2: nothing else changes);
- mode "recover" (a lost phone): every KovaLink owner token and every web session end, in that step and only after the code was
  right - nothing is reset before (a wrong, expired or unused code changes nothing).
KOVA: 웹 로그인 = 콤마 화면 코드, 더하기 / 분실 복구(옛 토큰·세션 전부 무효, 맞는 코드 뒤에만).
"""
from __future__ import annotations

import asyncio
import re

from aiohttp import web

from openpilot.kovapilot.gateway.auth_generation import GenerationChanged
from openpilot.kovapilot.gateway.kovaweb.app import ACCESS_KEY, SESSIONS_KEY, answer, error, login, public, read_json
from openpilot.kovapilot.gateway.owner_pairing import PairingBlocked, PairingBusy, PairingCodeInvalid, PairingExpired

CODE = re.compile(r"[0-9]{6}")
MODES = ("add", "recover")


def owner_part(pairing, state=None, registry=None):
  """pairing: the gateway's OwnerPairing (one live code for KovaLink and kovaweb); state: its PairingStop (refreshed before use);
  registry: the KovaLink owner registry (cleared by a recovery)."""

  def observe():
    if state is not None:
      try:
        state.refresh()
      except Exception:
        state.until = -1
        pairing.cancel()
    pairing.expire()

  @public
  async def start(request: web.Request) -> web.Response:
    await read_json(request)
    if pairing is None or not pairing.available:
      return error(404, "owner_pairing_unavailable", "owner registration needs the comma's automatic Wi-Fi access")
    observe()
    try:
      seconds = await asyncio.to_thread(pairing.start)
    except PairingBlocked:
      return error(409, "owner_pairing_not_stopped", "stop in Park, or in Drive with the brake held, or turn the car off")
    except PairingBusy:
      return error(429, "owner_pairing_busy", "a code was just requested")
    except OSError:
      return error(503, "owner_pairing_unavailable", "the comma could not show a code")
    asyncio.get_running_loop().call_later(seconds, pairing.expire)
    return answer({"expiresIn": seconds})

  @public
  async def confirm(request: web.Request) -> web.Response:
    body = await read_json(request)
    if pairing is None or not pairing.available:
      return error(404, "owner_pairing_unavailable", "owner registration needs the comma's automatic Wi-Fi access")
    code, mode = body.get("code"), body.get("mode", "add")
    if set(body) - {"code", "mode"} or not isinstance(code, str) or CODE.fullmatch(code) is None or mode not in MODES:
      return error(400, "invalid_request", "expected a six digit code and mode add or recover")
    observe()
    sessions = request.app[SESSIONS_KEY]
    # KOVA kova_kovaweb_1216_fix3 [인증 고침 A6]: the generation this login is authorized in, read before the code is checked - a
    # recovery from another page after this point makes the new session refused (410, a new code), never a session of the new
    # generation (an unreadable generation: -1, never written)
    try:
      authorized = await asyncio.to_thread(sessions.generation.current)
    except ValueError:
      authorized = -1
    try:
      await asyncio.to_thread(pairing.verify, code)
    except PairingBlocked:
      return error(409, "owner_pairing_not_stopped", "stop in Park, or in Drive with the brake held, or turn the car off")
    except PairingExpired:
      return error(410, "owner_pairing_expired", "show a new code on the comma")
    except PairingCodeInvalid as exc:
      return error(403, "owner_pairing_code_invalid", "the code does not match", remainingAttempts=exc.remaining)
    label = (request.headers.get("User-Agent") or "")[:60]
    try:
      if mode == "recover":
        # KOVA kova_kovaweb_1216_fix2 [인증 고침 A3] (비서실장님 코드 검토): the security generation moves on first, in one write
        # (gateway/auth_generation.py) - from that moment every older KovaLink token (owner or read) and every older web session
        # fails. Only then the registries are emptied and the new session made. The first write failing changes nothing (503);
        # anything failing after it leaves the old ones dead and only this login answers 503 (a new code does it again).
        # KOVA: 세대 먼저 → 지우기 → 새 세션, 어디서 실패해도 옛 것은 이미 무효.
        authorized = await asyncio.to_thread(sessions.generation.bump)
        # KOVA fix2 [인증 고침 A1]: the KovaLink read tokens go with the owners (a code made before is refused by its generation)
        readers = getattr(request.app[ACCESS_KEY], "readers", None)
        for registered in (registry, readers):
          if registered is not None:
            await asyncio.to_thread(registered.clear)
        secret = await asyncio.to_thread(sessions.create, label, replace_all=True, expected_generation=authorized)
      else:
        secret = await asyncio.to_thread(sessions.create, label, expected_generation=authorized)
    except GenerationChanged:
      return error(410, "owner_pairing_expired", "a recovery came in between: show a new code on the comma")
    except (OSError, ValueError):
      return error(503, "owner_pairing_unavailable", "the comma could not save the registration")
    return login(answer({"loggedIn": True, "mode": mode}), secret)

  def describe(request: web.Request) -> dict:
    allowed = None
    if pairing is not None and pairing.available:
      try:
        allowed = bool(pairing.allowed())
      except Exception:
        allowed = False
    return {"pairing": {"available": pairing is not None and pairing.available, "allowed": allowed}}

  def attach(app: web.Application):
    app.router.add_post("/api/pair/start", start)
    app.router.add_post("/api/pair/confirm", confirm)
    return "owner", describe
  return attach
