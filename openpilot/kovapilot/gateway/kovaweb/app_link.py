"""kovaweb '앱 연결' (kova_kovaweb_1216_fix2 [인증 고침 A1], D10 A — 장푸님 12/16 18:46:35): the logged-in page makes the one-time code
a KovaLink on the comma's Wi-Fi trades for a read-only token (gateway/app_link.py), and ends every app connection.

The code is in this answer only (no-store) and on this page only; the token itself never comes here - the comma gives it to the
app. Every route needs the login and, for a change, the same origin and CSRF (kovaweb/app.py web_guard).
KOVA: 웹 '앱 연결' = 일회용 코드 만들기(이 화면에만) · 연결된 앱 수 · 모두 지우기 — 토큰은 웹으로 안 옴.
"""
from __future__ import annotations

import asyncio

from aiohttp import web

from openpilot.kovapilot.gateway.app_link import AppLinkBusy, AppLinkUnavailable
from openpilot.kovapilot.gateway.kovaweb.app import answer, error, read_json


def app_link_part(link=None):
  def state() -> dict:
    available = link is not None and link.available
    return {"available": available, "connected": link.connected() if available else 0,
            "expiresIn": link.seconds_left() if available else None}

  def unavailable() -> web.Response:
    return error(404, "app_link_unavailable", "this comma gives no app connection (automatic Wi-Fi access only)")

  async def get_state(request: web.Request) -> web.Response:
    return answer(await asyncio.to_thread(state))

  async def start(request: web.Request) -> web.Response:
    await read_json(request)
    if link is None or not link.available:
      return unavailable()
    try:
      code, seconds = await asyncio.to_thread(link.start)
    except AppLinkUnavailable:
      return unavailable()
    except AppLinkBusy:
      return error(429, "app_link_busy", "a code was just made")
    except (OSError, ValueError):
      return error(503, "app_link_unavailable", "the comma could not make a code")
    return answer({**await asyncio.to_thread(state), "code": code, "expiresIn": seconds})

  async def clear(request: web.Request) -> web.Response:
    await read_json(request)
    if link is None or not link.available:
      return unavailable()
    try:
      await asyncio.to_thread(link.clear)
    except (OSError, ValueError):
      return error(503, "app_link_unavailable", "the comma could not end the app connections")
    return answer(await asyncio.to_thread(state))

  def attach(app: web.Application):
    app.router.add_get("/api/app-link", get_state)
    app.router.add_post("/api/app-link/start", start)
    app.router.add_post("/api/app-link/clear", clear)
    return "appLink", None
  return attach
