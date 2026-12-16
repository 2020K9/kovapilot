"""kovaweb restart (kova_kovaweb_1216): the comma's own Reboot, from the page after it asked to confirm.

The rule stays as it is (device_restart.restart_allowed: any time, offroad or on, janpoo6427 2026-11-27 - while driving it ends
steering and longitudinal control at once; the page asks first). Only this route restarts; no setting save or Git preparation
calls it.
KOVA: 웹 재시작 버튼(확인 물음), 11/27 규칙 그대로, 다른 길은 재시작 안 부름.
"""
from __future__ import annotations

import asyncio

from aiohttp import web

from openpilot.kovapilot.gateway.device_restart import RestartBlocked
from openpilot.kovapilot.gateway.kovaweb.app import answer, error, read_json


def device_part(restart=None):

  async def device_restart(request: web.Request) -> web.Response:
    body = await read_json(request)
    if body != {"confirm": True}:
      return error(400, "confirm_required", "confirm the restart on the page")
    if restart is None:
      return error(503, "restart_unavailable", "device restart is unavailable")
    try:
      await asyncio.to_thread(restart.restart, True)
    except RestartBlocked:
      return error(403, "restart_blocked", "this device cannot restart from here")
    except OSError:
      return error(503, "restart_unavailable", "device restart could not be requested")
    return answer({"restarting": True}, status=202)

  def attach(app: web.Application):
    app.router.add_post("/api/device/restart", device_restart)
    return "device", None
  return attach
