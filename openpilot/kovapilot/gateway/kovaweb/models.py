"""kovaweb driving model choice (kova_kovaweb_1216): the eGPU model list and its four writes, as KovaLink had them (models_api.py,
kova_modelsel_impl_1202), from the page after login. KovaLink reads the list only now (gateway/app.py LINK_WRITES).

The model service keeps its own rules (download offroad, the choice judged at the next ignition - its 'appliesAt'); nothing
here restarts. KOVA: 모델 고르기도 웹에서(서비스 규칙 그대로), 링크는 목록 읽기만.
"""
from __future__ import annotations

import asyncio

from aiohttp import web

from openpilot.kovapilot.gateway.kovaweb.app import answer, error, read_json

NAMES = ("request", "cancel", "retry", "unschedule")


def models_part(service=None):

  async def get_models(request: web.Request) -> web.Response:
    if service is None:
      return error(503, "models_unavailable", "models are unavailable")
    try:
      return answer(await asyncio.to_thread(service.document, True))
    except Exception:
      return error(503, "models_unavailable", "models are unavailable")

  async def post_models(request: web.Request) -> web.Response:
    body = await read_json(request)
    if service is None:
      return error(503, "models_unavailable", "models are unavailable")
    try:
      status, result = await asyncio.to_thread(service.write, f"/v1/models/{request.match_info['name']}", body, True)
    except Exception:
      return error(503, "models_unavailable", "models are unavailable")
    return answer(result, status=status)

  def attach(app: web.Application):
    app.router.add_get("/api/models", get_models)
    app.router.add_post(r"/api/models/{name:request|cancel|retry|unschedule}", post_models)
    return "models", None
  return attach
