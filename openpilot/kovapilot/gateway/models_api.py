"""KovaLink Gateway routes of the model selection (API_DRAFT 판3 1장): GET /v1/models, GET /v1/models/jobs/{jobId},
POST /v1/models/request, cancel, retry, unschedule.

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41). Reading is open like /v1/vehicle-info; writing needs the
owner token over Wi-Fi or the loopback (the same rule as the Git and restart routes). Errors keep the Gateway shape
{"error": {"code", "message"}} plus "retryable".
KOVA: 모델 고르기 길 6개. 읽기는 vehicle-info와 같고, 쓰기는 주인(또는 기기 안)만.
"""
from __future__ import annotations

import asyncio
import threading

from aiohttp import web

from openpilot.kovapilot.models.model_service import FrameCounter, ModelService, error_body

MODELS_KEY = web.AppKey("models", ModelService)


def _authorized(request: web.Request) -> bool:
  # KOVA kova_kovaweb_1216 [전달 ②]: KovaLink reads only; the model choice is made on kovaweb (its writes are refused by
  # app.link_read_only before they get here). KOVA: 링크는 읽기만.
  return False


def _service(request: web.Request) -> ModelService | None:
  return request.app.get(MODELS_KEY)


def _unavailable() -> web.Response:
  return web.json_response(error_body("models_unavailable"), status=503)


async def get_models(request: web.Request) -> web.Response:
  service = _service(request)
  if service is None:
    return _unavailable()
  try:
    body = await asyncio.to_thread(service.document, _authorized(request))
  except Exception:
    return _unavailable()
  return web.json_response(body, headers={"Cache-Control": "no-store"})


async def get_job(request: web.Request) -> web.Response:
  service = _service(request)
  if service is None:
    return _unavailable()
  try:
    job = await asyncio.to_thread(service.job, request.match_info["job_id"])
  except Exception:
    return _unavailable()
  if job is None:
    return web.json_response(error_body("unknown_job"), status=404)
  return web.json_response({"job": job}, headers={"Cache-Control": "no-store"})


async def post_models(request: web.Request) -> web.Response:
  service = _service(request)
  if service is None:
    return _unavailable()
  try:
    body = await request.json()
  except (ValueError, TypeError):
    return web.json_response(error_body("invalid_request"), status=400)
  try:
    status, answer = await asyncio.to_thread(service.write, request.path, body, _authorized(request))
  except Exception:
    # not stored: the same requestId may be sent again
    return _unavailable()
  return web.json_response(answer, status=status, headers={"Cache-Control": "no-store"})


def attach(app: web.Application, service: ModelService) -> None:
  app[MODELS_KEY] = service
  app.router.add_get("/v1/models", get_models)
  app.router.add_get("/v1/models/jobs/{job_id}", get_job)
  for name in ("request", "cancel", "retry", "unschedule"):
    app.router.add_post(f"/v1/models/{name}", post_models)


class ModelV2Feed:
  """Every modelV2 into the FrameCounter (the first-drive check counts each frame), and deviceState for the network."""

  def __init__(self, counter: FrameCounter):
    self.counter = counter
    self._device: dict | None = None
    self._lock = threading.Lock()
    self._stop = threading.Event()

  def device_state(self) -> dict | None:
    with self._lock:
      return None if self._device is None else dict(self._device)

  def start(self) -> None:
    threading.Thread(target=self._run, name="kova-models-modelv2", daemon=True).start()

  def stop(self) -> None:
    self._stop.set()

  def _run(self) -> None:
    import openpilot.cereal.messaging as messaging
    model = messaging.sub_sock("modelV2", conflate=False)
    device = messaging.sub_sock("deviceState", conflate=True)
    while not self._stop.is_set():
      try:
        for msg in messaging.drain_sock(model):
          mv = msg.modelV2
          self.counter.add(msg.logMonoTime, mv.big, mv.frameId, mv.modelExecutionTime)
        for msg in messaging.drain_sock(device):
          ds = msg.deviceState
          with self._lock:
            self._device = {"networkType": str(ds.networkType), "networkMetered": bool(ds.networkMetered),
                            "chestnutPresent": bool(ds.chestnutPresent)}
      except Exception:
        pass
      self._stop.wait(0.2)
