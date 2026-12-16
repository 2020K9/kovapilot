"""KOVA kova_modelsel_impl_1202: the six model routes of the KovaLink Gateway (gateway/models_api.py).

janpoo6427 2026-12-02 18:41, API_DRAFT 판3: GET /v1/models, GET /v1/models/jobs/{jobId}, POST request/cancel/retry/
unschedule; writes only by the owner (or the loopback); errors {"error": {"code", "message", "retryable"}}.
KOVA: 게이트웨이 길 6개 시험(주인 아님 403, 오류 모양)."""
import asyncio
import ipaddress

from aiohttp import ClientSession, TCPConnector, web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import LINK_READ_ONLY_MESSAGE, create_app
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend
from openpilot.kovapilot.tests.test_model_download import SHA, FakeServer
from openpilot.kovapilot.tests.test_model_service import TEST_ID, Rig, _seen_egpu

# KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 글 1582694898291703839 'kovaweb A'): the four model writes of the
# link (request/cancel/retry/unschedule) are refused for every client before anything of them runs (0c2388259 [전달 ②]); the
# reads answer as before. No job is made, so the job id the old answers named does not exist: what the device answers (no job)
# is used as it comes. Picking a model moved to kovaweb (test_kovaweb_models_1216::test_models_from_the_page).
# KOVA: 링크 모델 쓰기 넷 403 link_read_only · 작업 0·revision 그대로 · 고르기는 kovaweb.
REFUSED = {"error": {"code": "link_read_only", "message": LINK_READ_ONLY_MESSAGE}}


def _rig(tmp_path):
  server = FakeServer()
  rig = Rig(tmp_path, server.url)
  svc = rig.service()
  _seen_egpu(rig, svc)
  return server, rig, svc


def test_loopback_routes(tmp_path):
  server, rig, svc = _rig(tmp_path)

  async def check():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, models=svc)
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/models")
      assert response.status == 200 and response.headers["Cache-Control"] == "no-store"
      doc = await response.json()
      assert {"schemaVersion", "revision", "clock", "updatedAt", "catalog", "device", "hardware", "current", "next",
              "previous", "apply", "job", "storage", "actions", "models"} == set(doc)
      body = {"requestId": "g-1", "modelId": TEST_ID, "sha256": SHA, "expectedRevision": doc["revision"], "schedule": True}
      response = await client.post("/v1/models/request", json=body)
      assert response.status == 403
      job = (await response.json()).get("job") or {"jobId": None}  # refused: no job (its id is none)
      again = await client.post("/v1/models/request", json=body)
      assert again.status == 403 and (await again.json()) == REFUSED and job["jobId"] is None
      response = await client.get(f"/v1/models/jobs/{job['jobId']}")
      assert response.status == 404 and (await response.json())["error"]["code"] == "unknown_job"
      response = await client.get("/v1/models/jobs/nope")
      assert response.status == 404 and (await response.json())["error"]["code"] == "unknown_job"
      response = await client.post("/v1/models/cancel", data=b"{nope", headers={"Content-Type": "application/json"})
      assert response.status == 403
      assert await response.json() == REFUSED
      rev = (await (await client.get("/v1/models")).json())["revision"]
      response = await client.post("/v1/models/cancel", json={"requestId": "g-2", "jobId": job["jobId"], "expectedRevision": rev})
      assert response.status == 403 and (await response.json()) == REFUSED
      response = await client.post("/v1/models/retry", json={"requestId": "g-3", "jobId": job["jobId"], "expectedRevision": 0})
      assert response.status == 403 and (await response.json())["error"]["code"] == "link_read_only"
      after = await (await client.get("/v1/models")).json()
      rev = after["revision"]
      response = await client.post("/v1/models/unschedule", json={"requestId": "g-4", "expectedRevision": rev})
      assert response.status == 403 and (await response.json())["error"]["code"] == "link_read_only"
      # nothing moved on the device: no job, the same revision as before the first request
      assert (after["job"], rev) == (None, doc["revision"])
  try:
    asyncio.run(check())
  finally:
    server.close()


def test_without_the_service_routes_are_absent_and_a_failing_service_is_503(tmp_path):
  server, rig, svc = _rig(tmp_path)

  async def check():
    async with TestClient(TestServer(create_app(KovaParamsStore(MemoryBackend()), lambda: True))) as client:
      assert (await client.get("/v1/models")).status == 404
    def broken(*a, **k):
      raise OSError("disk")
    svc.document = broken
    svc.write = broken
    async with TestClient(TestServer(create_app(KovaParamsStore(MemoryBackend()), lambda: True, models=svc))) as client:
      response = await client.get("/v1/models")
      assert response.status == 503 and (await response.json())["error"] == {
        "code": "models_unavailable", "message": (await response.json())["error"]["message"], "retryable": True}
      response = await client.post("/v1/models/unschedule", json={"requestId": "x", "expectedRevision": 0})
      # KOVA kova_kovaweb_1216_move: refused before the (broken) service is asked - it writes nothing either way
      assert response.status == 403 and (await response.json()) == REFUSED
  try:
    asyncio.run(check())
  finally:
    server.close()


def test_wifi_reader_who_is_not_the_owner_cannot_write(tmp_path, monkeypatch):
  server, rig, svc = _rig(tmp_path)
  directory = prepare_tls_identity(tmp_path / "identity")
  access, context = lan.load_lan_config(directory, require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))

  async def check():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access, models=svc)
    runner = web.AppRunner(app)
    await runner.setup()
    try:
      await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
      base = f"https://127.0.0.1:{runner.addresses[0][1]}"
      async with ClientSession(base, connector=TCPConnector(ssl=False)) as client:
        async with client.get("/v1/models") as response:
          assert response.status == 200
          doc = await response.json()
          assert doc["actions"]["cancel"] == {"allowed": False, "reason": "not_authorized"}
          # checker 12/02 19:58: nothing offered per model either (the owner sees this model allowed)
          model = next(m for m in doc["models"] if m["modelId"] == TEST_ID)
          assert model["request"] == {"allowed": False, "reason": "not_authorized", "meteredConsentAllowed": False}
          assert model["selectable"] is False and model["unselectableReasons"] == ["not_authorized"]
          assert all(m["request"]["allowed"] is False for m in doc["models"])
        body = {"requestId": "w-1", "modelId": TEST_ID, "sha256": SHA, "expectedRevision": doc["revision"], "schedule": True}
        async with client.post("/v1/models/request", json=body) as response:
          assert response.status == 403
          # KOVA kova_kovaweb_1216_move: owner or not, the link writes no model (link_read_only)
          assert (await response.json())["error"]["code"] == "link_read_only"
    finally:
      await runner.cleanup()
  try:
    asyncio.run(check())
    assert svc.document(True)["job"] is None  # nothing happened, nothing stored
    owner = next(m for m in svc.document(True)["models"] if m["modelId"] == TEST_ID)
    assert owner["request"]["allowed"] is True
    assert svc.write("/v1/models/request", {"requestId": "w-1", "modelId": TEST_ID, "sha256": SHA, "schedule": True,
                                            "expectedRevision": svc.document(True)["revision"]}, True)[0] == 202
  finally:
    server.close()
