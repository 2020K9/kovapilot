"""kovaweb model choice (kova_kovaweb_1216): the page reads the list as the owner and makes the four writes; KovaLink reads only.
KOVA: 모델 고르기 웹 길 — 주인으로 읽고 쓰기 넷, 링크는 읽기만(test_link_read_only_1216).
"""
import asyncio
import ipaddress

from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.models import NAMES, models_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity


class Service:
  def __init__(self):
    self.writes = []

  def document(self, authorized):
    return {"authorized": authorized, "revision": 3, "models": []}

  def write(self, path, body, authorized):
    self.writes.append((path, body, authorized))
    return 200, {"ok": True}


def test_models_from_the_page(tmp_path, monkeypatch):
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  service = Service()
  app = create_web_app(access, sessions, parts=[models_part(service)])

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    headers = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async with client.get("/api/models", headers=headers) as r:
          assert (await r.json())["authorized"] is True
        for name in NAMES:
          async with client.post(f"/api/models/{name}", headers=headers, json={"requestId": name, "expectedRevision": 3}) as r:
            assert r.status == 200
        async with client.post("/api/models/delete", headers=headers, json={}) as r:
          assert r.status == 404
        async with client.get("/api/models", headers={"Origin": origin}) as r:
          assert r.status == 401
    finally:
      await runner.cleanup()
  asyncio.run(check())
  assert [(p, a) for p, _, a in service.writes] == [(f"/v1/models/{n}", True) for n in NAMES]
