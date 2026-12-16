"""kovaweb base (kova_kovaweb_1216): its own listener, session, same origin and CSRF; a KovaLink token never works here.

Every check is made through a real TLS listener on 127.0.0.1 (the comma's Wi-Fi address in the test, as test_gateway_owner.py).
KOVA: 웹 권한 — 세션 없음·다른 출처·CSRF 없음·링크 bearer 는 웹 쓰기 거절, 링크 API 의 Origin 거절은 그대로.
"""
import asyncio
import ipaddress
import os
import socket
import stat
from contextlib import suppress

import pytest
from aiohttp import ClientError, ClientSession, ClientTimeout, TCPConnector, web

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, answer, create_web_app
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSION_SECONDS, SESSIONS_FILE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend


class Clock:
  def __init__(self):
    self.now = 1_800_000_000.0

  def __call__(self):
    return self.now


def _access(tmp_path, monkeypatch):
  loaded = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access, context = loaded
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  return access, context


def _probe(app):
  async def read(request):
    return answer({"read": True})

  async def change(request):
    return answer({"changed": True})
  app.router.add_get("/api/probe", read)
  app.router.add_post("/api/probe", change)
  return "probe", None


async def _serve(app, context):
  runner = web.AppRunner(app)
  await runner.setup()
  await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
  return runner, runner.addresses[0][1]


def _run(coro):
  asyncio.run(coro)


def test_page_and_session_state_before_login(tmp_path, monkeypatch):
  access, context = _access(tmp_path, monkeypatch)
  sessions = WebSessions(tmp_path / "identity" / SESSIONS_FILE)

  async def check():
    runner, port = await _serve(create_web_app(access, sessions, parts=[_probe]), context)
    try:
      async with ClientSession(f"https://127.0.0.1:{port}", connector=TCPConnector(ssl=False)) as client:
        async with client.get("/") as r:
          assert r.status == 200
          assert r.headers["Content-Type"].startswith("text/html")
          assert "script-src 'self'" in r.headers["Content-Security-Policy"]
          assert r.headers["X-Frame-Options"] == "DENY"
          assert "kovaweb" in await r.text()
        for name in ("kovaweb.css", "kovaweb.js", "kova_design_tokens.json"):
          async with client.get(f"/static/{name}") as r:
            assert r.status == 200
        async with client.get("/static/app.py") as r:
          assert r.status == 404
        async with client.get("/api/session") as r:
          body = await r.json()
          assert body["loggedIn"] is False and "csrf" not in body and body["parts"] == ["probe"]
        async with client.get("/api/probe") as r:
          assert r.status == 401 and (await r.json())["error"]["code"] == "login_required"
    finally:
      await runner.cleanup()
  _run(check())


def test_changes_need_same_origin_session_and_csrf(tmp_path, monkeypatch):
  access, context = _access(tmp_path, monkeypatch)
  clock = Clock()
  sessions = WebSessions(tmp_path / "identity" / SESSIONS_FILE, clock=clock)

  async def check():
    runner, port = await _serve(create_web_app(access, sessions, parts=[_probe]), context)
    origin = f"https://127.0.0.1:{port}"
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async def post(headers=None, body=None, **kw):
          async with client.post("/api/probe", json={} if body is None else body, headers=headers or {}, **kw) as r:
            return r.status, (await r.json())["error"]["code"] if r.status >= 400 else None
        # no session
        assert await post({"Origin": origin}) == (401, "login_required")
        secret = sessions.create("test")
        cookie = {"Cookie": f"{COOKIE}={secret}"}
        good = {**cookie, "Origin": origin, CSRF_HEADER: csrf_token(secret)}
        # another site, no Origin, a cross-site fetch, a form post
        assert await post({**good, "Origin": "https://evil.test"}) == (403, "same_origin_required")
        assert await post({k: v for k, v in good.items() if k != "Origin"}) == (403, "same_origin_required")
        assert await post({**good, "Sec-Fetch-Site": "cross-site"}) == (403, "same_origin_required")
        async with client.post("/api/probe", data="a=1", headers={**good, "Content-Type": "application/x-www-form-urlencoded"}) as r:
          assert r.status == 415
        # no or a wrong CSRF token
        assert await post({**cookie, "Origin": origin}) == (403, "csrf_required")
        assert await post({**good, CSRF_HEADER: csrf_token("ab" * 32)}) == (403, "csrf_required")
        # a KovaLink bearer token: never, also with the right session and CSRF
        assert await post({**good, "Authorization": "Bearer " + "cd" * 32}) == (403, "link_token_not_accepted")
        async with client.get("/api/probe", headers={**cookie, "Authorization": "Bearer " + "cd" * 32}) as r:
          assert r.status == 403
        # all right
        assert await post(good) == (200, None)
        async with client.get("/api/session", headers=cookie) as r:
          body = await r.json()
          assert body["loggedIn"] is True and body["csrf"] == csrf_token(secret)
        # expiry
        clock.now += SESSION_SECONDS + 1
        assert await post(good) == (401, "login_required")
    finally:
      await runner.cleanup()
  _run(check())


def test_same_wifi_host_and_tls_only(tmp_path, monkeypatch):
  access, context = _access(tmp_path, monkeypatch)
  sessions = WebSessions(tmp_path / "identity" / SESSIONS_FILE)

  async def check():
    app = create_web_app(access, sessions, parts=[_probe])
    runner, port = await _serve(app, context)
    plain = web.AppRunner(create_web_app(access, sessions, parts=[_probe]))
    await plain.setup()
    await web.TCPSite(plain, "127.0.0.1", 0).start()
    try:
      async with ClientSession(connector=TCPConnector(ssl=False)) as client:
        async with client.get(f"https://127.0.0.1:{port}/api/session", headers={"Host": "comma.example"}) as r:
          assert r.status == 403 and (await r.json())["error"]["code"] == "host_mismatch"
        async with client.get(f"http://127.0.0.1:{plain.addresses[0][1]}/api/session") as r:
          assert r.status == 403 and (await r.json())["error"]["code"] == "tls_required"
        monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("10.0.0.0/8"),))
        async with client.get(f"https://127.0.0.1:{port}/api/session") as r:
          assert r.status == 403 and (await r.json())["error"]["code"] == "same_wifi_required"
        access.address = None  # Wi-Fi gone
        async with client.get(f"https://127.0.0.1:{port}/api/session") as r:
          assert r.status == 403
    finally:
      await runner.cleanup()
      await plain.cleanup()
  _run(check())


def test_login_cookie_logout_and_the_session_file(tmp_path, monkeypatch):
  access, context = _access(tmp_path, monkeypatch)
  path = tmp_path / "identity" / SESSIONS_FILE
  sessions = WebSessions(path)

  def login_part(app):
    from openpilot.kovapilot.gateway.kovaweb.app import login, public

    @public
    async def enter(request):
      return login(answer({"ok": True}), sessions.create("phone"))
    app.router.add_post("/api/test-login", enter)
    return "test", None

  async def check():
    runner, port = await _serve(create_web_app(access, sessions, parts=[_probe, login_part]), context)
    origin = f"https://127.0.0.1:{port}"
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async with client.post("/api/test-login", json={}, headers={"Origin": origin}) as r:
          assert r.status == 200
          raw = r.headers["Set-Cookie"]
          for part in ("HttpOnly", "SameSite=Strict", "Secure", f"Max-Age={SESSION_SECONDS}", "Path=/"):
            assert part in raw, part
          secret = r.cookies[COOKIE].value
        cookie = {"Cookie": f"{COOKIE}={secret}"}
        good = {**cookie, "Origin": origin, CSRF_HEADER: csrf_token(secret)}
        async with client.get("/api/probe", headers=cookie) as r:
          assert r.status == 200
        async with client.post("/api/logout", json={}, headers=good) as r:
          assert r.status == 200
          assert r.cookies[COOKIE].value == ""
        async with client.get("/api/probe", headers=cookie) as r:
          assert r.status == 401
    finally:
      await runner.cleanup()
  _run(check())
  mode = stat.S_IMODE(os.stat(path).st_mode)
  assert mode & 0o077 == 0
  assert secrets_not_in(path, sessions)


def secrets_not_in(path, sessions) -> bool:
  secret = sessions.create("x")
  return secret not in path.read_text(encoding="ascii")


def test_link_api_still_refuses_every_origin(tmp_path, monkeypatch):
  """The KovaLink API middleware (gateway/app.py local_client) stays as it was: a browser request with an Origin is refused."""
  access, context = _access(tmp_path, monkeypatch)

  async def check():
    runner, port = await _serve(create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access), context)
    try:
      async with ClientSession(f"https://127.0.0.1:{port}", connector=TCPConnector(ssl=False)) as client:
        async with client.get("/v1/health") as r:
          assert r.status == 200
        async with client.get("/v1/health", headers={"Origin": f"https://127.0.0.1:{port}"}) as r:
          assert r.status == 403 and (await r.json())["error"]["code"] == "wifi_client_required"
    finally:
      await runner.cleanup()
  _run(check())


def test_unreadable_session_record_authorizes_nobody(tmp_path):
  path = tmp_path / SESSIONS_FILE
  sessions = WebSessions(path)
  secret = sessions.create("a")
  assert sessions.lookup(secret)
  os.chmod(path, 0o644)
  assert sessions.lookup(secret) is None
  os.chmod(path, 0o600)
  assert sessions.lookup(secret)
  assert sessions.lookup("zz") is None and sessions.lookup(None) is None
  for _ in range(20):
    sessions.create("many")
  assert sessions.count() <= 8


def _free_port() -> int:
  with socket.socket() as probe:
    probe.bind(("127.0.0.1", 0))
    return probe.getsockname()[1]


def test_serve_lan_puts_kovaweb_on_the_wifi_address_only(tmp_path, monkeypatch):
  """gateway/lan.serve_lan: kovaweb listens on the Wi-Fi address (here 127.0.0.2 on lo) next to KovaLink, never on loopback."""
  access, context = _access(tmp_path, monkeypatch)
  access.address = None
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
  monkeypatch.setattr(lan, "WIFI_INTERFACE", "lo")
  address = ipaddress.IPv4Interface("127.0.0.2/8")
  monkeypatch.setattr(lan, "wifi_address", lambda: address)
  port, web_port = _free_port(), _free_port()

  async def run():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access)
    task = asyncio.create_task(lan.serve_lan(app, port, context, lambda: pytest.fail("bind failed"),
                                             web_app=create_web_app(access, WebSessions(None)), web_port=web_port))
    try:
      async with asyncio.timeout(5):
        while access.address != address:
          if task.done():
            task.result()
          await asyncio.sleep(0.05)
      async with ClientSession(connector=TCPConnector(ssl=False), timeout=ClientTimeout(total=3)) as client:
        async with client.get(f"https://127.0.0.2:{web_port}/api/session") as r:
          assert r.status == 200 and (await r.json())["loggedIn"] is False
        async with client.get(f"https://127.0.0.2:{port}/v1/health") as r:
          assert r.status == 200
        with pytest.raises(ClientError):
          await client.get(f"https://127.0.0.1:{web_port}/api/session")
        with pytest.raises(ClientError):
          await client.get(f"http://127.0.0.1:{web_port}/api/session")
    finally:
      task.cancel()
      with suppress(asyncio.CancelledError):
        await task
  asyncio.run(run())
