"""kovaweb's one port for https and plain http (kova_kovaweb_1216_webfix W1 — janpoo 12/17 01:01 'http로 접속하게 하거나 https 로
리다이렉트' · 01:05 '포트 넣어'): http://<IP>:8085/ answers one 308 to https://<the same IP>:8085/ and nothing else; TLS on the same
port is kovaweb as it was (the same app, guard and certificate, the real peer and local address).

Every check goes through a real listener on lo (the Wi-Fi address is 127.0.0.2 here, as test_kovaweb_auth_1216 does) and raw
sockets for the plain side, so the exact bytes are seen.
KOVA: 평문 = 고정 308 하나(Host·경로·쿼리 반사 0, 처리기·세션·쿠키 0) · 같은 포트 TLS = 지금 kovaweb 그대로 · 느린·쓰레기 연결은 한도 안에 닫힘.
"""
import asyncio
import importlib
import inspect
import ipaddress
import json
import socket
import ssl
from contextlib import suppress

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.kovaweb import listener
from openpilot.kovapilot.gateway.kovaweb.app import ACCESS_KEY, CSRF_HEADER, answer, create_web_app
from openpilot.kovapilot.gateway.kovaweb.listener import SplitSite
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSIONS_FILE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend

REAL_TCP_SITE = web.TCPSite


class FakePairing:
  """A pairing that only notes who asked: the plain side must never reach it."""
  available = True

  def __init__(self):
    self.calls = []

  def __getattr__(self, name):
    def call(*args, **kwargs):
      self.calls.append(name)
      return 120
    return call


def _identity(tmp_path):
  return lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)


def _recording(app, seen):
  @web.middleware
  async def record(request, handler):
    local = request.transport.get_extra_info("sockname") if request.transport else None
    seen.append((request.method, request.path, request.remote, tuple(local[:2]) if local else None, request.secure))
    return await handler(request)
  app.middlewares.insert(0, record)
  return app


def _probe(calls):
  def attach(app):
    async def save(request):
      calls.append("settings/save")
      return answer({"saved": True})
    app.router.add_post("/api/settings/save", save)
    return "probe", None
  return attach


def _free_port(host="127.0.0.1") -> int:
  with socket.socket() as probe:
    probe.bind((host, 0))
    return probe.getsockname()[1]


async def _raw(host, port, data: bytes, *, source=None, limit=5.0):
  """Send [data] on a plain connection and read to the end: (bytes, seconds, reset)."""
  loop = asyncio.get_running_loop()
  reader, writer = await asyncio.open_connection(host, port, local_addr=(source, 0) if source else None)
  start = loop.time()
  got, reset = b"", False
  try:
    if data:
      writer.write(data)
      await writer.drain()
    async with asyncio.timeout(limit):
      got = await reader.read()
  except ConnectionResetError:
    reset = True
  finally:
    writer.close()
    with suppress(Exception):
      await writer.wait_closed()
  return got, loop.time() - start, reset


def _parse(raw: bytes):
  head, _, body = raw.partition(b"\r\n\r\n")
  lines = head.decode("ascii").split("\r\n")
  headers = [tuple(part.strip() for part in line.split(":", 1)) for line in lines[1:]]
  return lines[0], headers, body


def _expect_redirect(raw: bytes, location: str):
  status, headers, body = _parse(raw)
  assert status == "HTTP/1.1 308 Permanent Redirect", raw
  assert headers == [("Location", location), ("Cache-Control", "no-store"), ("Connection", "close"),
                     ("Content-Length", "0")], headers
  assert body == b""
  assert not any(name.lower() == "set-cookie" for name, _ in headers)


def _request(method, path, host, extra=b"", body=b""):
  head = f"{method} {path} HTTP/1.1\r\nHost: {host}\r\n".encode("ascii") + extra
  if body:
    head += f"Content-Type: application/json\r\nContent-Length: {len(body)}\r\n".encode("ascii")
  return head + b"\r\n" + body


def test_plain_http_on_the_kovaweb_port_gets_one_fixed_redirect_and_nothing_else(tmp_path, monkeypatch):
  """serve_lan as the gateway runs it: GET/HEAD/POST on / · /api/session · /api/pair/confirm · /api/settings/save, a foreign
  Host, a path with a query, an absolute URL and a session cookie all get the same 308 to https://<bound IP>:<port>/ and the
  connection closes; no request reaches the app, no session is read or written, no cookie set. TLS on the same port is the page."""
  access, context = _identity(tmp_path)
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
  monkeypatch.setattr(lan, "WIFI_INTERFACE", "lo")
  address = ipaddress.IPv4Interface("127.0.0.2/8")
  monkeypatch.setattr(lan, "wifi_address", lambda: address)
  port, web_port = _free_port(), _free_port("127.0.0.2")
  path = tmp_path / "identity" / SESSIONS_FILE
  sessions = WebSessions(path)
  secret = sessions.create("phone")
  record = path.read_bytes()
  pairing, calls, seen = FakePairing(), [], []
  web_app = _recording(create_web_app(access, sessions, parts=[owner_part(pairing), _probe(calls)]), seen)
  location = f"https://127.0.0.2:{web_port}/"
  host = f"127.0.0.2:{web_port}"
  confirm = json.dumps({"code": "123456", "mode": "recover"}).encode()
  cases = [
    _request("GET", "/", host),
    _request("HEAD", "/", host),
    _request("GET", "/api/session", host),
    _request("GET", "/api/session", host, extra=f"Cookie: {COOKIE}={secret}\r\n".encode()),
    _request("POST", "/api/pair/confirm", host, extra=f"Origin: http://{host}\r\n".encode(), body=confirm),
    _request("POST", "/api/settings/save", host,
             extra=f"Cookie: {COOKIE}={secret}\r\n{CSRF_HEADER}: {csrf_token(secret)}\r\n".encode(), body=b'{"key":"x"}'),
    _request("GET", "/?next=https://evil.example/&x=1", "evil.example"),
    _request("GET", "http://evil.example/steal?y=2", "evil.example:8085"),
    _request("OPTIONS", "*", host),
  ]

  async def run():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access)
    task = asyncio.create_task(lan.serve_lan(app, port, context, lambda: pytest.fail("bind failed"), web_app=web_app,
                                             web_port=web_port))
    try:
      async with asyncio.timeout(5):
        while access.address != address or not _listening("127.0.0.2", web_port):
          if task.done():
            task.result()
          await asyncio.sleep(0.05)
      for request in cases:
        raw, _, reset = await _raw("127.0.0.2", web_port, request)
        assert not reset
        _expect_redirect(raw, location)
      assert seen == [] and calls == [] and pairing.calls == []
      assert path.read_bytes() == record
      async with ClientSession(connector=TCPConnector(ssl=False)) as client:
        async with client.get(f"https://127.0.0.2:{web_port}/api/session") as r:
          assert r.status == 200 and (await r.json())["loggedIn"] is False
        async with client.get(f"https://127.0.0.2:{web_port}/api/session", headers={"Cookie": f"{COOKIE}={secret}"}) as r:
          assert r.status == 200 and (await r.json())["loggedIn"] is True
        async with client.get(f"https://127.0.0.2:{port}/v1/health") as r:
          assert r.status == 200
      assert [s[:2] for s in seen] == [("GET", "/api/session")] * 2 and all(s[3] == ("127.0.0.2", web_port) and s[4] for s in seen)
    finally:
      task.cancel()
      with suppress(asyncio.CancelledError):
        await task
  asyncio.run(run())


def _listening(host, port) -> bool:
  with socket.socket() as probe:
    probe.settimeout(1)
    return probe.connect_ex((host, port)) == 0


async def _until(check, seconds=3.0):
  """Wait for something the server side counts when its task ends."""
  async with asyncio.timeout(seconds):
    while True:
      if check():
        return
      await asyncio.sleep(0.01)


async def _split(app, context, access, bind="127.0.0.2", **limits):
  runner = web.AppRunner(app)
  await runner.setup()
  sock = socket.socket()
  sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  sock.bind((bind, 0))
  site = SplitSite(runner, sock, context, target=lambda conn: lan.wifi_redirect_target(access, conn), **limits)
  await site.start()
  return runner, site, sock.getsockname()[1]


def test_tls_on_the_one_port_keeps_the_real_peer_and_the_guard(tmp_path, monkeypatch):
  """No proxy in between: request.remote is the phone's own address and sockname the bound one, so a peer of another network
  gets same_wifi_required over TLS (and nothing at all on plain http), a foreign Host host_mismatch, a change without a
  session login_required and with the session and CSRF the probe."""
  access, context = _identity(tmp_path)
  access.address = ipaddress.IPv4Interface("127.0.0.2/30")  # the Wi-Fi network 127.0.0.0/30: 127.0.0.1 in, 127.0.0.5 out
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
  sessions = WebSessions(tmp_path / "identity" / SESSIONS_FILE)
  calls, seen = [], []
  app = _recording(create_web_app(access, sessions, parts=[_probe(calls)]), seen)

  async def run():
    runner, site, port = await _split(app, context, access)
    base, origin = f"https://127.0.0.2:{port}", f"https://127.0.0.2:{port}"
    try:
      async with ClientSession(connector=TCPConnector(ssl=False, local_addr=("127.0.0.1", 0))) as phone, \
                 ClientSession(connector=TCPConnector(ssl=False, local_addr=("127.0.0.5", 0))) as stranger:
        async with phone.get(base + "/api/session") as r:
          assert r.status == 200
        async with stranger.get(base + "/api/session") as r:
          assert r.status == 403 and (await r.json())["error"]["code"] == "same_wifi_required"
        async with phone.get(base + "/api/session", headers={"Host": "comma.example"}) as r:
          assert r.status == 403 and (await r.json())["error"]["code"] == "host_mismatch"
        async with phone.post(base + "/api/settings/save", json={}, headers={"Origin": origin}) as r:
          assert r.status == 401 and (await r.json())["error"]["code"] == "login_required"
        secret = sessions.create("phone")
        good = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
        async with phone.post(base + "/api/settings/save", json={}, headers=good) as r:
          assert r.status == 200 and calls == ["settings/save"]
      assert [(s[2], s[3]) for s in seen[:2]] == [("127.0.0.1", ("127.0.0.2", port)), ("127.0.0.5", ("127.0.0.2", port))]
      raw, _, _ = await _raw("127.0.0.2", port, _request("GET", "/", f"127.0.0.2:{port}"), source="127.0.0.5")
      assert raw == b""
      raw, _, _ = await _raw("127.0.0.2", port, _request("GET", "/", f"127.0.0.2:{port}"), source="127.0.0.1")
      _expect_redirect(raw, f"https://127.0.0.2:{port}/")
      await _until(lambda: site.counts["redirected"] >= 1)  # counted when the connection has closed after the answer
      assert site.counts["tls"] >= 2 and site.counts["redirected"] == 1
    finally:
      await runner.cleanup()
  asyncio.run(run())


def test_slow_garbage_and_too_many_connections_close_within_the_limits_and_tls_still_gets_in(tmp_path, monkeypatch):
  """Limits made short for the test: nothing within first_byte_seconds, a head without its end within head_seconds, a head
  over HEAD_BYTES, bytes that are neither TLS nor HTTP, a request line that is not HTTP/1.x - each closed without a byte.
  More than max_pending waiting at once: the one that waited longest is closed, and a TLS guest that comes meanwhile is served."""
  access, context = _identity(tmp_path)
  access.address = ipaddress.IPv4Interface("127.0.0.2/8")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
  assert listener.FIRST_BYTE_SECONDS <= 10 and 5 <= listener.HEAD_SECONDS <= 10 and listener.HEAD_BYTES <= 8 * 1024
  assert 0 < listener.MAX_PENDING <= 64

  async def run():
    runner, site, port = await _split(create_web_app(access, WebSessions(None)), context, access, first_byte_seconds=0.6,
                                      head_seconds=0.8, max_pending=8)
    try:
      # slow and broken ones, each at once
      results = await asyncio.gather(
        _raw("127.0.0.2", port, b""),                                              # silent
        _raw("127.0.0.2", port, b"GET / HTTP/1.1\r\nHost: a\r\n"),                  # a head that never ends
        _raw("127.0.0.2", port, b"GET / HTTP/1.1\r\nX: " + b"a" * 9000),            # too long
        _raw("127.0.0.2", port, b"\x00\x01\x02\x03 binary"),                         # neither TLS nor HTTP
        _raw("127.0.0.2", port, b"GET /\r\n\r\n"),                                   # not HTTP/1.x
      )
      for (raw, seconds, _), most in zip(results, (0.6, 0.8, 0.8, 0.6, 0.8), strict=True):
        assert raw == b"" and seconds < most + 1.0, (raw, seconds)
      assert site.counts["closed"] == 5 and site.counts["evicted"] == 0 and site.counts["redirected"] == 0
    finally:
      await runner.cleanup()

  async def crowd():
    # four silent connections fill the sorting; a TLS guest still gets the page, the oldest silent one is closed for it
    runner, site, port = await _split(create_web_app(access, WebSessions(None)), context, access, first_byte_seconds=5,
                                      head_seconds=5, max_pending=4)
    try:
      loop = asyncio.get_running_loop()
      idle = [await asyncio.open_connection("127.0.0.2", port) for _ in range(4)]
      await _until(lambda: len(site._pending) >= 4)
      start = loop.time()
      async with ClientSession(connector=TCPConnector(ssl=False)) as client:
        async with client.get(f"https://127.0.0.2:{port}/api/session") as r:
          assert r.status == 200
      assert loop.time() - start < 1.0 and site.counts["evicted"] == 1 and site.counts["tls"] == 1
      oldest, _ = idle[0]
      async with asyncio.timeout(1):
        assert await oldest.read() == b""
      for _, writer in idle:
        writer.close()
    finally:
      await runner.cleanup()
  asyncio.run(run())
  asyncio.run(crowd())


def test_the_redirect_follows_the_wifi_address(tmp_path, monkeypatch):
  """The Wi-Fi address changes: kovaweb moves with it as before and the plain answer points at the new address."""
  access, context = _identity(tmp_path)
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
  monkeypatch.setattr(lan, "WIFI_INTERFACE", "lo")
  monkeypatch.setattr(lan, "WATCH_SECONDS", 0.05)
  now = {"address": ipaddress.IPv4Interface("127.0.0.2/8")}
  monkeypatch.setattr(lan, "wifi_address", lambda: now["address"])
  port, web_port = _free_port(), _free_port()

  async def run():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access)
    task = asyncio.create_task(lan.serve_lan(app, port, context, lambda: pytest.fail("bind failed"),
                                             web_app=create_web_app(access, WebSessions(None)), web_port=web_port))
    try:
      for ip in ("127.0.0.2", "127.0.0.3"):
        now["address"] = ipaddress.IPv4Interface(f"{ip}/8")
        async with asyncio.timeout(5):
          while str(access.address.ip if access.address else "") != ip or not _listening(ip, web_port):
            if task.done():
              task.result()
            await asyncio.sleep(0.02)
        raw, _, _ = await _raw(ip, web_port, _request("GET", "/", f"{ip}:{web_port}"))
        _expect_redirect(raw, f"https://{ip}:{web_port}/")
      assert not _listening("127.0.0.2", web_port)
    finally:
      task.cancel()
      with suppress(asyncio.CancelledError):
        await task
  asyncio.run(run())


# The kovaweb tests that serve the page over TLS, run again with every kovaweb TLS listener of theirs (web.TCPSite with an
# ssl_context on a kovaweb app) being the one-port listener: they pass as they are.
RERUN = [
  ("test_kovaweb_auth_1216", "test_page_and_session_state_before_login"),
  ("test_kovaweb_auth_1216", "test_changes_need_same_origin_session_and_csrf"),
  ("test_kovaweb_auth_1216", "test_same_wifi_host_and_tls_only"),
  ("test_kovaweb_auth_1216", "test_login_cookie_logout_and_the_session_file"),
  ("test_kovaweb_pairing_1216", "test_add_keeps_every_other_owner"),
  ("test_kovaweb_pairing_1216", "test_recovery_ends_every_old_token_and_session"),
  ("test_kovaweb_pairing_1216", "test_nothing_is_reset_before_a_right_code"),
  ("test_kovaweb_pairing_1216", "test_session_state_tells_the_page_about_registration"),
  ("test_kovaweb_network_1216", "test_vpn_while_driving_off_again_and_registered_again_over_the_wifi"),
  ("test_kovaweb_network_1216", "test_lab_key_while_driving_from_the_page"),
  ("test_kovaweb_network_1216", "test_restart_only_after_the_confirmation_and_once"),
  ("test_kovaweb_recover_1216", "test_add_is_as_it_was"),
  ("test_kovaweb_recover_1216", "test_the_generation_write_failing_changes_nothing"),
  ("test_kovaweb_app_link_1216", "test_one_flow_web_login_app_code_read_token_vpn_reads_writes_refused_recovery_ends_it"),
  ("test_kovaweb_app_link_1216", "test_wifi_only_and_a_login_first"),
  ("test_kovaweb_models_1216", "test_models_from_the_page"),
  ("test_kovaweb_generation_race_1216", "test_a_recovery_between_a_login_code_check_and_its_session_gives_no_session"),
  ("test_kovaweb_generation_race_1216", "test_a_login_before_the_recovery_is_ended_by_it"),
  ("test_kovaweb_settings_1216", "test_web_routes_while_driving_never_restart"),
  ("test_kovaweb_save_reread_1216", "test_a_failed_save_answers_503_with_its_reason_and_the_page_reads_the_saved_state"),
]


@pytest.mark.parametrize("module, name", RERUN)
def test_the_kovaweb_tests_pass_through_the_one_port_listener(tmp_path, module, name):
  sites = []

  def site(runner, host=None, port=None, *, ssl_context=None, **kwargs):
    if ssl_context is None or ACCESS_KEY not in runner.app:
      return REAL_TCP_SITE(runner, host, port, ssl_context=ssl_context, **kwargs)
    sock = socket.socket()
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((host, port or 0))
    split = SplitSite(runner, sock, ssl_context, target=lambda conn: f"https://{host}:{conn.getsockname()[1]}/")
    sites.append(split)
    return split

  test = getattr(importlib.import_module(f"openpilot.kovapilot.tests.{module}"), name)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(web, "TCPSite", site)
    wanted = inspect.signature(test).parameters
    test(**{k: v for k, v in (("tmp_path", tmp_path), ("monkeypatch", mp)) if k in wanted})
  assert sites and all(s.counts["tls"] > 0 for s in sites)


def test_a_tls_hello_that_fails_closes_only_that_connection(tmp_path, monkeypatch):
  """A first byte 0x16 that is no real TLS hello: that connection closes, the next guest is served."""
  access, context = _identity(tmp_path)
  access.address = ipaddress.IPv4Interface("127.0.0.2/8")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))

  async def run():
    runner, _, port = await _split(create_web_app(access, WebSessions(None)), context, access)
    try:
      raw, _, _ = await _raw("127.0.0.2", port, b"\x16\x03\x01\x00\x05hello", limit=5)
      assert raw[:1] in (b"", b"\x15")  # nothing, or a TLS alert record - never HTTP
      client_context = ssl.create_default_context()
      client_context.check_hostname = False
      client_context.verify_mode = ssl.CERT_NONE
      async with ClientSession(connector=TCPConnector(ssl=client_context)) as client:
        async with client.get(f"https://127.0.0.2:{port}/api/session") as r:
          assert r.status == 200
    finally:
      await runner.cleanup()
  asyncio.run(run())
