"""KovaLink's read-only token for the VPN (kova_kovaweb_1216_fix2 [인증 고침 A1], 비서실장님 12/16 18:4x 코드 검토 · D10 A = 장푸님 12/16
18:46:35 '앱 연결 → 같은 Wi-Fi에서 2분 유효 일회용 6자리 코드 → 콤마가 앱에 읽기 전용 토큰 직접 발급. 관리자 세션 공유·앱 쓰기 권한 없음').

Before: the web registration gave a browser session only, the link's owner pair/confirm answer 403, and a VPN read needs an owner
token - a new or recovered KovaLink had no way to read over the VPN. One flow through the real gateway app and the real kovaweb
app (TLS listeners: kovaweb, the link's Wi-Fi, the link's VPN listener, the VPN device snapshot): web login -> '앱 연결' code ->
the code sent the way KovaLink sends it -> the token -> VPN reads -> every write 403 -> recovery -> the same token 401. Around
it: the code rules (2 minutes, 5 tries, 3 seconds, one live code), Wi-Fi only, '앱 연결 지우기', a code from before a recovery,
the token never in kovaweb, never an owner (the routes only an owner reads stay the owner's), and no read token on a comma with a
provisioned bearer token. KOVA_APP_LINK_RECORD=<file> writes the measured answers (status, JSON) for KovaLink's test.
KOVA: 앱 읽기 토큰 한 흐름(진짜 앱 둘) · 코드 규칙 · Wi-Fi 만 · 지우기·복구로 끝 · 웹으로 안 감 · 주인 아님 · 쓰기 18 그대로 403.
"""
import asyncio
import hashlib
import hmac
import ipaddress
import json
import os
import socket
import stat

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import LINK_READS, LINK_WRITES, create_app
from openpilot.kovapilot.gateway.app_link import AppLink
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.app_link import app_link_part
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSIONS_FILE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.lan import TAILNET_KEY
from openpilot.kovapilot.gateway.owner_pairing import CODE_SECONDS, MAX_ATTEMPTS, OwnerPairing
from openpilot.kovapilot.gateway.owner_registry import READER_FILE
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.gateway.tailscale import READ_TOKEN_CONTEXT, TAILSCALE_KEY, Tailscale
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend

SCREEN_CODE = "246810"
APP_CODES = iter(f"{n:06d}" for n in range(135790, 999999, 7))
KOVALINK = {"User-Agent": "KovaLink/1.0.59 (android)", "Accept": "application/json"}


class Clock:
  def __init__(self):
    self.now = 100.0

  def __call__(self):
    return self.now


def _free_port():
  with socket.socket() as probe:
    probe.bind(("127.0.0.1", 0))
    return probe.getsockname()[1]


class World:
  """A comma in automatic Wi-Fi mode, its kovaweb and its KovaLink API (Wi-Fi, VPN listener) with a VPN that is up."""

  def __init__(self, tmp_path, monkeypatch, *, bearer=None):
    self.identity = prepare_tls_identity(tmp_path / "identity")
    self.access, self.context = lan.load_lan_config(self.identity, require_token=False)
    if bearer is not None:  # a comma provisioned with a bearer token (kovalink_gateway_setup)
      self.access.token_digest = hashlib.sha256(bearer.encode()).digest()
    self.access.address = ipaddress.IPv4Interface("127.0.0.1/32")
    monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (self.access.address.network,))
    self.sessions = WebSessions(self.identity / SESSIONS_FILE, generation=self.access.generation)
    self.clock, self.shown = Clock(), []
    self.pairing = OwnerPairing(self.access, lambda: True, self.shown.append, clock=self.clock, new_code=lambda: SCREEN_CODE)
    self.link = AppLink(self.access, clock=self.clock, new_code=lambda: next(APP_CODES))
    self.web = create_web_app(self.access, self.sessions, parts=[owner_part(self.pairing, None, self.access.registry),
                                                                app_link_part(self.link)])
    self.api = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=self.access, app_link=self.link)
    self.vpn = Tailscale(tmp_path / "tailscale", self.access, lambda: True, lambda: {"speedMps": 0.0},
                         lambda: {"branch": "kova/kovaweb-1216", "version": "1.0", "commit": "0" * 40})
    self.vpn.current = {"state": "connected", "host": "100.64.0.9", "port": lan.TAILNET_PORT}
    self.api[TAILSCALE_KEY] = self.vpn
    self.api.router.add_get("/v1/vpn", self.vpn.manage, allow_head=False)
    self.api.router.add_post(r"/v1/vpn/{action:connect|stop|disconnect}", self.vpn.manage)
    self.tailnet = _free_port()
    self.api[TAILNET_KEY] = self.tailnet
    self.snapshot = web.Application()
    self.snapshot.router.add_get("/v1/vpn/device", self.vpn._snapshot, allow_head=False)


class Client:
  def __init__(self, world, session, page, wifi, vpn, device):
    self.world, self.http, self.page, self.wifi, self.vpn, self.device = world, session, page, wifi, vpn, device
    self.cookie = None

  async def call(self, method, url, *, body=None, headers=None):
    async with self.http.request(method, url, json=body, headers=headers or {}) as r:
      try:
        data = await r.json(content_type=None)
      except ValueError:
        data = None
      return r.status, data, dict(r.headers), r.cookies

  async def web(self, path, body=None, cookie=None):
    headers = {"Origin": self.page}
    if cookie:
      headers.update({"Cookie": f"{COOKIE}={cookie}", CSRF_HEADER: csrf_token(cookie)})
    status, data, _, cookies = await self.call("GET" if body is None else "POST", self.page + path, body=body, headers=headers)
    return status, data, (cookies[COOKIE].value if COOKIE in cookies else None)

  async def login(self, mode="add"):
    self.world.clock.now += 5
    assert (await self.web("/api/pair/start", {}))[0] == 200
    status, data, cookie = await self.web("/api/pair/confirm", {"code": SCREEN_CODE, "mode": mode})
    assert status == 200 and cookie, (status, data)
    return cookie

  async def app_code(self, cookie):
    self.world.clock.now += 5
    status, data, _ = await self.web("/api/app-link/start", {}, cookie)
    assert status == 200, (status, data)
    return data

  async def kovalink_confirm(self, code, over=None):
    """POST /v1/app-link/confirm as KovaLink sends it on the comma's Wi-Fi (its HTTP client: JSON, no Origin, no token)."""
    status, data, headers, _ = await self.call("POST", (over or self.wifi) + "/v1/app-link/confirm", body={"code": code},
                                               headers=KOVALINK)
    return status, data, headers

  async def read(self, base, path, token):
    status, data, _, _ = await self.call("GET", base + path, headers={**KOVALINK, "Authorization": f"Bearer {token}"})
    return status, data

  async def device_snapshot(self, token):
    derived = hmac.new(hashlib.sha256(token.encode()).digest(), READ_TOKEN_CONTEXT, "sha256").hexdigest()
    status, data, _, _ = await self.call("GET", self.device + "/v1/vpn/device", headers={"Authorization": f"Bearer {derived}"})
    return status, data


def _run(world, scenario):
  async def go():
    runners = [web.AppRunner(app) for app in (world.web, world.api, world.snapshot)]
    for runner in runners:
      await runner.setup()
    await web.TCPSite(runners[0], "127.0.0.1", 0, ssl_context=world.context).start()
    await web.TCPSite(runners[1], "127.0.0.1", 0).start()  # loopback (plain)
    await web.TCPSite(runners[1], "127.0.0.1", 0, ssl_context=world.context).start()  # the Wi-Fi listener
    await web.TCPSite(runners[1], "127.0.0.1", world.tailnet, ssl_context=world.context).start()  # the VPN listener
    await web.TCPSite(runners[2], "127.0.0.1", 0).start()  # /v1/vpn/device (tailscale serve's target)
    page = f"https://127.0.0.1:{runners[0].addresses[0][1]}"
    loopback, wifi = (f"http://127.0.0.1:{runners[1].addresses[0][1]}", f"https://127.0.0.1:{runners[1].addresses[1][1]}")
    vpn, device = f"https://127.0.0.1:{world.tailnet}", f"http://127.0.0.1:{runners[2].addresses[0][1]}"
    try:
      async with ClientSession(connector=TCPConnector(ssl=False)) as http:
        client = Client(world, http, page, wifi, vpn, device)
        client.loopback = loopback
        await scenario(client)
    finally:
      for runner in reversed(runners):
        await runner.cleanup()
  asyncio.run(go())


def _record(name, status, data):
  path = os.environ.get("KOVA_APP_LINK_RECORD")
  if path:
    found = json.loads(open(path).read()) if os.path.exists(path) else {}
    found[name] = {"status": status, "body": data}
    with open(path, "w") as f:
      json.dump(found, f, indent=1, sort_keys=True)


def test_one_flow_web_login_app_code_read_token_vpn_reads_writes_refused_recovery_ends_it(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  seen = {}

  async def scenario(c):
    # KovaLink's old way (owner pair/confirm) stays refused - as the real comma answers it
    assert (await c.kovalink_confirm("000000"))[0] == 410  # no code made yet
    for path, body in (("/v1/owner/pair", {}), ("/v1/owner/confirm", {"code": SCREEN_CODE})):
      status, data, _, _ = await c.call("POST", c.wifi + path, body=body, headers=KOVALINK)
      assert status == 403 and data["error"]["code"] == "link_read_only", (path, status, data)
      _record("old" + path.rsplit("/", 1)[1].capitalize(), status, data)
    # web login (the comma-screen code) -> '앱 연결' -> a code on the page only
    cookie = await c.login()
    code = await c.app_code(cookie)
    assert set(code) == {"available", "connected", "expiresIn", "code"} and code["expiresIn"] == CODE_SECONDS
    assert code["available"] is True and code["connected"] == 0 and len(code["code"]) == 6
    # a wrong code first, then the right one, the way KovaLink sends it
    status, data, _ = await c.kovalink_confirm("999999" if code["code"] != "999999" else "111111")
    assert status == 403 and data["error"]["code"] == "app_link_code_invalid" and data["error"]["remainingAttempts"] == MAX_ATTEMPTS - 1
    _record("confirmWrong", status, data)
    status, data, headers = await c.kovalink_confirm(code["code"])
    assert status == 200 and set(data) == {"token", "access"} and data["access"] == "read" and headers["Cache-Control"] == "no-store"
    _record("confirmRight", status, data)
    token = data["token"]
    assert len(token) == 64 and int(token, 16) >= 0
    # used up
    assert (await c.kovalink_confirm(code["code"]))[0] == 410
    # VPN reads with it
    status, health = await c.read(c.vpn, "/v1/health", token)
    assert status == 200 and health["bindScope"] == "tailnet" and health["reader"] is True and health["owner"] is False
    _record("healthVpnReader", status, health)
    status, wifi_health = await c.read(c.wifi, "/v1/health", token)
    assert status == 200 and wifi_health["reader"] is True and wifi_health["owner"] is False and wifi_health["appLink"] is True
    _record("healthWifiReader", status, wifi_health)
    status, doc = await c.read(c.vpn, "/v1/kova-params", token)
    assert status == 200 and doc["settings"] and all(s["access"] == "readOnly" for s in doc["settings"])
    status, state = await c.read(c.vpn, "/v1/vpn", token)
    assert status == 200 and state["state"] == "connected"
    _record("vpnReader", status, state)
    status, snapshot = await c.device_snapshot(token)
    assert status == 200 and snapshot["branch"] == "kova/kovaweb-1216" and snapshot["telemetry"] == {"speedMps": 0.0}
    # what only an owner read before stays the owner's
    assert (await c.read(c.vpn, "/v1/lab-access", token))[0] == 401
    # every write: 403, over the VPN and the Wi-Fi, for every app version
    for base in (c.vpn, c.wifi):
      for agent in ("KovaLink/1.0.37", "KovaLink/1.0.59", "KovaLink/1.1.0"):
        for method, path in sorted(LINK_WRITES):
          status, data, _, _ = await c.call(method, base + path.replace("{job_id}", "x"), body={},
                                            headers={"User-Agent": agent, "Authorization": f"Bearer {token}"})
          assert status == 403 and data["error"]["code"] == "link_read_only", (base, agent, path, status)
    # the token never went to kovaweb: no answer of the page and no file of its sessions holds it
    status, state_doc, _ = await c.web("/api/app-link", None, cookie)
    assert status == 200 and state_doc["connected"] == 1 and token not in json.dumps(state_doc)
    assert token not in (world.identity / SESSIONS_FILE).read_text()
    # recovery (a new comma-screen code): the same token fails at once
    await c.login("recover")
    status, data = await c.read(c.vpn, "/v1/health", token)
    assert status == 401
    _record("healthVpnAfterRecovery", status, data)
    status, data = await c.read(c.wifi, "/v1/health", token)
    assert status == 401
    _record("healthWifiAfterRecovery", status, data)
    assert (await c.device_snapshot(token))[0] == 403
    seen["token"] = token
  _run(world, scenario)
  # kept as a digest only, 0600, in the owner registry's form next to it
  record = world.identity / READER_FILE
  assert record.exists() and seen["token"] not in record.read_text() and stat.S_IMODE(record.stat().st_mode) == 0o600
  assert not world.access.is_owner([f"Bearer {seen['token']}"])


def test_the_code_rules_are_the_comma_screen_code_rules(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(c):
    cookie = await c.login()
    first = await c.app_code(cookie)
    # 3 seconds between codes
    assert (await c.web("/api/app-link/start", {}, cookie))[0] == 429
    # one live code: a new one replaces it (the first is then just a wrong code)
    second = await c.app_code(cookie)
    assert first["code"] != second["code"]
    status, data, _ = await c.kovalink_confirm(first["code"])
    assert status == 403 and data["error"]["code"] == "app_link_code_invalid"
    # five tries
    third = await c.app_code(cookie)
    wrong = "000000" if third["code"] != "000000" else "000001"
    for left in range(MAX_ATTEMPTS - 1, 0, -1):
      status, data, _ = await c.kovalink_confirm(wrong)
      assert status == 403 and data["error"]["remainingAttempts"] == left
    assert (await c.kovalink_confirm(wrong))[0] == 410
    assert (await c.kovalink_confirm(third["code"]))[0] == 410
    # two minutes
    fourth = await c.app_code(cookie)
    world.clock.now += CODE_SECONDS
    assert (await c.kovalink_confirm(fourth["code"]))[0] == 410
    assert world.access.reader_secrets == ()
  _run(world, scenario)


def test_wifi_only_and_a_login_first(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  owner = "cd" * 32
  world.access.set_owner(owner, replace=False)

  async def scenario(c):
    # no page code without a login (and no change without the page's origin)
    assert (await c.call("POST", c.page + "/api/app-link/start", body={}, headers={"Origin": c.page}))[0] == 401
    cookie = await c.login()
    code = (await c.app_code(cookie))["code"]
    # not over the VPN (even with the owner token), not over loopback: the code stays live for the Wi-Fi
    status, data, _, _ = await c.call("POST", c.vpn + "/v1/app-link/confirm", body={"code": code},
                                      headers={**KOVALINK, "Authorization": f"Bearer {owner}"})
    assert status == 404 and data["error"]["code"] == "app_link_unavailable"
    assert (await c.call("POST", c.vpn + "/v1/app-link/confirm", body={"code": code}, headers=KOVALINK))[0] == 401
    assert (await c.call("POST", c.loopback + "/v1/app-link/confirm", body={"code": code}, headers=KOVALINK))[0] == 404
    # a browser (Origin) is refused by the link API as before
    assert (await c.call("POST", c.wifi + "/v1/app-link/confirm", body={"code": code}, headers={"Origin": c.page}))[0] == 403
    assert (await c.kovalink_confirm(code))[0] == 200
  _run(world, scenario)


def test_ending_every_app_connection_and_a_code_from_before_a_recovery(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(c):
    cookie = await c.login()
    token = (await c.kovalink_confirm((await c.app_code(cookie))["code"]))[1]["token"]
    other = (await c.kovalink_confirm((await c.app_code(cookie))["code"]))[1]["token"]
    assert (await c.web("/api/app-link", None, cookie))[1]["connected"] == 2
    status, data, _ = await c.web("/api/app-link/clear", {}, cookie)
    assert status == 200 and data["connected"] == 0
    for t in (token, other):
      assert (await c.read(c.vpn, "/v1/health", t))[0] == 401
    # a code made, then a recovery: that code gives nothing (it came from a login that ended)
    pending = (await c.app_code(cookie))["code"]
    fresh = await c.login("recover")
    assert (await c.kovalink_confirm(pending))[0] == 410
    assert (await c.web("/api/app-link", None, cookie))[0] == 401  # the old page is logged out too
    new = (await c.kovalink_confirm((await c.app_code(fresh))["code"]))[1]["token"]
    assert (await c.read(c.vpn, "/v1/health", new))[0] == 200
  _run(world, scenario)


def test_every_route_a_read_token_reaches_is_a_read(tmp_path, monkeypatch):
  """The is_owner table (RESULT_FIX2): over the VPN a read token gets past local_client for every read; the routes that ask
  for the owner themselves stay closed; every write is refused before."""
  world = World(tmp_path, monkeypatch)

  async def scenario(c):
    cookie = await c.login()
    token = (await c.kovalink_confirm((await c.app_code(cookie))["code"]))[1]["token"]
    for method, path in sorted(LINK_READS):
      url = c.vpn + path.replace("{job_id}", "x")
      status, data, _, _ = await c.call(method, url, body={"sdp": "v=0", "cameras": ["road"]} if method == "POST" else None,
                                        headers={**KOVALINK, "Authorization": f"Bearer {token}"})
      code = (data or {}).get("error", {}).get("code") if isinstance(data, dict) else None
      if path == "/v1/lab-access":
        assert status == 401, (path, status)  # owner only (kova_labkey_1204): a read token is no owner
      elif path == "/v1/app-link/confirm":
        assert status == 404 and code == "app_link_unavailable"  # Wi-Fi only
      else:
        assert status not in (401, 403), (method, path, status, data)
    # tailscale manage: GET reads, POST stays the owner's (refused before it anyway)
    assert (await c.read(c.vpn, "/v1/vpn", token))[0] == 200
    status, data, _, _ = await c.call("POST", c.vpn + "/v1/vpn/stop", body={}, headers={"Authorization": f"Bearer {token}"})
    assert status == 403 and data["error"]["code"] == "link_read_only"
  _run(world, scenario)


def test_no_read_token_on_a_comma_with_a_provisioned_bearer_token(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch, bearer="ef" * 32)
  assert world.link.available is False and world.access.readers is None

  async def scenario(c):
    status, data, _, _ = await c.call("POST", c.wifi + "/v1/app-link/confirm", body={"code": "123456"},
                                      headers={**KOVALINK, "Authorization": f"Bearer {'ef' * 32}"})
    assert status == 404 and data["error"]["code"] == "app_link_unavailable"
  _run(world, scenario)


@pytest.mark.parametrize("fail", ["registry", "generation"])
def test_a_token_that_cannot_be_saved_is_not_given(tmp_path, monkeypatch, fail):
  world = World(tmp_path, monkeypatch)

  async def scenario(c):
    cookie = await c.login()
    code = (await c.app_code(cookie))["code"]
    if fail == "registry":
      def boom(*a, **k):
        raise OSError("disk")
      monkeypatch.setattr(world.access.readers, "register", boom)
    else:
      (world.identity / "kova_auth_generation.json").write_text("{")
    status, data, _ = await c.kovalink_confirm(code)
    assert status in (503, 410) and "token" not in (data or {}), (status, data)
    assert world.access.reader_secrets == ()
  _run(world, scenario)


def test_a_recovery_failing_at_the_read_tokens_leaves_the_old_one_dead(tmp_path, monkeypatch):
  """A3 with A1: the read-token record cannot be emptied (OSError) - the recovery answers 503, the record still holds the old
  entry, yet the old token never passes again (VPN, Wi-Fi, the device snapshot); a recovery again then works."""
  world = World(tmp_path, monkeypatch)
  real_clear, failing = world.access.readers.clear, [True]

  def clear():
    if failing[0]:
      raise OSError("the disk refused")
    real_clear()
  monkeypatch.setattr(world.access.readers, "clear", clear)

  async def scenario(c):
    cookie = await c.login()
    token = (await c.kovalink_confirm((await c.app_code(cookie))["code"]))[1]["token"]
    assert (await c.read(c.vpn, "/v1/health", token))[0] == 200
    world.clock.now += 5
    await c.web("/api/pair/start", {})
    status, _, fresh = await c.web("/api/pair/confirm", {"code": SCREEN_CODE, "mode": "recover"})
    assert status == 503 and fresh is None
    for _ in range(3):
      assert (await c.read(c.vpn, "/v1/health", token))[0] == 401
      assert (await c.read(c.wifi, "/v1/health", token))[0] == 401
      assert (await c.device_snapshot(token))[0] == 403
    assert len(json.loads((world.identity / READER_FILE).read_text())["owners"]) == 1
    failing[0] = False
    fresh = await c.login("recover")
    assert fresh and (await c.read(c.vpn, "/v1/health", token))[0] == 401
  _run(world, scenario)
  assert world.access.reader_secrets == () and json.loads((world.identity / READER_FILE).read_text())["owners"] == {}
