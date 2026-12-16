"""kovaweb at the comma's VPN address (kova_kovaweb_1216_webfix W2 — janpoo 12/17 01:03 글 1582790285287620894 'vpn
연결상태에서는 vpn ip로도 접속 되야해').

The comma's Tailscale is userspace: a tailnet connection to <tailnet IP>:8085 reaches the comma as a loopback connection that
tailscaled makes to 127.0.0.1:8085. Here a small forwarder process plays tailscaled (it holds the other end of every connection
it makes, as tailscaled does), and the gateway's real Tailscale.tailscaled_only looks it up in /proc like on the comma:
- a loopback connection of anybody else (this test process) is closed at once, TLS or plain;
- tailscaled's connections: kovaweb, Host/Origin only the tailnet IPv4, no session = 401, the comma-screen code registers the
  browser there and the page works at once, the VPN is not changed over the VPN (403) while other changes work, plain http
  gets one 308 to https://<tailnet IP>:<port>/;
- the VPN off, its address unknown or tailscaled gone: every connection closed (and a connection already open is refused);
- the KovaLink side (loopback API, Wi-Fi API, its VPN port) answers the same with the kovaweb VPN listener on.
KOVA: VPN 길 = tailscaled 가 넘긴 연결만 · tailnet IP 만 · 세션 없으면 401 · VPN 길 등록 → 바로 씀 · VPN 바꾸기 403 · 꺼짐/IP 모름 = 닫음.
"""
import asyncio
import ipaddress
import json
import re
import shutil
import socket
import subprocess
import sys
from contextlib import suppress
from pathlib import Path

import pytest
from aiohttp import ClientError, ClientSession, ClientTimeout, TCPConnector

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, answer, create_web_app
from openpilot.kovapilot.gateway.kovaweb.network import network_part
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSIONS_FILE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.kovaweb.vpn import VpnPath
from openpilot.kovapilot.gateway.lan import LOOPBACK_GUARD_KEY, TAILNET_KEY
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.gateway.tailscale import Tailscale
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend

TAILNET_IP = "100.101.102.103"
WIFI = ipaddress.IPv4Interface("127.0.0.2/8")

FORWARDER = r"""
import socket, sys, threading
target = int(sys.argv[1])
server = socket.socket()
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(("127.0.0.1", 0))
server.listen(32)
print(server.getsockname()[1], flush=True)

def pipe(a, b):
  try:
    while (data := a.recv(65536)):
      b.sendall(data)
    b.shutdown(socket.SHUT_WR)
  except OSError:
    for s in (a, b):
      try:
        s.shutdown(socket.SHUT_RDWR)
      except OSError:
        pass

def serve(client):
  try:
    upstream = socket.create_connection(("127.0.0.1", target))
  except OSError:
    client.close()
    return
  threading.Thread(target=pipe, args=(client, upstream), daemon=True).start()
  threading.Thread(target=pipe, args=(upstream, client), daemon=True).start()

while True:
  conn, _ = server.accept()
  threading.Thread(target=serve, args=(conn,), daemon=True).start()
"""


def _free_port(host="127.0.0.1") -> int:
  with socket.socket() as probe:
    probe.bind((host, 0))
    return probe.getsockname()[1]


class World:
  def __init__(self, tmp_path, monkeypatch, *, vpn=True):
    self.access, self.context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
    monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
    monkeypatch.setattr(lan, "WIFI_INTERFACE", "lo")
    monkeypatch.setattr(lan, "WATCH_SECONDS", 0.05)
    monkeypatch.setattr(lan, "wifi_address", lambda: WIFI)
    self.tailscale = Tailscale(tmp_path / "ts", self.access, lambda: True, dict, dict)
    self.tailscale.current = {"state": "connected", "host": TAILNET_IP, "port": lan.TAILNET_PORT}
    self.changes = []

    async def change(action):
      self.changes.append(action)
      return dict(self.tailscale.current)
    self.tailscale.change = change
    self.shown = []
    self.pairing = OwnerPairing(self.access, lambda: True, self.shown.append, new_code=lambda: "135790")
    self.sessions = WebSessions(tmp_path / "identity" / SESSIONS_FILE)
    self.saved = []
    self.vpn = VpnPath(self.tailscale) if vpn else None
    self.port, self.web_port, self.tailnet = _free_port(), _free_port(), _free_port()
    self.errors = []

  def probe(self, app):
    async def save(request):
      self.saved.append(True)
      return answer({"saved": True})
    app.router.add_post("/api/settings/save", save)
    return "settings", None

  def serve(self):
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=self.access)
    app[TAILNET_KEY] = self.tailnet
    app[LOOPBACK_GUARD_KEY] = self.tailscale.from_daemon
    web_app = create_web_app(self.access, self.sessions, vpn=self.vpn, parts=[
      owner_part(self.pairing, None, self.access.registry), network_part(tailscale=self.tailscale), self.probe])
    return lan.serve_lan(app, self.port, self.context, lambda: self.errors.append(True), web_app=web_app,
                         web_port=self.web_port, web_vpn=self.vpn)


def _run(world, scenario):
  async def go():
    daemon = await asyncio.create_subprocess_exec(sys.executable, "-c", FORWARDER, str(world.web_port),
                                                  stdout=asyncio.subprocess.PIPE)
    world.tailscale.daemon = daemon
    forward = int((await daemon.stdout.readline()).decode().strip())
    task = asyncio.create_task(world.serve())
    try:
      async with asyncio.timeout(5):
        while (world.access.address != WIFI or not _listening("127.0.0.2", world.web_port)
               or (world.vpn is not None and not _listening("127.0.0.1", world.web_port))):
          if task.done():
            task.result()
          await asyncio.sleep(0.02)
      async with ClientSession(connector=TCPConnector(ssl=False, force_close=True), timeout=ClientTimeout(total=5)) as http:
        await scenario(http, forward)
    finally:
      task.cancel()
      with suppress(asyncio.CancelledError):
        await task
      with suppress(ProcessLookupError):
        daemon.kill()
      await daemon.wait()
  asyncio.run(go())


def _listening(host, port) -> bool:
  with socket.socket() as probe:
    probe.settimeout(1)
    return probe.connect_ex((host, port)) == 0


async def _raw(port, data: bytes, limit=5.0) -> bytes:
  reader, writer = await asyncio.open_connection("127.0.0.1", port)
  try:
    writer.write(data)
    await writer.drain()
    async with asyncio.timeout(limit):
      return await reader.read()
  except ConnectionResetError:
    return b""
  finally:
    writer.close()
    with suppress(Exception):
      await writer.wait_closed()


def _plain(host: str) -> bytes:
  return f"GET /api/session?x=1 HTTP/1.1\r\nHost: {host}\r\n\r\n".encode("ascii")


def _redirect(raw: bytes) -> str | None:
  head = raw.split(b"\r\n\r\n", 1)[0].decode("ascii") if raw else ""
  if not head.startswith("HTTP/1.1 308 "):
    return None
  return dict(line.split(": ", 1) for line in head.split("\r\n")[1:]).get("Location")


async def _call(http, method, base, path, host, *, body=None, cookie=None, origin=None):
  headers = {"Host": host}
  if origin:
    headers["Origin"] = origin
  if cookie:
    headers.update({"Cookie": f"{COOKIE}={cookie}", CSRF_HEADER: csrf_token(cookie)})
  async with http.request(method, base + path, headers=headers, json=body) as r:
    data = await r.json() if r.content_type == "application/json" else None
    return r.status, data, (r.cookies[COOKIE].value if COOKIE in r.cookies else None)


def test_only_tailscaleds_connections_and_only_the_tailnet_address(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(http, forward):
    vpn_base, host = f"https://127.0.0.1:{forward}", f"{TAILNET_IP}:{world.web_port}"
    origin = f"https://{host}"
    # anybody else on the comma: closed at once, TLS or plain
    with pytest.raises((ClientError, OSError)):
      await http.get(f"https://127.0.0.1:{world.web_port}/api/session", headers={"Host": host})
    assert await _raw(world.web_port, _plain(host)) == b""
    # tailscaled's connection: kovaweb, it knows it came over the VPN, nobody is registered yet
    status, body, _ = await _call(http, "GET", vpn_base, "/api/session", host)
    assert status == 200 and body["loggedIn"] is False and body["viaVpn"] is True
    status, body, _ = await _call(http, "GET", vpn_base, "/api/session", TAILNET_IP)
    assert status == 200
    for wrong in (f"127.0.0.1:{world.web_port}", "comma.tail1234.ts.net", f"127.0.0.2:{world.web_port}", "100.101.102.104"):
      status, body, _ = await _call(http, "GET", vpn_base, "/api/session", wrong)
      assert (status, body["error"]["code"]) == (403, "host_mismatch"), wrong
    status, body, _ = await _call(http, "GET", vpn_base, "/api/network", host)
    assert (status, body["error"]["code"]) == (401, "login_required")
    # plain http over the VPN: one 308 to the tailnet address, whatever the Host says
    for asked in (host, "evil.example", TAILNET_IP):
      assert _redirect(await _raw(forward, _plain(asked))) == f"https://{TAILNET_IP}:{world.web_port}/"
    # registration with the comma-screen code over the VPN: the page works at once
    status, _, _ = await _call(http, "POST", vpn_base, "/api/pair/start", host, body={}, origin=origin)
    assert status == 200 and world.shown == ["135790"]
    status, body, cookie = await _call(http, "POST", vpn_base, "/api/pair/confirm", host, body={"code": "135790"},
                                       origin=origin)
    assert status == 200 and body == {"loggedIn": True, "mode": "add"} and cookie
    status, body, _ = await _call(http, "GET", vpn_base, "/api/session", host, cookie=cookie)
    assert body["loggedIn"] is True and body["viaVpn"] is True
    status, body, _ = await _call(http, "GET", vpn_base, "/api/network", host, cookie=cookie)
    assert status == 200 and body["viaVpn"] is True and body["vpn"]["state"] == "connected"
    # the VPN is not changed over the VPN; other changes are as on the Wi-Fi
    for action in ("connect", "stop", "disconnect"):
      status, body, _ = await _call(http, "POST", vpn_base, f"/api/vpn/{action}", host, body={}, cookie=cookie, origin=origin)
      assert (status, body["error"]["code"]) == (403, "vpn_change_needs_wifi"), action
    assert world.changes == []
    status, _, _ = await _call(http, "POST", vpn_base, "/api/settings/save", host, body={}, cookie=cookie, origin=origin)
    assert status == 200 and world.saved == [True]
    status, body, _ = await _call(http, "POST", vpn_base, "/api/settings/save", host, body={}, cookie=cookie,
                                  origin=f"https://127.0.0.1:{forward}")
    assert (status, body["error"]["code"]) == (403, "same_origin_required")
    # the same browser at the Wi-Fi address: the VPN is changed there
    wifi = f"https://127.0.0.2:{world.web_port}"
    wifi_host = f"127.0.0.2:{world.web_port}"
    status, body, _ = await _call(http, "GET", wifi, "/api/session", wifi_host)
    assert body["viaVpn"] is False
    status, _, _ = await _call(http, "POST", wifi, "/api/vpn/stop", wifi_host, body={}, cookie=cookie, origin=f"https://{wifi_host}")
    assert status == 200 and world.changes == ["stop"]
  _run(world, scenario)


@pytest.mark.parametrize("off", ["stopped", "starting", "no address", "outside the tailnet", "daemon gone"])
def test_the_vpn_off_or_its_address_unknown_closes_everything(tmp_path, monkeypatch, off):
  world = World(tmp_path, monkeypatch)

  async def scenario(http, forward):
    host = f"{TAILNET_IP}:{world.web_port}"
    status, _, _ = await _call(http, "GET", f"https://127.0.0.1:{forward}", "/api/session", host)
    assert status == 200
    if off == "stopped":
      world.tailscale.current = {"state": "stopped"}
    elif off == "starting":
      world.tailscale.current = {"state": "starting"}
    elif off == "no address":
      world.tailscale.current = {"state": "connected", "host": None, "port": lan.TAILNET_PORT}
    elif off == "outside the tailnet":
      world.tailscale.current = {"state": "connected", "host": "192.168.1.5", "port": lan.TAILNET_PORT}
    else:
      world.tailscale.daemon.kill()
      await world.tailscale.daemon.wait()
    if off != "daemon gone":
      with pytest.raises((ClientError, OSError)):
        await http.get(f"https://127.0.0.1:{forward}/api/session", headers={"Host": host})
      assert await _raw(forward, _plain(host)) == b""
    with pytest.raises((ClientError, OSError)):
      await http.get(f"https://127.0.0.1:{world.web_port}/api/session", headers={"Host": host})
  _run(world, scenario)


def test_an_open_vpn_connection_is_refused_once_the_vpn_is_off(tmp_path, monkeypatch):
  """web_guard asks again on every request: a kept-alive connection from before the VPN went off gets 403 vpn_required."""
  world = World(tmp_path, monkeypatch)

  async def scenario(_http, forward):
    host = f"{TAILNET_IP}:{world.web_port}"
    async with ClientSession(connector=TCPConnector(ssl=False, limit=1), timeout=ClientTimeout(total=5)) as kept:
      async with kept.get(f"https://127.0.0.1:{forward}/api/session", headers={"Host": host}) as r:
        assert r.status == 200
      world.tailscale.current = {"state": "stopped"}
      async with kept.get(f"https://127.0.0.1:{forward}/api/session", headers={"Host": host}) as r:
        assert r.status == 403 and (await r.json())["error"]["code"] == "vpn_required"
  _run(world, scenario)


def test_the_kovalink_side_answers_the_same_with_the_kovaweb_vpn_listener(tmp_path, monkeypatch):
  """KovaLink's loopback API, its Wi-Fi API and its VPN port: the same answers with and without the kovaweb VPN listener, and
  a tailscaled connection to the plain loopback API is still refused (local_client_required)."""
  seen = {}
  for name, vpn in (("without", False), ("with", True)):
    world = World(tmp_path / name, monkeypatch, vpn=vpn)

    async def scenario(http, forward, world=world, name=name):
      assert _listening("127.0.0.1", world.web_port) is (world.vpn is not None)  # never on loopback without the VPN path
      answers = []
      for base in (f"http://127.0.0.1:{world.port}", f"https://127.0.0.2:{world.port}"):
        async with http.get(base + "/v1/health") as r:
          answers.append((r.status, await r.read()))
      async with http.get(f"https://127.0.0.1:{world.tailnet}/v1/health") as r:
        answers.append((r.status, await r.read()))
      seen[name] = answers
    _run(world, scenario)
  assert seen["with"] == seen["without"]
  assert [s for s, _ in seen["with"]] == [200, 200, 401]


def test_the_strict_owner_check_says_yes_only_when_sure(tmp_path):
  """connection_owner: True/False/None; the plain loopback API's guard refuses on None (as before), the kovaweb VPN
  listener takes only True."""
  assert lan.connection_owner(1, ("127.0.0.1", 1), ("127.0.0.1", 2)) is None  # no such connection
  assert lan.connection_from_process(1, ("127.0.0.1", 1), ("127.0.0.1", 2)) is True
  access, _ = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  service = Tailscale(tmp_path / "ts", access, lambda: True, dict, dict)
  assert service.tailscaled_only(("127.0.0.1", 1), ("127.0.0.1", 2)) is False  # no daemon
  service.current = {"state": "connected", "host": TAILNET_IP}
  assert service.tailnet_address() == TAILNET_IP
  for current in ({"state": "connected", "host": "10.0.0.1"}, {"state": "stopped", "host": TAILNET_IP}, {"state": "connected"},
                  {"state": "connected", "host": "fd7a:115c:a1e0::1"}, {"state": "connected", "host": 5}):
    service.current = current
    assert service.tailnet_address() is None, current


NODE = shutil.which("node")
JS = Path(lan.__file__).parent / "kovaweb" / "static" / "kovaweb.js"
HTML = Path(lan.__file__).parent / "kovaweb" / "static" / "index.html"

RENDER = r"""
const elements = {};
function el(id) {
  if (!elements[id]) {
    const classes = new Set(["kw-hidden"]);
    elements[id] = { id, textContent: "", href: "", className: "",
      classList: { toggle: (c, on) => { if (on) classes.add(c); else classes.delete(c); }, contains: (c) => classes.has(c) } };
  }
  return elements[id];
}
const $ = el;
const window = { location: { port: "8085" } };
function show(e, on) { e.classList.toggle("kw-hidden", !on); }
__VPN_TEXT__
__RENDER__
const out = {};
for (const [name, doc] of Object.entries(__DOCS__)) {
  renderNetwork(doc);
  out[name] = Object.fromEntries(["kw-vpn-connect", "kw-vpn-stop", "kw-vpn-disconnect", "kw-vpn-here", "kw-vpn-address"].map(
    (id) => [id, { shown: !el(id).classList.contains("kw-hidden"), text: el(id).textContent }]));
}
console.log(JSON.stringify(out));
"""


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_the_page_at_the_vpn_address_offers_no_vpn_buttons_and_says_why(tmp_path):
  js = JS.read_text(encoding="utf-8")
  render = js[js.index("function renderNetwork(doc) {"):js.index("async function loadNetwork() {")]
  vpn_text = re.search(r"const VPN_TEXT = \{.*?\};", js, re.S).group(0)
  docs = {
    "vpn page": {"viaVpn": True, "wifi": {"address": None}, "vpn": {"state": "connected", "host": TAILNET_IP}},
    "wifi page": {"viaVpn": False, "wifi": {"address": "192.168.1.9"}, "vpn": {"state": "connected", "host": TAILNET_IP}},
    "wifi page, vpn off": {"viaVpn": False, "wifi": {"address": "192.168.1.9"}, "vpn": {"state": "stopped"}},
  }
  source = RENDER.replace("__VPN_TEXT__", vpn_text).replace("__RENDER__", render).replace("__DOCS__", json.dumps(docs))
  path = tmp_path / "render.js"
  path.write_text(source, encoding="utf-8")
  done = subprocess.run([NODE, str(path)], capture_output=True, text=True, timeout=60, check=False)
  assert done.returncode == 0, done.stderr
  out = json.loads(done.stdout.strip().splitlines()[-1])
  page = out["vpn page"]
  assert not any(page[b]["shown"] for b in ("kw-vpn-connect", "kw-vpn-stop", "kw-vpn-disconnect"))
  assert page["kw-vpn-here"]["shown"] and not page["kw-vpn-address"]["shown"]
  wifi = out["wifi page"]
  assert [wifi[b]["shown"] for b in ("kw-vpn-connect", "kw-vpn-stop", "kw-vpn-disconnect")] == [False, True, True]
  assert not wifi["kw-vpn-here"]["shown"] and wifi["kw-vpn-address"]["shown"]
  assert f"{TAILNET_IP}:8085" in wifi["kw-vpn-address"]["text"]
  off = out["wifi page, vpn off"]
  assert [off[b]["shown"] for b in ("kw-vpn-connect", "kw-vpn-stop", "kw-vpn-disconnect")] == [True, False, True]
  assert not off["kw-vpn-address"]["shown"]
  html = HTML.read_text(encoding="utf-8")
  reason = re.search(r'<p [^>]*id="kw-vpn-here"[^>]*>(.*?)</p>', html).group(1)
  assert "VPN 주소로 열려" in reason and "Wi-Fi 에서 바꿔" in reason
