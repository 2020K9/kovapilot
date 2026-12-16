"""KovaLink reads only (kova_kovaweb_1216 [전달 ②], janpoo 12/16 09:01 '링크의 설정은 앱자체의 로드뷰나 기타 설정만 담당하고, 읽기용
데이터만 전달받으며').

One table (gateway/app.py LINK_READS / LINK_WRITES) classifies every route of the KovaLink API. Every write is refused by the
comma for every client - an old or a new KovaLink, over loopback, Wi-Fi or the VPN, with or without the owner token - before
anything on the device moves; every read (and the camera offer, a read negotiation) answers as before.
KOVA: 링크 쓰기 API 표 전부 거절(앱 판·토큰·경로 상관없음), 읽기·카메라 협상 그대로.
"""
import asyncio
import hashlib
import ipaddress
import re
import subprocess

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import LINK_READS, LINK_WRITES, create_app
from openpilot.kovapilot.gateway.device_restart import DeviceRestart
from openpilot.kovapilot.gateway.git_maintenance import GitRepository
from openpilot.kovapilot.gateway.lan import TAILNET_KEY
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend

OWNER = "cd" * 32
NOT_ROUTES = {("POST", "/v1/lab-access/keys"), ("POST", "/v1/lab-access/keys/remove")}  # KovaLink 1.0.59 calls; no route here


class Spy:
  def __init__(self):
    self.calls = []

  def __call__(self, *args, **kwargs):
    self.calls.append(args)
    return {"state": "stopped"}


class FakeVpn:
  def __init__(self):
    self.calls = []

  async def manage(self, request):
    self.calls.append(request.method)
    return web.json_response({"state": "stopped"})


class FakeModels:
  def __init__(self):
    self.writes = []

  def document(self, authorized):
    return {"authorized": authorized}

  def job(self, job_id):
    return None

  def write(self, path, body, authorized):
    self.writes.append(path)
    return 200, {}


def _repo(tmp_path):
  path = tmp_path / "repo"
  path.mkdir()
  for args in (["init", "-q", "-b", "master"], ["-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "--allow-empty", "-m", "a"]):
    subprocess.run(["git", *args], cwd=path, check=True, capture_output=True)
  return path


def _world(tmp_path, monkeypatch):
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  access.set_owner(OWNER, replace=False)
  spies = {"reboot": Spy(), "shown": Spy(), "enqueue": Spy()}
  store = KovaParamsStore(MemoryBackend())
  pairing = OwnerPairing(access, lambda: True, spies["shown"])
  git = GitRepository(_repo(tmp_path), lambda: "idle", apply_allowed=lambda: True, enqueue=spies["enqueue"])
  models = FakeModels()
  app = create_app(store, lambda: True, lan_access=access, git=git, restart=DeviceRestart(lambda: True, spies["reboot"]),
                   owner_pairing=pairing, models=models)
  vpn = FakeVpn()
  app.router.add_get("/v1/vpn", vpn.manage, allow_head=False)
  app.router.add_post(r"/v1/vpn/{action:connect|stop|disconnect}", vpn.manage)
  return app, access, context, store, spies, vpn, models


def _expanded(app):
  """(method, path) of every route; a {name:a|b} route gives one path per choice."""
  found = set()
  for route in app.router.routes():
    if route.method == "HEAD":
      continue
    info = route.resource.get_info()
    pattern = info.get("pattern")
    if pattern is None:
      found.add((route.method, info.get("path", route.resource.canonical)))
      continue
    choices = re.findall(r"\(\?P<\w+>([a-z|]+)\)", pattern.pattern)
    if choices:
      prefix = route.resource.canonical.split("{", 1)[0]
      found |= {(route.method, prefix + choice) for choice in choices[0].split("|")}
    else:
      found.add((route.method, route.resource.canonical))
  return found


def test_every_route_is_in_the_table(tmp_path, monkeypatch):
  app = _world(tmp_path, monkeypatch)[0]
  routes = _expanded(app)
  assert not LINK_READS & LINK_WRITES
  assert routes <= LINK_READS | LINK_WRITES, routes - (LINK_READS | LINK_WRITES)
  assert (LINK_READS | LINK_WRITES) - routes == NOT_ROUTES
  assert ("POST", "/v1/stream") in LINK_READS and ("GET", "/v1/git/branches") in LINK_READS


def _url_path(path):
  return path.replace("{job_id}", "job1")


def _free_port():
  import socket
  with socket.socket() as probe:
    probe.bind(("127.0.0.1", 0))
    return probe.getsockname()[1]


def test_every_write_is_refused_for_every_client_and_nothing_moves(tmp_path, monkeypatch):
  app, access, context, store, spies, vpn, models = _world(tmp_path, monkeypatch)
  revision = store.document()["revision"]
  tailnet = _free_port()
  app[TAILNET_KEY] = tailnet

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0).start()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    await web.TCPSite(runner, "127.0.0.1", tailnet, ssl_context=context).start()
    loopback, wifi = (address[1] for address in runner.addresses[:2])
    clients = {
      "loopback": (f"http://127.0.0.1:{loopback}", {}),
      "wifi": (f"https://127.0.0.1:{wifi}", {}),
      "wifi-owner": (f"https://127.0.0.1:{wifi}", {"Authorization": f"Bearer {OWNER}"}),
      "vpn-owner": (f"https://127.0.0.1:{tailnet}", {"Authorization": f"Bearer {OWNER}"}),
    }
    try:
      async with ClientSession(connector=TCPConnector(ssl=False)) as client:
        for kind, (base, auth) in clients.items():
          for agent in ("KovaLink/1.0.37", "KovaLink/1.0.59", "KovaLink/1.1.0"):
            for method, path in sorted(LINK_WRITES):
              headers = {**auth, "User-Agent": agent}
              async with client.request(method, base + _url_path(path), json={"key": "display.onroad_screen_mode", "value": 1,
                                                                            "expectedRevision": revision}, headers=headers) as r:
                assert r.status == 403, (kind, agent, method, path, r.status)
                assert (await r.json())["error"]["code"] == "link_read_only", (kind, method, path)
          # an unknown change is refused too
          async with client.post(base + "/v1/anything/new", json={}, headers=auth) as r:
            assert r.status == 403
    finally:
      await runner.cleanup()
  asyncio.run(check())
  assert all(not spy.calls for spy in spies.values()), {k: v.calls for k, v in spies.items()}
  assert vpn.calls == [] and models.writes == []
  assert store.document()["revision"] == revision
  assert access.registry.digests() == (hashlib.sha256(OWNER.encode()).digest(),)


def test_reads_answer_as_before(tmp_path, monkeypatch):
  app, _access, context, _store, _spies, vpn, models = _world(tmp_path, monkeypatch)

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0).start()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    loopback, wifi = (address[1] for address in runner.addresses)
    try:
      async with ClientSession(connector=TCPConnector(ssl=False)) as client:
        for base, auth in ((f"http://127.0.0.1:{loopback}", {}), (f"https://127.0.0.1:{wifi}", {"Authorization": f"Bearer {OWNER}"})):
          async with client.get(base + "/v1/health", headers=auth) as r:
            body = await r.json()
            assert r.status == 200 and body["status"] == "ok"
          async with client.get(base + "/v1/kova-params", headers=auth) as r:
            doc = await r.json()
            assert r.status == 200 and doc["settings"] and all(s["access"] == "readOnly" for s in doc["settings"])
          async with client.get(base + "/v1/git/status", headers=auth) as r:
            status = await r.json()
            assert r.status == 200 and status["mutationEnabled"] is False and status["restartEnabled"] is False
            assert status["mutationBlock"] == "authorization" and status["head"]
          async with client.get(base + "/v1/git/log", headers=auth) as r:
            assert r.status == 200 and len((await r.json())["entries"]) == 1
          # the branches as last fetched: no fetch (this repository has no origin - a fetch would answer 503)
          async with client.get(base + "/v1/git/branches", headers=auth) as r:
            assert r.status == 200 and (await r.json()) == {"branches": []}
          async with client.get(base + "/v1/models", headers=auth) as r:
            assert r.status == 200 and (await r.json()) == {"authorized": False}
          async with client.get(base + "/v1/models/jobs/x", headers=auth) as r:
            assert r.status == 404
          async with client.get(base + "/v1/vpn", headers=auth) as r:
            assert r.status == 200
          # the camera offer is a read: no camera here -> 503 camera_unavailable, not link_read_only
          async with client.post(base + "/v1/stream", json={"sdp": "v=0", "cameras": ["road"]}, headers=auth) as r:
            assert r.status == 503 and (await r.json())["error"]["code"] == "camera_unavailable"
        async with client.get(f"https://127.0.0.1:{wifi}/v1/health", headers={"Authorization": f"Bearer {OWNER}"}) as r:
          body = await r.json()
          assert body["owner"] is True and body["ownerPairing"] is False and "ownerPairingAllowed" not in body
    finally:
      await runner.cleanup()
  asyncio.run(check())
  assert vpn.calls == ["GET", "GET"] and models.writes == []


@pytest.mark.parametrize("path", ["/v1/kova-params/update", "/v1/git/apply", "/v1/device/restart", "/v1/owner/confirm"])
def test_head_and_odd_methods_do_not_reach_a_write(tmp_path, monkeypatch, path):
  app, *_ = _world(tmp_path, monkeypatch)

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0).start()
    base = f"http://127.0.0.1:{runner.addresses[0][1]}"
    try:
      async with ClientSession() as client:
        for method in ("PUT", "PATCH", "DELETE"):
          async with client.request(method, base + path, json={}) as r:
            assert r.status == 403, (method, path, r.status)
    finally:
      await runner.cleanup()
  asyncio.run(check())
