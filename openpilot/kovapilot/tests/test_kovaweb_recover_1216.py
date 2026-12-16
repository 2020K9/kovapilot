"""kovaweb lost-phone recovery that fails in the middle (kova_kovaweb_1216_fix2 [인증 고침 A3], 비서실장님 12/16 18:4x 코드 검토:
kovaweb/pairing.py recover = registry.clear, then sessions.create(replace_all) - the second failing answered 503 with the old
KovaLink tokens gone but the lost phone's web session alive).

Now the recovery moves the security generation on first (one atomic write, gateway/auth_generation.py), then empties the owner
registry and makes the new session. Each step gets an OSError here:
- the generation write fails: nothing changed (503) - the old token and session still work, as before the code was typed;
- a later step fails: 503 for this login only, and from the moment the generation moved on, the old KovaLink owner token (over
  the Wi-Fi and the VPN listeners) and the old web session never pass again - asked over the real listeners;
- a recovery again with a new code then works; 'add' is as it was (nothing of the others moves, a failure changes nothing).
KOVA: 복구 = 세대 먼저(한 번에) → 지우기 → 새 세션 · 단계마다 OSError → 옛 것 한 번도 안 통함 · 다시 하면 됨 · 더하기 그대로.
"""
import asyncio
import ipaddress
import json
import os
import socket

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSIONS_FILE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.lan import TAILNET_KEY
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend

OLD_TOKEN = "ab" * 32
CODE = "246810"


class Clock:
  def __init__(self):
    self.now = 100.0

  def __call__(self):
    return self.now


class Fails:
  """An OSError from the wrapped call while on."""

  def __init__(self, call, when=lambda *a, **k: True):
    self.call, self.when, self.on, self.calls = call, when, True, 0

  def __call__(self, *args, **kwargs):
    self.calls += 1
    if self.on and self.when(*args, **kwargs):
      raise OSError("the disk refused")
    return self.call(*args, **kwargs)


class World:
  """A comma in automatic Wi-Fi mode: one KovaLink owner (paired before kovaweb) and the lost phone's web session."""

  def __init__(self, tmp_path, monkeypatch):
    self.identity = prepare_tls_identity(tmp_path / "identity")
    self.access, self.context = lan.load_lan_config(self.identity, require_token=False)
    self.access.address = ipaddress.IPv4Interface("127.0.0.1/32")
    monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (self.access.address.network,))
    self.access.set_owner(OLD_TOKEN, replace=False)
    self.sessions = WebSessions(self.identity / SESSIONS_FILE)
    self.old_session = self.sessions.create("lost phone")
    self.clock, self.shown = Clock(), []
    self.pairing = OwnerPairing(self.access, lambda: True, self.shown.append, clock=self.clock, new_code=lambda: CODE)
    self.web = create_web_app(self.access, self.sessions, parts=[owner_part(self.pairing, None, self.access.registry)])
    self.link = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=self.access)
    with socket.socket() as probe:
      probe.bind(("127.0.0.1", 0))
      self.tailnet = probe.getsockname()[1]
    self.link[TAILNET_KEY] = self.tailnet


def _run(world, scenario):
  async def go():
    web_runner, link_runner = web.AppRunner(world.web), web.AppRunner(world.link)
    await web_runner.setup()
    await link_runner.setup()
    await web.TCPSite(web_runner, "127.0.0.1", 0, ssl_context=world.context).start()
    await web.TCPSite(link_runner, "127.0.0.1", 0, ssl_context=world.context).start()
    await web.TCPSite(link_runner, "127.0.0.1", world.tailnet, ssl_context=world.context).start()
    page = f"https://127.0.0.1:{web_runner.addresses[0][1]}"
    wifi, vpn = f"https://127.0.0.1:{link_runner.addresses[0][1]}", f"https://127.0.0.1:{world.tailnet}"
    try:
      async with ClientSession(connector=TCPConnector(ssl=False)) as client:
        async def post(path, body):
          async with client.post(page + path, json=body, headers={"Origin": page}) as r:
            return r.status, await r.json(), (r.cookies[COOKIE].value if COOKIE in r.cookies else None)

        async def logged_in(secret):
          async with client.get(page + "/api/session", headers={"Cookie": f"{COOKIE}={secret}"}) as r:
            return (await r.json())["loggedIn"]

        async def old():
          """(the lost phone's web session, a change with it, its KovaLink owner token over the Wi-Fi, over the VPN)"""
          bearer = {"Authorization": f"Bearer {OLD_TOKEN}"}
          async with client.get(wifi + "/v1/health", headers=bearer) as r:
            over_wifi = r.status
          async with client.get(vpn + "/v1/kova-params", headers=bearer) as r:
            over_vpn = r.status
          # a change with the old session to a route that changes nothing: 401 when it is no session, 404 when it still is one
          headers = {"Origin": page, "Cookie": f"{COOKIE}={world.old_session}", CSRF_HEADER: csrf_token(world.old_session)}
          async with client.post(page + "/api/nothing-here", json={}, headers=headers) as r:
            change = r.status
          return await logged_in(world.old_session), change, over_wifi, over_vpn

        await scenario(post, old, logged_in)
    finally:
      await link_runner.cleanup()
      await web_runner.cleanup()
  asyncio.run(go())


async def _recover(world, post):
  world.clock.now += 5  # a new code after the 3 seconds between codes
  status, _, _ = await post("/api/pair/start", {})
  assert status == 200 and world.shown[-1] == CODE
  return await post("/api/pair/confirm", {"code": CODE, "mode": "recover"})


@pytest.mark.parametrize("step", ["owners", "session"])
def test_a_recovery_failing_after_the_code_leaves_no_old_credential(tmp_path, monkeypatch, step):
  """The owner registry cannot be emptied / the new session cannot be written: 503, and the old token and session are dead."""
  world = World(tmp_path, monkeypatch)
  if step == "owners":
    fails = Fails(world.access.registry.clear)
    monkeypatch.setattr(world.access.registry, "clear", fails)
  else:
    fails = Fails(world.sessions.create, when=lambda *a, replace_all=False, **k: replace_all)
    monkeypatch.setattr(world.sessions, "create", fails)

  async def scenario(post, old, logged_in):
    assert await old() == (True, 404, 200, 200)
    status, body, cookie = await _recover(world, post)
    assert status == 503 and cookie is None and fails.calls == 1, (status, body)
    for _ in range(3):  # never once again
      assert await old() == (False, 401, 401, 401)
    fails.on = False
    status, body, cookie = await _recover(world, post)
    assert status == 200 and body == {"loggedIn": True, "mode": "recover"} and await logged_in(cookie)
    assert await old() == (False, 401, 401, 401)
  _run(world, scenario)
  assert world.access.registry.digests() == () and world.sessions.count() == 1


def test_the_generation_write_failing_changes_nothing(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  fails = Fails(world.sessions.generation.bump)
  monkeypatch.setattr(world.sessions.generation, "bump", fails)

  async def scenario(post, old, logged_in):
    status, _, cookie = await _recover(world, post)
    assert status == 503 and cookie is None and fails.calls == 1
    # as before the code: the old owner token and the session work
    assert await old() == (True, 404, 200, 200)
  _run(world, scenario)
  assert not (world.identity / "kova_auth_generation.json").exists()
  assert len(world.access.registry.digests()) == 1


def test_a_cleared_registry_is_not_needed_the_generation_ends_the_old_entries(tmp_path, monkeypatch):
  """The owner registry keeps the old entry (its clear failed), yet the entry authorizes nothing in the new generation."""
  world = World(tmp_path, monkeypatch)
  monkeypatch.setattr(world.access.registry, "clear", Fails(world.access.registry.clear))

  async def scenario(post, old, logged_in):
    status, _, _ = await _recover(world, post)
    assert status == 503
  _run(world, scenario)
  entries = json.loads((world.identity / "owner.sha256").read_text())["owners"]
  assert len(entries) == 1 and world.access.registry.digests() == ()
  assert world.sessions.generation.current() == 1 and world.access.generation.current() == 1
  assert not world.access.is_owner([f"Bearer {OLD_TOKEN}"]) and world.sessions.lookup(world.old_session) is None


def test_add_is_as_it_was(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  fails = Fails(world.sessions.create)
  monkeypatch.setattr(world.sessions, "create", fails)

  async def scenario(post, old, logged_in):
    world.clock.now += 5
    await post("/api/pair/start", {})
    status, _, cookie = await post("/api/pair/confirm", {"code": CODE, "mode": "add"})
    assert status == 503 and cookie is None
    assert await old() == (True, 404, 200, 200)
    fails.on = False
    world.clock.now += 5
    await post("/api/pair/start", {})
    status, body, cookie = await post("/api/pair/confirm", {"code": CODE, "mode": "add"})
    assert status == 200 and body["mode"] == "add" and await logged_in(cookie) and await logged_in(world.old_session)
  _run(world, scenario)
  assert world.sessions.generation.current() == 0 and len(world.access.registry.digests()) == 1


@pytest.mark.parametrize("bad", ["broken", "unsafe", "symlink"])
def test_an_untrusted_generation_file_authorizes_nothing_until_a_recovery(tmp_path, monkeypatch, bad):
  world = World(tmp_path, monkeypatch)
  path = world.identity / "kova_auth_generation.json"
  if bad == "symlink":
    (world.identity / "elsewhere.json").write_text(json.dumps({"version": 1, "generation": 0}))
    os.symlink(world.identity / "elsewhere.json", path)
  else:
    path.write_text("{" if bad == "broken" else json.dumps({"version": 1, "generation": 0}))
    path.chmod(0o600 if bad == "broken" else 0o644)

  async def scenario(post, old, logged_in):
    assert await old() == (False, 401, 401, 401)
    world.clock.now += 5
    await post("/api/pair/start", {})
    status, _, _ = await post("/api/pair/confirm", {"code": CODE, "mode": "add"})
    assert status == 503  # no session is made in a generation nobody can read
    status, _, cookie = await _recover(world, post)
    assert status == 200 and await logged_in(cookie)
    assert await old() == (False, 401, 401, 401)
  _run(world, scenario)
  assert not path.is_symlink() and path.stat().st_mode & 0o777 == 0o600
  assert world.sessions.generation.current() > 1


def test_the_web_sessions_and_the_kovalink_tokens_read_one_generation(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  assert world.sessions.generation.path == world.access.generation.path == world.identity / "kova_auth_generation.json"
  assert world.access.registry.generation is world.access.generation
  # the gateway hands its own (gateway/__main__.py): the very same object
  assert WebSessions(world.identity / SESSIONS_FILE, generation=world.access.generation).generation is world.access.generation
