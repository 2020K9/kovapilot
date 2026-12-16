"""kovaweb owner registration (kova_kovaweb_1216): the comma-screen code (expiry, 5 tries), add vs recovery (D2), D1 B switch.

KOVA: 등록 — 만료·시도 제한 그대로 · 더하기는 옛 것 그대로 · 분실 복구 = 옛 링크 토큰·웹 세션 전부 무효(맞는 코드 뒤에만) ·
같은 Wi-Fi 만(VPN 0) · D1 무답 B(멈춤·시동 끔만), 스위치 하나로 A.
"""
import asyncio
import ipaddress
from types import SimpleNamespace as NS

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.gateway import lan, pairing_stop
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSIONS_FILE, WebSessions
from openpilot.kovapilot.gateway.owner_pairing import CODE_SECONDS, MAX_ATTEMPTS, OwnerPairing
from openpilot.kovapilot.gateway.pairing_stop import SERVICES, PairingStop
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity

NOW = 10**11
OLD_TOKEN = "ab" * 32


class Clock:
  def __init__(self):
    self.now = 100.0

  def __call__(self):
    return self.now


class SM(dict):
  def update(self, timeout):
    assert timeout == 0


def _car(moving: bool):
  sm = SM(carState=NS(canValid=True, standstill=not moving, vEgo=13.0 if moving else 0.0, gearShifter="drive" if moving else "park",
                      brakePressed=False),
          carControl=NS(enabled=moving, latActive=moving, longActive=moving), selfdriveState=NS(enabled=moving, active=moving))
  sm.alive = dict.fromkeys(SERVICES, True)
  sm.valid = sm.alive.copy()
  sm.logMonoTime = dict.fromkeys(SERVICES, NOW)
  return sm


class World:
  """A comma in automatic Wi-Fi mode with one KovaLink owner (paired before) and one web session."""

  def __init__(self, tmp_path, monkeypatch, allowed=None, state=None):
    identity = prepare_tls_identity(tmp_path / "identity")
    self.access, self.context = lan.load_lan_config(identity, require_token=False)
    self.access.address = ipaddress.IPv4Interface("127.0.0.1/32")
    monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (self.access.address.network,))
    self.access.set_owner(OLD_TOKEN, replace=False)
    self.sessions = WebSessions(identity / SESSIONS_FILE)
    self.old_session = self.sessions.create("old phone")
    self.clock, self.shown, self.offroad = Clock(), [], [True]
    self.pairing = OwnerPairing(self.access, allowed or (lambda: self.offroad[0]), self.shown.append, clock=self.clock,
                                new_code=lambda: "246810")
    self.app = create_web_app(self.access, self.sessions, parts=[owner_part(self.pairing, state, self.access.registry)])

  def old_token_valid(self):
    return self.access.is_owner([f"Bearer {OLD_TOKEN}"])

  def old_session_valid(self):
    return self.sessions.lookup(self.old_session) is not None


def _run(world, scenario):
  async def go():
    runner = web.AppRunner(world.app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=world.context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async def post(path, body, cookie=None):
          headers = {"Origin": origin}
          if cookie:
            from openpilot.kovapilot.gateway.kovaweb.sessions import csrf_token
            headers.update({"Cookie": f"{COOKIE}={cookie}", CSRF_HEADER: csrf_token(cookie)})
          async with client.post(path, json=body, headers=headers) as r:
            return r.status, await r.json(), (r.cookies[COOKIE].value if COOKIE in r.cookies else None)
        await scenario(post, client)
    finally:
      await runner.cleanup()
  asyncio.run(go())


def test_add_keeps_every_other_owner(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(post, client):
    status, body, _ = await post("/api/pair/start", {})
    assert (status, body) == (200, {"expiresIn": CODE_SECONDS}) and world.shown == ["246810"]
    status, body, _ = await post("/api/pair/confirm", {"code": "111111", "mode": "add"})
    assert status == 403 and body["error"]["remainingAttempts"] == MAX_ATTEMPTS - 1
    status, body, secret = await post("/api/pair/confirm", {"code": "246810", "mode": "add"})
    assert status == 200 and body == {"loggedIn": True, "mode": "add"} and secret
    assert world.sessions.lookup(secret) is not None
    assert world.shown[-1] is None  # the code is gone from the comma screen and used up
    status, body, _ = await post("/api/pair/confirm", {"code": "246810", "mode": "add"})
    assert status == 410
  _run(world, scenario)
  assert world.old_token_valid() and world.old_session_valid()


def test_recovery_ends_every_old_token_and_session(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  assert world.old_token_valid() and world.old_session_valid()
  other = world.sessions.create("third")

  async def scenario(post, client):
    await post("/api/pair/start", {})
    status, body, secret = await post("/api/pair/confirm", {"code": "246810", "mode": "recover"})
    assert status == 200 and body["mode"] == "recover"
    assert world.sessions.lookup(secret) is not None
    # the old session cannot change anything any more
    status, body, _ = await post("/api/logout", {}, cookie=world.old_session)
    assert status == 401
  _run(world, scenario)
  assert not world.old_token_valid() and not world.old_session_valid() and world.sessions.lookup(other) is None
  assert world.access.registry.digests() == ()
  assert world.sessions.count() == 1


def test_nothing_is_reset_before_a_right_code(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(post, client):
    # asking for a code alone resets nothing
    assert (await post("/api/pair/start", {}))[0] == 200
    assert world.old_token_valid() and world.old_session_valid()
    # wrong codes until the code is used up: nothing reset
    for _ in range(MAX_ATTEMPTS - 1):
      assert (await post("/api/pair/confirm", {"code": "000000", "mode": "recover"}))[0] == 403
    assert (await post("/api/pair/confirm", {"code": "000000", "mode": "recover"}))[0] == 410
    assert (await post("/api/pair/confirm", {"code": "246810", "mode": "recover"}))[0] == 410
    assert world.old_token_valid() and world.old_session_valid()
    # an expired code: nothing reset
    world.clock.now += 10
    assert (await post("/api/pair/start", {}))[0] == 200
    world.clock.now += CODE_SECONDS
    assert (await post("/api/pair/confirm", {"code": "246810", "mode": "recover"}))[0] == 410
    assert world.old_token_valid() and world.old_session_valid()
    # bad requests
    for bad in ({}, {"code": 246810}, {"code": "24681"}, {"code": "246810", "mode": "wipe"}, {"code": "246810", "x": 1}):
      assert (await post("/api/pair/confirm", bad))[0] == 400
  _run(world, scenario)
  assert world.old_token_valid() and world.old_session_valid()


def test_a_code_every_three_seconds_at_most(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(post, client):
    assert (await post("/api/pair/start", {}))[0] == 200
    assert (await post("/api/pair/start", {}))[0] == 429
    world.clock.now += 3
    assert (await post("/api/pair/start", {}))[0] == 200
  _run(world, scenario)


@pytest.mark.parametrize("switch", [False, True])
def test_d1_code_while_moving_only_with_the_switch(tmp_path, monkeypatch, switch):
  """D1 (unanswered = B): moving, the code is not shown nor taken; CODE_WHILE_MOVING True (A) shows and takes it."""
  monkeypatch.setattr(pairing_stop, "CODE_WHILE_MOVING", switch)
  sm = _car(moving=True)
  state = PairingStop(lambda: False, sm, lambda: NOW)
  world = World(tmp_path, monkeypatch, allowed=state, state=state)

  async def scenario(post, client):
    status, body, _ = await post("/api/pair/start", {})
    if not switch:
      assert status == 409 and body["error"]["code"] == "owner_pairing_not_stopped" and world.shown == []
      # stopped in Park: the same code path works (B)
      sm["carState"].standstill, sm["carState"].vEgo, sm["carState"].gearShifter = True, 0.0, "park"
      for name in ("carControl", "selfdriveState"):
        for field in vars(sm[name]):
          setattr(sm[name], field, False)
      status, body, _ = await post("/api/pair/start", {})
    assert status == 200
    assert (await post("/api/pair/confirm", {"code": "246810", "mode": "add"}))[0] == 200
  _run(world, scenario)


def test_session_state_tells_the_page_about_registration(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(post, client):
    async with client.get("/api/session") as r:
      body = await r.json()
    assert body["parts"] == ["owner"] and body["pairing"] == {"available": True, "allowed": True}
    world.offroad[0] = False
    async with client.get("/api/session") as r:
      assert (await r.json())["pairing"]["allowed"] is False
  _run(world, scenario)
