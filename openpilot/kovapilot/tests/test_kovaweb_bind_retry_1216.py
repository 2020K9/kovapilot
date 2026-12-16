"""kovaweb's listener is bound again at the same Wi-Fi address after a failed bind (kova_kovaweb_1216_fix2 [인증 고침 A4], 비서실장님
12/16 18:4x 코드 검토: gateway/lan.serve_lan bound kovaweb only when the address changed - one failed bind left the page off at
that address until the address changed).

serve_lan with a real Wi-Fi address on lo (127.0.0.2/8, as test_kovaweb_auth_1216) and a short round (lan.WATCH_SECONDS); the
kovaweb bind fails on purpose (lan._start_sock_site for the kovaweb port):
- the first bind fails, the address stays: the next round binds it and the page answers; the failure is told once;
- it keeps failing at the same address: tried every round, told once, KovaLink answers all along;
- the address changes: kovaweb moves with KovaLink (the old address is closed) - as before;
- KovaLink's own bind fails: its failure is told apart, kovaweb waits for it (its guard needs that address), then both answer.
KOVA: 웹 bind 실패 → 주소 그대로 다음 고리에 켜짐 · 같은 주소 알림 한 번 · 주소 바뀜 그대로 · 링크 실패와 따로.
"""
import asyncio
import ipaddress
import socket
from contextlib import suppress

import pytest
from aiohttp import ClientError, ClientSession, ClientTimeout, TCPConnector

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.kovaweb.app import create_web_app
from openpilot.kovapilot.gateway.kovaweb.sessions import WebSessions
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend

A, B = ipaddress.IPv4Interface("127.0.0.2/8"), ipaddress.IPv4Interface("127.0.0.3/8")


def _free_port():
  with socket.socket() as probe:
    probe.bind(("127.0.0.1", 0))
    return probe.getsockname()[1]


class Binds:
  """lan._start_sock_site, failing for the chosen ports while they are listed."""

  def __init__(self, monkeypatch):
    self.real = lan._start_sock_site
    self.failing: set[int] = set()
    self.tries: list[tuple[str, int]] = []
    monkeypatch.setattr(lan, "_start_sock_site", self)

  async def __call__(self, runner, address, port, context):
    self.tries.append((str(address.ip), port))
    if port in self.failing:
      raise OSError(98, "Address already in use")
    return await self.real(runner, address, port, context)


class World:
  def __init__(self, tmp_path, monkeypatch):
    self.access, self.context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
    monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (ipaddress.IPv4Network("127.0.0.0/8"),))
    monkeypatch.setattr(lan, "WIFI_INTERFACE", "lo")
    monkeypatch.setattr(lan, "WATCH_SECONDS", 0.05, raising=False)  # (raising=False: the form of a serve_lan without it, 2 s rounds)
    self.address = [A]
    monkeypatch.setattr(lan, "wifi_address", lambda: self.address[0])
    self.binds = Binds(monkeypatch)
    self.errors = []
    self.port, self.web_port = _free_port(), _free_port()

  def serve(self):
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=self.access)
    return lan.serve_lan(app, self.port, self.context, lambda: self.errors.append(self.address[0]),
                         web_app=create_web_app(self.access, WebSessions(None)), web_port=self.web_port)


def _run(world, scenario):
  async def go():
    task = asyncio.create_task(world.serve())
    try:
      async with ClientSession(connector=TCPConnector(ssl=False), timeout=ClientTimeout(total=2)) as client:
        async def answers(address, port):
          try:
            async with client.get(f"https://{address.ip}:{port}/" + ("api/session" if port == world.web_port else "v1/health")) as r:
              return r.status == 200
          except (ClientError, OSError, TimeoutError):
            return False

        async def until(check, seconds=5):
          async with asyncio.timeout(seconds):
            while not await check():
              if task.done():
                task.result()
              await asyncio.sleep(0.02)
        await scenario(answers, until)
    finally:
      task.cancel()
      with suppress(asyncio.CancelledError):
        await task
  asyncio.run(go())


def _web_tries(world, address):
  return sum(1 for ip, port in world.binds.tries if ip == str(address.ip) and port == world.web_port)


def test_a_failed_kovaweb_bind_is_tried_again_at_the_same_address(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  world.binds.failing.add(world.web_port)

  async def scenario(answers, until):
    await until(lambda: answers(A, world.port))
    await until(lambda: asyncio.sleep(0, _web_tries(world, A) >= 1))
    assert not await answers(A, world.web_port) and world.errors == [A]
    world.binds.failing.clear()  # whatever held the port let it go; the address is the same
    await until(lambda: answers(A, world.web_port))
    assert world.address[0] == A and world.errors == [A] and _web_tries(world, A) >= 2
  _run(world, scenario)


def test_a_kovaweb_bind_that_keeps_failing_is_told_once_and_kovalink_answers(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  world.binds.failing.add(world.web_port)

  async def scenario(answers, until):
    await until(lambda: answers(A, world.port))
    await until(lambda: asyncio.sleep(0, _web_tries(world, A) >= 5))
    assert world.errors == [A] and await answers(A, world.port) and not await answers(A, world.web_port)
  _run(world, scenario)


def test_kovaweb_moves_with_the_address_as_before(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(answers, until):
    await until(lambda: answers(A, world.web_port))
    world.address[0] = B
    await until(lambda: answers(B, world.web_port))
    assert await answers(B, world.port) and not await answers(A, world.web_port) and not await answers(A, world.port)
    assert world.errors == []
  _run(world, scenario)


def test_kovalink_failing_is_told_apart_and_kovaweb_waits_for_it(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  world.binds.failing.add(world.port)

  async def scenario(answers, until):
    await until(lambda: asyncio.sleep(0, sum(1 for ip, port in world.binds.tries if port == world.port) >= 3))
    assert world.errors == [A] and _web_tries(world, A) == 0 and world.access.address is None
    world.binds.failing.clear()
    await until(lambda: answers(A, world.web_port))
    assert await answers(A, world.port) and world.errors == [A] and world.access.address == A
  _run(world, scenario)


@pytest.mark.parametrize("seconds", [2])
def test_the_round_is_as_it_was(seconds):
  assert lan.WATCH_SECONDS == seconds
