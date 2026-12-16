"""A recovery in the middle of a login or an app connection (kova_kovaweb_1216_fix3 [인증 고침 A6] - 비서실장님 12/16 20:54·21:00
independent review of 96efa99f3, their component repro reproduce-a1-race.py: the app code's generation was checked
(app_link.py:107), then add_reader stopped; the recovery ran to its end (generation 0 -> 1, owners and readers cleared); the
confirm went on and the registry wrote the token with the generation current at the write (1) - so a token from a code made
before the recovery passed after it: old_code_generation 0, current_generation 1, confirmation_succeeded True,
reader_valid_after_recovery True).

Now the generation a credential was authorized in goes to its record (OwnerRegistry.register, WebSessions.create:
expected_generation) and is compared and written under the record's folder lock - the lock AuthGeneration.bump takes: the entry
written first is ended by the bump, a bump first refuses the entry (the app: 410 app_link_expired with no token; the web login:
410 owner_pairing_expired with no session). The pause stands where theirs did (add_reader's entry; for the web login
WebSessions.create's), passes every argument on, and is checked to have stopped and gone on. The recovery here never cancels the
live app code (the generation alone refuses it). Through the real gateway app and the real kovaweb app (TLS listeners).
Their scenes -> these tests: pause at add_reader + bump/clear + resume -> test_a_recovery_between_the_app_code_check_and_its_record
_gives_no_token (HTTP) and test_the_registry_form_of_the_reviewers_scene (their objects); the other order -> test_an_app_token
_recorded_before_the_recovery_is_ended_by_it; the same gap for the web login -> test_a_recovery_between_a_login_code_check_and_its
_session_gives_no_session.
KOVA: 확인과 기록 사이에 복구가 끼면 기록 0(이름 붙은 거절) · 기록이 먼저면 복구가 끝냄 · 웹 로그인도 같은 꼴 · 공개 조회 그대로.
"""
import asyncio
import threading

import pytest

from openpilot.kovapilot.gateway.app_link import AppLink, AppLinkExpired
from openpilot.kovapilot.gateway.auth_generation import GENERATION_FILE, AuthGeneration, GenerationChanged
from openpilot.kovapilot.gateway.lan import LanAccess
from openpilot.kovapilot.gateway.owner_registry import READER_FILE, OwnerRegistry
from openpilot.kovapilot.tests.test_kovaweb_app_link_1216 import KOVALINK, SCREEN_CODE, World, _run


class Pause:
  """Stops the first call where the reviewer's pause stood until released, passing every argument on (expected_generation too)."""

  def __init__(self, call):
    self.call, self.calls = call, []
    self.stopped, self.release, self.resumed = threading.Event(), threading.Event(), threading.Event()

  def __call__(self, *args, **kwargs):
    self.calls.append((args, kwargs))
    first = len(self.calls) == 1
    if first:
      self.stopped.set()
      assert self.release.wait(20)
    try:
      return self.call(*args, **kwargs)
    finally:
      if first:
        self.resumed.set()


def test_a_recovery_between_the_app_code_check_and_its_record_gives_no_token(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  made, real_token = [], world.link.new_token
  world.link.new_token = lambda: made.append(real_token()) or made[-1]
  pause = Pause(world.access.add_reader)
  monkeypatch.setattr(world.access, "add_reader", pause)

  async def scenario(c):
    cookie = await c.login()
    code = (await c.app_code(cookie))["code"]
    confirm = asyncio.ensure_future(c.kovalink_confirm(code))
    assert await asyncio.to_thread(pause.stopped.wait, 20)  # past the generation check, at the record
    recovered = await c.login(mode="recover")  # another page: generation 0 -> 1, owners and readers cleared (no app code cancel)
    pause.release.set()
    status, data, _ = await confirm
    assert pause.resumed.is_set()
    assert status == 410 and data["error"]["code"] == "app_link_expired" and "token" not in data, (status, data)
    assert pause.calls[0][1].get("expected_generation") == 0 and world.access.generation.current() == 1
    assert world.access.reader_secrets == () and world.link.connected() == 0  # no reader of this generation, none counted
    # the token made then: refused where a token is needed (the VPN listener, a token sent on the Wi-Fi)
    assert (await c.read(c.vpn, "/v1/health", made[0]))[0] == 401
    assert (await c.read(c.wifi, "/v1/health", made[0]))[0] == 401
    assert (await c.call("GET", c.wifi + "/v1/health", headers=KOVALINK))[0] == 200  # the public state, no token, as before
    status, data, _ = await c.kovalink_confirm((await c.app_code(recovered))["code"])  # a new code after the recovery
    assert status == 200 and (await c.read(c.vpn, "/v1/health", data["token"]))[0] == 200
    assert world.link.connected() == 1
  _run(world, scenario)


def test_an_app_token_recorded_before_the_recovery_is_ended_by_it(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(c):
    cookie = await c.login()
    status, data, _ = await c.kovalink_confirm((await c.app_code(cookie))["code"])
    token = data["token"]
    assert status == 200 and (await c.read(c.vpn, "/v1/health", token))[0] == 200
    await c.login(mode="recover")
    assert (await c.read(c.vpn, "/v1/health", token))[0] == 401
    assert (await c.read(c.wifi, "/v1/health", token))[0] == 401
    assert world.link.connected() == 0
  _run(world, scenario)


def test_the_registry_form_of_the_reviewers_scene(tmp_path):
  """Their objects as they wrote them (LanAccess, AppLink, a pause at add_reader, bump and the two clears, no code cancel)."""
  folder = tmp_path / "identity"
  folder.mkdir(mode=0o700)
  access = LanAccess(None, owner_file=folder / "owner.sha256", reader_file=folder / READER_FILE)
  link = AppLink(access, new_code=lambda: "123456")
  code, _ = link.start()
  pause, result = Pause(access.add_reader), {}
  access.add_reader = pause

  def confirm():
    try:
      result["token"] = link.confirm(code)
    except AppLinkExpired:
      result["refused"] = True

  thread = threading.Thread(target=confirm)
  thread.start()
  try:
    assert pause.stopped.wait(20)
    access.generation.bump()
    access.registry.clear()
    access.readers.clear()
  finally:
    pause.release.set()
    thread.join(20)
  assert not thread.is_alive() and pause.resumed.is_set()
  assert result == {"refused": True}  # the named refusal - no token
  assert link.generation == 0 and access.generation.current() == 1
  assert access.reader_secrets == () and link.connected() == 0


def test_a_recovery_between_a_login_code_check_and_its_session_gives_no_session(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  pause = Pause(world.sessions.create)
  monkeypatch.setattr(world.sessions, "create", pause)

  async def scenario(c):
    world.clock.now += 5
    assert (await c.web("/api/pair/start", {}))[0] == 200
    login = asyncio.ensure_future(c.web("/api/pair/confirm", {"code": SCREEN_CODE, "mode": "add"}))
    assert await asyncio.to_thread(pause.stopped.wait, 20)  # the screen code is right, the session not written yet
    recovered = await c.login(mode="recover")
    pause.release.set()
    status, data, cookie = await login
    assert pause.resumed.is_set()
    assert status == 410 and data["error"]["code"] == "owner_pairing_expired" and cookie is None, (status, data)
    assert pause.calls[0][1]["expected_generation"] == 0 and pause.calls[1][1]["expected_generation"] == 1
    assert world.sessions.count() == 1 and world.sessions.lookup(recovered) is not None
    assert (await c.web("/api/app-link", None, recovered))[0] == 200
  _run(world, scenario)


def test_a_login_before_the_recovery_is_ended_by_it(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(c):
    cookie = await c.login()
    assert (await c.web("/api/app-link", None, cookie))[0] == 200
    recovered = await c.login(mode="recover")
    assert (await c.web("/api/app-link", None, cookie))[0] == 401
    assert (await c.web("/api/app-link", None, recovered))[0] == 200
  _run(world, scenario)


def test_a_record_refuses_an_entry_authorized_before_the_generation_moved_on(tmp_path):
  folder = tmp_path / "identity"
  folder.mkdir(mode=0o700)
  generation = AuthGeneration(folder / GENERATION_FILE)
  registry = OwnerRegistry(folder / READER_FILE, generation)
  registry.register(b"\x01" * 32, expected_generation=0)
  generation.bump()
  before = (folder / READER_FILE).read_bytes()
  with pytest.raises(GenerationChanged):
    registry.register(b"\x02" * 32, expected_generation=0)
  assert (folder / READER_FILE).read_bytes() == before and registry.digests() == ()
  registry.register(b"\x03" * 32, expected_generation=1)
  registry.register(b"\x04" * 32)  # no expected generation: the current one, as before
  assert set(registry.digests()) == {b"\x03" * 32, b"\x04" * 32}
