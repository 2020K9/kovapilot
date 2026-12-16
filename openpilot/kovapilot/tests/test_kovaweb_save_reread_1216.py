"""kovaweb saves, every write read back (kova_kovaweb_1216_fix3 [검토 고침 S4] - 비서실장님 12/16 19:47·20:0x independent review of
e56ef65ef: a DisableUpdates put that did not write still answered 'immediate', moved the revision and dropped the downloaded
update - automatic updates stayed on while the ready overlay, UpdateAvailable and UpdaterFetchAvailable were gone).

The stock Params.put returns without writing on an I/O error, so a save stands only once it reads back: KovaParams (immediate,
reserved, openpilot longitudinal, cancel - the revision) and DisableUpdates (automatic updates). This fake Params does what a real
write can do (silent, after, raise - see test_kova_params_boot_reread_1216). For each: the answer, the revision and what is outside
KovaParams (DisableUpdates, UpdateAvailable, UpdaterFetchAvailable, the overlay ready file) are what reads back - a write that
landed stands (also when an error came after it), one that did not is a failed save (503 save_failed with its reason) with the
revision and everything outside as they were; what cannot be put back (the downloaded update) goes only once DisableUpdates and the
revision both read back. The page has a Korean line for every reason.
KOVA: 웹 저장 — 조용한 실패·쓴 뒤 오류·안 쓰고 오류 → 응답·revision·곁일 = 다시 읽은 실제 상태 · 되돌릴 수 없는 곁일은 둘 다 확인 뒤.
"""
import ast
import asyncio
import inspect
import ipaddress
import re
import textwrap
from copy import deepcopy
from pathlib import Path

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.config import kova_params
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, WRITE_FAILED_REASONS, KovaParamsStore, KovaParamsWriteFailed)
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.auto_update import KEY as AUTO_UPDATE_KEY, AutoUpdate
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.kovaweb.settings import WebSettings, settings_part
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, PARAM as NATIVE_PARAM, NativeLongitudinal
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity

CONTRACTS = ("silent", "after", "raise")
OUTSIDE = ("DisableUpdates", "UpdateAvailable", "UpdaterFetchAvailable")  # the Params auto_update.save touches (+ the ready file)
STATIC = Path(kova_params.__file__).parent.parent / "gateway" / "kovaweb" / "static"
HANGUL = re.compile(r"[가-힣]")


class Params:
  """plan[key] = what the next puts of key do: ok, silent (not written, returns), after (written, then an error), raise."""

  def __init__(self):
    self.values = {"DisableUpdates": False, "UpdateAvailable": True, "UpdaterFetchAvailable": True}
    self.plan = {}

  def get(self, key, *args, **kwargs):
    return deepcopy(self.values.get(key))

  def put(self, key, value, block=False):
    action = self.plan[key].pop(0) if self.plan.get(key) else "ok"
    if action == "silent":
      return None
    if action == "raise":
      raise OSError(f"cannot write {key}")
    self.values[key] = deepcopy(value)
    if action == "after":
      raise OSError(f"{key} written, then an error")

  def get_bool(self, key, *args, **kwargs):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value), block)


class Backend:
  def __init__(self, params):
    self.params = params

  def get(self, key):
    return self.params.get(key)

  def put(self, key, value, block=False):
    self.params.put(key, value, block)


class World:
  def __init__(self, tmp_path):
    self.params = Params()
    self.store = KovaParamsStore(Backend(self.params))
    self.store.initialize_storage()
    self.staging = tmp_path / "safe_staging"
    (self.staging / "finalized").mkdir(parents=True)
    self.ready = self.staging / "finalized" / ".overlay_consistent"
    self.ready.write_text("")
    self.native = NativeLongitudinal(self.params, lambda: (True, self.params.get_bool(NATIVE_PARAM)), lambda: False)
    self.auto_update = AutoUpdate(self.params, root=str(self.staging))
    self.web = WebSettings(self.store, native=self.native, auto_update=self.auto_update)

  def outside(self):
    return tuple(self.params.get_bool(key) for key in OUTSIDE) + (self.ready.exists(),)

  def revision(self):
    return self.store.web_state()["revision"]

  def save(self, call):
    try:
      return call()
    except OSError as exc:
      return exc


DROPPED = (True, False, False, False)  # automatic updates off: DisableUpdates, the update dropped (flags, ready file)


@pytest.mark.parametrize("contract", CONTRACTS)
@pytest.mark.parametrize("write", ["DisableUpdates", KOVA_PARAMS_KEY])
def test_turning_automatic_updates_off_answers_what_reads_back(tmp_path, write, contract):
  w = World(tmp_path)
  start, revision = w.outside(), w.revision()
  w.params.plan[write] = [contract]
  answer = w.save(lambda: w.web.save(AUTO_UPDATE_KEY, 0, revision))
  if contract == "after":  # it landed: the save stands
    assert answer == "immediate" and w.revision() == revision + 1 and w.outside() == DROPPED
    return
  # not written: a failed save - the revision, DisableUpdates and the downloaded update as they were (before fix3 with
  # DisableUpdates silent: 'immediate', revision + 1, (False, False, False, False))
  assert isinstance(answer, OSError), answer
  assert w.revision() == revision and w.outside() == start
  if contract == "silent":
    assert isinstance(answer, KovaParamsWriteFailed) and answer.reason == "notSaved"
  w.params.plan.clear()
  assert w.web.save(AUTO_UPDATE_KEY, 0, revision) == "immediate"  # the same request again goes through
  assert w.revision() == revision + 1 and w.outside() == DROPPED


@pytest.mark.parametrize("contract", CONTRACTS)
def test_turning_automatic_updates_on_answers_what_reads_back(tmp_path, contract):
  w = World(tmp_path)
  assert w.web.save(AUTO_UPDATE_KEY, 0, w.revision()) == "immediate"
  w.ready.write_text("")  # a later download is ready again
  start, revision = w.outside(), w.revision()
  w.params.plan["DisableUpdates"] = [contract]
  answer = w.save(lambda: w.web.save(AUTO_UPDATE_KEY, 1, revision))
  if contract == "after":
    assert answer == "immediate" and w.revision() == revision + 1 and w.outside() == (False,) + start[1:]
  else:
    assert isinstance(answer, OSError) and w.revision() == revision and w.outside() == start


@pytest.mark.parametrize("contract", ["silent", "raise"])
def test_putting_automatic_updates_back_failing_is_said_and_nothing_is_dropped(tmp_path, contract):
  """DisableUpdates written, the revision not, and putting DisableUpdates back does not write either: the answer says so
  (putBackFailed) - the revision stays, the downloaded update is kept, and the page reads updates off (what is so)."""
  w = World(tmp_path)
  revision = w.revision()
  w.params.plan[KOVA_PARAMS_KEY] = ["silent"]
  w.params.plan["DisableUpdates"] = ["ok", contract]
  answer = w.save(lambda: w.web.save(AUTO_UPDATE_KEY, 0, revision))
  assert isinstance(answer, KovaParamsWriteFailed) and answer.reason == "putBackFailed"
  assert w.revision() == revision
  assert w.outside() == (True, True, True, True)  # DisableUpdates as it reads now; nothing dropped
  current = next(s for s in w.web.document()["settings"] if s["key"] == AUTO_UPDATE_KEY)["current"]
  assert current == 0


def _branch(w, branch):
  key = {"immediate": "display.onroad_screen_mode", "reboot": "steering.always_on", "openpilot longitudinal": NATIVE_KEY,
         "cancel": "steering.always_on"}[branch]
  if branch == "cancel":
    w.web.save(key, 1, w.revision())
    return key, lambda revision: w.web.cancel(key, revision)
  return key, lambda revision: w.web.save(key, 1, revision)


@pytest.mark.parametrize("contract", CONTRACTS)
@pytest.mark.parametrize("branch", ["immediate", "reboot", "openpilot longitudinal", "cancel"])
def test_every_kovaweb_save_answers_what_reads_back(tmp_path, branch, contract):
  w = World(tmp_path)
  key, call = _branch(w, branch)
  before, outside = w.store.web_state(), w.outside()
  w.params.plan[KOVA_PARAMS_KEY] = [contract]
  answer = w.save(lambda: call(before["revision"]))
  after = w.store.web_state()
  if contract == "after":  # it landed: the save stands
    assert not isinstance(answer, OSError) and after["revision"] == before["revision"] + 1
    if branch == "immediate":
      assert after["values"][key] == 1
    elif branch == "cancel":
      assert key not in after["pending"]
    else:
      assert after["pending"][key] == 1
  else:
    assert isinstance(answer, OSError) and after == before  # the revision, values and reserved values as they were
    if contract == "silent":
      assert isinstance(answer, KovaParamsWriteFailed) and answer.reason == "notSaved"
  assert w.params.get_bool(NATIVE_PARAM) is False and w.outside() == outside  # nothing else moved


def test_a_failed_save_answers_503_with_its_reason_and_the_page_reads_the_saved_state(tmp_path, monkeypatch):
  w = World(tmp_path)
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  app = create_web_app(access, sessions, parts=[settings_part(w.store, native=w.native, auto_update=w.auto_update)])
  start = w.outside()

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    headers = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    seen = {}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async with client.get("/api/settings", headers=headers) as r:
          revision = (await r.json())["revision"]
        w.params.plan["DisableUpdates"] = ["silent"]
        async with client.post("/api/settings/save", headers=headers,
                               json={"key": AUTO_UPDATE_KEY, "value": 0, "expectedRevision": revision}) as r:
          seen["auto"] = (r.status, (await r.json())["error"])
        w.params.plan[KOVA_PARAMS_KEY] = ["silent"]
        async with client.post("/api/settings/save", headers=headers,
                               json={"key": "display.onroad_screen_mode", "value": 1, "expectedRevision": revision}) as r:
          seen["immediate"] = (r.status, (await r.json())["error"])
        w.params.plan[KOVA_PARAMS_KEY] = ["raise"]
        async with client.post("/api/settings/cancel", headers=headers,
                               json={"key": "steering.always_on", "expectedRevision": revision}) as r:
          seen["cancel"] = (r.status, (await r.json())["error"])
        async with client.get("/api/settings", headers=headers) as r:
          seen["revision"] = (await r.json())["revision"]
        seen["first"] = revision
    finally:
      await runner.cleanup()
    return seen
  seen = asyncio.run(check())
  assert seen["auto"][0] == 503 and seen["auto"][1]["code"] == "save_failed" and seen["auto"][1]["reason"] == "notSaved"
  assert seen["immediate"][0] == 503 and seen["immediate"][1]["reason"] == "notSaved"
  assert seen["cancel"][0] == 503 and seen["cancel"][1]["code"] == "storage_failed"
  assert seen["revision"] == seen["first"] and w.outside() == start


def _lines(name: str) -> dict[str, str]:
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  block = re.search(rf"const {name} = \{{(.*?)\}};", js, re.S)
  assert block is not None, name
  return dict(re.findall(r'(\w+): "([^"]*)"', block.group(1)))


def _source(obj) -> ast.AST:
  return ast.parse(textwrap.dedent(inspect.getsource(obj)))


def test_every_save_failure_reads_in_korean_on_kovaweb():
  """Every reason a KovaParamsWriteFailed carries (the code's own literals, ast) is in WRITE_FAILED_REASONS and has its Korean line."""
  said = set()
  for node in ast.walk(_source(kova_params)):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "KovaParamsWriteFailed" and len(node.args) >= 2:
      assert isinstance(node.args[1], ast.Constant), ast.dump(node)
      said.add(node.args[1].value)
  assert said == set(WRITE_FAILED_REASONS)
  lines = _lines("SAVE_FAILED")
  assert set(WRITE_FAILED_REASONS) | {"storageFailed"} <= set(lines)
  assert all(HANGUL.search(lines[r]) for r in lines)
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  assert js.count("await saveFailed(e)") == 2  # save and cancel
