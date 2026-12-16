"""The lab access key's refusals run on the real install path again (kova_kovaweb_1216_final, W5-1 A - 부모 12/17 03:3x 정함 ·
장푸님 12/17 00:55 '알아서'; RESULT_WEBFIX 6절 ①: the 13 scenes W5 did not move).

1b156aab3 (move) turned test_gateway_lab_access's install requests into link refusals (403 link_read_only), and W5
(test_kovaweb_lab_install_1216) ran its failure-injection and success scenes again on the two real ways a key goes in now. These
are the other 13 - a wrong kovapilot key file (9), missing key files, the current key listed as retired, unreadable and CRLF lines
that stay, and a gateway without lab access - each on both ways, with test_gateway_lab_access's own fixtures, fakes and
parameters (read from its parametrize marks; that file is not changed):
- kovaweb: POST /api/lab/install from a registered browser (session, CSRF, same origin); the state is read with GET /api/network,
  whose lab part is the lab status document, or {"error": <message>} where the link's GET answered 503;
- directly: LabAccess.status() and LabAccess.install(any_state=True), what those routes call.
A refusal is 503 lab_access_unavailable (kovaweb) / LabAccessUnavailable (directly) with the message of the key files' own
refusal, nothing is even tried to be saved, and the comma's keys file stays byte for byte with its inode and mtime, SSH off.
A gateway without lab access answers a browser without a registration 401 login_required first (the old 'owner only'); there is
no LabAccess to call directly, so that way runs network_part's own routes with nothing in front of them.
KOVA: 연구실 키 거절 장면 13(틀린 키 파일 9·키 파일 없음·현재 키가 은퇴 목록·이상한 줄 보존·연구실 키 없는 게이트웨이)를 kovaweb·직접 두 길에서 —
503/예외·같은 까닭 글·쓰기 시도 0·키 파일 바이트·inode·mtime·SSH 그대로(이상한 줄 보존은 성공 길: 키 줄 하나만 덧붙임).
"""
import asyncio
import ipaddress

import pytest
from aiohttp import ClientSession, DummyCookieJar, TCPConnector, web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.common.params import Params
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.kovaweb.app import ACCESS_KEY, CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.network import network_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.lab_access import SSH_PARAM, LabAccessUnavailable, load_keys
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.tests import test_gateway_lab_access as old
from openpilot.kovapilot.tests.test_gateway_lab_access import (
  GITHUB, KEY_LINE, OLD, ed25519, file_id, make_lab, put_raw, raw, rsa, ssh_file,
)
from openpilot.kovapilot.tests.test_kovaweb_lab_install_1216 import WAYS, _changed, _install, _old_params
from openpilot.kovapilot.tests.test_kovaweb_network_1216 import _run as run_kovaweb


class RecordingParams:
  """Params as they are, every save written down (the refusals below try none)."""

  def __init__(self, params):
    self._params = params
    self.puts = []

  def __getattr__(self, name):
    return getattr(self._params, name)

  def put(self, key, value, block=False):
    self.puts.append(key)
    self._params.put(key, value, block=block)

  def put_bool(self, key, value, block=False):
    self.puts.append(key)
    self._params.put_bool(key, value, block=block)


def _lab(tmp_path, **kwargs):
  params = RecordingParams(Params((tmp_path / "params").as_posix()))
  lab, _ = make_lab(tmp_path, params=params, **kwargs)
  return lab, params


def _message(lab) -> str:
  """What kovapilot's key files say when they refuse (load_keys), as the two ways must tell it."""
  with pytest.raises(LabAccessUnavailable) as refused:
    load_keys(lab.key_file, lab.retired_file)
  return str(refused.value)


def _steps(tmp_path, monkeypatch, lab, way, steps):
  """In one gateway run, each step: "read" (kovaweb GET /api/network's lab part / lab.status()), "install" (kovaweb POST
  /api/lab/install / lab.install(any_state=True)) or a function (kovapilot's key files changed between two requests).
  A list of (step, "ok", document) or (step, "unavailable", answer) - kovaweb's answer (200, message) for a read and
  (503, code, message) for an install, the LabAccessUnavailable directly."""
  results = []
  if way == "direct":
    async def go():
      for step in steps:
        if callable(step):
          step()
          continue
        try:
          results.append((step, "ok", await (lab.status() if step == "read" else lab.install(any_state=True))))
        except LabAccessUnavailable as exc:
          results.append((step, "unavailable", exc))
    asyncio.run(go())
    return results

  async def scenario(post, get):
    for step in steps:
      if callable(step):
        step()
        continue
      if step == "read":
        status, body = await get("/api/network")
        part = body["lab"]
        if isinstance(part, dict) and set(part) == {"error"}:
          results.append((step, "unavailable", (status, part["error"])))
        else:
          assert status == 200
          results.append((step, "ok", part))
      else:
        status, body = await post("/api/lab/install")
        if status == 200:
          results.append((step, "ok", body["lab"]))
        else:
          results.append((step, "unavailable", (status, body["error"]["code"], body["error"]["message"])))
  run_kovaweb(tmp_path, monkeypatch, scenario, parts=lambda access: [network_part(lab=lab)])
  return results


def _refused(way, result, step, message):
  """[result] is [step] refused with kovapilot's own [message]: kovaweb GET 200 with the lab part's error / POST 503
  lab_access_unavailable, directly LabAccessUnavailable."""
  what, kind, answer = result
  assert (what, kind) == (step, "unavailable")
  if way == "direct":
    assert isinstance(answer, LabAccessUnavailable) and str(answer) == message
  elif step == "read":
    assert answer == (200, message)
  else:
    assert answer == (503, "lab_access_unavailable", message)


def _untouched(params, before):
  """Nothing tried to save, the keys file byte for byte with its inode and mtime (or still absent), SSH off."""
  assert params.puts == []
  assert file_id(params) == before
  assert ssh_file(params) is None and params.get_bool(SSH_PARAM) is False


@pytest.mark.parametrize("way", WAYS)
def test_the_current_key_listed_as_retired_is_refused(tmp_path, monkeypatch, way):
  lab, params = _lab(tmp_path, retired=[KEY_LINE])
  message = _message(lab)
  put_raw(params, GITHUB)
  before = file_id(params)
  read, install = _steps(tmp_path, monkeypatch, lab, way, ["read", "install"])
  _refused(way, read, "read", message)
  _refused(way, install, "install", message)
  _untouched(params, before)


@pytest.mark.parametrize("content", _old_params(old.test_a_wrong_key_file_answers_503_and_writes_nothing, "content"))
@pytest.mark.parametrize("way", WAYS)
def test_a_wrong_key_file_answers_503_and_writes_nothing(tmp_path, monkeypatch, way, content):
  lab, params = _lab(tmp_path, key_content=content)
  message = _message(lab)
  put_raw(params, GITHUB)
  before = file_id(params)
  read, install = _steps(tmp_path, monkeypatch, lab, way, ["read", "install"])
  _refused(way, read, "read", message)
  _refused(way, install, "install", message)
  _untouched(params, before)


@pytest.mark.parametrize("way", WAYS)
def test_missing_key_files_answer_503(tmp_path, monkeypatch, way):
  lab, params = _lab(tmp_path)
  lab.key_file.unlink()
  messages = [_message(lab)]

  def the_key_back_and_no_retired_file():
    lab.key_file.write_bytes(KEY_LINE + b"\n")
    lab.retired_file.unlink()
    messages.append(_message(lab))

  def a_retired_line_that_is_not_a_key():
    lab.retired_file.write_bytes(b"not a key\n")
    messages.append(_message(lab))

  results = _steps(tmp_path, monkeypatch, lab, way, ["read", "install", the_key_back_and_no_retired_file, "install",
                                                     a_retired_line_that_is_not_a_key, "read"])
  assert len(results) == 4 and len(messages) == 3
  _refused(way, results[0], "read", messages[0])
  _refused(way, results[1], "install", messages[0])
  _refused(way, results[2], "install", messages[1])
  _refused(way, results[3], "read", messages[2])
  assert raw(params) is None and ssh_file(params) is None
  _untouched(params, None)


@pytest.mark.parametrize("way", WAYS)
def test_unreadable_and_crlf_lines_stay(tmp_path, monkeypatch, way):
  lab, params = make_lab(tmp_path, retired=[OLD])
  # the same bytes as the old test's own (test_gateway_lab_access.test_unreadable_and_crlf_lines_stay)
  old_data = OLD.split(b" ")[1]
  keep = b"".join([
    b"garbage line\r\n",
    b"ssh-ed25519 not-base64!! openclaw-kova-device\n",
    b'command="unterminated ssh-ed25519 ' + old_data + b' openclaw-kova-device\n',  # sshd cannot read it either
    b'command="ssh-ed25519 ' + old_data + b'" ' + rsa(4, b"quoted") + b"\n",  # the line's key is the rsa one
    b"ssh-ed25519\x0b" + old_data + b"\n",
    ed25519(6, b"windows") + b"\r\n",
    b"   \t\n",
    b"# ssh-ed25519 " + old_data + b"\n",
  ])
  put_raw(params, keep)
  (_, status), (kind, document) = _install(tmp_path, monkeypatch, lab, way, read_first=True)
  assert status["key"]["state"] == "missing"
  assert kind == "ok" and document["key"]["state"] == "installed"
  _changed(way, document, {"added": True, "replaced": 0, "sshEnabled": True})
  assert document["ssh"] == {"enabled": True, "user": "comma", "willEnable": False}
  assert raw(params) == keep + KEY_LINE + b"\n"
  assert params.get_bool(SSH_PARAM) is True


def _run_kovaweb_with_a_stranger(tmp_path, monkeypatch, scenario, *, parts):
  """test_kovaweb_network_1216._run (the comma's Wi-Fi, TLS, a registered browser), and a browser on the same page that has no
  registration: the same origin and JSON, no session cookie and no CSRF header (and no cookie jar)."""
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  app = create_web_app(access, sessions, parts=parts(access))

  async def go():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    owner = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False), cookie_jar=DummyCookieJar()) as client:
        def way(headers):
          async def post(path):
            async with client.post(path, json={}, headers=headers) as r:
              return r.status, await r.json()

          async def get(path):
            async with client.get(path, headers=headers) as r:
              return r.status, await r.json()
          return post, get
        await scenario(way(owner), way({"Origin": origin}))
    finally:
      await runner.cleanup()
  asyncio.run(go())


@pytest.mark.parametrize("way", WAYS)
def test_a_gateway_without_lab_access_answers_503_to_the_owner_only(tmp_path, monkeypatch, way):
  answers = []
  if way == "kovaweb":
    async def scenario(owner, stranger):
      for method in ("GET", "POST"):
        for post, get in (stranger, owner):
          status, body = await (get("/api/network") if method == "GET" else post("/api/lab/install"))
          answers.append((method, status, body["error"]["code"] if status != 200 else body["lab"]))
    _run_kovaweb_with_a_stranger(tmp_path, monkeypatch, scenario, parts=lambda access: [network_part(lab=None)])
    assert answers == [("GET", 401, "login_required"), ("GET", 200, None),
                       ("POST", 401, "login_required"), ("POST", 503, "lab_access_unavailable")]
    return

  async def direct():
    # no LabAccess to call: network_part's own routes, with nothing in front of them (no kovaweb guard, no session)
    app = web.Application()
    app[ACCESS_KEY] = None
    network_part(lab=None)(app)
    async with TestClient(TestServer(app)) as client:
      for method in ("GET", "POST"):
        async with (client.get("/api/network") if method == "GET" else client.post("/api/lab/install", json={})) as r:
          body = await r.json()
          answers.append((method, r.status, body["error"]["code"] if r.status != 200 else body["lab"]))
  asyncio.run(direct())
  assert answers == [("GET", 200, None), ("POST", 503, "lab_access_unavailable")]
