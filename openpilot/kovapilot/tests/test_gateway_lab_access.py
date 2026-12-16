"""KovaLink's lab access key (kova_labkey_1204): GET /v1/lab-access and POST /v1/lab-access/install.

The owner adds kovapilot's lab public key to the comma's SSH keys (GithubSshKeys) from KovaLink; the key is picked by its
value only, every other byte of the file stays, and nothing but the owner's request writes it."""

import asyncio
import base64
import hashlib
import ipaddress
import json
import os
import socket
import ssl
import stat
import subprocess
from contextlib import suppress
from pathlib import Path
from unittest.mock import AsyncMock

import pytest
from aiohttp import ClientSession, ClientTimeout, TCPConnector, web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.common.params import Params
from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lab_access, lan
from openpilot.kovapilot.gateway.app import LINK_READ_ONLY_MESSAGE, create_app
from openpilot.kovapilot.gateway.lab_access import (
  KEY_FILE, KEYS_PARAM, RETIRED_FILE, SSH_PARAM, LabAccess, LabAccessUnavailable, keep_owner, key_state, load_keys, plan_install,
  read_line,
)
from openpilot.kovapilot.gateway.lan import LOOPBACK_GUARD_KEY, TAILNET_KEY, LanAccess
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.gateway.tailscale import TAILSCALE_KEY, Tailscale
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend


TOKEN = "e" * 64
OWNER = {"Authorization": f"Bearer {TOKEN}"}
KEY_LINE = b"ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOPop1CMJNiNRIYVwndwWoNRH6UZtJFJFzPMK0eP9qJO openclaw-kova-device"
KEY_DATA = KEY_LINE.split(b" ")[1]
# `ssh-keygen -lf` of the key line on the worker (2026-12-04 19:1x): 256 SHA256:U58b... openclaw-kova-device (ED25519)
FINGERPRINT = "SHA256:U58bSa6oK3EGyBts1ipHk8ZOxgBP8EbGvea0+mX8uXA"
HOSTNAME = "comma-1a2b3c4d"
# KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 글 1582694898291703839 'kovaweb A'): POST /v1/lab-access/install is a
# KovaLink write, refused for every client before anything of it runs (0c2388259 [전달 ②], janpoo 12/16 09:01): these tests keep
# their scenes and now expect that refusal with the keys file and SSH as they were. The key goes in from kovaweb
# (test_kovaweb_network_1216::test_lab_key_while_driving_from_the_page), GET /v1/lab-access reads as before.
# KOVA: 링크 설치는 403 link_read_only · 키 파일·SSH 그대로(기기 바뀜 0) · 설치는 kovaweb · 읽기는 그대로.
REFUSED = {"error": {"code": "link_read_only", "message": LINK_READ_ONLY_MESSAGE}}


def _string(data: bytes) -> bytes:
  return len(data).to_bytes(4, "big") + data


def ed25519(seed: int, comment: bytes = b"") -> bytes:
  blob = _string(b"ssh-ed25519") + _string(hashlib.sha256(bytes([seed])).digest())
  return b"ssh-ed25519 " + base64.b64encode(blob) + (b" " + comment if comment else b"")


def rsa(seed: int, comment: bytes = b"") -> bytes:
  blob = _string(b"ssh-rsa") + _string(b"\x01\x00\x01") + _string(b"\x00" + hashlib.sha512(bytes([seed])).digest() * 4)
  return b"ssh-rsa " + base64.b64encode(blob) + (b" " + comment if comment else b"")


# GitHub keys as the settings screen saves them (ssh_key.py: the response text stripped, no final line end)
GITHUB = ed25519(1) + b"\n" + rsa(2)
# a key of an earlier release, and someone else's key that happens to use the same comment
OLD = ed25519(9, b"openclaw-kova-device")
SAME_COMMENT = ed25519(5, b"openclaw-kova-device")


def make_lab(tmp_path: Path, *, retired=(), can_change=lambda: True, hostname=lambda: HOSTNAME, params=None,
             key_content: bytes | None = None):
  directory = tmp_path / "kovapilot"
  directory.mkdir(exist_ok=True)
  key_file = directory / "lab_access_key.pub"
  key_file.write_bytes(KEY_FILE.read_bytes() if key_content is None else key_content)
  retired_file = directory / "lab_access_keys_retired.pub"
  retired_file.write_bytes(b"# retired lab access keys\n" + b"".join(line + b"\n" for line in retired))
  params = Params((tmp_path / "params").as_posix()) if params is None else params
  return LabAccess(params, can_change, key_file=key_file, retired_file=retired_file, hostname=hostname), params


def keys_path(params) -> Path:
  return Path(params.get_param_path(KEYS_PARAM))


def put_raw(params, content: bytes, mode: int = 0o600) -> None:
  # test setup only: the file as another tool left it
  path = keys_path(params)
  path.write_bytes(content)
  os.chmod(path, mode)


def raw(params) -> bytes | None:
  path = keys_path(params)
  return path.read_bytes() if path.exists() else None


def file_id(params):
  """(bytes, inode, mtime): a write (Params.put renames a new file in) changes the inode."""
  path = keys_path(params)
  if not path.exists():
    return None
  info = os.stat(path)
  return path.read_bytes(), info.st_ino, info.st_mtime_ns


def ssh_file(params) -> bytes | None:
  path = Path(params.get_param_path(SSH_PARAM))
  return path.read_bytes() if path.exists() else None


def wifi_access(tmp_path: Path, monkeypatch):
  """The owner phone on automatic Wi-Fi (test_gateway_owner): TLS, the paired owner token."""
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  access.set_owner(TOKEN)
  return access, context


def run_wifi(tmp_path, monkeypatch, check, *, lab=None, tailscale=None, access=None):
  access, context = wifi_access(tmp_path, monkeypatch) if access is None else access

  async def main():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access, lab_access=lab)
    if tailscale is not None:
      app[TAILSCALE_KEY] = tailscale
    runner = web.AppRunner(app)
    await runner.setup()
    try:
      await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
      async with ClientSession(f"https://127.0.0.1:{runner.addresses[0][1]}", connector=TCPConnector(ssl=False)) as client:
        await check(client)
    finally:
      await runner.cleanup()

  asyncio.run(main())


async def call(client, method, headers=OWNER, **kwargs):
  path = "/v1/lab-access/install" if method == "POST" else "/v1/lab-access"
  async with client.request(method, path, headers=headers, **kwargs) as response:
    return response.status, await response.json(), response.headers


# --- kovapilot's key files --------------------------------------------------------------------------------------------

def test_the_shipped_key_is_one_ed25519_line_and_is_not_retired():
  content = KEY_FILE.read_bytes()
  assert content == KEY_LINE + b"\n", "the key line as given (janpoo6427 2026-12-04 18:52) and one line end"
  kind, data, comment = content[:-1].split(b" ")
  assert (kind, comment) == (b"ssh-ed25519", b"openclaw-kova-device")
  blob = base64.b64decode(data, validate=True)
  assert blob[:4] == (11).to_bytes(4, "big") and blob[4:15] == b"ssh-ed25519"
  assert blob[15:19] == (32).to_bytes(4, "big") and len(blob[19:]) == 32 and len(blob) == 51
  keys = load_keys()
  assert keys.line == KEY_LINE and keys.comment == "openclaw-kova-device" and not keys.current.options
  assert keys.current.fingerprint == FINGERPRINT
  assert keys.current.identity not in keys.retired
  # 2026-12-04: no key replaced yet, the retired list holds its explanation only
  assert keys.retired == frozenset()
  for line in RETIRED_FILE.read_bytes().splitlines():
    assert not line.strip() or line.lstrip().startswith(b"#"), line


def test_the_current_key_listed_as_retired_is_refused(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path, retired=[KEY_LINE])
  with pytest.raises(LabAccessUnavailable):
    load_keys(lab.key_file, lab.retired_file)
  put_raw(params, GITHUB)
  before = file_id(params)

  async def check(client):
    for method in ("GET", "POST"):
      status, body, _ = await call(client, method)
      assert (status, body["error"]["code"]) == ((503, "lab_access_unavailable") if method == "GET" else (403, "link_read_only"))
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) is None


@pytest.mark.parametrize("content", [
  b"",  # empty
  KEY_LINE,  # no line end
  KEY_LINE + b"\n" + KEY_LINE + b"\n",  # two lines
  KEY_LINE + b"\r\n",
  b"# lab key\n" + KEY_LINE + b"\n",
  b' from="10.0.0.1" ' + KEY_LINE + b"\n",  # options
  b"ssh-ed25519 " + KEY_DATA[:-2] + b" openclaw-kova-device\n",  # base64 broken
  b"ssh-ed25519 " + base64.b64encode(_string(b"ssh-ed25519") + _string(bytes(31))) + b" openclaw-kova-device\n",  # 31 bytes
  b"ssh-rsa " + KEY_DATA + b" openclaw-kova-device\n",  # type word not the key's
])
def test_a_wrong_key_file_answers_503_and_writes_nothing(tmp_path, monkeypatch, content):
  lab, params = make_lab(tmp_path, key_content=content)
  put_raw(params, GITHUB)
  before = file_id(params)

  async def check(client):
    for method in ("GET", "POST"):
      status, body, _ = await call(client, method)
      assert (status, body["error"]["code"]) == ((503, "lab_access_unavailable") if method == "GET" else (403, "link_read_only"))
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) is None


def test_missing_key_files_answer_503(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  lab.key_file.unlink()

  async def check(client):
    for method in ("GET", "POST"):
      status, body, _ = await call(client, method)
      assert (status, body["error"]["code"]) == ((503, "lab_access_unavailable") if method == "GET" else (403, "link_read_only"))
    lab.key_file.write_bytes(KEY_LINE + b"\n")
    lab.retired_file.unlink()
    status, body, _ = await call(client, "POST")
    assert (status, body["error"]["code"]) == (403, "link_read_only")
    lab.retired_file.write_bytes(b"not a key\n")
    status, body, _ = await call(client, "GET")
    assert (status, body["error"]["code"]) == (503, "lab_access_unavailable"), "a retired line that is not a key"
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) is None and ssh_file(params) is None


# --- reading lines like sshd ----------------------------------------------------------------------------------------

def test_lines_are_read_by_their_key_like_sshd():
  key = read_line(KEY_LINE)
  assert key is not None and (key.kind, key.comment, key.options) == (b"ssh-ed25519", b"openclaw-kova-device", False)
  assert read_line(b"\t " + KEY_LINE).identity == key.identity
  assert read_line(b"ssh-ed25519 " + KEY_DATA).comment == b""
  with_options = read_line(b'from="10.0.0.0/8",command="echo a b \\"c d\\"",no-pty ' + KEY_LINE)
  assert with_options.identity == key.identity and with_options.options
  # a key inside a quoted option is not the line's key
  inside = read_line(b'command="x ssh-ed25519 ' + KEY_DATA + b' y" ' + rsa(3, b"r"))
  assert inside.kind == b"ssh-rsa" and inside.identity != key.identity
  for line in (b"", b"   ", b"# " + KEY_LINE, b"  #" + KEY_LINE, b"garbage", b"ssh-ed25519", b"ssh-ed25519 !!!! x",
               b"ssh-ed25519 " + KEY_DATA[:-1] + b" x",  # padding cut
               b"ssh-ed25519 " + base64.b64encode(_string(b"ssh-rsa") + _string(b"\x01")),  # data of another type
               b"ssh-foo " + KEY_DATA, b'command="unterminated ' + KEY_LINE,
               b"ssh-ed25519\x0b" + KEY_DATA):  # only space and tab separate words
    assert read_line(line) is None, line


def test_states_and_plans_are_byte_exact():
  keys = load_keys()
  retired = type(keys)(keys.current, keys.line, frozenset({read_line(OLD).identity}))
  assert key_state(b"", keys) == "missing"
  assert key_state(GITHUB, keys) == "missing"
  assert key_state(GITHUB + b"\n" + KEY_LINE + b"\n", keys) == "installed"
  assert key_state(OLD + b"\n" + KEY_LINE + b"\n", retired) == "outdated"
  assert key_state(OLD + b"\n", retired) == "outdated"
  assert key_state(OLD + b"\n", keys) == "missing", "not retired: someone else's key"
  plan = plan_install(b"", keys)
  assert (plan.content, plan.added, plan.replaced) == (KEY_LINE + b"\n", True, 0)
  plan = plan_install(GITHUB, keys)
  assert plan.content == GITHUB + b"\n" + KEY_LINE + b"\n"
  plan = plan_install(GITHUB + b"\n", keys)
  assert plan.content == GITHUB + b"\n" + KEY_LINE + b"\n"
  content = rsa(4, b"a") + b"\r\n" + OLD + b"\r\ngarbage\n" + ed25519(6) + b"\n"
  plan = plan_install(content, retired)
  assert plan.content == rsa(4, b"a") + b"\r\ngarbage\n" + ed25519(6) + b"\n" + KEY_LINE + b"\n"
  assert (plan.added, plan.replaced) == (True, 1)
  plan = plan_install(KEY_LINE + b"\n" + OLD, retired)
  assert (plan.content, plan.added, plan.replaced) == (KEY_LINE + b"\n", False, 1)
  plan = plan_install(content.replace(OLD, KEY_LINE), keys)
  assert (plan.content, plan.added, plan.replaced) == (content.replace(OLD, KEY_LINE), False, 0)


# --- install ---------------------------------------------------------------------------------------------------------

def test_install_without_a_keys_file_writes_only_the_key_line(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  events = []
  monkeypatch.setattr(lab_access.cloudlog, "event", lambda name, **kwargs: events.append((name, kwargs)))

  async def check(client):
    status, body, headers = await call(client, "POST")
    assert status == 403 and "Cache-Control" not in headers
    assert body == REFUSED
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) is None
  assert params.get_bool(SSH_PARAM) is False
  # no install, no install log line
  assert events == []


@pytest.mark.parametrize("before, after", [
  (GITHUB + b"\n", GITHUB + b"\n" + KEY_LINE + b"\n"),  # GitHub keys with a final line end
  (GITHUB, GITHUB + b"\n" + KEY_LINE + b"\n"),  # as the settings screen saves them: no final line end
  (b'no-pty ' + rsa(7, b"x@y") + b"\r\n# note\n\n", b'no-pty ' + rsa(7, b"x@y") + b"\r\n# note\n\n" + KEY_LINE + b"\n"),
])
def test_install_appends_and_keeps_every_byte_before(tmp_path, monkeypatch, before, after):
  lab, params = make_lab(tmp_path)
  put_raw(params, before)
  params.put_bool(SSH_PARAM, True, block=True)

  async def check(client):
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
    assert "key" not in body
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == before != after and params.get_bool(SSH_PARAM) is True


@pytest.mark.parametrize("present", [
  KEY_LINE,
  b"ssh-ed25519 " + KEY_DATA + b" lab@somewhere",  # same key, another comment
  b"ssh-ed25519 " + KEY_DATA,  # same key, no comment
  b'from="10.0.0.0/8",no-agent-forwarding ' + KEY_LINE,  # options before it
])
def test_a_key_already_there_writes_nothing(tmp_path, monkeypatch, present):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB + b"\n" + present + b"\n" + rsa(8))
  params.put_bool(SSH_PARAM, True, block=True)
  before, ssh_before = file_id(params), ssh_file(params)

  async def check(client):
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
    assert "key" not in body
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) == ssh_before


def test_install_twice_in_a_row_and_at_once_keeps_one_key_line(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)

  async def check(client):
    first, second = await call(client, "POST"), await call(client, "POST")
    assert [(r[0], r[1]) for r in (first, second)] == [(403, REFUSED), (403, REFUSED)]
    assert raw(params).count(KEY_DATA) == 0
    put_raw(params, GITHUB)
    both = await asyncio.gather(call(client, "POST"), call(client, "POST"))
    assert [r[1] for r in both] == [REFUSED, REFUSED]
    assert all(r[0] == 403 for r in both)
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == GITHUB


def test_a_body_is_not_read(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)

  async def check(client):
    status, body, _ = await call(client, "POST", data=b"{not json", headers=OWNER | {"Content-Type": "application/json"})
    assert status == 403 and body == REFUSED
    status, body, _ = await call(client, "POST", json={"key": "ssh-rsa AAAA other"})
    assert status == 403 and body == REFUSED
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) is None


# --- retired keys: by value only --------------------------------------------------------------------------------------

@pytest.mark.parametrize("before, after", [
  (GITHUB + b"\n" + OLD + b"\n" + rsa(3) + b"\n", GITHUB + b"\n" + rsa(3) + b"\n" + KEY_LINE + b"\n"),  # a middle line
  (GITHUB + b"\n" + OLD, GITHUB + b"\n" + KEY_LINE + b"\n"),  # the last line, no line end
  (b'no-pty ' + OLD.replace(b"openclaw-kova-device", b"other") + b"\r\n" + GITHUB, GITHUB + b"\n" + KEY_LINE + b"\n"),
  (OLD + b"\n" + KEY_LINE + b"\n", KEY_LINE + b"\n"),  # both: only the old line goes
])
def test_a_retired_key_line_is_replaced_and_nothing_else_moves(tmp_path, monkeypatch, before, after):
  lab, params = make_lab(tmp_path, retired=[OLD])
  put_raw(params, before)
  params.put_bool(SSH_PARAM, True, block=True)

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert status == 200 and body["key"]["state"] == "outdated"
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
    assert "changed" not in body
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == before != after


def test_someone_elses_key_with_the_same_comment_stays(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path, retired=[OLD])
  before = SAME_COMMENT + b"\n" + GITHUB + b"\n"
  put_raw(params, before)

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert body["key"]["state"] == "missing", "a comment never makes a key ours"
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == before


def test_unreadable_and_crlf_lines_stay(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path, retired=[OLD])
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

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert body["key"]["state"] == "missing"
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == keep


def test_a_file_that_is_not_utf8_is_read_but_not_written(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB + b"\n" + rsa(5, b"caf\xe9") + b"\n")
  before = file_id(params)

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert status == 200 and body["key"]["state"] == "missing"
    status, body, _ = await call(client, "POST")
    assert (status, body["error"]["code"]) == (403, "link_read_only")
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) is None


# --- status ----------------------------------------------------------------------------------------------------------

def test_status_reads_only_and_shows_the_three_states(tmp_path, monkeypatch):
  parked = [False]
  lab, params = make_lab(tmp_path, retired=[OLD], can_change=lambda: parked[0])

  async def check(client):
    status, body, headers = await call(client, "GET")
    assert status == 200 and headers["Cache-Control"] == "no-store"
    assert body == {
      "key": {"state": "missing", "comment": "openclaw-kova-device", "fingerprint": FINGERPRINT},
      "ssh": {"enabled": False, "user": "comma", "willEnable": True},
      "hostname": HOSTNAME,
      "tailscale": None,
      "canChange": False,
    }
    assert raw(params) is None and ssh_file(params) is None, "GET writes nothing"
    for content, state in ((GITHUB, "missing"), (GITHUB + b"\n" + KEY_LINE + b"\n", "installed"),
                           (OLD + b"\n", "outdated"), (KEY_LINE + b"\n" + OLD + b"\n", "outdated")):
      put_raw(params, content)
      before = file_id(params)
      parked[0] = not parked[0]
      status, body, _ = await call(client, "GET")
      # KovaLink never changes the key any more (canChange false whether parked or not, app.py lab_access_status)
      assert (status, body["key"]["state"], body["canChange"]) == (200, state, False)
      assert file_id(params) == before and ssh_file(params) is None
    params.put_bool(SSH_PARAM, True, block=True)
    status, body, _ = await call(client, "GET")
    assert body["ssh"] == {"enabled": True, "user": "comma", "willEnable": False}
  run_wifi(tmp_path, monkeypatch, check, lab=lab)


def no_hostname():
  raise OSError("no name")


@pytest.mark.parametrize("hostname", [no_hostname, lambda: ""])
def test_hostname_that_cannot_be_read_is_null(tmp_path, monkeypatch, hostname):
  lab, _ = make_lab(tmp_path, hostname=hostname)

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert status == 200 and body["hostname"] is None
  run_wifi(tmp_path, monkeypatch, check, lab=lab)


def test_the_default_hostname_is_the_os_name(tmp_path):
  lab = LabAccess(Params((tmp_path / "params").as_posix()), lambda: True)
  assert lab._hostname() == (socket.gethostname() or None)


def tailscale_service(tmp_path) -> Tailscale:
  (tmp_path / "run").mkdir(exist_ok=True)
  return Tailscale(tmp_path / "ts", LanAccess(hashlib.sha256(TOKEN.encode()).digest()), lambda: True, dict, dict,
                   runtime_dir=tmp_path / "run")


def test_the_vpn_view_comes_from_the_last_status_without_a_new_command(tmp_path, monkeypatch):
  service = tailscale_service(tmp_path)
  assert service.lab_view() == {"state": "notInstalled", "dnsName": None, "ipv4": None}
  app = web.Application()
  service.attach(app)
  assert app[TAILSCALE_KEY] is service

  async def check():
    command = AsyncMock(return_value=json.dumps({"BackendState": "Running", "Self": {
      "DNSName": f"{HOSTNAME}.tail1234.ts.net.", "TailscaleIPs": ["fd7a:115c:a1e0::1", "100.101.102.103"]}}))
    monkeypatch.setattr(service, "_command", command)
    await service._refresh()
    # GET /v1/vpn as before: the kept name is not in it
    assert service.current == {"state": "connected", "host": "100.101.102.103", "port": lan.TAILNET_PORT}
    assert service.lab_view() == {"state": "connected", "dnsName": f"{HOSTNAME}.tail1234.ts.net", "ipv4": "100.101.102.103"}
    command.return_value = json.dumps({"BackendState": "Running", "Self": {"DNSName": "", "TailscaleIPs": ["192.168.0.5"]}})
    await service._refresh()
    assert service.lab_view() == {"state": "starting", "dnsName": None, "ipv4": None}
    command.return_value = json.dumps({"BackendState": "Running", "Self": {"DNSName": ".", "TailscaleIPs": "100.1.2.3"}})
    await service._refresh()
    assert service.lab_view()["dnsName"] is None and service.lab_view()["ipv4"] is None
    command.return_value = json.dumps({"BackendState": "NeedsMachineAuth", "Self": {"DNSName": "x.tail1234.ts.net."}})
    await service._refresh()
    assert service.lab_view() == {"state": "approvalRequired", "dnsName": "x.tail1234.ts.net", "ipv4": None}
    command.return_value = None  # the status command failed: nothing is kept
    await service._refresh()
    assert service.lab_view()["dnsName"] is None and service.lab_view()["ipv4"] is None
    assert all(c.args == ("status", "--json") for c in command.await_args_list), "no command of its own"
  asyncio.run(check())


def test_status_shows_the_vpn_view(tmp_path, monkeypatch):
  lab, _ = make_lab(tmp_path)
  service = tailscale_service(tmp_path)
  service.current = {"state": "connected", "host": "100.101.102.103", "port": lan.TAILNET_PORT}
  service.dns_name, service.ipv4 = f"{HOSTNAME}.tail1234.ts.net", "100.101.102.103"

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert body["tailscale"] == {"state": "connected", "dnsName": f"{HOSTNAME}.tail1234.ts.net", "ipv4": "100.101.102.103"}
    status, body, _ = await call(client, "POST")
    assert "tailscale" not in body and (status, body) == (403, REFUSED)
  run_wifi(tmp_path, monkeypatch, check, lab=lab, tailscale=service)


# --- refusals: nothing written ---------------------------------------------------------------------------------------

def test_install_outside_park_or_offroad_is_409(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path, can_change=lambda: False)
  put_raw(params, GITHUB)
  params.put_bool(SSH_PARAM, False, block=True)
  before, ssh_before = file_id(params), ssh_file(params)

  async def check(client):
    status, body, _ = await call(client, "POST")
    assert (status, body["error"]["code"]) == (403, "link_read_only")
    status, body, _ = await call(client, "GET")
    assert status == 200 and body["canChange"] is False
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) == ssh_before


def test_wifi_without_the_owner_token_is_401(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)
  before = file_id(params)

  async def check(client):
    for method in ("GET", "POST"):
      # the install is refused before any credential is looked at (link_read_only runs first); the read asks for the owner
      refused = (401, "authentication_required") if method == "GET" else (403, "link_read_only")
      status, body, headers = await call(client, method, headers={})
      assert (status, body["error"]["code"], headers.get("WWW-Authenticate")) == (*refused, "Bearer" if method == "GET" else None)
      status, body, _ = await call(client, method, headers={"Authorization": "Bearer " + "0" * 64})
      assert (status, body["error"]["code"]) == refused
      status, body, _ = await call(client, method, headers={"Authorization": "Basic " + TOKEN})
      assert (status, body["error"]["code"]) == refused
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) is None


def test_provisioned_bearer_token_is_the_owner(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  _, context = wifi_access(tmp_path, monkeypatch)
  access = LanAccess(hashlib.sha256(TOKEN.encode()).digest(), address=ipaddress.IPv4Interface("127.0.0.1/32"))

  async def check(client):
    status, _, _ = await call(client, "GET", headers={})
    assert status == 401
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
  run_wifi(tmp_path, monkeypatch, check, lab=lab, access=(access, context))
  assert raw(params) is None


def test_plain_loopback_never_gets_through(tmp_path):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)
  before = file_id(params)

  async def check():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lab_access=lab)
    async with TestClient(TestServer(app)) as client:
      for headers in ({}, OWNER):
        for method in ("GET", "POST"):
          status, body, _ = await call(client, method, headers=headers)
          assert (status, body["error"]["code"]) == (
            (401, "authentication_required") if method == "GET" else (403, "link_read_only")), (method, headers)
  asyncio.run(check())
  assert file_id(params) == before and ssh_file(params) is None


def test_a_gateway_without_lab_access_answers_503_to_the_owner_only(tmp_path, monkeypatch):
  async def check(client):
    for method in ("GET", "POST"):
      status, body, _ = await call(client, method, headers={})
      assert status == (401 if method == "GET" else 403)
      status, body, _ = await call(client, method)
      assert (status, body["error"]["code"]) == ((503, "lab_access_unavailable") if method == "GET" else (403, "link_read_only"))
  run_wifi(tmp_path, monkeypatch, check, lab=None)


class SilentlyFailingPut:
  """Params.put does not check the C++ result: a failed save looks like success, the read back tells."""

  def __init__(self, params):
    self._params = params
    self.puts = []

  def __getattr__(self, name):
    return getattr(self._params, name)

  def put(self, key, value, block=False):
    self.puts.append(key)


class RaisingPut(SilentlyFailingPut):
  def put(self, key, value, block=False):
    raise RuntimeError("Failed to write param")


@pytest.mark.parametrize("fake", [SilentlyFailingPut, RaisingPut])
def test_a_save_that_does_not_read_back_is_503_and_ssh_stays_off(tmp_path, monkeypatch, fake):
  real = Params((tmp_path / "params").as_posix())
  put_raw(real, GITHUB)
  params = fake(real)
  lab, _ = make_lab(tmp_path, params=params)
  before = file_id(real)

  async def check(client):
    status, body, _ = await call(client, "POST")
    assert (status, body["error"]["code"]) == (403, "link_read_only")
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(real) == before
  assert ssh_file(real) is None and real.get_bool(SSH_PARAM) is False, "no SSH after a failed key save"


# --- SSH -------------------------------------------------------------------------------------------------------------

def test_install_turns_ssh_on_only_when_off(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  put_raw(params, KEY_LINE + b"\n")
  params.put_bool(SSH_PARAM, False, block=True)
  before = file_id(params)

  async def check(client):
    status, body, _ = await call(client, "GET")
    assert body["ssh"] == {"enabled": False, "user": "comma", "willEnable": True}
    status, body, _ = await call(client, "POST")
    assert status == 403 and body == REFUSED
    assert "ssh" not in body
    status, body, _ = await call(client, "POST")
    assert (status, body) == (403, REFUSED)
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before, "the key was already there: the keys file is not written"
  assert params.get_bool(SSH_PARAM) is False


# --- file owner and mode ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("mode, kept", [(None, 0o600), (0o600, 0o600), (0o644, 0o644), (0o666, 0o644), (0o640, 0o640)])
def test_the_saved_file_has_no_group_or_other_write_and_keeps_its_owner(tmp_path, monkeypatch, mode, kept):
  lab, params = make_lab(tmp_path)
  if mode is not None:
    put_raw(params, GITHUB, mode)

  async def check(client):
    status, _, _ = await call(client, "POST")
    assert status == 403
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  # nothing is saved: no file appears, and a file another tool left keeps its bytes, mode (not yet `kept`) and owner
  if mode is None:
    assert raw(params) is None
  else:
    info = os.stat(keys_path(params))
    assert stat.S_IMODE(info.st_mode) == mode and raw(params) == GITHUB
    assert (info.st_uid, info.st_gid) == (os.geteuid(), os.getegid())


def test_running_as_root_gives_the_file_back_its_owner(tmp_path, monkeypatch):
  ours = (os.geteuid(), os.getegid())
  path = tmp_path / "d" / KEYS_PARAM
  path.parent.mkdir()
  path.write_bytes(KEY_LINE + b"\n")
  os.chmod(path, 0o600)
  chowns = []
  monkeypatch.setattr(lab_access.os, "chown", lambda p, uid, gid: chowns.append((Path(p), uid, gid)))
  before = os.stat_result((stat.S_IFREG | 0o600, 0, 0, 1, 4242, 4343, 1, 0, 0, 0))
  keep_owner(path, before)
  assert chowns == [], "not root: the file stays ours"
  monkeypatch.setattr(lab_access.os, "geteuid", lambda: 0)
  keep_owner(path, before)
  assert chowns == [(path, 4242, 4343)]
  # a new file: the owner of the params folder (the comma user on the device)
  real_stat = os.stat

  def folder_owned_by_another_user(p, *args, **kwargs):
    info = real_stat(p, *args, **kwargs)
    if Path(p) == path.parent:
      return os.stat_result((info.st_mode, info.st_ino, info.st_dev, info.st_nlink, 5151, 5252, info.st_size, 0, 0, 0))
    return info
  monkeypatch.setattr(lab_access.os, "stat", folder_owned_by_another_user)
  chowns.clear()
  keep_owner(path, None)
  assert chowns == [(path, 5151, 5252)]
  assert stat.S_IMODE(real_stat(path).st_mode) == 0o600
  # the same owner as the folder: nothing to do
  monkeypatch.setattr(lab_access.os, "stat", real_stat)
  chowns.clear()
  assert real_stat(path.parent).st_uid == ours[0]
  keep_owner(path, None)
  assert chowns == []


# --- over the VPN, and nothing else writes ---------------------------------------------------------------------------

def free_port():
  with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    return s.getsockname()[1]


def test_the_owner_over_the_vpn_and_never_loopback(tmp_path, monkeypatch):
  key = tmp_path / "server.key"
  cert = tmp_path / "server.pem"
  subprocess.run(["openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:prime256v1",
                  "-nodes", "-days", "1", "-subj", "/CN=localhost", "-addext", "subjectAltName=IP:127.0.0.1",
                  "-keyout", key, "-out", cert], check=True, capture_output=True)
  key.chmod(0o600)
  server_ssl = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  server_ssl.load_cert_chain(cert, key)
  client_ssl = ssl.create_default_context(cafile=cert)
  monkeypatch.setattr(lan, "wifi_address", lambda: None)
  port, tailnet = free_port(), free_port()
  access = LanAccess(None, owner_digest=hashlib.sha256(TOKEN.encode()).digest())
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)

  async def run():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access, lab_access=lab)
    app[TAILNET_KEY] = tailnet
    app[LOOPBACK_GUARD_KEY] = lambda local, peer: False
    task = asyncio.create_task(lan.serve_lan(app, port, server_ssl, lambda: pytest.fail("bind failed")))
    try:
      vpn = f"https://127.0.0.1:{tailnet}"
      async with ClientSession(timeout=ClientTimeout(total=5)) as client:
        for _ in range(100):
          with suppress(OSError):
            async with client.get(f"{vpn}/v1/health", ssl=client_ssl):
              break
          await asyncio.sleep(0.05)
        for headers in ({}, {"Authorization": "Bearer " + "d" * 64}):
          for method, path in (("GET", "/v1/lab-access"), ("POST", "/v1/lab-access/install")):
            async with client.request(method, vpn + path, ssl=client_ssl, headers=headers) as response:
              assert response.status == (401 if method == "GET" else 403)
        async with client.get(f"{vpn}/v1/lab-access", ssl=client_ssl, headers=OWNER | {"Origin": "https://x.example"}) as response:
          assert response.status == 403
        assert raw(params) == GITHUB
        async with client.get(f"{vpn}/v1/lab-access", ssl=client_ssl, headers=OWNER) as response:
          assert response.status == 200 and (await response.json())["key"]["state"] == "missing"
        for headers in ({}, OWNER):
          for method, path in (("GET", "/v1/lab-access"), ("POST", "/v1/lab-access/install")):
            async with client.request(method, f"http://127.0.0.1:{port}{path}", headers=headers) as response:
              assert response.status == (401 if method == "GET" else 403), "the plain loopback API never gets through"
        assert raw(params) == GITHUB
        async with client.post(f"{vpn}/v1/lab-access/install", ssl=client_ssl, headers=OWNER) as response:
          assert response.status == 403 and (await response.json()) == REFUSED
    finally:
      task.cancel()
      with suppress(asyncio.CancelledError):
        await task

  asyncio.run(run())
  assert raw(params) == GITHUB


def test_only_the_owner_request_writes_the_key():
  """2A (janpoo6427 2026-12-04): no boot, start or timer writes the key, only POST /v1/lab-access/install."""
  root = Path(lab_access.__file__).resolve().parents[1]
  sources = {p.relative_to(root).as_posix(): p.read_text(encoding="utf-8", errors="replace")
             for p in root.rglob("*.py") if "tests" not in p.relative_to(root).parts}
  assert sorted(name for name, text in sources.items() if KEYS_PARAM in text) == ["gateway/lab_access.py"]
  assert sorted(name for name, text in sources.items() if "LabAccess(" in text) == ["gateway/__main__.py"]
  assert sorted(name for name, text in sources.items() if ".install(request" in text) == ["gateway/app.py"]
  assert sources["gateway/app.py"].count(".install(") == 1
