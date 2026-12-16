"""The lab access key goes in on the real install path again (kova_kovaweb_1216_webfix W5 — 부모 NOTE 12/17 01:45, 비서실장님 move
독립 검토 전언: 1b156aab3 turned the link install tests into 403 checks, so the real install's failure and success paths no longer
ran; test_kovaweb_network_1216 has one plain install).

Every scene of test_gateway_lab_access's install tests that the move turned into a link refusal runs here on the two real ways a
key goes in now - kovaweb's POST /api/lab/install (a registered browser: session, CSRF, same origin) and LabAccess.install(
any_state=True), what that route calls - with that file's own fixtures, fakes and parameters (taken from its test functions'
parametrize marks; that file is not changed):
- a save that does not read back (SilentlyFailingPut, RaisingPut): 503 lab_access_unavailable / LabAccessUnavailable, the keys file
  byte for byte as it was, SSH not on;
- no keys file, appending, a key already there, twice and at once, a retired line, SSH only when off, the file's mode and owner,
  someone else's key with the same comment, a file that is not UTF-8.
KOVA: 연구실 키 설치 실패(조용한 실패·예외) = 503/예외·키 파일 바이트 그대로·SSH 꺼짐 · 성공 길(덧붙임·은퇴 키·권한·있으면 안 씀·두 번/동시·SSH) 다시.
"""
import asyncio
import os
import stat

import pytest

from openpilot.common.params import Params
from openpilot.kovapilot.gateway import lab_access
from openpilot.kovapilot.gateway.kovaweb.network import network_part
from openpilot.kovapilot.gateway.lab_access import KEYS_PARAM, SSH_PARAM, LabAccessUnavailable
from openpilot.kovapilot.tests import test_gateway_lab_access as old
from openpilot.kovapilot.tests.test_gateway_lab_access import (
  FINGERPRINT, GITHUB, HOSTNAME, KEY_DATA, KEY_LINE, OLD, SAME_COMMENT, RaisingPut, SilentlyFailingPut, file_id, keys_path,
  make_lab, put_raw, raw, rsa, ssh_file,
)
from openpilot.kovapilot.tests.test_kovaweb_network_1216 import _run as run_kovaweb

WAYS = ["kovaweb", "direct"]


def _old_params(test, names: str) -> list:
  """The parameters of an install test of test_gateway_lab_access, as its parametrize mark has them."""
  for mark in getattr(test, "pytestmark", []):
    if mark.name == "parametrize" and mark.args[0].replace(" ", "") == names.replace(" ", ""):
      return list(mark.args[1])
  raise LookupError(f"{test.__name__} has no parametrize {names}")


def _install(tmp_path, monkeypatch, lab, way, *, twice=False, together=False, read_first=False):
  """Install the key [way] once (or twice in a row, or twice at once): a list of ('ok', install or network document) or
  ('unavailable', status/exception) - the status document first when read_first."""
  results = []
  if way == "direct":
    async def go():
      if read_first:
        results.append(("status", await lab.status()))

      async def one():
        try:
          return "ok", await lab.install(any_state=True)
        except LabAccessUnavailable as exc:
          return "unavailable", exc
      if together:
        results.extend(await asyncio.gather(one(), one()))
      else:
        for _ in range(2 if twice else 1):
          results.append(await one())
    asyncio.run(go())
    return results

  async def scenario(post, get):
    if read_first:
      status, body = await get("/api/network")
      assert status == 200
      results.append(("status", body["lab"]))

    async def one():
      status, body = await post("/api/lab/install")
      return ("ok", body["lab"]) if status == 200 else ("unavailable", (status, body["error"]["code"]))
    if together:
      results.extend(await asyncio.gather(one(), one()))
    else:
      for _ in range(2 if twice else 1):
        results.append(await one())
  run_kovaweb(tmp_path, monkeypatch, scenario, parts=lambda access: [network_part(lab=lab)])
  return results


def _changed(way, document, expected):
  """The install document says what changed (the direct way); kovaweb answers its network document (the key state only)."""
  if way == "direct":
    assert document["changed"] == expected


@pytest.mark.parametrize("fake", [SilentlyFailingPut, RaisingPut])
@pytest.mark.parametrize("way", WAYS)
def test_a_save_that_does_not_read_back_is_503_and_ssh_stays_off(tmp_path, monkeypatch, way, fake):
  real = Params((tmp_path / "params").as_posix())
  put_raw(real, GITHUB)
  params = fake(real)
  lab, _ = make_lab(tmp_path, params=params)
  before = file_id(real)
  [(kind, answer)] = _install(tmp_path, monkeypatch, lab, way)
  assert kind == "unavailable"
  if way == "kovaweb":
    assert answer == (503, "lab_access_unavailable")
  else:
    assert isinstance(answer, LabAccessUnavailable)
  assert params.puts == ([] if fake is RaisingPut else [KEYS_PARAM])  # the key save was tried; SSH never
  assert file_id(real) == before
  assert ssh_file(real) is None and real.get_bool(SSH_PARAM) is False, "no SSH after a failed key save"


@pytest.mark.parametrize("way", WAYS)
def test_install_without_a_keys_file_writes_only_the_key_line(tmp_path, monkeypatch, way):
  lab, params = make_lab(tmp_path)
  events = []
  monkeypatch.setattr(lab_access.cloudlog, "event", lambda name, **kwargs: events.append((name, kwargs)))
  [(kind, document)] = _install(tmp_path, monkeypatch, lab, way)
  assert kind == "ok"
  expected = {
    "key": {"state": "installed", "comment": "openclaw-kova-device", "fingerprint": FINGERPRINT},
    "ssh": {"enabled": True, "user": "comma", "willEnable": False},
    "hostname": HOSTNAME,
    "tailscale": None,
    "canChange": True,
  }
  if way == "direct":
    assert document == {**expected, "changed": {"added": True, "replaced": 0, "sshEnabled": True}}
  else:
    assert document == expected
  assert raw(params) == KEY_LINE + b"\n"
  assert params.get_bool(SSH_PARAM) is True
  # one log line: the fingerprint and what changed, never a key or another line of the file
  assert events == [("kova_lab_access_install", {"fingerprint": FINGERPRINT, "added": True, "replaced": 0, "sshEnabled": True})]


@pytest.mark.parametrize("before, after", _old_params(old.test_install_appends_and_keeps_every_byte_before, "before, after"))
@pytest.mark.parametrize("way", WAYS)
def test_install_appends_and_keeps_every_byte_before(tmp_path, monkeypatch, way, before, after):
  lab, params = make_lab(tmp_path)
  put_raw(params, before)
  params.put_bool(SSH_PARAM, True, block=True)
  [(kind, document)] = _install(tmp_path, monkeypatch, lab, way)
  assert kind == "ok" and document["key"]["state"] == "installed"
  _changed(way, document, {"added": True, "replaced": 0, "sshEnabled": False})
  assert raw(params) == after


@pytest.mark.parametrize("present", _old_params(old.test_a_key_already_there_writes_nothing, "present"))
@pytest.mark.parametrize("way", WAYS)
def test_a_key_already_there_writes_nothing(tmp_path, monkeypatch, way, present):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB + b"\n" + present + b"\n" + rsa(8))
  params.put_bool(SSH_PARAM, True, block=True)
  before, ssh_before = file_id(params), ssh_file(params)
  [(kind, document)] = _install(tmp_path, monkeypatch, lab, way)
  assert kind == "ok" and document["key"]["state"] == "installed"
  _changed(way, document, {"added": False, "replaced": 0, "sshEnabled": False})
  assert file_id(params) == before and ssh_file(params) == ssh_before


@pytest.mark.parametrize("way", WAYS)
def test_install_twice_in_a_row_and_at_once_keeps_one_key_line(tmp_path, monkeypatch, way):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)
  first, second = _install(tmp_path, monkeypatch, lab, way, twice=True)
  assert [first[0], second[0]] == ["ok", "ok"]
  if way == "direct":
    assert [r[1]["changed"]["added"] for r in (first, second)] == [True, False]
  assert raw(params).count(KEY_DATA) == 1
  put_raw(params, GITHUB)
  lab, _ = make_lab(tmp_path, params=params)  # a new gateway run (its lock is made in the run's loop)
  both = _install(tmp_path, monkeypatch, lab, way, together=True)
  assert [r[0] for r in both] == ["ok", "ok"]
  if way == "direct":
    assert sorted(r[1]["changed"]["added"] for r in both) == [False, True]
  assert raw(params) == GITHUB + b"\n" + KEY_LINE + b"\n"


@pytest.mark.parametrize("before, after", _old_params(old.test_a_retired_key_line_is_replaced_and_nothing_else_moves,
                                                      "before, after"))
@pytest.mark.parametrize("way", WAYS)
def test_a_retired_key_line_is_replaced_and_nothing_else_moves(tmp_path, monkeypatch, way, before, after):
  lab, params = make_lab(tmp_path, retired=[OLD])
  put_raw(params, before)
  params.put_bool(SSH_PARAM, True, block=True)
  (_, status), (kind, document) = _install(tmp_path, monkeypatch, lab, way, read_first=True)
  assert status["key"]["state"] == "outdated"
  assert kind == "ok" and document["key"]["state"] == "installed"
  _changed(way, document, {"added": KEY_DATA not in before, "replaced": 1, "sshEnabled": False})
  assert raw(params) == after


@pytest.mark.parametrize("way", WAYS)
def test_someone_elses_key_with_the_same_comment_stays(tmp_path, monkeypatch, way):
  lab, params = make_lab(tmp_path, retired=[OLD])
  before = SAME_COMMENT + b"\n" + GITHUB + b"\n"
  put_raw(params, before)
  (_, status), (kind, document) = _install(tmp_path, monkeypatch, lab, way, read_first=True)
  assert status["key"]["state"] == "missing", "a comment never makes a key ours"
  assert kind == "ok"
  if way == "direct":
    assert document["changed"]["replaced"] == 0
  assert raw(params) == before + KEY_LINE + b"\n"


@pytest.mark.parametrize("way", WAYS)
def test_a_file_that_is_not_utf8_is_read_but_not_written(tmp_path, monkeypatch, way):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB + b"\n" + rsa(5, b"caf\xe9") + b"\n")
  before = file_id(params)
  (_, status), (kind, answer) = _install(tmp_path, monkeypatch, lab, way, read_first=True)
  assert status["key"]["state"] == "missing"
  assert kind == "unavailable" and (answer == (503, "lab_access_unavailable") if way == "kovaweb" else
                                    isinstance(answer, LabAccessUnavailable))
  assert file_id(params) == before and ssh_file(params) is None


@pytest.mark.parametrize("way", WAYS)
def test_install_turns_ssh_on_only_when_off(tmp_path, monkeypatch, way):
  lab, params = make_lab(tmp_path)
  put_raw(params, KEY_LINE + b"\n")
  params.put_bool(SSH_PARAM, False, block=True)
  before = file_id(params)
  (_, status), first = _install(tmp_path, monkeypatch, lab, way, read_first=True)
  assert status["ssh"] == {"enabled": False, "user": "comma", "willEnable": True}
  assert first[0] == "ok" and first[1]["ssh"] == {"enabled": True, "user": "comma", "willEnable": False}
  _changed(way, first[1], {"added": False, "replaced": 0, "sshEnabled": True})
  lab, _ = make_lab(tmp_path, params=params)
  [(kind, second)] = _install(tmp_path, monkeypatch, lab, way)
  assert kind == "ok"
  _changed(way, second, {"added": False, "replaced": 0, "sshEnabled": False})
  assert file_id(params) == before, "the key was already there: the keys file is not written"
  assert params.get_bool(SSH_PARAM) is True


@pytest.mark.parametrize("mode, kept", _old_params(old.test_the_saved_file_has_no_group_or_other_write_and_keeps_its_owner,
                                                   "mode, kept"))
@pytest.mark.parametrize("way", WAYS)
def test_the_saved_file_has_no_group_or_other_write_and_keeps_its_owner(tmp_path, monkeypatch, way, mode, kept):
  lab, params = make_lab(tmp_path)
  if mode is not None:
    put_raw(params, GITHUB, mode)
  [(kind, _)] = _install(tmp_path, monkeypatch, lab, way)
  assert kind == "ok"
  info = os.stat(keys_path(params))
  assert stat.S_IMODE(info.st_mode) == kept and not info.st_mode & 0o022
  assert (info.st_uid, info.st_gid) == (os.geteuid(), os.getegid())
