"""kovaweb Git cancel answer (kova_kovaweb_1216 Git 통합, 부모 12/16): /api/git/cancel passes git_stage.cancel's answer on -
cancelRequested (taken while preparing: that version never becomes the next boot's) and cancelDeferred 'busy' (not taken) -
beside the stage it reads again. The page needs it: the stage read again still shows 'preparing' for a cancel taken mid-prepare.
KOVA: 웹 취소 답 그대로 — 받음·못 받음·취소함 셋을 화면이 가림(실제 TLS·세션·CSRF 듣는 곳, git_stage.cancel 만 바꿔 끼움).
"""
import asyncio
import ipaddress
import subprocess

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.gateway import git_stage, lan
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.git import git_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity


@pytest.mark.parametrize("reply, expected", [
  ({"phase": "preparing", "pid": 1, "cancelRequested": True}, {"cancelRequested": True, "cancelDeferred": None}),
  ({"phase": "ready", "cancelDeferred": "busy"}, {"cancelRequested": False, "cancelDeferred": "busy"}),
  ({"phase": "cancelled"}, {"cancelRequested": False, "cancelDeferred": None}),
], ids=["taken-while-preparing", "not-taken-busy", "cancelled"])
def test_the_cancel_answer_reaches_the_page(tmp_path, monkeypatch, reply, expected):
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  repo, stage = tmp_path / "repo", tmp_path / "stage"
  subprocess.run(["git", "init", "-q", str(repo)], check=True, capture_output=True)
  calls = []

  def cancel(r=None):
    calls.append(r)
    return dict(reply)
  monkeypatch.setattr(git_stage, "cancel", cancel)
  app = create_web_app(access, sessions, parts=[git_part(repo, stage_root=stage, spawn=lambda *a, **k: None, ls_remote=lambda: [])])

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    headers = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async with client.post("/api/git/cancel", headers=headers, json={}) as r:
          assert r.status == 200
          return await r.json()
    finally:
      await runner.cleanup()
  doc = asyncio.run(check())
  assert calls == [stage]
  assert doc["cancel"] == expected
  assert doc["stage"] == {"phase": "none"} and "current" in doc  # the stage is read again, the answer rides beside it
