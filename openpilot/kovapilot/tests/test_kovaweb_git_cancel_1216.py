"""kovaweb Git cancel answer (kova_kovaweb_1216 Git 통합, 부모 12/16): /api/git/cancel passes git_stage.cancel's answer on -
cancelRequested (taken while preparing: that version never becomes the next boot's) and cancelDeferred 'busy' (not taken) -
beside the stage it reads again. The page needs it: the stage read again still shows 'preparing' for a cancel taken mid-prepare.
KOVA: 웹 취소 답 그대로 — 받음·못 받음·취소함 셋을 화면이 가림(실제 TLS·세션·CSRF 듣는 곳, git_stage.cancel 만 바꿔 끼움).
"""
import asyncio
import ipaddress
import re
import subprocess
from pathlib import Path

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


def test_the_page_reads_a_preparing_stage_again_until_it_ends():
  """A taken cancel (cancelRequested) and a started preparation end later, in git_stage's own process: the page keeps the two
  apart - 'stopping' now, the end (cancelled/ready/failed) only from a later read - and reads the stage again while it is
  preparing (3 s, at most 30 minutes, no branch listing), off this tab or logged out it stops, back on the page it reads at once."""
  js = (Path(git_stage.__file__).parent / "kovaweb" / "static" / "kovaweb.js").read_text(encoding="utf-8")
  assert re.search(r"const GIT_POLL = \{ everyMs: 3000, limitMs: 1800000 \};", js)
  for name in ("loadGit(refresh)", "gitPrepare()", "gitCancel()"):  # every read and every answer starts the watch
    body = re.search(rf"async function {re.escape(name)} \{{(.*?)\n\}}", js, re.S).group(1)
    assert "watchGit(doc)" in body, name
  tick = re.search(r"async function gitTick\(\) \{(.*?)\n\}", js, re.S).group(1)
  assert 'kw.tab !== "git"' in tick and "kw.session.loggedIn" in tick and 'gitCall("/api/git")' in tick and "gitPreparing(doc)" in tick
  assert "gen !== gitWatch.gen" in tick and "gitWatch.pending > 0" in tick  # 웹 층 3: 옛 세대 답은 안 그림·길에 있으면 안 보냄
  assert 'doc.stage.phase === "preparing"' in re.search(r"function gitPreparing\(doc\) \{(.*?)\n\}", js, re.S).group(1)
  for name in ("openTab(tab)", "refreshSession()"):
    assert "stopGitWatch()" in re.search(rf"async function {re.escape(name)} \{{(.*?)\n\}}", js, re.S).group(1), name
  assert 'document.addEventListener("visibilitychange", gitBack)' in js and 'window.addEventListener("focus", gitBack)' in js
  # the taken cancel says 'stopping', never that it is cancelled already
  cancel = re.search(r"async function gitCancel\(\) \{(.*?)\n\}", js, re.S).group(1)
  taken = re.search(r"else if \(answer\.cancelRequested\) message\(\"([^\"]*)\"", cancel).group(1)
  assert "멈추는 중" in taken and "취소했습니다" not in taken
