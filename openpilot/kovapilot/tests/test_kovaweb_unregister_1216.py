"""Unregistering this browser says done only when it is done (kova_kovaweb_1216_final F3 - 비서실장님 W3 검토 P2, 부모 NOTE 12/17
03:37·03:39: kovaweb.js logout() swallowed a failed POST /api/logout and said '이 브라우저 등록을 해제했습니다.' whenever the
session could be read again, even with the browser still registered).

- the page (the real kovaweb.js in node, test_kovaweb_register_1216's page): a POST /api/logout that is refused (403), fails
  (500) or never arrives (the network) says it did not unregister, never the done line, and the page stays registered with its
  settings (no session read, no registration screen); the done line and the registration screen come only when the comma took
  it and the session read again says this browser is not registered; when that read fails, or says it is still registered, no
  done line either;
- the comma (a real TLS listener, test_kovaweb_register_1216's world): an unregistering that is refused (no or a wrong CSRF
  header, another or no Origin, a cross-site fetch, not JSON, a KovaLink token) or fails (the revoke raises) sends no cookie
  removal, writes no session and leaves the session working (200).
The comma's own code (app.py, sessions.py) is not changed; only kovaweb.js logout().
KOVA: 등록 해제 실패(403·500·네트워크) = 실패 글·성공 글 0·등록 화면 안 감 · 성공 글 = POST 성공 + 다시 읽은 세션 loggedIn false 일 때만
· 다시 읽기 실패·아직 등록 = 성공 글 0 · 서버: 실패한 해제에 쿠키 지우기 0·세션 기록 쓰기 0·그 세션 그대로 200.
"""
import asyncio
import json
import re
import subprocess

import pytest
from aiohttp import ClientSession, DummyCookieJar, TCPConnector, web

from openpilot.kovapilot.gateway.kovaweb import STATIC_DIR
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, csrf_token
from openpilot.kovapilot.tests.test_kovaweb_register_1216 import NODE, PAGE, World

FAILED = "이 브라우저 등록을 해제하지 못했습니다 — "
DONE = "이 브라우저 등록을 해제했습니다."
UNCHECKED = "등록 해제 결과를 확인하지 못했습니다 — 페이지를 새로 고쳐 확인해 주세요."
STILL = "등록 해제가 확인되지 않았습니다 — 이 브라우저는 아직 등록돼 있습니다."

# a registered browser on test_kovaweb_register_1216's page; how the comma answers the unregistering and the session read after it
SERVER = r"""(() => {
  const state = { registered: true, logout: __LOGOUT__, reread: __REREAD__, reads: 0 };
  const settings = { revision: 0, groups: [{ id: "g", title: { ko: "묶음" } }], settings: [{ key: "k", groupId: "g",
    title: { ko: "설정" }, type: "enum", control: "switch", options: [0, 1], current: 0, access: "readWrite", applyTiming: "now" }] };
  return (path, options, body) => {
    if (path === "/api/session") {
      state.reads += 1;
      if (state.reads > 1 && state.reread === "500") return [500, null];
      if (state.reads > 1 && state.reread === "network") throw new TypeError("Failed to fetch");
      return [200, { loggedIn: state.registered, csrf: state.registered ? "c" : undefined, parts: ["owner", "settings", "device"],
        device: { offroad: true }, viaVpn: false }];
    }
    if (path === "/api/settings") return state.registered ? [200, settings] : [401, { error: { code: "login_required", message: "x" } }];
    if (path === "/api/logout") {
      if (state.logout === "403") return [403, { error: { code: "csrf_required", message: "reload the page" } }];
      if (state.logout === "500") return [500, null];
      if (state.logout === "network") throw new TypeError("Failed to fetch");
      if (state.logout === "kept") return [200, { loggedIn: false }];  // an answer, but the registration stayed
      state.registered = false;
      return [200, { loggedIn: false }];
    }
    return [404, { error: { code: "not_found", message: "x" } }];
  };
})()"""

SCENARIO = """
  out.open = { login: shown("kw-login"), nav: shown("kw-nav"), settings: shown("kw-settings") };
  calls.length = 0;
  document.getElementById("kw-logout").click(); await flush();
  const box = document.getElementById("kw-message");
  out.after = { login: shown("kw-login"), nav: shown("kw-nav"), settings: shown("kw-settings"), calls: calls.slice(),
    asked: asked.length, said: box.textContent, kind: box.className, box: shown("kw-message") };
"""


def _unregister(tmp_path, logout, reread="ok") -> dict:
  """test_kovaweb_register_1216._page with this file's comma: the registered page, then '이 브라우저 등록 해제' (confirmed)."""
  js = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
  server = SERVER.replace("__LOGOUT__", json.dumps(logout)).replace("__REREAD__", json.dumps(reread))
  path = tmp_path / "page.js"
  path.write_text(PAGE.replace("__SERVER__", server).replace("__JS__", js).replace("__SCENARIO__", SCENARIO), encoding="utf-8")
  done = subprocess.run([NODE, str(path)], capture_output=True, text=True, timeout=60, check=False)
  assert done.returncode == 0, done.stderr
  out = json.loads(done.stdout.strip().splitlines()[-1])
  assert "error" not in out, out["error"]
  assert out["open"] == {"login": False, "nav": True, "settings": True}, "a registered browser on its settings"
  assert out["after"]["asked"] == 1
  return out["after"]


@pytest.mark.skipif(NODE is None, reason="node is not installed")
@pytest.mark.parametrize("logout, reason", [("403", "reload the page"), ("500", "HTTP 500"), ("network", "Failed to fetch")])
def test_a_refused_or_failed_unregistering_says_so_and_the_page_stays_registered(tmp_path, logout, reason):
  after = _unregister(tmp_path, logout)
  assert after["calls"] == ["POST /api/logout"], "no session read: nothing changed"
  assert (after["said"], after["kind"], after["box"]) == (FAILED + reason, "kw-state error", True)
  assert DONE not in after["said"]
  assert (after["login"], after["nav"], after["settings"]) == (False, True, True), "not the registration screen"


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_the_done_line_only_when_the_comma_took_it_and_the_session_says_so(tmp_path):
  after = _unregister(tmp_path, "ok")
  assert after["calls"] == ["POST /api/logout", "GET /api/session"]
  assert (after["said"], after["kind"]) == (DONE, "kw-state success")
  assert (after["login"], after["nav"]) == (True, False), "the registration screen"


@pytest.mark.skipif(NODE is None, reason="node is not installed")
@pytest.mark.parametrize("reread", ["500", "network"])
def test_an_unregistering_whose_session_read_fails_is_not_called_done(tmp_path, reread):
  after = _unregister(tmp_path, "ok", reread)
  assert after["calls"] == ["POST /api/logout", "GET /api/session"]
  assert (after["said"], after["kind"]) == (UNCHECKED, "kw-state error")
  assert DONE not in after["said"]


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_an_unregistering_the_session_read_still_shows_is_not_called_done(tmp_path):
  after = _unregister(tmp_path, "kept")
  assert after["calls"] == ["POST /api/logout", "GET /api/session", "GET /api/settings"]
  assert (after["said"], after["kind"]) == (STILL, "kw-state error")
  assert (after["login"], after["nav"], after["settings"]) == (False, True, True)


def _requests(world, scenario):
  """test_kovaweb_register_1216._run's listener (the comma's Wi-Fi, TLS), with the request headers as given (no cookie jar)."""
  async def go():
    runner = web.AppRunner(world.app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=world.context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False), cookie_jar=DummyCookieJar()) as client:
        async def send(method, path, headers, **kwargs):
          async with client.request(method, path, headers=headers, **kwargs) as r:
            body = await r.json() if r.content_type == "application/json" else await r.text()
            return r.status, body, r.headers.getall("Set-Cookie", [])

        async def register():
          world.clock.now += 4  # a new code, three seconds apart
          assert (await send("POST", "/api/pair/start", {"Origin": origin}, json={}))[0] == 200
          status, body, cookies = await send("POST", "/api/pair/confirm", {"Origin": origin},
                                             json={"code": world.shown[-1], "mode": "add"})
          assert status == 200 and body == {"loggedIn": True, "mode": "add"}, body
          return re.match(rf"{COOKIE}=([0-9a-f]{{64}});", cookies[0]).group(1)
        await scenario(send, register, origin)
    finally:
      await runner.cleanup()
  asyncio.run(go())


def test_a_refused_or_failed_unregistering_keeps_the_cookie_and_the_session(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  real_revoke = world.sessions.revoke

  def revoke_fails(secret):
    raise OSError("the sessions file could not be written")

  async def scenario(send, register, origin):
    a = await register()
    cookie, csrf = f"{COOKIE}={a}", csrf_token(a)
    good = {"Origin": origin, "Cookie": cookie, CSRF_HEADER: csrf}
    refused = [
      ("no CSRF header", {"Origin": origin, "Cookie": cookie}, {"json": {}}, (403, "csrf_required")),
      ("a wrong CSRF header", good | {CSRF_HEADER: "0" * 64}, {"json": {}}, (403, "csrf_required")),
      ("another origin", good | {"Origin": "https://127.0.0.1:1"}, {"json": {}}, (403, "same_origin_required")),
      ("no Origin", {"Cookie": cookie, CSRF_HEADER: csrf}, {"json": {}}, (403, "same_origin_required")),
      ("a cross-site fetch", good | {"Sec-Fetch-Site": "cross-site"}, {"json": {}}, (403, "same_origin_required")),
      ("not JSON", good | {"Content-Type": "text/plain"}, {"data": b"{}"}, (415, "json_required")),
      ("a KovaLink token", good | {"Authorization": "Bearer " + "e" * 64}, {"json": {}}, (403, "link_token_not_accepted")),
    ]
    writes = len(world.writes)
    for name, headers, body, expected in refused:
      status, answer, cookies = await send("POST", "/api/logout", headers, **body)
      assert (status, answer["error"]["code"]) == expected, name
      assert cookies == [], f"{name}: no cookie removal"
      assert (await send("GET", "/api/probe", {"Cookie": cookie}))[0] == 200, f"{name}: the session still works"
    monkeypatch.setattr(world.sessions, "revoke", revoke_fails)
    status, _, cookies = await send("POST", "/api/logout", good, json={})
    assert status == 500 and cookies == [], "a revoke that fails: no cookie removal"
    assert (await send("GET", "/api/probe", {"Cookie": cookie}))[0] == 200
    assert len(world.writes) == writes, "no session written"
    monkeypatch.setattr(world.sessions, "revoke", real_revoke)
    status, answer, cookies = await send("POST", "/api/logout", good, json={})
    assert (status, answer) == (200, {"loggedIn": False}) and len(cookies) == 1 and "Max-Age=0" in cookies[0]
    assert (await send("GET", "/api/probe", {"Cookie": cookie}))[0] == 401
  _requests(world, scenario)
