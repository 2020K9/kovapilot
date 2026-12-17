"""kovaweb without a 'login' (kova_kovaweb_1216_webfix W3 — janpoo 12/17 01:03 글 1582790285287620894 '로그인은 왜 넣은거야 그냥
소유자 등록만 하면 바로 쓸수 있게 해주고').

- the comma-screen code registers this browser and the page goes straight to the settings (no reload, no other step);
- a registered browser that comes back works without a code: every use moves the end to 30 days after it, written at most once
  a day per session, and then the cookie's Max-Age is given again; 30 days unused ends it;
- unregistering this browser, a recovery and another generation end it as before; past MAX_SESSIONS the least recently used goes;
- no kovaweb 'login' in what a person reads (the page, its dialogs and the comma's answers) - Tailscale's own login stays.
Server checks go through a real TLS listener (as test_kovaweb_auth_1216); the page flow runs the real kovaweb.js in node.
KOVA: 맞는 코드 = 곧바로 설정 · 다시 와도 코드 0(쓸 때마다 끝 늘림, 하루 한 번 쓰기, 쿠키 max_age 다시) · 30일 안 쓰면 끝 · 해제·복구 거절 · '로그인' 글 0.
"""
import ast
import asyncio
import ipaddress
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.kovaweb import STATIC_DIR
from openpilot.kovapilot.gateway.kovaweb import sessions as sessions_module
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, answer, create_web_app
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.kovaweb.sessions import (
  COOKIE, EXTEND_SECONDS, MAX_SESSIONS, SESSION_SECONDS, SESSIONS_FILE, WebSessions, csrf_token,
)
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity

DAY = 24 * 3600


class Clock:
  def __init__(self):
    self.now = 1_800_000_000.0

  def __call__(self):
    return self.now


class World:
  def __init__(self, tmp_path, monkeypatch):
    self.access, self.context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
    self.access.address = ipaddress.IPv4Interface("127.0.0.1/32")
    monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (self.access.address.network,))
    self.clock = Clock()
    self.path = tmp_path / "identity" / SESSIONS_FILE
    self.sessions = WebSessions(self.path, clock=self.clock)
    self.shown = []
    self.codes = iter(["135790", "246802", "975310", "864200"])
    self.pairing = OwnerPairing(self.access, lambda: True, self.shown.append, new_code=lambda: next(self.codes),
                                clock=self.clock)
    self.writes = []
    real = os.replace

    def replace(src, dst, *args, **kwargs):
      if Path(dst) == self.path:
        self.writes.append(self.clock.now)
      return real(src, dst, *args, **kwargs)
    monkeypatch.setattr(sessions_module.os, "replace", replace)

    def probe(app):
      async def read(request):
        return answer({"read": True})
      app.router.add_get("/api/probe", read)
      return "settings", None
    self.app = create_web_app(self.access, self.sessions, parts=[owner_part(self.pairing, None, self.access.registry), probe])


def _run(world, scenario):
  async def go():
    runner = web.AppRunner(world.app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=world.context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async def call(method, path, cookie=None, body=None):
          headers = {"Origin": origin} if method != "GET" else {}
          if cookie:
            headers.update({"Cookie": f"{COOKIE}={cookie}", CSRF_HEADER: csrf_token(cookie)})
          async with client.request(method, path, headers=headers, json=body) as r:
            data = await r.json() if r.content_type == "application/json" else await r.text()
            return r.status, data, r.headers.getall("Set-Cookie", [])

        async def register(mode="add"):
          world.clock.now += 4  # a new code, three seconds apart
          assert (await call("POST", "/api/pair/start", body={}))[0] == 200
          status, body, cookies = await call("POST", "/api/pair/confirm", body={"code": world.shown[-1], "mode": mode})
          assert status == 200 and body == {"loggedIn": True, "mode": mode}, body
          return re.match(rf"{COOKIE}=([0-9a-f]{{64}});", cookies[0]).group(1), cookies[0]
        await scenario(call, register)
    finally:
      await runner.cleanup()
  asyncio.run(go())


def _max_age(cookie_header: str) -> int:
  return int(re.search(r"Max-Age=(\d+)", cookie_header).group(1))


def test_a_registered_browser_comes_back_without_a_code_and_its_end_moves_out(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(call, register):
    secret, cookie = await register()
    start = world.clock.now
    assert _max_age(cookie) == SESSION_SECONDS and all(p in cookie for p in ("HttpOnly", "Secure", "SameSite=Strict", "Path=/"))
    # straight on: the next request is the page's settings, no other step
    status, body, _ = await call("GET", "/api/session", secret)
    assert status == 200 and body["loggedIn"] is True and body["csrf"] == csrf_token(secret)
    assert (await call("GET", "/api/probe", secret))[0] == 200
    writes = len(world.writes)
    # an hour later: works, nothing written, no new cookie
    world.clock.now = start + 3600
    status, body, cookies = await call("GET", "/api/session", secret)
    assert body["loggedIn"] is True and cookies == [] and len(world.writes) == writes
    # three days later: the page itself moves the end out once and gives the cookie again
    world.clock.now = start + 3 * DAY
    status, _, cookies = await call("GET", "/", secret)
    assert status == 200 and len(cookies) == 1 and f"{COOKIE}={secret};" in cookies[0] and _max_age(cookies[0]) == SESSION_SECONDS
    assert len(world.writes) == writes + 1
    for path in ("/api/session", "/api/probe", "/static/kovaweb.js"):
      status, _, cookies = await call("GET", path, secret)
      assert status == 200 and cookies == [], path
    assert len(world.writes) == writes + 1
    # past the end the code gave (start + 30 days) it still works: the end is 30 days after the last move
    world.clock.now = start + SESSION_SECONDS + DAY
    assert (await call("GET", "/api/probe", secret))[0] == 200
    moved = world.clock.now
    assert len(world.writes) == writes + 2
    # unused for 30 days after that: over (no code-less way back)
    world.clock.now = moved + SESSION_SECONDS + 1
    status, body, _ = await call("GET", "/api/probe", secret)
    assert (status, body["error"]["code"]) == (401, "login_required")
    status, body, cookies = await call("GET", "/api/session", secret)
    assert body["loggedIn"] is False and cookies == []
    assert len(world.writes) == writes + 2
  _run(world, scenario)


def test_uses_at_once_write_the_move_once(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(call, register):
    secret, _ = await register()
    world.clock.now += 2 * DAY
    writes = len(world.writes)
    answers = await asyncio.gather(*(call("GET", path, secret) for path in ["/", "/api/session", "/api/probe"] * 3))
    assert all(status == 200 for status, _, _ in answers)
    assert len(world.writes) == writes + 1
    assert sum(len(cookies) for _, _, cookies in answers) == 1
  _run(world, scenario)


def test_unregistering_a_recovery_and_another_generation_end_it(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)

  async def scenario(call, register):
    a, _ = await register()
    status, body, cookies = await call("POST", "/api/logout", a, body={})
    assert status == 200 and body == {"loggedIn": False} and len(cookies) == 1 and "Max-Age=0" in cookies[0]
    assert (await call("GET", "/api/probe", a))[0] == 401
    world.clock.now += 2 * DAY
    writes = len(world.writes)
    assert world.sessions.use(a) is False and len(world.writes) == writes  # nothing to move
    b, _ = await register()
    c, _ = await register("recover")
    assert (await call("GET", "/api/probe", b))[0] == 401
    assert (await call("GET", "/api/probe", c))[0] == 200
    world.clock.now += 2 * DAY
    writes = len(world.writes)
    assert world.sessions.use(b) is False and len(world.writes) == writes
    world.access.generation.bump()  # a recovery whose session write did not come: the old generation is dead
    assert (await call("GET", "/api/probe", c))[0] == 401
    assert world.sessions.use(c) is False and len(world.writes) == writes
  _run(world, scenario)


def test_past_max_sessions_the_least_recently_used_goes(tmp_path):
  clock = Clock()
  sessions = WebSessions(tmp_path / SESSIONS_FILE, clock=clock)
  made = []
  for _ in range(MAX_SESSIONS):
    made.append(sessions.create("phone"))
    clock.now += 60
  # no use since their codes: the oldest goes, as before
  clock.now += 60
  ninth = sessions.create("ninth")
  assert sessions.lookup(made[0]) is None and all(sessions.lookup(s) for s in made[1:] + [ninth])
  # the second one is used two days later: the one whose end comes first now is the third
  clock.now += 2 * EXTEND_SECONDS
  assert sessions.use(made[1]) is True and sessions.use(made[1]) is False
  sessions.create("tenth")
  assert sessions.lookup(made[1]) and sessions.lookup(made[2]) is None


def _visible_html() -> list[str]:
  html = (STATIC_DIR / "index.html").read_text(encoding="utf-8")
  body = re.sub(r"<(script|style)[^>]*>.*?</\1>", "", html, flags=re.S)
  texts = [t.strip() for t in re.split(r"<[^>]+>", body) if t.strip()]
  texts += re.findall(r'(?:placeholder|aria-label|title)="([^"]*)"', html)
  return texts


def _js_strings() -> list[str]:
  js = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
  code = re.sub(r"//[^\n]*", "", js)
  return [m.group(2) for m in re.finditer(r"([\"'])((?:\\.|(?!\1).)*)\1", code)]


# the only 로그인 left on the page: Tailscale's own account login (VPN), as before
TAILSCALE_LOGIN = {"로그인 기다림", "로그인 열기", "VPN 등록을 지웁니다. 다시 쓰려면 새로 로그인해야 합니다. 계속할까요?"}


def test_no_kovaweb_login_in_what_a_person_reads():
  texts = _visible_html() + _js_strings()
  logins = {t for t in texts if "로그인" in t or "로그아웃" in t}
  assert logins == TAILSCALE_LOGIN, logins
  assert "소유자 등록(콤마 화면 코드)" in texts and "이 브라우저 등록 해제" in texts
  # the comma's answers the page may show: no 'log in' (the code names - login_required and the like - stay)
  for name in ("app.py", "pairing.py", "network.py", "settings.py", "git.py", "device.py", "models.py", "app_link.py"):
    tree = ast.parse((STATIC_DIR.parent / name).read_text(encoding="utf-8"))
    for node in ast.walk(tree):
      if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "error" and len(node.args) >= 3:
        text = node.args[2].value if isinstance(node.args[2], ast.Constant) else ""
        assert not re.search(r"log ?in|log ?out|logged", str(text), re.I), (name, text)


NODE = shutil.which("node")
PAGE = r"""
const listeners = {};
const calls = [], asked = [];
let server = __SERVER__;
class Classes {
  constructor(on) { this.set = new Set(on ? ["kw-hidden"] : []); }
  toggle(c, on) { if (on === undefined) on = !this.set.has(c); if (on) this.set.add(c); else this.set.delete(c); return on; }
  add(c) { this.set.add(c); } remove(c) { this.set.delete(c); } contains(c) { return this.set.has(c); }
}
function element(tag, id, hidden, data) {
  const e = { tagName: tag, id: id || "", children: [], textContent: "", value: "", className: "", href: "", disabled: false,
    selected: false, dataset: data || {}, attributes: {}, events: {}, classList: new Classes(hidden) };
  e.setAttribute = (k, v) => { e.attributes[k] = v; };
  e.removeAttribute = (k) => { delete e.attributes[k]; };
  e.getAttribute = (k) => e.attributes[k];
  e.addEventListener = (type, fn) => { (e.events[type] = e.events[type] || []).push(fn); };
  e.appendChild = (c) => { e.children.push(c); return c; };
  e.append = (...cs) => { e.children.push(...cs); };
  e.replaceChildren = (...cs) => { e.children = cs; };
  // Native details queries used by the presentation layer; retain real descendants.
  e.querySelectorAll = (selector) => {
    const all = e.children.flatMap((child) => [child, ...(child.querySelectorAll ? child.querySelectorAll('*') : [])]);
    return selector === '*' ? all : all.filter((child) => selector === 'details[open]' && child.tagName === 'details' && child.open);
  };
  e.focus = () => {};
  e.click = () => { for (const fn of e.events.click || []) fn(); };
  return e;
}
const byId = {};
for (const id of ["kw-login", "kw-nav", "kw-pair-entry", "kw-message", "kw-vpn-first", "kw-settings-apply"]) byId[id] = element("div", id, true);
const tabs = ["settings", "git", "network", "models", "device"];
const sections = tabs.map((t) => (byId["kw-" + t] = element("section", "kw-" + t, true, { part: t })));
const buttons = tabs.map((t) => element("button", "", false, { tab: t }));
const document = {
  visibilityState: "visible",
  getElementById: (id) => byId[id] || (byId[id] = element("div", id, false)),
  querySelectorAll: (sel) => sel === "nav.kw-nav button" ? buttons : sel === "section[data-part]" ? sections : [],
  addEventListener: (type, fn) => { (listeners[type] = listeners[type] || []).push(fn); },
  createElement: (tag) => element(tag, "", false),
  createTextNode: (text) => ({ textContent: text }),
};
const window = {
  location: { port: "8085", reload: () => calls.push("RELOAD") },
  confirm: (text) => { asked.push(text); return true; },
  addEventListener: () => {},
};
const crypto = { getRandomValues: (a) => a };
function setTimeout() { return 0; }
function clearTimeout() {}
async function fetch(path, options) {
  calls.push((options.method || "GET") + " " + path);
  const [status, body] = server(path, options, JSON.parse(options.body || "null"));
  return { ok: status < 400, status, json: async () => body };
}
__JS__
const flush = async () => { for (let i = 0; i < 40; i++) await new Promise((r) => setImmediate(r)); };
const shown = (id) => !document.getElementById(id).classList.contains("kw-hidden");
const out = {};
(async () => {
  for (const fn of listeners.DOMContentLoaded) fn();
  await flush();
__SCENARIO__
})().then(() => console.log(JSON.stringify(out)), (e) => console.log(JSON.stringify({ error: String((e && e.stack) || e) })));
"""

SERVER = r"""(() => {
  const state = { registered: __REGISTERED__, viaVpn: __VIA_VPN__ };
  const settings = { revision: 0, groups: [{ id: "g", title: { ko: "묶음" } }], settings: [{ key: "k", groupId: "g",
    title: { ko: "설정" }, type: "enum", control: "switch", options: [0, 1], current: 0, access: "readWrite", applyTiming: "now" }] };
  return (path, options, body) => {
    if (path === "/api/session") return [200, { loggedIn: state.registered, csrf: state.registered ? "c" : undefined,
      parts: ["owner", "settings", "device"], device: { offroad: true }, viaVpn: state.viaVpn }];
    if (path === "/api/pair/start") return [200, { expiresIn: 120 }];
    if (path === "/api/pair/confirm") {
      state.registered = body.code === "135790";
      if (state.registered) return [200, { loggedIn: true, mode: body.mode }];
      return [403, { error: { code: "owner_pairing_code_invalid", message: "x", remainingAttempts: 4 } }];
    }
    if (path === "/api/settings") return state.registered ? [200, settings] : [401, { error: { code: "login_required", message: "x" } }];
    if (path === "/api/logout") { state.registered = false; return [200, { loggedIn: false }]; }
    return [404, { error: { code: "not_found", message: "x" } }];
  };
})()"""


def _page(tmp_path, scenario, *, registered=False, via_vpn=False) -> dict:
  js = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
  server = SERVER.replace("__REGISTERED__", json.dumps(registered)).replace("__VIA_VPN__", json.dumps(via_vpn))
  source = PAGE.replace("__SERVER__", server).replace("__JS__", js).replace("__SCENARIO__", scenario)
  path = tmp_path / "page.js"
  path.write_text(source, encoding="utf-8")
  done = subprocess.run([NODE, str(path)], capture_output=True, text=True, timeout=60, check=False)
  assert done.returncode == 0, done.stderr
  out = json.loads(done.stdout.strip().splitlines()[-1])
  assert "error" not in out, out["error"]
  return out


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_the_page_goes_straight_to_the_settings_after_the_code(tmp_path):
  out = _page(tmp_path, """
  out.first = { login: shown("kw-login"), nav: shown("kw-nav"), settings: shown("kw-settings"), vpnFirst: shown("kw-vpn-first"), calls: calls.slice() };
  document.getElementById("kw-pair-start").click(); await flush();
  out.entry = shown("kw-pair-entry");
  document.getElementById("kw-code").value = "135790";
  calls.length = 0;
  document.getElementById("kw-pair-add").click(); await flush();
  out.after = { login: shown("kw-login"), nav: shown("kw-nav"), settings: shown("kw-settings"), calls: calls.slice(),
    said: document.getElementById("kw-message").textContent, code: document.getElementById("kw-code").value,
    rows: document.getElementById("kw-settings-list").children.length };
  """)
  assert out["first"] == {"login": True, "nav": False, "settings": False, "vpnFirst": False, "calls": ["GET /api/session"]}
  assert out["entry"] is True
  after = out["after"]
  assert after["calls"] == ["POST /api/pair/confirm", "GET /api/session", "GET /api/settings"]  # no reload, no other step
  assert (after["login"], after["nav"], after["settings"]) == (False, True, True)
  assert after["said"].startswith("등록했습니다") and after["code"] == ""
  assert after["rows"] == 1  # a visible section alone must not hide a rendering exception


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_a_registered_browser_opens_on_the_settings_and_unregistering_asks_first(tmp_path):
  out = _page(tmp_path, """
  out.open = { login: shown("kw-login"), settings: shown("kw-settings"), calls: calls.slice(),
    rows: document.getElementById("kw-settings-list").children.length, said: document.getElementById("kw-message").textContent };
  calls.length = 0;
  document.getElementById("kw-logout").click(); await flush();
  out.off = { login: shown("kw-login"), nav: shown("kw-nav"), calls: calls.slice(), asked: asked.slice(),
    said: document.getElementById("kw-message").textContent };
  """, registered=True)
  assert out["open"] == {"login": False, "settings": True, "calls": ["GET /api/session", "GET /api/settings"], "rows": 1, "said": ""}
  off = out["off"]
  assert off["calls"] == ["POST /api/logout", "GET /api/session"] and (off["login"], off["nav"]) == (True, False)
  assert len(off["asked"]) == 1 and "등록을 해제" in off["asked"][0] and "콤마 화면 코드" in off["asked"][0]
  assert off["said"] == "이 브라우저 등록을 해제했습니다."


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_the_first_visit_at_the_vpn_address_says_why_it_registers_again(tmp_path):
  out = _page(tmp_path, """
  out.first = { login: shown("kw-login"), vpnFirst: shown("kw-vpn-first") };
  """, via_vpn=True)
  assert out["first"] == {"login": True, "vpnFirst": True}
