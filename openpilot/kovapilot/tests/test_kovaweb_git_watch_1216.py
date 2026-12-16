"""kovaweb Git watch: one request at a time, one timer, no older answer drawn (kova_kovaweb_1216 Git 통합 웹 층 3, 비서실장님
12/16 22:5x 재현 — efc42d6fd 의 gitTick 이 GET 을 기다리는 동안 watchGit 이 다시 걸리면 예약이 둘이 되고 멈춘 뒤에도 하나가 남았으며,
옛 preparing 답이 뒤늦게 끝(cancelled)을 덮을 수 있었음). The real functions of kovaweb.js (loadGit .. gitCancel) run in node with
fake timers and answers this test releases by hand, so every order is fixed: an answer of an older watch is neither drawn nor
scheduled again, requests go one at a time in the order sent, there is never more than one timer, a cancel or a read started
meanwhile wins over a read on its way, another tab or a logout stops the watch.
KOVA: 노드로 진짜 함수 돌림(가짜 timer·손으로 푸는 답) — 세대·한 번에 하나·예약 하나 · 수락(cancelRequested)과 완료(cancelled) 따로.
"""
import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from openpilot.kovapilot.gateway import git_stage

JS = Path(git_stage.__file__).parent / "kovaweb" / "static" / "kovaweb.js"
NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="node is not installed")

HARNESS = r"""
let nextId = 1;
const timers = new Map();
function setTimeout(fn, ms) { const id = nextId++; timers.set(id, fn); return id; }
function clearTimeout(id) { timers.delete(id); }
const calls = [], drawn = [], said = [];
function api(path, body) { return new Promise((resolve, reject) => calls.push({ path, body, resolve, reject })); }
function renderGit(doc) { kw.git = doc; drawn.push(doc.stage.phase); }
function message(text, kind) { said.push([text, kind]); }
async function refreshSession() {}
const kw = { tab: "git", session: { loggedIn: true }, git: null };
const document = { visibilityState: "visible" };
const elements = { "kw-git-branch": { value: "dev" }, "kw-git-commit": { value: "" } };
function $(id) { return elements[id]; }
__CANCEL_DEFERRED__
__BLOCK__
const flush = async () => { for (let i = 0; i < 30; i++) await new Promise((r) => setImmediate(r)); };
const fire = () => { const due = [...timers.values()]; timers.clear(); for (const fn of due) fn(); };
const doc = (phase, extra) => ({ stage: { phase: phase }, ...(extra || {}) });
const paths = () => calls.map((c) => c.path);
const out = {};
(async () => {
__SCENARIO__
})().then(() => console.log(JSON.stringify(out)), (e) => console.log(JSON.stringify({ error: String((e && e.stack) || e) })));
"""


def run(tmp_path, scenario: str) -> dict:
  js = JS.read_text(encoding="utf-8")
  block = js[js.index("async function loadGit(refresh) {"):js.index("// ---- network ----")]
  deferred = re.search(r"const CANCEL_DEFERRED = \{.*?\};", js, re.S).group(0)
  source = HARNESS.replace("__CANCEL_DEFERRED__", deferred).replace("__BLOCK__", block).replace("__SCENARIO__", scenario)
  path = tmp_path / "harness.js"
  path.write_text(source, encoding="utf-8")
  done = subprocess.run([NODE, str(path)], capture_output=True, text=True, timeout=60, check=False)
  assert done.returncode == 0, done.stderr
  out = json.loads(done.stdout.strip().splitlines()[-1])
  assert "error" not in out, out["error"]
  return out


def test_a_cancel_while_a_read_waits_keeps_one_timer_and_drops_the_old_answer(tmp_path):
  """비서실장님 재현 장면: a read of the watch waits; the cancel stops the watch, its POST waits behind the read; the old
  'preparing' answer is not drawn and schedules nothing; the taken cancel says 'stopping', the end comes from a later read."""
  out = run(tmp_path, """
  watchGit(doc("preparing"));
  out.armed = timers.size;
  fire(); await flush();
  out.reads = paths();
  gitCancel(); await flush();
  out.timers_after_click = timers.size;
  out.sent_before_old_answer = paths();
  calls[0].resolve(doc("preparing")); await flush();
  out.drawn_after_old_answer = drawn.slice();
  out.timers_after_old_answer = timers.size;
  out.sent_after_old_answer = paths();
  calls[1].resolve(doc("preparing", { cancel: { cancelRequested: true, cancelDeferred: null } })); await flush();
  out.drawn_after_cancel = drawn.slice();
  out.said_after_cancel = said[said.length - 1];
  out.timers_after_cancel = timers.size;
  fire(); await flush();
  calls[2].resolve(doc("cancelled")); await flush();
  out.drawn_end = drawn.slice();
  out.timers_end = timers.size;
  out.sent_end = paths();
  """)
  assert out["armed"] == 1 and out["reads"] == ["/api/git"]
  assert out["timers_after_click"] == 0 and out["sent_before_old_answer"] == ["/api/git"]  # one request at a time
  assert out["drawn_after_old_answer"] == [] and out["timers_after_old_answer"] == 0
  assert out["sent_after_old_answer"] == ["/api/git", "/api/git/cancel"]
  assert out["drawn_after_cancel"] == ["preparing"] and out["timers_after_cancel"] == 1
  assert "멈추는 중" in out["said_after_cancel"][0] and out["said_after_cancel"][1] == "success"
  assert out["drawn_end"] == ["preparing", "cancelled"] and out["timers_end"] == 0
  assert out["sent_end"] == ["/api/git", "/api/git/cancel", "/api/git"]


def test_a_finished_cancel_is_never_overwritten_by_an_older_read(tmp_path):
  """The end drawn first (a cancel of a ready version answers 'cancelled'); the read that was on its way when the cancel was
  pressed (it saw 'ready') answers later in time order but is not drawn - the page stays at 'cancelled' with no timer."""
  out = run(tmp_path, """
  watchGit(doc("preparing"));
  fire(); await flush();
  gitCancel(); await flush();
  calls[0].resolve(doc("ready")); await flush();
  calls[1].resolve(doc("cancelled", { cancel: { cancelRequested: false, cancelDeferred: null } })); await flush();
  out.drawn = drawn.slice();
  out.said = said[said.length - 1];
  out.timers = timers.size;
  fire(); await flush();
  out.sent = paths();
  """)
  assert out["drawn"] == ["cancelled"] and out["timers"] == 0
  assert out["said"][0].startswith("준비한 판을 취소했습니다")
  assert out["sent"] == ["/api/git", "/api/git/cancel"]


def test_a_read_started_again_wins_and_watching_again_keeps_one_timer(tmp_path):
  """watchGit three times: one timer. A read of the watch waits and the page reads again (focus/loadGit): the old answer is
  not drawn, the new read goes after it, and the watch it starts is the only timer; stopping leaves none."""
  out = run(tmp_path, """
  watchGit(doc("preparing")); watchGit(doc("preparing")); watchGit(doc("preparing"));
  out.timers_three_watches = timers.size;
  fire(); await flush();
  gitBack(); await flush();
  out.timers_while_both_wait = timers.size;
  out.sent_while_old_waits = paths();
  calls[0].resolve(doc("preparing")); await flush();
  out.drawn_after_old = drawn.slice();
  calls[1].resolve(doc("preparing")); await flush();
  out.drawn_after_new = drawn.slice();
  out.timers_after_new = timers.size;
  stopGitWatch();
  out.timers_after_stop = timers.size;
  """)
  assert out["timers_three_watches"] == 1
  assert out["timers_while_both_wait"] == 0 and out["sent_while_old_waits"] == ["/api/git"]
  assert out["drawn_after_old"] == []
  assert out["drawn_after_new"] == ["preparing"] and out["timers_after_new"] == 1
  assert out["timers_after_stop"] == 0


def test_another_tab_or_a_logout_stops_and_drops_the_read_on_its_way(tmp_path):
  out = run(tmp_path, """
  watchGit(doc("preparing"));
  fire(); await flush();
  kw.tab = "device"; stopGitWatch();
  calls[0].resolve(doc("preparing")); await flush();
  out.tab = { drawn: drawn.slice(), timers: timers.size };
  watchGit(doc("preparing"));
  out.watch_off_tab = timers.size;
  kw.tab = "git";
  watchGit(doc("preparing"));
  fire(); await flush();
  kw.session.loggedIn = false; stopGitWatch();
  calls[1].resolve(doc("preparing")); await flush();
  out.logout = { drawn: drawn.slice(), timers: timers.size };
  watchGit(doc("preparing"));
  out.watch_logged_out = timers.size;
  """)
  assert out["tab"] == {"drawn": [], "timers": 0} and out["watch_off_tab"] == 0
  assert out["logout"] == {"drawn": [], "timers": 0} and out["watch_logged_out"] == 0


def test_a_tick_never_sends_while_another_request_is_on_its_way(tmp_path):
  """A read the user started waits; a cancel is pressed (it waits behind it); the read answers 'preparing' and starts a watch -
  its timer fires while the cancel is still on its way: the tick sends nothing, the cancel's answer starts the watch again."""
  out = run(tmp_path, """
  loadGit(false); await flush();
  gitCancel(); await flush();
  out.sent_first = paths();
  calls[0].resolve(doc("preparing")); await flush();
  out.timers_after_read = timers.size;
  fire(); await flush();
  out.sent_after_tick = paths();
  calls[1].resolve(doc("preparing", { cancel: { cancelRequested: false, cancelDeferred: "busy" } })); await flush();
  out.said = said[said.length - 1];
  out.timers_after_cancel = timers.size;
  out.drawn = drawn.slice();
  """)
  assert out["sent_first"] == ["/api/git"]
  assert out["timers_after_read"] == 1
  assert out["sent_after_tick"] == ["/api/git", "/api/git/cancel"]  # the tick sent nothing
  assert out["said"][1] == "warning" and "받지 못했습니다" in out["said"][0]
  assert out["timers_after_cancel"] == 1 and out["drawn"] == ["preparing", "preparing"]
