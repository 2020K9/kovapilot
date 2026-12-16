"""kovaweb reads the VPN state again while it moves on (kova_kovaweb_1216_fix2 [인증 고침 A2], 비서실장님 12/16 18:4x 코드 검토:
kovaweb.js vpn() and the page load drew one answer only - Tailscale's login address, which comes after the connect answer, never
showed). The page behaviour is checked in a real browser (fix2/s/vpn_demo.py + vpn_poll_check.py, RESULT_FIX2); this keeps the
contract it rests on: the waiting states are states the comma's Tailscale gives, the rhythm (2 s, at most 2 minutes), the page
reads again when it comes back, and the login address is a link the user opens - never opened by the page.
KOVA: VPN 기다림 상태 = 콤마가 주는 상태 · 2초·2분 · 돌아오면 새로 읽음 · 로그인 주소는 링크로만.
"""
import ast
import inspect
import re
from pathlib import Path

from openpilot.kovapilot.gateway import tailscale

STATIC = Path(tailscale.__file__).parent / "kovaweb" / "static"


def _js() -> str:
  return (STATIC / "kovaweb.js").read_text(encoding="utf-8")


def _tailscale_states() -> set[str]:
  states = set()
  for node in ast.walk(ast.parse(inspect.getsource(tailscale))):
    if isinstance(node, ast.Dict):
      for key, value in zip(node.keys, node.values, strict=True):
        if isinstance(key, ast.Constant) and key.value == "state":
          states |= {v.value for v in ((value.body, value.orelse) if isinstance(value, ast.IfExp) else (value,))
                     if isinstance(v, ast.Constant)}
  return states


def test_the_waiting_states_are_states_the_comma_gives():
  waiting = set(re.findall(r'"(\w+)"', re.search(r"const VPN_WAITING = \[(.*?)\];", _js()).group(1)))
  assert waiting == {"authorizing", "starting", "approvalRequired"}
  states = _tailscale_states()
  assert waiting <= states, waiting - states
  # every state the page may stop at has its Korean line
  shown = set(re.findall(r"(\w+): \"", re.search(r"const VPN_TEXT = \{(.*?)\};", _js(), re.S).group(1)))
  assert states <= shown, states - shown


def test_two_seconds_at_most_two_minutes_and_again_when_the_page_comes_back():
  js = _js()
  assert re.search(r"const VPN_POLL = \{ everyMs: 2000, limitMs: 120000 \};", js)
  assert 'document.addEventListener("visibilitychange", networkBack)' in js
  assert 'window.addEventListener("focus", networkBack)' in js
  for answer in ("vpn(action)", "loadNetwork()"):  # the VPN answer and every read of the tab start the watch
    body = re.search(rf"async function {re.escape(answer)} \{{(.*?)\n\}}", js, re.S).group(1)
    assert "watchVpn(doc)" in body, answer


def test_the_login_address_is_a_link_the_user_opens():
  js = _js()
  for opener in ("window.open", "location.assign", "location.replace", "location.href =", "location ="):
    assert opener not in js, opener
  assert '$("kw-vpn-url").href = vpn.loginUrl' in js
  html = (STATIC / "index.html").read_text(encoding="utf-8")
  assert '<a id="kw-vpn-url" rel="noreferrer noopener" target="_blank">' in html
