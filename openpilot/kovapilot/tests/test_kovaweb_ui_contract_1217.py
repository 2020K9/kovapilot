"""Unified settings presentation regression: base controls/transport preserved."""
import hashlib
import re
import shutil

import pytest
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
STATIC = ROOT / 'openpilot/kovapilot/gateway/kovaweb/static'
# Baseline d3ce86959: fixtures work in shallow CI clones without git history.
BASE_IDS = {
  'kw-applink', 'kw-applink-clear', 'kw-applink-code', 'kw-applink-start', 'kw-applink-state',
  'kw-code', 'kw-device', 'kw-dot', 'kw-drive', 'kw-git',
  'kw-git-branch', 'kw-git-cancel', 'kw-git-commit', 'kw-git-current', 'kw-git-prepare',
  'kw-git-refresh', 'kw-git-stage', 'kw-lab', 'kw-lab-install', 'kw-login',
  'kw-logout', 'kw-message', 'kw-models', 'kw-models-current', 'kw-models-list',
  'kw-models-unschedule', 'kw-nav', 'kw-network', 'kw-pair-add', 'kw-pair-entry',
  'kw-pair-help', 'kw-pair-recover', 'kw-pair-start', 'kw-restart', 'kw-settings',
  'kw-settings-apply', 'kw-settings-list', 'kw-vpn', 'kw-vpn-address', 'kw-vpn-connect',
  'kw-vpn-disconnect', 'kw-vpn-first', 'kw-vpn-here', 'kw-vpn-login', 'kw-vpn-stop',
  'kw-vpn-url', 'kw-wifi',
}
UNCHANGED_JS_SHA256 = "c03c21574a2a7eba7bd3068ef19adb65aa43adb16aaff857adc5ff996cae8771"


def test_all_existing_html_ids_and_tab_routes_remain():
  after = (STATIC / 'index.html').read_text()
  def ids(text):
    return re.findall(r'\bid="([^"]+)"', text)
  assert BASE_IDS <= set(ids(after))
  assert len(ids(after)) == len(set(ids(after)))
  for attribute in ('data-tab', 'data-part'):
    assert re.findall(fr'{attribute}="([^"]+)"', after) == ['settings', 'git', 'network', 'models', 'device']


def test_only_settings_presentation_function_changes_in_javascript():
  after = (STATIC / 'kovaweb.js').read_text()
  # Everything outside rendering settings must be byte-identical: transport,
  # event handlers, payloads, auth, timers, writes and error handling included.
  start, end = 'function renderSettings(doc) {', 'async function loadSettings()'
  prefix_b, body_b = after.split(start, 1)
  unchanged = prefix_b + body_b.split(end, 1)[1]
  assert hashlib.sha256(unchanged.encode()).hexdigest() == UNCHANGED_JS_SHA256
  render = body_b.split(end, 1)[0]
  assert 'api(' not in render and 'fetch(' not in render
  assert 'for (const s of items) card.appendChild(settingRow(s, doc.revision));' in render
  assert 'groups.get(s.groupId).items.push(s)' in render


def test_category_disclosure_renders_every_setting_and_keeps_open_state(tmp_path):
  # Exercise the production rendering code with a minimal DOM, not a screenshot.
  if shutil.which('node') is None:
    pytest.skip('node is not installed; run this case on the worker host')
  js = (STATIC / 'kovaweb.js').read_text()
  harness = r'''
const assert = require('node:assert/strict');
class Element {
  constructor(tag) { this.tagName=tag; this.children=[]; this.dataset={}; this.className=''; this.open=false; }
  appendChild(x) { this.children.push(x); return x; }
  append(...xs) { this.children.push(...xs); }
  replaceChildren(...xs) { this.children=xs; }
  querySelectorAll(s) { return this.children.filter(x=>x.tagName==='details' && x.open); }
}
const els = {'kw-settings-list':new Element('div'),'kw-settings-apply':new Element('div')};
const document = {createElement:tag=>new Element(tag)};
const $ = id => els[id]; const kw={};
const title = obj=>typeof obj==='string'?obj:(obj && (obj.ko||obj.en))||'';
const show = (el,on)=>{el.visible=on;};
const reservedApplyText = doc=>doc.reservedApply?'pending':'';
const settingRow = (s,rev)=>({key:s.key,revision:rev});
'''
  body = js[js.index('function renderSettings(doc) {'):js.index('async function loadSettings()')]
  checks = r'''
const doc={revision:7, groups:[{id:'steering',title:{ko:'조향'}},{id:'empty',title:{ko:'없음'}}],
 settings:[{key:'a',groupId:'steering',title:{ko:'첫째'}},{key:'b',groupId:'steering',title:{ko:'둘째'}},
 {key:'unknown',groupId:'future',title:{ko:'새 기능'}}]};
renderSettings(doc);
assert.equal(els['kw-settings-list'].children.length,2);
let cards=els['kw-settings-list'].children;
assert.deepEqual(cards.flatMap(c=>c.children.filter(x=>x.key).map(x=>x.key)),['a','b','unknown']);
assert(cards.every(c=>c.children[0].tagName==='summary'));
assert(cards.every(c=>!c.open));
cards[0].open=true; doc.revision=8; doc.reservedApply={state:'unfinished'};
renderSettings(doc);
cards=els['kw-settings-list'].children;
assert.equal(cards[0].open,true); assert.equal(cards[1].open,false);
assert.equal(cards[0].children[1].revision,8); assert.equal(els['kw-settings-apply'].visible,true);
console.log('render coverage and expansion retention: OK');
'''
  path = tmp_path / 'ui-contract.cjs'
  path.write_text(harness + body + checks)
  result = subprocess.run(['node', str(path)], capture_output=True, text=True, timeout=20)
  assert result.returncode == 0, result.stdout + result.stderr
