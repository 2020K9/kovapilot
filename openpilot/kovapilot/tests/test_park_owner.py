import asyncio
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

import pytest

from openpilot.kovapilot.gateway import app as api
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing, PairingBlocked, PairingExpired, show_pairing_code
from openpilot.kovapilot.gateway.pairing_display import PairingDisplay
from openpilot.kovapilot.gateway.pairing_stop import OFFROAD_ALERT, SERVICES, PairingStop, stopped


NOW = 10**11


class SM(dict):
  def update(self, timeout):
    assert timeout == 0


def fixture():
  sm = SM(carState=NS(canValid=True, standstill=True, vEgo=0., gearShifter='park', brakePressed=False),
          carControl=NS(enabled=False, latActive=False, longActive=False), selfdriveState=NS(enabled=False, active=False))
  sm.alive = dict.fromkeys(SERVICES, True)
  sm.valid = sm.alive.copy()
  sm.logMonoTime = dict.fromkeys(SERVICES, NOW)
  return sm


@pytest.mark.parametrize(('service', 'field', 'value'), [
  ('carState', 'gearShifter', 'drive'), ('carState', 'gearShifter', 'unknown'), ('carState', 'gearShifter', 'neutral'),
  ('carState', 'gearShifter', 'reverse'), ('carState', 'canValid', False), ('carState', 'standstill', False),
  ('carState', 'vEgo', 0.11), ('carState', 'vEgo', -0.11), ('carState', 'vEgo', float('nan')),
  ('carControl', 'enabled', True), ('carControl', 'latActive', True), ('carControl', 'longActive', True),
  ('selfdriveState', 'enabled', True), ('selfdriveState', 'active', True)])
def test_refused(service, field, value):
  sm = fixture()
  setattr(sm[service], field, value)
  assert not stopped(sm, NOW)


@pytest.mark.parametrize('service', SERVICES)
@pytest.mark.parametrize('invalid', ['old', 'future', 'dead', 'invalid'])
def test_signal_fails_closed(service, invalid):
  sm = fixture()
  if invalid in ('old', 'future'):
    sm.logMonoTime[service] = NOW + (-500_000_001 if invalid == 'old' else 1)
  else:
    (sm.alive if invalid == 'dead' else sm.valid)[service] = False
  assert not stopped(sm, NOW)


@pytest.mark.parametrize('gear', ['park', 'drive'])
def test_local_display_approval_and_revoke(gear):
  sm = fixture()
  sm['carState'].gearShifter = gear
  sm['carState'].brakePressed = gear == 'drive'
  state = PairingStop(lambda: False, sm, lambda: NOW)
  params, access = MagicMock(), MagicMock(token_digest=None)
  values = {}
  params.put.side_effect = lambda key, val, block: values.update({key: val})
  params.remove.side_effect = lambda key: values.pop(key, None)
  params.get.side_effect = values.get
  pair = OwnerPairing(access, state, lambda c: show_pairing_code(params, c, local_deadline=True))
  req = NS(app={api.PAIR_STATE_KEY: state})
  api._observe_pairing(req, pair)
  ui = NS(sm=sm, started=True, params=params)
  with patch('time.monotonic_ns', return_value=NOW):
    pair.start()
  screen = PairingDisplay()
  val = screen.visible(ui, NOW, False)
  assert val and len(val) == 6
  assert screen.visible(ui, NOW, True) is None
  assert PairingDisplay().visible(ui, NOW + 121_000_000_000, False) is None
  # Both screen sizes share the post-layout call; exercise actual draw against a public interface stub.
  import sys
  renderer, application = MagicMock(), MagicMock()
  for width in (1080, 2160):
    application.gui_app.width = width
    renderer.measure_text_ex.return_value.x = 180
    renderer.Vector2.side_effect = lambda x, y: NS(x=x, y=y)
    with patch.dict(sys.modules, {'raylib_nb': renderer, 'openpilot.system.ui.lib.application': application}):
      PairingDisplay().render(ui, NOW, False)
    assert renderer.draw_text_ex.call_count
    renderer.reset_mock()
  sm['carState'].standstill = False
  assert screen.visible(ui, NOW, False) is None
  api._observe_pairing(req, pair)
  with pytest.raises(PairingBlocked):
    pair.confirm(val)
  sm['carState'].standstill = True
  api._observe_pairing(req, pair)
  with pytest.raises(PairingExpired):
    pair.confirm(val)
  assert not access.set_owner.called and OFFROAD_ALERT not in values
  # A fresh challenge at a sustained verified stop can be confirmed.
  fresh = OwnerPairing(access, state, lambda c: show_pairing_code(params, c, local_deadline=True))
  fresh.start()
  fresh.confirm(values[OFFROAD_ALERT]['extra'])
  assert access.set_owner.called and OFFROAD_ALERT not in values


def test_ignition_off_and_expiry_of_snapshot():
  sm, off, now = fixture(), [False], [NOW]
  state = PairingStop(lambda: off[0], sm, lambda: now[0])
  state.refresh()
  assert state()
  now[0] += 500_000_001
  assert not state()
  off[0] = True
  assert state()


def test_monitor_purges_code_without_phone_request():
  async def run():
    state = PairingStop(lambda: False, fixture(), lambda: NOW)
    state.refresh()
    show = MagicMock()
    pair = OwnerPairing(NS(token_digest=None), state, show)
    pair.start()
    state.sm['selfdriveState'].enabled = True
    monitor = api.watch_pairing(None, pairing=pair, state=state)
    await anext(monitor)
    await asyncio.sleep(0)
    assert pair.code is None
    assert show.call_args.args == (None,)
    await monitor.aclose()
  asyncio.run(run())


def test_http_start_and_confirm_use_current_stop_and_do_not_return_the_local_code():
  import json
  from aiohttp.test_utils import make_mocked_request
  from aiohttp import web

  async def run():
    sm = fixture()
    state = PairingStop(lambda: False, sm, lambda: NOW)
    params = {}
    access = MagicMock(token_digest=None, authentication="localNetwork", owner_secret=None)
    pair = OwnerPairing(access, state, lambda c: params.update(local=c))
    app = web.Application()
    app[api.PAIR_STATE_KEY] = state
    app[api.OWNER_PAIRING_KEY] = pair
    app[api.LAN_ACCESS_KEY] = access
    def request(path):
      return make_mocked_request('POST', 'https://example.invalid' + path, app=app, sslcontext=True)
    start = request('/v1/owner/pair')
    resp = await api.owner_pair(start)
    assert resp.status == 200 and set(json.loads(resp.text)) == {'expiresIn'}
    assert params['local'] not in resp.text
    # KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 'kovaweb A'): the link health no longer offers the
    # pairing (ownerPairing false, no ownerPairingAllowed - 0c2388259 [전달 ②]; the code logs in on kovaweb,
    # test_kovaweb_pairing_1216). The stop rules of the code below are the ones kovaweb uses. KOVA: 링크 건강 글에 등록 안내 없음.
    health = json.loads((await api.health(start)).text)
    assert health['ownerPairing'] is False and 'ownerPairingAllowed' not in health
    code = params['local']
    confirm = request('/v1/owner/confirm')
    from unittest.mock import AsyncMock
    confirm.json = AsyncMock(return_value={'code': code})
    sm['carState'].brakePressed = False
    sm['carState'].gearShifter = 'drive'
    blocked = await api.owner_confirm(confirm)
    assert blocked.status == 409 and json.loads(blocked.text)['error']['code'] == 'owner_pairing_not_stopped'
    assert params['local'] is None
    health = json.loads((await api.health(start)).text)
    assert health['ownerPairing'] is False and 'ownerPairingAllowed' not in health
    sm['carState'].brakePressed = True
    assert (await api.owner_confirm(confirm)).status == 410
    assert not access.set_owner.called
  asyncio.run(run())
