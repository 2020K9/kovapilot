"""kovaweb settings: when a saved value takes effect (kova_kovaweb_1216 [전달 ①], janpoo 12/16 09:06 · plan 4).

For every setting of kova_params.json: saved at any vehicle state (the vehicle state is never asked), immediate -> the value,
reboot -> the reserved value with the value in effect unchanged, cancel, revision (an older one is refused), the boot hook puts
every reserved value in place at once, and nothing restarts. openpilot longitudinal (saved in Park only before) is reserved only.
KOVA: 설정마다 지금/예약/취소/revision · 주행 중 저장 · 즉시/부팅 때 반영 · 재시작 안 부름.
"""
import asyncio
import ipaddress
import json
from copy import deepcopy

import pytest
from aiohttp import ClientSession, TCPConnector, web

from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, PENDING, WEB_ONLY_FIELDS, KovaParamsRevisionConflict, KovaParamsStore,
                                                   load_bundled_catalog)
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.auto_update import KEY as AUTO_UPDATE_KEY, AutoUpdate
from openpilot.kovapilot.gateway.device_restart import DeviceRestart
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.kovaweb.settings import WebSettings, settings_part
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, PARAM as NATIVE_PARAM, NativeLongitudinal
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity

CATALOG = load_bundled_catalog()
SETTINGS = CATALOG["settings"]
REBOOT = {"steering.always_on", "steering.stock_hands_off_clear", "steering.auto_blinker", "engagement.auto_cruise",
          "engagement.lane_departure_haptic", NATIVE_KEY,
          "labs.small_model_first"}  # KOVA kova_smallfirst_1217: the new switch, read once at the start (next start)


class Params:
  """Params for the store, openpilot longitudinal and automatic updates; puts are counted (nothing else may be written)."""

  def __init__(self):
    self.values = {}
    self.puts = []

  def get(self, key, *args, **kwargs):
    return deepcopy(self.values.get(key))

  def put(self, key, value, block=False):
    self.puts.append(key)
    self.values[key] = deepcopy(value)

  def get_bool(self, key, *args, **kwargs):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value))


class Backend:
  def __init__(self, params):
    self.params = params

  def get(self, key):
    return self.params.get(key)

  def put(self, key, value, block=False):
    self.params.put(key, value, block)

  def put_storage(self, setting, value):
    storage = setting["storage"]
    self.params.put_bool(storage["param"], (value == 0) if storage.get("inverted", False) else (value == 1))


def _world(driving=True):
  params = Params()
  store = KovaParamsStore(Backend(params))
  store.initialize_storage()
  native = NativeLongitudinal(params, lambda: (True, params.get_bool(NATIVE_PARAM)), lambda: not driving)
  auto_update = AutoUpdate(params)
  return params, store, WebSettings(store, native=native, auto_update=auto_update)


def _other(setting, value):
  options = setting.get("options")
  if options:
    return next(option for option in options if option != value)
  return setting["minimum"] if value != setting["minimum"] else setting["maximum"]


def test_every_setting_says_when_it_takes_effect():
  assert {s["key"] for s in SETTINGS if s["applyTiming"] == "reboot"} == REBOOT
  for setting in SETTINGS:
    assert setting["applyTiming"] in ("immediate", "reboot")
    if setting["applyPolicy"] != "immediate" or setting.get("savePolicy") == "parked":
      assert setting["applyTiming"] == "reboot", setting["key"]
    if "immediateValues" in setting:
      assert setting["applyTiming"] == "reboot" and setting["immediateValues"] == [setting["offValue"]], setting["key"]
  assert {s["key"] for s in SETTINGS if "immediateValues" in s} == {"steering.auto_blinker", "engagement.auto_cruise"}


def test_kovalink_document_keeps_its_shape():
  params, store, _ = _world()
  for setting in store.document()["settings"]:
    assert not set(WEB_ONLY_FIELDS) & set(setting), setting["key"]
  native = NativeLongitudinal(params, lambda: (True, False), lambda: True)
  assert not set(WEB_ONLY_FIELDS) & set(native.setting()) and not set(WEB_ONLY_FIELDS) & set(AutoUpdate(params).setting())


@pytest.mark.parametrize("key", [s["key"] for s in SETTINGS])
def test_each_setting_saved_while_driving_reserved_or_now_cancel_and_revision(key):
  params, _store, web_settings = _world(driving=True)
  setting = next(s for s in SETTINGS if s["key"] == key)
  doc = web_settings.document()
  item = next(s for s in doc["settings"] if s["key"] == key)
  current = item["current"]
  assert item["reserved"] is None and item["applyTiming"] == setting["applyTiming"]
  value = _other(setting, current)
  revision = doc["revision"]
  how = web_settings.save(key, value, revision)
  doc = web_settings.document()
  item = next(s for s in doc["settings"] if s["key"] == key)
  assert doc["revision"] == revision + 1
  if setting["applyTiming"] == "immediate" or value in setting.get("immediateValues", ()):
    assert how == "immediate" and item["current"] == value and item["reserved"] is None
  else:
    assert how == "reboot" and item["current"] == current and item["reserved"] == value
    # an older revision is refused, the reservation stays
    with pytest.raises(KovaParamsRevisionConflict):
      web_settings.save(key, current, revision)
    with pytest.raises(KovaParamsRevisionConflict):
      web_settings.cancel(key, revision)
    web_settings.cancel(key, doc["revision"])
    item = next(s for s in web_settings.document()["settings"] if s["key"] == key)
    assert item["reserved"] is None and item["current"] == current
  assert "DoReboot" not in params.puts


def test_boot_puts_every_reserved_value_in_place_at_once():
  params, store, web_settings = _world(driving=True)
  for key, value in (("steering.always_on", 1), ("engagement.lane_departure_haptic", 1), (NATIVE_KEY, 1),
                     ("steering.stock_hands_off_clear", 0)):
    web_settings.save(key, value, web_settings.document()["revision"])
  before = store.web_state()
  assert before[PENDING] == {"steering.always_on": 1, "engagement.lane_departure_haptic": 1, NATIVE_KEY: 1,
                             "steering.stock_hands_off_clear": 0}
  assert not params.get_bool(NATIVE_PARAM) and before["values"]["steering.always_on"] == 0
  writes = len(params.puts)
  # the next boot (manager_init -> initialize_storage)
  KovaParamsStore(Backend(params)).initialize_storage()
  after = store.web_state()
  assert after[PENDING] == {} and after["revision"] == before["revision"] + 1
  assert after["values"]["steering.always_on"] == 1 and after["values"]["engagement.lane_departure_haptic"] == 1
  assert after["values"]["steering.stock_hands_off_clear"] == 0
  assert params.get_bool(NATIVE_PARAM) is True
  assert params.puts[writes:] == [NATIVE_PARAM, KOVA_PARAMS_KEY]  # one KovaParams write, the stock key before it
  assert PENDING not in params.values[KOVA_PARAMS_KEY]
  # an invalid reserved value is never applied
  state = params.values[KOVA_PARAMS_KEY]
  state[PENDING] = {"steering.always_on": 7, "no.such": 1}
  KovaParamsStore(Backend(params)).initialize_storage()
  assert store.web_state()["values"]["steering.always_on"] == 1


def test_openpilot_longitudinal_is_reserved_never_now():
  """It could be saved only in Park before; now any time, but only for the next boot (TASK 5 '즉시로 바꾸지 않음')."""
  for driving in (True, False):
    params, _store, web_settings = _world(driving=driving)
    assert web_settings.save(NATIVE_KEY, 1, web_settings.document()["revision"]) == "reboot"
    assert not params.get_bool(NATIVE_PARAM)
    item = next(s for s in web_settings.document()["settings"] if s["key"] == NATIVE_KEY)
    assert item["current"] == 0 and item["reserved"] == 1


def test_immediate_value_of_a_reboot_setting_drops_its_reservation():
  _params, store, web_settings = _world()
  key = "engagement.auto_cruise"
  web_settings.save(key, 1, web_settings.document()["revision"])  # reserved (on needs the next start)
  assert store.pending() == {key: 1}
  assert web_settings.save(key, 0, web_settings.document()["revision"]) == "immediate"  # off at once
  assert store.pending() == {} and store.values()[key] == 0


def test_auto_update_saves_now_and_moves_the_revision():
  params, _store, web_settings = _world()
  revision = web_settings.document()["revision"]
  assert web_settings.save(AUTO_UPDATE_KEY, 0, revision) == "immediate"
  assert params.get_bool("DisableUpdates") is True
  with pytest.raises(KovaParamsRevisionConflict):
    web_settings.save(AUTO_UPDATE_KEY, 1, revision)


def test_two_pages_one_revision_the_second_save_is_refused():
  _params, _store, web_settings = _world()
  revision = web_settings.document()["revision"]
  web_settings.save("display.onroad_screen_mode", 1, revision)
  with pytest.raises(KovaParamsRevisionConflict):
    web_settings.save("steering.lane_centering", 1, revision)


def test_web_routes_while_driving_never_restart(tmp_path, monkeypatch):
  params, store, _ = _world(driving=True)
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  reboots = []
  restart = DeviceRestart(lambda: True, lambda: reboots.append(True))
  native = NativeLongitudinal(params, lambda: (True, False), lambda: False)
  app = create_web_app(access, sessions, parts=[settings_part(store, native=native, auto_update=AutoUpdate(params))])
  link = create_app(store, lambda: False, parked_provider=lambda: False, restart=restart)

  async def check():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    headers = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async with client.get("/api/settings", headers=headers) as r:
          doc = await r.json()
        assert {s["key"] for s in doc["settings"]} == {s["key"] for s in SETTINGS}
        async with client.post("/api/settings/save", headers=headers,
                               json={"key": NATIVE_KEY, "value": 1, "expectedRevision": doc["revision"]}) as r:
          body = await r.json()
          assert r.status == 200 and body["applied"] == "reboot"
        async with client.post("/api/settings/save", headers=headers,
                               json={"key": "display.onroad_screen_mode", "value": 1, "expectedRevision": doc["revision"]}) as r:
          assert r.status == 409
        rev = body["document"]["revision"]
        async with client.post("/api/settings/save", headers=headers,
                               json={"key": "display.onroad_screen_mode", "value": 1, "expectedRevision": rev}) as r:
          assert r.status == 200 and (await r.json())["applied"] == "immediate"
        async with client.post("/api/settings/cancel", headers=headers,
                               json={"key": NATIVE_KEY, "expectedRevision": rev + 1}) as r:
          assert r.status == 200
        for bad in ({"key": NATIVE_KEY}, {"key": 1, "value": 1, "expectedRevision": 0}, {"key": "x.y", "value": 1, "expectedRevision": rev + 2}):
          async with client.post("/api/settings/save", headers=headers, json=bad) as r:
            assert r.status == 400
    finally:
      await runner.cleanup()
  asyncio.run(check())
  assert reboots == [] and "DoReboot" not in params.puts
  assert link is not None
  assert json.dumps(store.pending()) == "{}"
