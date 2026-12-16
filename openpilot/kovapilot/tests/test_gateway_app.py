import asyncio
import ipaddress
from copy import deepcopy

from aiohttp import ClientSession, TCPConnector, web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.cruise_sync_settings import read_cruise_sync_settings
from openpilot.kovapilot.config.kova_params import CRUISE_SYNC_KEY, CRUISE_SYNC_SHADOW_KEY, CURVE_SLOWDOWN_KEY, KOVA_PARAMS_KEY, KovaParamsStore
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.config.kova_params import LABS_ENABLED_KEY  # kova_paramstree_1208
from openpilot.kovapilot.gateway.app import LINK_READ_ONLY_MESSAGE, create_app
from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.git_maintenance import GitRepository
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_LONG_KEY, PARAM as NATIVE_LONG_PARAM
from openpilot.kovapilot.gateway.native_longitudinal import NativeLongitudinal, vehicle_dependency_conditions
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity

# KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 글 1582694898291703839 'kovaweb A'): POST /v1/kova-params/update is a
# KovaLink write, refused for every client before anything of it runs (0c2388259 [전달 ②], janpoo 12/16 09:01 '읽기용 데이터만'),
# and the link document shows every setting readOnly. The tests below keep their scenes and now expect that refusal, with
# the saved values, the revision and the stores as they were (read back from the document or the store). Saving moved to
# kovaweb (test_kovaweb_settings_1216). KOVA: 링크 설정 쓰기는 403 link_read_only · 저장값·revision 그대로(기기 바뀜 0).
REFUSED = {"error": {"code": "link_read_only", "message": LINK_READ_ONLY_MESSAGE}}


class MemoryBackend:
  def __init__(self):
    self.value = None

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY
    assert block is True
    self.value = deepcopy(value)


async def _with_client(test_case, *, is_offroad=True):
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: is_offroad)
  async with TestClient(TestServer(app)) as client:
    await test_case(client)


def test_auto_engage_is_saved_while_driving_and_shows_one_row():
  # janpoo 11/27: saved while driving (previously Park only). kova_settingsapply_1203 (janpoo 12/03 22:36 "응 그렇게 고쳐"):
  # one row like every setting, from this start's CarParams (no live steering and cruise rows from selfdrived's status
  # file): on needs the panda flag of the start (pedal resume), off applies at once.
  from openpilot.kovapilot.tests.test_gateway_apply_states import VehicleParams, car_params
  # kova_settingsfix_1204: the automatic cruise names its car condition (autoCruiseCapable): the app takes the conditions
  # from the same CarParams, as the gateway does on the comma
  vehicle = VehicleParams(car_params(long=True, pedal_resume=True))
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: False, parked_provider=lambda: False,
                   car_params=lambda: car_params(long=True, pedal_resume=True),
                   dependency_conditions=lambda: vehicle_dependency_conditions(vehicle))

  async def check():
    data = {"key": AUTO_CRUISE_KEY, "value": 1, "expectedRevision": 0}
    async with TestClient(TestServer(app)) as client:
      async def read_item():
        return next(s for s in (await (await client.get("/v1/kova-params")).json())["settings"] if s["key"] == AUTO_CRUISE_KEY)

      # KOVA kova_kovaweb_1216_move: refused; the document still reads the saved 0 (off, applied), as before the request
      response = await client.post("/v1/kova-params/update", json=data)
      assert response.status == 403 and await response.json() == REFUSED
      item = await read_item()
      assert (item["value"], item["appliedValue"], item["applyState"]) == (0, 0, "applied")
      assert [(s["title"]["ko"], s["state"]) for s in item["runtimeStates"]] == [("자동 크루즈", "off")]
      response = await client.post("/v1/kova-params/update", json={"key": AUTO_CRUISE_KEY, "value": 0, "expectedRevision": 1})
      assert (response.status, await response.json()) == (403, REFUSED)
      item = await read_item()
      assert (item["appliedValue"], item["applyState"]) == (0, "applied")
      assert [s["state"] for s in item["runtimeStates"]] == ["off"]

  asyncio.run(check())


def test_lead_restart_setting_removed_and_old_saved_value_ignored():
  # cruise.lead_restart_response was replaced by the driving personality (kovapilot/config/personality_weights.py)
  backend = MemoryBackend()
  backend.value = {"schemaVersion": 1, "revision": 2, "values": {"cruise.lead_restart_response": 3}}
  app = create_app(KovaParamsStore(backend), lambda: True)

  async def check():
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/kova-params")
      assert response.status == 200
      document = await response.json()
      assert document["revision"] == 2
      assert "cruise.lead_restart_response" not in {item["key"] for item in document["settings"]}
      response = await client.post("/v1/kova-params/update", json={"key": "cruise.lead_restart_response", "value": 1, "expectedRevision": 2})
      # KOVA kova_kovaweb_1216_move: refused before the key is looked at; the stored revision stays 2
      assert response.status == 403 and await response.json() == REFUSED
      assert backend.value["revision"] == 2

  asyncio.run(check())


def test_gateway_reports_saved_and_applied_dependency_states_without_rewriting_preferences():
  from opendbc.car.structs import car

  class VehicleParams:
    values = {}

    def get(self, key):
      return self.values.get(key)

    def get_bool(self, key):
      return bool(self.get(key))

  vehicle = VehicleParams()
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  app = create_app(store, lambda: True, dependency_conditions=lambda: vehicle_dependency_conditions(vehicle))

  async def check():
    async with TestClient(TestServer(app)) as client:
      async def setting(key):
        response = await client.get("/v1/kova-params")
        document = await response.json()
        return next(item for item in document["settings"] if item["key"] == key)

      async def update(key, value, revision):
        response = await client.post("/v1/kova-params/update", json={"key": key, "value": value, "expectedRevision": revision})
        # KOVA kova_kovaweb_1216_move: every link update is refused, nothing saved
        assert response.status == 403
        return await response.json()

      def state(item, condition):
        # kova_paramstree_1208: a setting dependency (the labs switch over the diagnostics) has no condition
        return next(d["state"] for d in item["dependencies"] if d.get("condition") == condition)

      assert state(await setting(CRUISE_SYNC_KEY), "openpilotLongitudinalApplied") == "unknown"
      # kova_settingsfix_1204: verifiedCameraInput (met whenever the car was known) is gone from the definition
      assert state(await setting("navigation.speed_camera_profile"), "openpilotLongitudinalApplied") == "unknown"
      assert "verifiedCameraInput" not in {d.get("condition") for d in (await setting("navigation.speed_camera_profile"))["dependencies"]}
      # The screen brightness is the Fixed level and the auto maximum: no mode condition in any mode.
      assert not (await setting("display.onroad_brightness_fixed")).get("dependencies")
      assert (await update("display.onroad_brightness_mode", 2, 0)) == REFUSED and store.document()["revision"] == 0
      assert not (await setting("display.onroad_brightness_fixed")).get("dependencies")
      assert (await update(CRUISE_SYNC_KEY, 1, 1)) == REFUSED and store.document()["revision"] == 0

      cp = car.CarParams.new_message(alphaLongitudinalAvailable=True, pcmCruise=True)
      vehicle.values.update(CarParams=cp.to_bytes(), AlphaLongitudinalEnabled=True)
      cruise = await setting(CRUISE_SYNC_KEY)
      assert state(cruise, "openpilotLongitudinalApplied") == "pendingRestart"
      assert state(cruise, "openpilotCruiseSpeedOwner") == "pendingRestart"

      cp = car.CarParams.new_message(alphaLongitudinalAvailable=True, openpilotLongitudinalControl=True, pcmCruise=False)
      vehicle.values.update(CarParams=cp.to_bytes(), DisengageOnAccelerator=True)
      cruise = await setting(CRUISE_SYNC_KEY)
      assert state(cruise, "openpilotLongitudinalApplied") == "met"
      assert state(cruise, "openpilotCruiseSpeedOwner") == "met"
      assert state(cruise, "acceleratorDisengagementOff") == "unmet"
      assert state(await setting("navigation.speed_camera_profile"), "openpilotLongitudinalApplied") == "met"

      cp = car.CarParams.new_message(pcmCruise=True)
      vehicle.values["CarParams"] = cp.to_bytes()
      cruise = await setting(CRUISE_SYNC_KEY)
      assert state(cruise, "openpilotLongitudinalApplied") == "unsupported"
      assert state(await setting(CRUISE_SYNC_SHADOW_KEY), "stockCruiseSpeedOwner") == "met"
      assert cruise["value"] == 0
      assert all("state" not in entry for entry in next(s for s in store.document()["settings"] if s["key"] == CRUISE_SYNC_KEY)["dependencies"])
      assert (await update(CRUISE_SYNC_KEY, 0, 2)) == REFUSED and store.document()["revision"] == 0

  asyncio.run(check())


def test_same_subnet_can_save_control_preferences_without_a_token(tmp_path, monkeypatch):
  directory = prepare_tls_identity(tmp_path / "identity")
  certificate = (directory / "server.pem").read_bytes()
  assert prepare_tls_identity(directory) == directory
  assert (directory / "server.pem").read_bytes() == certificate
  assert (directory / "server.key").stat().st_mode & 0o077 == 0
  assert not (directory / "token.sha256").exists()
  access, context = lan.load_lan_config(directory, require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))

  async def check():
    parked = False
    applied_curve = 0
    store = KovaParamsStore(MemoryBackend())
    jobs = []
    app = create_app(store, lambda: False, parked_provider=lambda: parked, applied_cruise_provider=lambda: 0,
                     applied_curve_provider=lambda: applied_curve, lan_access=access,
                     git=GitRepository(tmp_path, apply_allowed=lambda: True, enqueue=jobs.append))
    runner = web.AppRunner(app)
    await runner.setup()
    try:
      await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
      base = f"https://127.0.0.1:{runner.addresses[0][1]}"
      async with ClientSession(base, connector=TCPConnector(ssl=False)) as client:
        async with client.get("/v1/health") as response:
          assert response.status == 200
          assert (await response.json())["authentication"] == "localNetwork"
        async with client.get("/v1/health", headers={"Origin": "https://example.test"}) as response:
          assert response.status == 403
        async def read_settings(response):
          assert response.status == 200
          doc = await response.json()
          return doc, {setting["key"]: setting for setting in doc["settings"]}

        _, settings = await read_settings(await client.get("/v1/kova-params"))
        first = settings
        for key in (CRUISE_SYNC_KEY, CURVE_SLOWDOWN_KEY, "steering.always_on", "navigation.speed_camera_profile",
                    "display.onroad_brightness_fixed"):
          # KOVA kova_kovaweb_1216_move: the link reads every setting, it changes none (kovaweb does)
          assert settings[key]["access"] == "readOnly"

        payload = {"key": CRUISE_SYNC_KEY, "value": 1, "expectedRevision": 0}
        async with client.post("/v1/kova-params/update", json=payload, headers={"Origin": "https://example.test"}) as response:
          assert response.status == 403
        assert store.values()[CRUISE_SYNC_KEY] == 0

        async def save(key, value, revision):
          # KOVA kova_kovaweb_1216_move: the save is refused (403 link_read_only); what the device holds is read back after it
          async with client.post("/v1/kova-params/update", json={
            "key": key, "value": value, "expectedRevision": revision,
          }) as response:
            assert response.status == 403 and await response.json() == REFUSED
          return await read_settings(await client.get("/v1/kova-params"))

        doc, settings = await save(CRUISE_SYNC_KEY, 1, 0)
        assert doc["revision"] == 0
        # nothing saved: the saved 0 is what card applies (0), no change to take
        assert settings[CRUISE_SYNC_KEY]["applyState"] == "applied"
        assert settings[CRUISE_SYNC_KEY]["appliedValue"] == 0

        doc, settings = await save(CURVE_SLOWDOWN_KEY, 1, 1)
        assert doc["device"] == {"offroad": False, "parked": False}
        # nothing saved: the saved 0 is what plannerd applies (0)
        assert settings[CURVE_SLOWDOWN_KEY]["applyState"] == "applied"
        assert settings[CURVE_SLOWDOWN_KEY]["appliedValue"] == 0

        _, settings = await save("steering.always_on", 1, 2)
        assert settings["steering.always_on"]["applyStatus"] == "available"
        assert "appliedValue" not in settings["steering.always_on"]
        _, settings = await save("display.onroad_brightness_fixed", 65, 3)
        assert settings["display.onroad_brightness_fixed"]["value"] == first["display.onroad_brightness_fixed"]["value"] != 65
        await save(CRUISE_SYNC_SHADOW_KEY, 1, 4)
        assert all(store.values()[key] == 0 for key in (CRUISE_SYNC_KEY, CURVE_SLOWDOWN_KEY, "steering.always_on", CRUISE_SYNC_SHADOW_KEY))

        parked = True
        applied_curve = 1
        doc, settings = await read_settings(await client.get("/v1/kova-params"))
        assert doc["device"] == {"offroad": False, "parked": True}
        # the saved 0 differs from what plannerd reports (1)
        assert settings[CURVE_SLOWDOWN_KEY]["applyState"] == "applying"

        applied_curve = "unsupported"
        _, settings = await read_settings(await client.get("/v1/kova-params"))
        assert settings[CURVE_SLOWDOWN_KEY]["access"] == "readOnly"
        payload = {"key": CURVE_SLOWDOWN_KEY, "value": 0, "expectedRevision": 5}
        async with client.post("/v1/kova-params/update", json=payload) as response:
          assert response.status == 403
        assert store.values()[CURVE_SLOWDOWN_KEY] == 0
        async with client.post("/v1/git/apply", json={}) as response:
          assert response.status == 403
        assert not jobs

        access.address = ipaddress.IPv4Interface("127.0.0.2/32")
        async with client.get("/v1/health") as response:
          assert response.status == 403
    finally:
      await runner.cleanup()

  asyncio.run(check())


def test_curve_slowdown_preference_is_saved_and_remains_pending():
  async def check(client):
    for revision, value in enumerate((1, 0)):
      payload = {"key": CURVE_SLOWDOWN_KEY, "value": value, "expectedRevision": revision}
      # KOVA kova_kovaweb_1216_move: refused; the document read back holds the saved 0 at revision 0
      async with client.post("/v1/kova-params/update", json=payload) as response:
        assert response.status == 403 and await response.json() == REFUSED
      async with client.get("/v1/kova-params") as response:
        document = await response.json()
        assert document["revision"] == 0
        setting = next(s for s in document["settings"] if s["key"] == CURVE_SLOWDOWN_KEY)
        assert setting["type"] == "enum"
        assert setting["defaultValue"] == 0
        assert type(setting["value"]) is int and setting["value"] == 0
        # kova_settingsfix_1204: plannerd reads both curve switches (the definition says available, not pendingConsumer);
        # without a planner report this app shows the saved value of an immediate setting as applied
        assert setting["applyStatus"] == "available"
        assert (setting["appliedValue"], setting["applyState"]) == (0, "applied")

  asyncio.run(_with_client(check, is_offroad=False))


def test_native_longitudinal_exposes_numeric_preference_only_when_supported_and_parked():
  supported, parked, applied = False, False, False
  values = {NATIVE_LONG_PARAM: False}

  class Params:
    def get_bool(self, key):
      return values[key]

    def put_bool(self, key, value, *, block):
      assert block
      values[key] = value

  native = NativeLongitudinal(Params(), lambda: (supported, applied), lambda: parked)

  async def run():
    nonlocal supported, parked, applied
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: False, native_longitudinal=native)
    async with TestClient(TestServer(app)) as client:
      payload = {"key": NATIVE_LONG_KEY, "value": 1, "expectedRevision": 0, "expectedValue": 0}
      async with client.get("/v1/kova-params") as response:
        item = next(s for s in (await response.json())["settings"] if s["key"] == NATIVE_LONG_KEY)
      assert item["access"] == "readOnly" and item["availability"] == "unsupported"
      assert (await client.post("/v1/kova-params/update", json=payload)).status == 403
      supported = True
      assert (await client.post("/v1/kova-params/update", json=payload)).status == 403
      parked = True
      # KOVA kova_kovaweb_1216_move: parked or not, the link update is refused; the switch stays off
      assert (await client.post("/v1/kova-params/update", json=dict(payload, value=True))).status == 403
      async with client.post("/v1/kova-params/update", json=payload) as response:
        assert response.status == 403 and await response.json() == REFUSED
      async with client.get("/v1/kova-params") as response:
        item = next(s for s in (await response.json())["settings"] if s["key"] == NATIVE_LONG_KEY)
      assert type(item["value"]) is int and item["value"] == 0 and item["appliedValue"] == 0
      assert item["applyState"] == "applied"
      assert values[NATIVE_LONG_PARAM] is False
      assert (await client.post("/v1/kova-params/update", json=payload)).status == 403
      applied = True
      async with client.get("/v1/kova-params") as response:
        item = next(s for s in (await response.json())["settings"] if s["key"] == NATIVE_LONG_KEY)
      # the saved off differs from this start's longitudinal (on)
      assert item["applyState"] == "pendingRestart"

  asyncio.run(run())


def test_gateway_updates_cruise_config_seen_by_another_store():
  backend = MemoryBackend()
  runtime = KovaParamsStore(backend)
  gateway = KovaParamsStore(backend)
  effective = None

  async def check():
    nonlocal effective
    async with TestClient(TestServer(create_app(gateway, lambda: False, applied_cruise_provider=lambda: effective))) as client:
      result = await client.get("/v1/kova-params")
      assert result.status == 200
      settings = {setting["key"]: setting for setting in (await result.json())["settings"]}
      assert settings[CRUISE_SYNC_KEY]["value"] == 0
      assert settings[CRUISE_SYNC_KEY]["applyState"] == "awaitingStart"
      assert settings[CRUISE_SYNC_SHADOW_KEY]["value"] == 0

      payload = {"key": CRUISE_SYNC_KEY, "value": 1, "expectedRevision": 0}
      effective = 0
      # KOVA kova_kovaweb_1216_move: refused; neither store sees a change (the other store reads both switches off)
      response = await client.post("/v1/kova-params/update", json=payload)
      assert response.status == 403 and await response.json() == REFUSED
      settings = {setting["key"]: setting for setting in (await (await client.get("/v1/kova-params")).json())["settings"]}
      # the saved 0 is what card applies (0)
      assert settings[CRUISE_SYNC_KEY]["applyState"] == "applied"
      assert type(settings[CRUISE_SYNC_KEY]["appliedValue"]) is int
      assert settings[CRUISE_SYNC_KEY]["appliedValue"] == 0
      assert read_cruise_sync_settings(runtime) == (False, False)

      # kova_paramstree_1208: the diagnostics runs under the labs switch - labs on first
      payload = {"key": LABS_ENABLED_KEY, "value": 1, "expectedRevision": 1}
      assert (await client.post("/v1/kova-params/update", json=payload)).status == 403
      payload = {"key": CRUISE_SYNC_SHADOW_KEY, "value": 1, "expectedRevision": 2}
      response = await client.post("/v1/kova-params/update", json=payload)
      assert response.status == 403
      assert read_cruise_sync_settings(runtime) == (False, False)
      effective = 1
      result = await client.get("/v1/kova-params")
      settings = {setting["key"]: setting for setting in (await result.json())["settings"]}
      # the saved 0 differs from what card reports (1)
      assert settings[CRUISE_SYNC_KEY]["applyState"] == "applying"

  asyncio.run(check())


def test_curve_slowdown_reports_planner_application_and_unsupported_vehicle():
  store = KovaParamsStore(MemoryBackend())
  applied = "unsupported"
  longitudinal = "unknown"

  async def check():
    nonlocal applied, longitudinal
    app = create_app(store, lambda: False, applied_curve_provider=lambda: applied,
                     dependency_conditions=lambda: {"openpilotLongitudinalApplied": longitudinal})
    async with TestClient(TestServer(app)) as client:
      async def setting(response):
        assert response.status == 200
        return next(s for s in (await response.json())["settings"] if s["key"] == CURVE_SLOWDOWN_KEY)

      payload = {"key": CURVE_SLOWDOWN_KEY, "value": 1, "expectedRevision": 0}
      pending = await setting(await client.get("/v1/kova-params"))
      assert pending["applyState"] == "awaitingStart"
      assert "appliedValue" not in pending
      longitudinal = "unmet"
      # KOVA kova_kovaweb_1216_move: refused; the document read back holds the saved 0, readOnly on the link
      response = await client.post("/v1/kova-params/update", json=payload)
      assert response.status == 403 and await response.json() == REFUSED
      saved = await setting(await client.get("/v1/kova-params"))
      assert (saved["value"], saved["applyStatus"], saved["applyState"], saved["access"]) == (
        0, "available", "awaitingLongitudinal", "readOnly")
      assert saved["dependencies"][0]["state"] == "unmet"
      assert "appliedValue" not in saved

      longitudinal = "pendingRestart"
      waiting = await setting(await client.get("/v1/kova-params"))
      assert waiting["applyState"] == "awaitingLongitudinal"
      assert waiting["dependencies"][0]["state"] == "pendingRestart"
      longitudinal, applied = "met", None
      assert (await setting(await client.get("/v1/kova-params")))["applyState"] == "awaitingStart"
      applied = 0
      saved = await setting(await client.get("/v1/kova-params"))
      assert saved["applyPolicy"] == "immediate"  # kova_settingsapply_1203 B: applies while driving (was parked)
      # nothing saved: the saved 0 is what plannerd applies (0)
      assert saved["applyState"] == "applied"
      assert saved["value"] == 0 and saved["appliedValue"] == 0
      applied = 1
      active = await setting(await client.get("/v1/kova-params"))
      # the saved 0 differs from what plannerd reports (1)
      assert active["applyState"] == "applying"
      applied = "unsupported"
      unsupported = await setting(await client.get("/v1/kova-params"))
      assert unsupported["applyStatus"] == "unsupported"
      assert unsupported["access"] == "readOnly"
      assert "appliedValue" not in unsupported
      payload.update(value=0, expectedRevision=1)
      response = await client.post("/v1/kova-params/update", json=payload)
      assert response.status == 403
      assert store.values()[CURVE_SLOWDOWN_KEY] == 0
      longitudinal, applied = "unsupported", None
      unsupported = await setting(await client.get("/v1/kova-params"))
      assert "applyState" not in unsupported
      assert unsupported["applyStatus"] == "unsupported"
      assert (await client.post("/v1/kova-params/update", json=payload)).status == 403

  asyncio.run(check())


def test_health_describes_loopback_security_stage():
  async def test_case(client):
    response = await client.get("/v1/health")
    assert response.status == 200
    assert await response.json() == {
      "status": "ok",
      "schemaVersion": 1,
      "bindScope": "loopback",
      "authentication": "localProcessOnly",
    }

  asyncio.run(_with_client(test_case))


def test_reads_localized_kova_params_document():
  async def test_case(client):
    response = await client.get("/v1/kova-params")
    document = await response.json()
    setting = document["settings"][0]
    assert response.status == 200
    assert document["revision"] == 0
    assert setting["key"] == "steering.always_on"
    assert setting["title"]["ko"] == "항시 조향"
    assert setting["value"] == 0

  asyncio.run(_with_client(test_case))


def test_updates_setting_with_authoritative_offroad_state():
  async def test_case(client):
    response = await client.post("/v1/kova-params/update", json={
      "key": "steering.always_on",
      "value": 1,
      "expectedRevision": 0,
    })
    document = await response.json()
    # KOVA kova_kovaweb_1216_move: refused; the document read back is the one of before (revision 0, off)
    assert response.status == 403 and document == REFUSED
    document = await (await client.get("/v1/kova-params")).json()
    assert document["revision"] == 0
    assert document["settings"][0]["value"] == 0
    assert document["settings"][0]["applyStatus"] == "available"

  asyncio.run(_with_client(test_case))


def test_saves_always_on_steering_while_onroad_for_the_next_start():
  async def test_case(client):
    response = await client.post("/v1/kova-params/update", json={
      "key": "steering.always_on",
      "value": 1,
      "expectedRevision": 0,
    })
    # KOVA kova_kovaweb_1216_move: refused while driving too; the document read back still holds off
    assert response.status == 403 and await response.json() == REFUSED
    setting = next(s for s in (await (await client.get("/v1/kova-params")).json())["settings"] if s["key"] == "steering.always_on")
    assert setting["applyStatus"] == "available"
    assert setting["applyPolicy"] == "restart"
    assert setting["value"] == 0

  asyncio.run(_with_client(test_case, is_offroad=False))


def test_rejects_stale_revision():
  async def test_case(client):
    payload = {"key": "steering.always_on", "value": 1, "expectedRevision": 0}
    # KOVA kova_kovaweb_1216_move: both refused before the revision is looked at (kovaweb keeps the revision check)
    assert (await client.post("/v1/kova-params/update", json=payload)).status == 403
    response = await client.post("/v1/kova-params/update", json=payload)
    assert response.status == 403
    assert (await response.json())["error"]["code"] == "link_read_only"
    document = await (await client.get("/v1/kova-params")).json()
    assert (document["revision"], document["settings"][0]["value"]) == (0, 0)

  asyncio.run(_with_client(test_case))


def test_rejects_extra_fields_and_invalid_value_type():
  async def test_case(client):
    # KOVA kova_kovaweb_1216_move: refused before the body is read (kovaweb checks the fields and the value type)
    response = await client.post("/v1/kova-params/update", json={
      "key": "steering.always_on",
      "value": 1,
      "expectedRevision": 0,
      "isOffroad": True,
    })
    assert response.status == 403
    assert (await response.json())["error"]["code"] == "link_read_only"

    response = await client.post("/v1/kova-params/update", json={
      "key": "steering.always_on",
      "value": True,
      "expectedRevision": 0,
    })
    assert response.status == 403
    assert (await response.json())["error"]["code"] == "link_read_only"
    document = await (await client.get("/v1/kova-params")).json()
    assert (document["revision"], document["settings"][0]["value"]) == (0, 0)

  asyncio.run(_with_client(test_case))


def test_rejects_malformed_json():
  async def test_case(client):
    response = await client.post(
      "/v1/kova-params/update",
      data="{not-json",
      headers={"Content-Type": "application/json"},
    )
    # KOVA kova_kovaweb_1216_move: refused before the body is read
    assert response.status == 403
    assert (await response.json())["error"]["code"] == "link_read_only"
    document = await (await client.get("/v1/kova-params")).json()
    assert (document["revision"], document["settings"][0]["value"]) == (0, 0)

  asyncio.run(_with_client(test_case))


def test_corrupt_settings_are_unavailable_without_details():
  async def test_case(client):
    response = await client.get("/v1/kova-params")
    assert response.status == 503
    assert await response.json() == {
      "error": {
        "code": "kova_params_unavailable",
        "message": "stored settings failed validation",
      },
    }

  backend = MemoryBackend()
  backend.value = {"schemaVersion": 999, "revision": 0, "values": {}}
  app = create_app(KovaParamsStore(backend), lambda: True)

  async def run_test():
    async with TestClient(TestServer(app)) as client:
      await test_case(client)

  asyncio.run(run_test())


def test_onroad_screen_mode_switches_while_driving():
  # kova_clockimpl_1203 (janpoo 12/03 14:11): KovaLink switches the onroad screen Driving 0 <-> Clock 1 while driving
  key = "display.onroad_screen_mode"

  async def check(client):
    async with client.get("/v1/kova-params") as response:
      item = next(s for s in (await response.json())["settings"] if s["key"] == key)
    # KOVA kova_kovaweb_1216_move: the link shows the switch, kovaweb changes it
    assert (item["value"], item["defaultValue"], item["options"], item["access"]) == (0, 0, [0, 1], "readOnly")
    assert item["optionTitles"] == {"0": {"ko": "주행", "en": "Driving"}, "1": {"ko": "시계", "en": "Clock"}}
    for revision, value in enumerate((1, 0, 1, 0)):
      async with client.post("/v1/kova-params/update", json={"key": key, "value": value, "expectedRevision": revision}) as response:
        assert response.status == 403 and await response.json() == REFUSED
      async with client.get("/v1/kova-params") as response:
        document = await response.json()
      item = next(s for s in document["settings"] if s["key"] == key)
      assert document["revision"] == 0
      assert type(item["value"]) is int and item["value"] == 0
      # kova_settingsapply_1203 (janpoo 12/03 21:43, 22:27): an immediate setting reports the saved value as applied
      assert item["applyStatus"] == "available" and (item["appliedValue"], item["applyState"]) == (0, "applied")
    for bad in (2, -1, True, "1", 1.0):
      async with client.post("/v1/kova-params/update", json={"key": key, "value": bad, "expectedRevision": 4}) as response:
        assert response.status == 403
    async with client.get("/v1/kova-params") as response:
      document = await response.json()
    assert document["revision"] == 0 and next(s for s in document["settings"] if s["key"] == key)["value"] == 0

  asyncio.run(_with_client(check, is_offroad=False))
