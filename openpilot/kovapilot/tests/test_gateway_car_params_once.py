"""The gateway reads the CarParams once per start for everything (kova_settingsapply2_1203 (바), janpoo 2026-12-03 23:56
"차량 정보를 4번 읽는건 줄여줘"): the dependency conditions and the openpilot longitudinal capability take the CarParams of
apply_states.SessionCarParams and the parse of apply_states.parse_car_params, so a KovaLink document reads no CarParams
and each CarParams is parsed once. The documents stay the same as when everything read the CarParams itself."""
import asyncio

import pytest
from aiohttp.test_utils import TestClient, TestServer

from opendbc.car.structs import car
from openpilot.kovapilot.config.kova_params import kova_params_settings, KovaParamsStore, load_bundled_catalog
from openpilot.kovapilot.gateway import apply_states, native_longitudinal
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.native_longitudinal import NativeLongitudinal, vehicle_capability, vehicle_dependency_conditions
from openpilot.kovapilot.tests.kovalink_text import link_activity, link_badge
from openpilot.kovapilot.tests.test_gateway_apply_states import VehicleParams, car_params
from openpilot.kovapilot.tests.test_gateway_runtime_states import MemoryBackend

CONDITIONS = ("openpilotLongitudinalApplied", "independentLateralControl", "blindSpotMonitor", "blinkerOutput")


def _alpha(**kwargs) -> bytes:
  # the test car with openpilot longitudinal available (its switch is then supported and gets an applyState)
  with car.CarParams.from_bytes(car_params(**kwargs)) as cp:
    builder = cp.as_builder()
  builder.alphaLongitudinalAvailable = True
  return builder.to_bytes()


ALL_FLAGS = _alpha(long=True, pedal_resume=True, blinker_flag=True, always_on=True)
STOCK_LONG = _alpha(long=False)
OPENPILOT_LONG = _alpha(long=True)


class Params(VehicleParams):
  """device_state_params: counts the CarParams reads (a file read on the comma)."""

  def put_bool(self, key, value, block=False):
    self.values[key] = value


@pytest.fixture
def parses(monkeypatch):
  """Counts car.CarParams.from_bytes, starting with an empty parse cache."""

  class Counting:
    count = 0

    def __getattr__(self, name):
      return getattr(original, name)

    def from_bytes(self, *args, **kwargs):
      Counting.count += 1
      return original.from_bytes(*args, **kwargs)

  original = car.CarParams
  cache_clear = getattr(getattr(apply_states, "parse_car_params", None), "cache_clear", lambda: None)
  cache_clear()
  monkeypatch.setattr(car, "CarParams", Counting())
  yield Counting
  cache_clear()


def gateway_app(vehicle, state, values=None):
  """The app the way gateway/__main__.py makes it: one SessionCarParams for applyState, the conditions and the capability."""
  def provider():
    state["provider_reads"] = state.get("provider_reads", 0) + 1
    return vehicle.get("CarParams")

  session = apply_states.SessionCarParams(provider)
  view = apply_states.SessionParams(vehicle, session, lambda: not state["onroad"])
  return create_app(KovaParamsStore(MemoryBackend(values)), lambda: not state["onroad"], parked_provider=lambda: False,
                    dependency_conditions=lambda: vehicle_dependency_conditions(view),
                    native_longitudinal=NativeLongitudinal(vehicle, lambda: vehicle_capability(view), lambda: False),
                    session_car_params=session)


def direct_app(vehicle, state, values=None):
  """The app as before (4c8d00d5e __main__.py): the conditions and the capability read the CarParams themselves."""
  return create_app(KovaParamsStore(MemoryBackend(values)), lambda: not state["onroad"], parked_provider=lambda: False,
                    dependency_conditions=lambda: vehicle_dependency_conditions(vehicle),
                    native_longitudinal=NativeLongitudinal(vehicle, lambda: vehicle_capability(vehicle), lambda: False),
                    car_params=lambda: vehicle.get("CarParams"))


async def _get(client):
  response = await client.get("/v1/kova-params")
  assert response.status == 200
  return {item["key"]: item for item in (await response.json())["settings"]}


def _run(app, steps):
  async def run():
    async with TestClient(TestServer(app)) as client:
      return await steps(client)

  return asyncio.run(run())


def test_a_document_reads_no_car_params_and_parses_each_once(parses):
  vehicle = Params(ALL_FLAGS)
  vehicle.values["AlphaLongitudinalEnabled"] = True
  state = {"onroad": True}

  async def steps(client):
    items = await _get(client)
    first = (vehicle.reads, parses.count)
    for _ in range(9):
      items = await _get(client)
    return first, items

  (reads, parsed), items = _run(gateway_app(vehicle, state, {"steering.always_on": 1}), steps)
  # the start's one read (SessionCarParams) and one parse for the session flags, the conditions and the capability
  assert (reads, parsed) == (1, 1) and state["provider_reads"] == 1
  assert (vehicle.reads, parses.count) == (1, 1)
  assert items["cruise.openpilot_longitudinal"]["applyState"] == "applied"
  assert items["steering.always_on"]["applyState"] == "applied"


def test_a_new_start_reads_the_new_car_params(parses):
  # offroad after a drive with stock longitudinal (openpilot longitudinal saved on), then a start where card writes new
  # CarParams with openpilot longitudinal
  vehicle = Params(STOCK_LONG)
  vehicle.values["AlphaLongitudinalEnabled"] = True
  state = {"onroad": False}

  async def steps(client):
    seen = []

    async def documents(count):
      items = None
      for _ in range(count):
        items = await _get(client)
      lane_change = items["steering.lane_change_one_touch_hold"]["dependencies"]  # kova_frontcell_1209: BSM is its first too
      seen.append((items["cruise.openpilot_longitudinal"]["applyState"], vehicle.reads, lane_change))

    await documents(3)
    # the next start: the manager clears the CarParams, card writes them a few seconds later
    vehicle.values["CarParams"] = None
    state["onroad"] = True
    await documents(2)
    vehicle.values["CarParams"] = OPENPILOT_LONG
    await documents(3)
    # the drive ends: the CarParams stay; read once more
    state["onroad"] = False
    await documents(2)
    return seen

  seen = _run(gateway_app(vehicle, state), steps)
  assert [(apply_state, reads) for apply_state, reads, _ in seen] == [
    ("pendingRestart", 1),  # offroad: one read for the last start's CarParams
    ("awaitingStart", 3),  # onroad, nothing written yet: read again until card writes
    ("applied", 4),  # card wrote them: once
    ("applied", 5)]  # offroad again: once
  # the lane camera needs the blind spot monitor (first dependency): unknown until card wrote the CarParams
  assert seen[1][2][0]["condition"] == "blindSpotMonitor" and seen[1][2][0]["state"] == "unknown"
  assert seen[2][2][0]["state"] != "unknown"
  assert parses.count == 2  # two CarParams, each parsed once


def test_conditions_follow_the_start_like_a_read_every_time():
  # every stage of the start above: the same documents as reading the CarParams on every document (as before)
  for raw in (STOCK_LONG, None, OPENPILOT_LONG, car_params(spas=False, long=True)):
    for onroad in (True, False):
      for saved in (False, True):
        shown = []
        for make in (gateway_app, direct_app):
          vehicle = Params(raw)
          vehicle.values["AlphaLongitudinalEnabled"] = saved

          async def steps(client):
            return [await _get(client) for _ in range(2)]

          shown.append(_run(make(vehicle, {"onroad": onroad}), steps))
        assert shown[0] == shown[1], (raw is None, onroad, saved)


def test_the_documents_are_the_same_as_reading_every_time():
  # settingsapply_1203 RESULT 5: 5 cars x onroad/offroad x 3 value sets x the saved openpilot longitudinal 2 ways
  catalog = kova_params_settings(load_bundled_catalog())  # kova_settingsfix_1204: the KovaParams values only
  every_on = {s["key"]: (s["options"][-1] if s.get("options") else s["defaultValue"]) for s in catalog}
  every_off = {s["key"]: (s["options"][0] if s.get("options") else s["defaultValue"]) for s in catalog}
  cars = (car_params(long=True, pedal_resume=True, blinker_flag=True, always_on=True), car_params(long=True),
          car_params(long=False), car_params(spas=False, long=True), None)
  compared = 0
  for raw in cars:
    for onroad in (True, False):
      for values in (every_on, every_off, {}):
        for saved in (False, True):
          documents = []
          for make in (gateway_app, direct_app):
            vehicle = Params(raw)
            vehicle.values["AlphaLongitudinalEnabled"] = saved
            documents.append(_run(make(vehicle, {"onroad": onroad}, values), _get))
          assert documents[0] == documents[1]
          assert ({k: (link_activity(s), link_badge(s)) for k, s in documents[0].items()} ==
                  {k: (link_activity(s), link_badge(s)) for k, s in documents[1].items()})
          compared += len(documents[0])
  assert compared >= 5 * 2 * 3 * 2 * 21


def test_a_setting_change_takes_this_starts_car_params(parses):
  vehicle = Params(OPENPILOT_LONG)
  vehicle.values["AlphaLongitudinalEnabled"] = True
  state = {"onroad": True}

  async def steps(client):
    await _get(client)
    reads = vehicle.reads
    document = await (await client.get("/v1/kova-params")).json()
    response = await client.post("/v1/kova-params/update", json={"key": "cruise.curve_slowdown", "value": 1,
                                                                  "expectedRevision": document["revision"]})
    # KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 'kovaweb A'): the link save is refused before it reads
    # anything (0c2388259 [전달 ②]); the setting stays off at the same revision. KOVA: 링크 저장 거절·값 그대로.
    after = await (await client.get("/v1/kova-params")).json()
    value = next(s for s in after["settings"] if s["key"] == "cruise.curve_slowdown")["value"]
    return reads, response.status, (value, after["revision"] == document["revision"])

  reads, status, saved = _run(gateway_app(vehicle, state), steps)
  assert status == 403 and reads == 1 and vehicle.reads == 1 and parses.count == 1
  assert saved == (0, True)


def test_direct_callers_read_the_car_params_once_and_parse_once(parses):
  # vehicle_info and the tests call the conditions with plain Params: one read a call (four before), one parse per CarParams
  vehicle = Params(car_params(long=True, blinker_flag=True))
  conditions = vehicle_dependency_conditions(vehicle)
  assert vehicle.reads == 1 and parses.count == 1
  assert vehicle_dependency_conditions(vehicle) == conditions and vehicle.reads == 2 and parses.count == 1
  assert {conditions[key] for key in CONDITIONS} <= {"met", "unsupported"}
  assert conditions["openpilotLongitudinalApplied"] == "met"
  assert vehicle_capability(vehicle) == (False, True) and vehicle.reads == 3 and parses.count == 1
  # unreadable and missing CarParams: unknown, as before
  assert {vehicle_dependency_conditions(Params(b"bad"))[key] for key in CONDITIONS} == {"unknown"}
  assert {vehicle_dependency_conditions(Params(None))[key] for key in CONDITIONS} == {"unknown"}
  assert native_longitudinal._vehicle_longitudinal_state(Params(b"bad")) == (None, False, None)
