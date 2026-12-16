"""When a saved KovaParams value takes effect, as the gateway tells KovaLink (kova_settingsapply_1203, janpoo 2026-12-03 21:43:
what changes while driving says so at once, what needs the next start says '다음 시동부터')."""
import asyncio
from copy import deepcopy
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsStore
from openpilot.kovapilot.gateway import apply_states
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.navigation.nav_blinker import MODE_LANE, NavBlinker, SESSION_FLAG, nav_blinker_session_output
from openpilot.kovapilot.tests.kovalink_text import link_badge
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import kova_spas

BLINKER = "steering.auto_blinker"
ALWAYS_ON = "steering.always_on"
AUTO_CRUISE = "engagement.auto_cruise"
NEXT_START = "저장됨 · 다음 시동부터 적용"


class MemoryBackend:
  def __init__(self):
    self.value = None

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY
    self.value = deepcopy(value)


class VehicleParams:
  """Params with this session's CarParams (written by card at the start); counts the CarParams reads."""

  def __init__(self, raw):
    self.values = {"CarParams": raw}
    self.reads = 0

  def get(self, key):
    if key == "CarParams":
      self.reads += 1
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))


def car_params(*, blinker_flag=False, always_on=False, spas=True, pedal_resume=False, long=False) -> bytes:
  cp = car.CarParams.new_message()
  cp.brand = "hyundai"
  cp.steerControlType = "angle"
  cp.flags = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC)
  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
  cp.kovaFlags = int(HyundaiKovaFlags.CANFD_ANGLE_STEERING) | (int(HyundaiKovaFlags.SPAS_BLINKER) if spas else 0)
  cp.openpilotLongitudinalControl = long
  cp.pcmCruise = not long
  configs = cp.init("safetyConfigs", 1)
  configs[0].safetyModel = "hyundaiCanfd"
  configs[0].safetyParam = SESSION_FLAG if blinker_flag else 0
  experience = 0
  if always_on:
    experience |= ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  if pedal_resume:
    experience |= ALTERNATIVE_EXPERIENCE.PEDAL_RESUME
  cp.alternativeExperience = experience
  return cp.to_bytes()


def make_app(*, onroad=True, raw=None, values=None):
  from openpilot.kovapilot.gateway.native_longitudinal import vehicle_dependency_conditions

  backend = MemoryBackend()
  backend.value = {"schemaVersion": 1, "revision": 1, "values": dict(values or {})}
  vehicle = VehicleParams(raw)
  state = {"onroad": onroad, "car_params_reads": 0}

  def session_car_params():
    state["car_params_reads"] += 1
    return vehicle.values["CarParams"]

  app = create_app(KovaParamsStore(backend), lambda: not state["onroad"], parked_provider=lambda: False,
                   car_params=session_car_params, dependency_conditions=lambda: vehicle_dependency_conditions(vehicle))
  return app, vehicle, state


def _documents(app, count=1):
  async def get():
    async with TestClient(TestServer(app)) as client:
      documents = []
      for _ in range(count):
        response = await client.get("/v1/kova-params")
        assert response.status == 200
        documents.append({item["key"]: item for item in (await response.json())["settings"]})
      return documents

  return asyncio.run(get())


def _document(**kwargs):
  return _documents(make_app(**kwargs)[0])[0]


# ---- A: chosen once per session (CarParams flags)
def test_auto_blinker_on_without_the_session_flag_says_next_start():
  item = _document(raw=car_params(blinker_flag=False), values={BLINKER: 2})[BLINKER]
  assert (item["appliedValue"], item["applyState"]) == (0, "pendingRestart")
  assert link_badge(item) == NEXT_START


def test_auto_blinker_with_the_session_flag_changes_at_once():
  for value in (0, 1, 2):
    item = _document(raw=car_params(blinker_flag=True), values={BLINKER: value})[BLINKER]
    assert (item["appliedValue"], item["applyState"]) == (value, "applied")
    assert link_badge(item) == "적용됨"
  off = _document(raw=car_params(blinker_flag=False), values={BLINKER: 0})[BLINKER]
  assert (off["appliedValue"], off["applyState"]) == (0, "applied")


def test_session_setting_offroad_waits_for_the_next_start_with_the_last_session_value():
  item = _document(onroad=False, raw=car_params(blinker_flag=False), values={BLINKER: 2})[BLINKER]
  assert (item["appliedValue"], item["applyState"]) == (0, "awaitingStart")
  assert link_badge(item) == NEXT_START
  same = _document(onroad=False, raw=car_params(blinker_flag=True), values={BLINKER: 2})[BLINKER]
  assert same["applyState"] == "awaitingStart" and link_badge(same) is None
  unknown = _document(onroad=False, raw=None, values={BLINKER: 2})[BLINKER]
  assert unknown["applyState"] == "awaitingStart" and "appliedValue" not in unknown


def test_always_on_follows_the_session_flag():
  on = _document(raw=car_params(always_on=True), values={ALWAYS_ON: 1})[ALWAYS_ON]
  assert (on["appliedValue"], on["applyState"]) == (1, "applied")
  turned_off = _document(raw=car_params(always_on=True), values={ALWAYS_ON: 0})[ALWAYS_ON]
  assert (turned_off["appliedValue"], turned_off["applyState"]) == (1, "pendingRestart")
  assert link_badge(turned_off) == NEXT_START
  turned_on = _document(raw=car_params(always_on=False), values={ALWAYS_ON: 1})[ALWAYS_ON]
  assert (turned_on["appliedValue"], turned_on["applyState"]) == (0, "pendingRestart")


def test_a_car_that_cannot_take_the_flag_gets_no_next_start_promise():
  item = _document(raw=car_params(spas=False), values={BLINKER: 2})[BLINKER]
  assert "applyState" not in item and "appliedValue" not in item


def test_auto_cruise_on_is_next_start_without_the_panda_flag_and_off_at_once():
  item = _document(raw=car_params(long=True, pedal_resume=False), values={AUTO_CRUISE: 1})[AUTO_CRUISE]
  assert (item["appliedValue"], item["applyState"]) == (0, "pendingRestart")
  assert item["applyPolicy"] == "restart" and link_badge(item) == NEXT_START
  with_flag = _document(raw=car_params(long=True, pedal_resume=True), values={AUTO_CRUISE: 1})[AUTO_CRUISE]
  assert (with_flag["appliedValue"], with_flag["applyState"]) == (1, "applied")
  turned_off = _document(raw=car_params(long=True, pedal_resume=True), values={AUTO_CRUISE: 0})[AUTO_CRUISE]
  assert (turned_off["appliedValue"], turned_off["applyState"]) == (0, "applied")
  # stock longitudinal (camera SCC angle steering): the SET/MAIN copy flag, the same way
  stock = _document(raw=car_params(long=False), values={AUTO_CRUISE: 1})[AUTO_CRUISE]
  assert (stock["appliedValue"], stock["applyState"]) == (0, "pendingRestart")


def test_car_params_are_read_once_per_start():
  app, vehicle, state = make_app(raw=car_params(blinker_flag=True), values={BLINKER: 2})

  async def check():
    async with TestClient(TestServer(app)) as client:
      async def documents(count):
        items = None
        for _ in range(count):
          response = await client.get("/v1/kova-params")
          items = {item["key"]: item for item in (await response.json())["settings"]}
        return items

      await documents(5)
      assert state["car_params_reads"] == 1
      state["onroad"] = False  # the drive ended: once more (the last session's CarParams stay until the next start)
      await documents(3)
      assert state["car_params_reads"] == 2
      # the next start: card clears and writes them again a few seconds later; read until they are there
      vehicle.values["CarParams"] = None
      state["onroad"] = True
      await documents(2)
      assert state["car_params_reads"] == 4
      vehicle.values["CarParams"] = car_params(blinker_flag=False)
      items = await documents(3)
      assert state["car_params_reads"] == 5
      assert items[BLINKER]["applyState"] == "pendingRestart"

  asyncio.run(check())


# ---- C: read again while running: the saved value is the applied one
def test_immediate_setting_says_applied_at_once():
  items = _document(raw=car_params(), values={"display.onroad_screen_mode": 1, "steering.lane_centering": 1})
  for key in ("display.onroad_screen_mode", "steering.lane_centering", "power.auto_power_off_minutes"):
    item = items[key]
    assert (item["appliedValue"], item["applyState"]) == (item["value"], "applied")
    assert link_badge(item) == "바로 적용됨"


def test_without_a_car_params_provider_session_settings_are_unchanged():
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: False)
  items = _documents(app)[0]
  assert "applyState" not in items[BLINKER] and "applyState" not in items[ALWAYS_ON]


# ---- no turn signal request in a session without the panda flag
class _Sm(dict):
  def __init__(self, data):
    super().__init__(data)
    self.logMonoTime = {"kovaNavigation": 1_000_000_000}


def _blinker_world(session_flag: bool, mode=MODE_LANE):
  configs = [SimpleNamespace(safetyModel="hyundaiCanfd", safetyParam=SESSION_FLAG if session_flag else 0)]
  nb = NavBlinker(SimpleNamespace(brand="hyundai", kovaFlags=kova_spas(True), safetyConfigs=configs), mode=mode)
  cs = SimpleNamespace(vEgo=20.0, leftBlinker=False, rightBlinker=False, leftBlinkerStalk=False, rightBlinkerStalk=False,
                       blinkerStalkFresh=True, steeringAngleDeg=0.0, gearShifter="drive", buttonEvents=[],
                       cruiseState=SimpleNamespace(available=True), standstill=False, steerFaultTemporary=False,
                       steerFaultPermanent=False)
  cc = SimpleNamespace(enabled=True, latActive=True, orientationNED=[0.0, 0.0, 0.0])
  current = SimpleNamespace(valid=True, turnType=12, distanceM=50.0)
  navigation = SimpleNamespace(source="kovaNaviV2", offRoute=False, current=current, laneValid=False, laneCount=0,
                               currentLane=0)
  sm = {"carState": cs, "carControl": cc, "kovaNavigation": navigation,
        "selfdriveState": SimpleNamespace(active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)}
  return nb, _Sm(sm)


def test_no_turn_signal_request_without_the_session_flag():
  for flag, expected in ((True, custom.KovaTurnSignal.left), (False, custom.KovaTurnSignal.none)):
    nb, sm = _blinker_world(flag)
    assert nb.update(sm, 1_100_000_000, log.LaneChangeState.off, log.LaneChangeDirection.none) == expected
    # the lane change turn signal (2) too
    nb, sm = _blinker_world(flag)
    sm["kovaNavigation"].current.valid = False
    lane = nb.update(sm, 1_100_000_000, log.LaneChangeState.laneChangeStarting, log.LaneChangeDirection.right)
    assert lane == (custom.KovaTurnSignal.right if flag else custom.KovaTurnSignal.none)
  assert not nav_blinker_session_output(SimpleNamespace(brand="hyundai", kovaFlags=kova_spas(True), safetyConfigs=[]))
  assert apply_states.SESSION_KEYS
