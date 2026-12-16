"""Comma getting ready after ignition (janpoo 11/30 08:45): "준비중 표시는 꼭 자동 크루즈만이 아니라 콤마 자체가
기능을 제공하기 전까지 표시하기 위함이야".

selfdrived shows commaPreparing (and selfdriveState.kovaPreparing for the link) from ignition until comma can engage:
selfdrived initialized, CAN valid, pandaStates, longitudinalPlan, carControl and modelV2 fresh, panda running the
safety of these CarParams with valid rx checks, all for 1 s (the automatic start uses the same system part), or
openpilot engaged. Whatever the automatic cruise preference, the gear, the longitudinal mode; the driver's part
(brake, doors, belt, speed, MAIN) does not count. Latched for the ignition session, shown again at the next one.
"""
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges.auto_engage_runtime import READY_SERVICES, CommaStartUp
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.kovapilot.tests.test_auto_engage_ready_hold import _finish_start_up, _ignition_in_drive, _preparing
from openpilot.kovapilot.tests.test_launch_engage import _status

EN = log.OnroadEvent.EventName


def _gone_after_one_second(runtime):
  for _ in range(10):
    runtime.step()
    assert _preparing(runtime)
  runtime.step()
  assert not _preparing(runtime)


def test_same_services_as_the_automatic_start():
  assert READY_SERVICES == ("pandaStates", "longitudinalPlan", "carControl", "modelV2")


def test_shown_in_park_with_the_automatic_cruise_off_until_ready(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path, requested=False)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.safetyModel = "noOutput"
  runtime.sd.initialized = False
  for _ in range(30):
    runtime.step()
    assert _preparing(runtime)
  assert runtime.cs.gearShifter == "park"
  _finish_start_up(runtime, panda)
  _gone_after_one_second(runtime)
  assert _status() == ("off", "off")
  # latched: a later loss is a fault with its own alerts
  panda.safetyRxChecksInvalid = True
  runtime.sd.sm.alive["modelV2"] = False
  for _ in range(5):
    runtime.step()
    assert not _preparing(runtime)


def test_each_part_keeps_it_shown(monkeypatch, tmp_path):
  parts = ("initialized", "can", "rx", "safety", *READY_SERVICES)
  for part in parts:
    (tmp_path / part).mkdir()
    runtime = _runtime(monkeypatch, tmp_path / part, requested=False)
    sm = runtime.sd.sm
    panda = sm["pandaStates"][0]
    if part == "initialized":
      runtime.sd.initialized = False
    elif part == "can":
      runtime.cs.canValid = False
    elif part == "rx":
      panda.safetyRxChecksInvalid = True
    elif part == "safety":
      panda.safetyModel = "noOutput"
    else:
      sm.valid[part] = False
    for _ in range(30):
      runtime.step()
      assert _preparing(runtime), part
    runtime.sd.initialized = True
    runtime.cs.canValid = True
    panda.safetyRxChecksInvalid = False
    panda.safetyModel = "hyundai"
    sm.valid = dict.fromkeys(sm, True)
    _gone_after_one_second(runtime)


def test_driver_part_does_not_count(monkeypatch, tmp_path):
  # brake held, doors open, belt off, no MAIN, standing still in Park, no controls allowed: comma is ready all the same
  runtime = _runtime(monkeypatch, tmp_path, requested=False)
  runtime.cs.brakePressed = True
  runtime.cs.doorOpen = True
  runtime.cs.seatbeltUnlatched = True
  runtime.cs.cruiseState.available = False
  runtime.sd.sm["pandaStates"][0].controlsAllowed = False
  _gone_after_one_second(runtime)


def test_any_gear_and_the_stock_longitudinal(monkeypatch, tmp_path):
  (tmp_path / "drive").mkdir()
  runtime = _runtime(monkeypatch, tmp_path / "drive")
  panda = _ignition_in_drive(runtime)
  assert _preparing(runtime)
  assert _status() == ("preparing", "preparing")
  _finish_start_up(runtime, panda)
  _gone_after_one_second(runtime)

  (tmp_path / "stock").mkdir()
  runtime = _runtime(monkeypatch, tmp_path / "stock", stock=True, requested=False)
  _gone_after_one_second(runtime)


def test_gone_at_the_engagement(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path, requested=False)
  panda = runtime.sd.sm["pandaStates"][0]
  panda.safetyModel = "noOutput"
  runtime.step()
  assert _preparing(runtime)
  # an engagement is the proof comma gives its functions (the start-up has its own 1 s still running)
  runtime.sd.enabled = True
  runtime.sd.auto_engage.update(runtime.cs, runtime.sd.sm, runtime.sd.events, initialized=True, enabled=True,
                                now_ns=runtime.now_ns)
  assert not runtime.sd.auto_engage.preparing
  runtime.sd.enabled = False
  runtime.step()
  assert not _preparing(runtime)


def test_shown_again_at_the_next_ignition(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path, requested=False)
  _gone_after_one_second(runtime)
  runtime.sd.sm["deviceState"].startedMonoTime = runtime.now_ns
  _gone_after_one_second(runtime)


def test_offroad_and_dashcam_never():
  assert not CommaStartUp(car.CarParams.new_message(passive=True)).preparing
  assert not CommaStartUp(car.CarParams.new_message(dashcamOnly=True)).preparing
  assert not CommaStartUp(car.CarParams.new_message(notCar=True)).preparing
  assert CommaStartUp(car.CarParams.new_message()).preparing


def test_offroad_runtime_not_preparing(monkeypatch, tmp_path):
  runtime = _runtime(monkeypatch, tmp_path, requested=False)
  runtime.sd.sm["deviceState"].started = False
  for _ in range(3):
    runtime.step()
    assert not _preparing(runtime)


def test_link_road_scene_preparing():
  class Sample(dict):
    pass

  sm = Sample(carState=car.CarState.new_message(vEgo=0.0, gearShifter="park"),
              selfdriveState=log.SelfdriveState.new_message(enabled=False),
              kovaSelfdriveState=custom.KovaSelfdriveState.new_message(kovaPreparing=True))  # kova_up10_1215 5부 B
  sm.valid = {"carState": True, "selfdriveState": True, "modelV2": False, "kovaNavigation": False}
  sm.alive = dict(sm.valid)
  sm.logMonoTime = dict.fromkeys(sm.valid, 1_000_000_000)
  assert road_scene(sm, 1_000_000_001)["preparing"] is True
  sm["kovaSelfdriveState"] = custom.KovaSelfdriveState.new_message()  # kova_up10_1215 5부 B: not preparing
  assert "preparing" not in road_scene(sm, 1_000_000_001)
  # stale selfdriveState: the app keeps its default (not preparing)
  sm.valid["selfdriveState"] = False
  assert "preparing" not in road_scene(sm, 1_000_000_001)

