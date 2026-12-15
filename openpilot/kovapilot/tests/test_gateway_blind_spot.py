"""KOVA kova_surround_1130: the blind-spot car in the KovaLink telemetry `objects` (gateway/radar_objects.py).

janpoo 2026-11-30 07:28: cars in the blind spot left the road view until they passed (rlog 000007b5).
KOVA: 측후방 감지가 켜져 있고 그쪽 옆·뒤에 레이더 차가 없으면 어림 자리 차 하나를 보냄."""
import json
from types import SimpleNamespace

from openpilot.kovapilot.gateway.radar_objects import (BLIND_SPOT_FRONT, BLIND_SPOT_IDS, LANE_LEFT, LANE_RIGHT,
                                                       REAR_CELL_IDS, REAR_CELL_LEFT, REAR_CELL_VEHICLE_LENGTH, RadarObjects)
from openpilot.kovapilot.tests.test_gateway_radar_objects import _point, _run, _sm
from openpilot.kovapilot.tests.test_gateway_rear_cells import _cell, _cells, _with_cells


def _bsm(sm, left=False, right=False, fresh=True):
  car = sm["carState"]
  car.leftBlindspot, car.rightBlindspot, car.blindspotFresh = left, right, fresh
  return sm


def _ids(scene):
  return [o["id"] for o in scene["objects"]] if "objects" in scene else None


def test_left_warning_without_radar_car_sends_one_approximate_car():
  objects = _run(RadarObjects(), _bsm(_sm([]), left=True))["objects"]
  assert objects == [{"id": BLIND_SPOT_IDS[0], "kind": "vehicle",
                      "distanceMeters": round(-(BLIND_SPOT_FRONT + REAR_CELL_VEHICLE_LENGTH), 2),
                      "leftMeters": REAR_CELL_LEFT, "relativeSpeedMps": 0.0, "lengthMeters": REAR_CELL_VEHICLE_LENGTH,
                      "lane": LANE_LEFT, "isLead": False, "approximate": True, "blindSpot": True}]
  json.dumps(objects)
  # inside the 6 m behind the ego the chase view draws and the app blind-spot zone
  assert -6.0 <= objects[0]["distanceMeters"] <= 0.5


def test_right_warning_and_both_sides():
  assert _ids(_run(RadarObjects(), _bsm(_sm([]), right=True))) == [BLIND_SPOT_IDS[1]]
  objects = _run(RadarObjects(), _bsm(_sm([]), left=True, right=True))["objects"]
  assert sorted(o["id"] for o in objects) == sorted(BLIND_SPOT_IDS)
  assert {o["lane"] for o in objects} == {LANE_LEFT, LANE_RIGHT}
  assert [o["leftMeters"] for o in objects if o["lane"] == LANE_RIGHT] == [-REAR_CELL_LEFT]


def test_no_warning_or_stale_monitor_changes_nothing():
  points = [_point(5, 12.3, 3.8, -1.25)]
  assert _run(RadarObjects(), _bsm(_sm(points))) == _run(RadarObjects(), _sm(points))
  assert _run(RadarObjects(), _bsm(_sm(points), left=True, fresh=False)) == _run(RadarObjects(), _sm(points))
  # stale carState: no car either
  sm = _bsm(_sm([]), left=True)
  sm.alive = dict(sm.alive, carState=False)
  scene = RadarObjects()(sm, 1_000_000_001)
  assert scene is None or all(o["id"] not in BLIND_SPOT_IDS for o in scene)


def test_radar_car_beside_is_kept_and_no_extra_car():
  # the radar reports the car beside at dRel 0 (000007b5 segment 2 45.6 s)
  scene = _run(RadarObjects(), _bsm(_sm([_point(195, 0.0, 3.7, 0.5)]), left=True))
  assert _ids(scene) == [195]


def test_radar_car_ahead_on_that_side_does_not_hide_the_blind_spot_car():
  scene = _run(RadarObjects(), _bsm(_sm([_point(195, 10.8, 4.1, 1.0)]), left=True))
  assert sorted(_ids(scene)) == sorted([BLIND_SPOT_IDS[0], 195])
  assert [o["distanceMeters"] for o in scene["objects"]] == sorted(o["distanceMeters"] for o in scene["objects"])


def test_near_rear_cell_car_is_the_same_car_far_one_stays():
  near = _with_cells(_bsm(_sm([]), left=True), _cells(left=_cell(True, 2.0)))
  assert _ids(_run(RadarObjects(), near)) == [BLIND_SPOT_IDS[0]]
  far = _with_cells(_bsm(_sm([]), left=True), _cells(left=_cell(True, 20.0)))
  assert sorted(_ids(_run(RadarObjects(), far))) == sorted([REAR_CELL_IDS[0], BLIND_SPOT_IDS[0]])
  # the other side's rear cell car stays
  other = _with_cells(_bsm(_sm([]), left=True), _cells(right=_cell(True, 2.0)))
  assert sorted(_ids(_run(RadarObjects(), other))) == sorted([REAR_CELL_IDS[1], BLIND_SPOT_IDS[0]])


def test_without_radar_tracks_the_blind_spot_car_alone():
  scene = _run(RadarObjects(), _bsm(_sm([_point(5, 12.3, 3.8, -1.25)], radar_fresh=False), right=True))
  assert _ids(scene) == [BLIND_SPOT_IDS[1]]


def test_car_state_without_the_fresh_field_sends_nothing():
  sm = _sm([])
  sm["carState"].leftBlindspot = True  # no blindspotFresh (older carState)
  assert _ids(_run(RadarObjects(), sm)) == []


def test_bad_car_state_never_raises():
  sm = _sm([])
  sm["carState"] = SimpleNamespace(vEgo=20., blindspotFresh=True)  # no leftBlindspot
  RadarObjects()(sm, 1_000_000_001)
