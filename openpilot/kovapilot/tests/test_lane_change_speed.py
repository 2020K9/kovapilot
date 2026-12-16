"""KOVA lane change speed (cruise.lane_change_speed, kovapilot/longitudinal/lane_change_speed.py).

janpoo 2026-11-29 18:24: while the turn signal waits for a lane change, fit the speed to the car ahead (side front) and
the car behind (side rear) in the target lane; the side front car is always checked. Closed-loop scenes run the real
LongitudinalPlanner (as selfdrive/test/longitudinal_maneuvers/maneuver.py) with side cars at constant speed.
"""
import json

import numpy as np
import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from opendbc.car.structs import car
from openpilot.kovapilot.tests.model_leads import no_model_leads  # kova_up10_1215 4부: comma 1.0 leadsV3 (model sees no lead)
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.kova_params import CATALOG_PATH
from openpilot.kovapilot.longitudinal import lane_change_speed as lcs
from openpilot.kovapilot.longitudinal.lane_change_speed import LaneChangeSpeed, front_speed, rear_speed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

KPH = CV.KPH_TO_MS
STANDARD = log.LongitudinalPersonality.standard
T_FOLLOW = get_T_FOLLOW(STANDARD)
LINE_X = [float(x) for x in np.linspace(0.0, 190.0, 33)]
LINES = [[-5.25] * 33, [-1.75] * 33, [1.75] * 33, [5.25] * 33]  # model y grows to the right
LANE_Y = {"left": 3.5, "right": -3.5, "own": 0.0}  # radar yRel grows to the left
NS = int(DT_MDL * 1e9)


def make_cp(radar=True):
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  CP.radarUnavailable = not radar
  return CP


class Scene:
  """Ego from v0 with the turn signal on to `side`, the model asking for model_accel. front/rear/lead/stand:
  (distance m, speed m/s); rear is behind the ego car. Events by time: gas_at, blinker_off_at, start_at (the lane change
  starts: DesireHelper leaves preLaneChange)."""

  def __init__(self, v0, cruise, *, front=None, rear=None, lead=None, stand=None, side="left", radar=True, radar_error=False,
               cells=True, hda=2, hda_flicker=False, nav_link=1, gas_at=None, blinker_off_at=None, start_at=None, duration=12.0, model_accel=0.0,
               enabled=True, use_feature=True, extra_front=None):
    self.__dict__.update(locals())
    del self.__dict__["self"]

  def run(self):
    CP = make_cp()
    planner = LongitudinalPlanner(CP, init_v=self.v0)
    feature = LaneChangeSpeed(CP, enabled=self.enabled) if self.use_feature else None
    n = round(self.duration / DT_MDL)
    x, v, a = 0.0, self.v0, 0.0
    others = {k: list(getattr(self, k)) for k in ("front", "rear", "lead", "stand", "extra_front") if getattr(self, k) is not None}
    if "rear" in others:
      others["rear"][0] = -others["rear"][0]
    out = {k: [] for k in ("t", "v", "a", "front", "rear", "lead", "cap", "floor", "active", "reason")}
    for i in range(n):
      t = i * DT_MDL
      now = 10**12 + i * NS
      gas = self.gas_at is not None and t >= self.gas_at
      blinker = not (self.blinker_off_at is not None and t >= self.blinker_off_at)
      waiting = blinker and not (self.start_at is not None and t >= self.start_at)
      gap = {k: p - x for k, (p, _) in others.items()}
      points = []
      for track_id, key in enumerate(("front", "extra_front", "stand")):
        if key in others and gap[key] >= 0.0:
          points.append({"trackId": track_id + 1, "dRel": gap[key], "yRel": LANE_Y[self.side], "vRel": others[key][1] - v})
      if "lead" in others:
        points.append({"trackId": 9, "dRel": gap["lead"], "yRel": 0.0, "vRel": others["lead"][1] - v})
      tracks = car.RadarData(points=points, errors={"radarFault": self.radar_error})
      cells = {"available": self.cells, "fresh": self.cells, "hdaIcon": 0 if self.hda_flicker and i % 5 in (1, 2) else self.hda,
               "navValid": self.nav_link is not None, "navLinkClass": self.nav_link or 0}
      if "rear" in others and 0.0 <= -gap["rear"] <= 25.0:
        cells["leftRear" if self.side == "left" else "rightRear"] = {"status": 1, "detected": True, "distance": -gap["rear"]}
      lead = (log.RadarState.LeadData(dRel=gap["lead"], vRel=others["lead"][1] - v, vLead=others["lead"][1],
                                      vLeadK=others["lead"][1], present=True, radar=True, modelProb=1.0)
              if "lead" in others else log.RadarState.LeadData())
      sm = {
        "radarState": log.RadarState(leadOne=lead),
        "modelV2": no_model_leads(log.ModelDataV2(action={"desiredAcceleration": self.model_accel},
                                   laneLines=[{"x": LINE_X, "y": y} for y in LINES],
                                   meta={"laneChangeState": "preLaneChange" if waiting else ("laneChangeStarting" if blinker else "off"),
                                         "laneChangeDirection": self.side if blinker else "none"})),
        "carState": car.CarState(vEgo=v, aEgo=a, standstill=v < 0.01, vCruise=self.cruise / KPH, gasPressed=gas,
                                 leftBlinker=blinker and self.side == "left", rightBlinker=blinker and self.side == "right",
                                 cruiseState={"enabled": True}, sideCells=cells),
        "controlsState": log.ControlsState(longControlState=LongCtrlState.pid),
        "selfdriveState": log.SelfdriveState(personality=STANDARD),
        "vehicleParameters": log.VehicleParameters(),
      }
      if feature is not None and self.radar:
        feature.receive_radar(tracks, now)
      planner.update(sm, now_ns=now, lane_change_speed=feature)
      plan = planner.lane_change_plan
      out["t"].append(t)
      out["v"].append(v)
      out["a"].append(a)
      for k in ("front", "rear", "lead"):
        out[k].append(gap.get(k, np.nan) if k != "rear" else -gap.get(k, np.nan))
      out["cap"].append(plan.cap if plan is not None and plan.cap is not None else np.nan)
      out["floor"].append(plan.floor if plan is not None and plan.floor is not None else np.nan)
      out["active"].append(plan is not None)
      out["reason"].append(feature.plan.reason if feature is not None else "")
      a = float(planner.output_a_target)
      v = max(v + a * DT_MDL, 0.0)
      x += v * DT_MDL
      for k in others:
        others[k][0] += others[k][1] * DT_MDL
    return {k: np.array(val) for k, val in out.items()}

  def baseline(self):
    self.use_feature = False
    try:
      return self.run()
    finally:
      self.use_feature = True


def same(a, b):
  for k in ("v", "a"):
    np.testing.assert_allclose(a[k], b[k], atol=1e-9)


def jerk_ok(a, limit=1.6 + 1e-6):
  return np.all(np.abs(np.diff(a)) <= limit * DT_MDL + 1e-9)


# ---- closed loop scenes

def test_no_side_cars_changes_nothing():
  scene = Scene(25.0, 27.0, lead=(60.0, 25.0))
  r = scene.run()
  same(r, scene.baseline())
  assert not r["active"][5:].all() or np.all(np.isnan(r["cap"])) and np.all(np.isnan(r["floor"]))


def test_side_front_only_slows_behind_it():
  # 90 km/h, a car 25 m ahead in the left lane at 72 km/h; set speed 90 km/h, the model holds the speed
  scene = Scene(25.0, 25.0, front=(25.0, 20.0), duration=20.0)
  r = scene.run()
  base = scene.baseline()
  assert base["front"][-1] < 0.0  # without it the car drives past the side front car
  assert r["v"][-1] <= 20.0 + 0.2  # at most the side front car speed in the end
  assert r["v"].min() >= 25.0 - lcs.DROP_MAX - 0.5
  assert r["front"].min() > STOP_DISTANCE
  assert r["front"][-1] > r["front"].min() + 5.0  # the gap opens again behind it
  assert r["a"].min() >= lcs.ACCEL_MIN - 1e-6
  assert r["v"].max() <= 25.0 + 1e-6
  assert jerk_ok(r["a"])


def test_side_front_closing_fast_slows_at_once():
  # 100 km/h, a car 40 m ahead in the left lane at 85 km/h (closing 4.2 m/s)
  scene = Scene(100 * KPH, 100 * KPH, front=(40.0, 85 * KPH), duration=20.0)
  r = scene.run()
  base = scene.baseline()
  first = np.argmax(r["a"] < -0.1)
  assert r["a"][first] < -0.1 and r["t"][first] <= 0.6
  assert r["a"].min() >= lcs.ACCEL_MIN - 1e-6
  assert base["front"][-1] < 0.0
  assert r["front"].min() > STOP_DISTANCE
  assert r["v"][-1] <= 85 * KPH + 0.2
  assert r["front"][-1] > r["front"].min()
  assert jerk_ok(r["a"])


def test_side_front_too_slow_to_follow_is_passed():
  # 100 km/h, a car 70 m ahead at 70 km/h: following it needs more than DROP_MAX; no slowing, it is passed
  scene = Scene(100 * KPH, 100 * KPH, front=(70.0, 70 * KPH), duration=10.0)
  r = scene.run()
  same(r, scene.baseline())
  assert np.all(np.isnan(r["cap"]))


def test_being_passed():
  low = 84 * KPH - lcs.DROP_MAX
  # drive 000007ab segment 18: 4 m ahead, 3.2 m/s slower (passed), and 46 m ahead, 4.0 m/s slower (fall in behind)
  assert lcs.being_passed(4.0, -3.2, 84 * KPH - 3.2, low)
  assert not lcs.being_passed(46.0, -4.0, 86 * KPH - 4.0, 86 * KPH - lcs.DROP_MAX)
  assert lcs.being_passed(10.0, -4.0, 20.0, 10.0)  # needs 2 m/s^2
  assert lcs.being_passed(70.0, -8.3, 70 * KPH, 80 * KPH)  # slower than the lowest speed allowed
  assert not lcs.being_passed(2.0, 0.5, 25.0, 20.0)  # not slower: a car beside at the same speed is fallen behind


def test_side_rear_with_flickering_stock_hda_still_raises():
  # the stock HDA icon flickers 0/3 (drive 000007ab): untrusted frames in between do not reset the closing speed
  scene = Scene(80 * KPH, 100 * KPH, rear=(12.0, 90 * KPH), duration=15.0, hda_flicker=True)
  r = scene.run()
  assert r["v"][-1] > 80 * KPH + 2.0
  assert r["v"].max() <= 100 * KPH + 1e-6
  assert r["a"].max() <= lcs.RAISE_ACCEL_MAX + 1e-6


def test_side_front_far_and_faster_changes_nothing():
  scene = Scene(25.0, 25.0, front=(80.0, 28.0))
  same(scene.run(), scene.baseline())


def test_side_rear_closing_fast_raises_within_set_speed():
  # 80 km/h, set speed 100, the model holds the speed; a car 12 m behind in the left lane at 90 km/h
  scene = Scene(80 * KPH, 100 * KPH, rear=(12.0, 90 * KPH), duration=15.0)
  r = scene.run()
  base = scene.baseline()
  assert base["v"][-1] == pytest.approx(80 * KPH, abs=0.05)
  assert r["v"][-1] > 80 * KPH + 2.0
  assert r["v"].max() <= 100 * KPH + 1e-6
  assert r["a"].max() <= lcs.RAISE_ACCEL_MAX + 1e-6
  assert jerk_ok(r["a"])
  assert r["rear"][-1] > base["rear"][-1] + 5.0 or np.isnan(r["rear"][-1])


def test_side_rear_raise_stops_at_set_speed():
  scene = Scene(80 * KPH, 90 * KPH, rear=(8.0, 85 * KPH), duration=15.0)
  r = scene.run()
  assert r["v"][-1] > 80 * KPH + 1.0
  assert r["v"].max() <= 90 * KPH + 1e-6


def test_side_rear_too_fast_to_get_ahead_is_let_pass():
  # 110 km/h from 8 m behind at 80 km/h, set speed 110: the speed cannot get above it within RISE_MAX
  scene = Scene(80 * KPH, 110 * KPH, rear=(8.0, 110 * KPH))
  r = scene.run()
  same(r, scene.baseline())
  assert np.all(np.isnan(r["floor"]))


def test_side_rear_raise_keeps_the_gap_to_the_own_lead():
  # own lead at the following gap at 80 km/h: no raise past it
  v = 80 * KPH
  scene = Scene(v, 100 * KPH, rear=(10.0, 95 * KPH), lead=(STOP_DISTANCE + T_FOLLOW * v, v), duration=15.0)
  r = scene.run()
  assert r["lead"].min() >= 0.9 * (STOP_DISTANCE + T_FOLLOW * v)
  assert r["v"].max() <= v + 1.0


def test_side_rear_raise_always_checks_the_side_front():
  # side front 30 m ahead at 80 km/h, side rear closing: never faster than the side front speed allows
  v = 80 * KPH
  scene = Scene(v, 110 * KPH, rear=(10.0, 95 * KPH), front=(30.0, v), duration=15.0)
  r = scene.run()
  assert r["front"].min() >= 30.0 - 0.01  # never nearer than when the signal came on
  assert r["v"].max() <= v + 1e-6
  assert np.all(r["floor"][~np.isnan(r["floor"])] <= front_speed(30.0, v, T_FOLLOW) + lcs.REL_SPEED_MAX)


def test_both_fits_between():
  # 80 km/h between a car 60 m ahead at 90 km/h and one 20 m behind at 85 km/h (closing 1.4 m/s), set speed 110
  scene = Scene(80 * KPH, 110 * KPH, front=(60.0, 90 * KPH), rear=(20.0, 85 * KPH), duration=15.0)
  r = scene.run()
  base = scene.baseline()
  assert r["front"].min() > STOP_DISTANCE + T_FOLLOW * 80 * KPH
  assert r["v"][-1] > 80 * KPH + 3.0  # raised into the gap
  assert np.nanmin(r["rear"]) >= np.nanmin(base["rear"])
  assert r["v"].max() <= min(80 * KPH + lcs.RISE_MAX, 90 * KPH + lcs.REL_SPEED_MAX) + 0.1
  assert r["a"].max() <= lcs.RAISE_ACCEL_MAX + 1e-6 and r["a"].min() >= lcs.ACCEL_MIN - 1e-6
  assert jerk_ok(r["a"])


def test_both_too_short_follows_the_side_front():
  # the side front car is near and slower: the side front speed wins over the side rear car
  scene = Scene(80 * KPH, 110 * KPH, front=(12.0, 75 * KPH), rear=(6.0, 90 * KPH), duration=10.0)
  r = scene.run()
  assert r["front"].min() > STOP_DISTANCE
  assert r["v"].max() <= 80 * KPH + 1e-6
  assert r["v"][-1] < 80 * KPH


@pytest.mark.parametrize("kw", [{"radar": False}, {"radar_error": True}, {"enabled": False}])
def test_without_radar_data_or_off_changes_nothing(kw):
  scene = Scene(25.0, 27.0, front=(20.0, 18.0), rear=(8.0, 28.0), **kw)
  r = scene.run()
  same(r, scene.baseline())
  assert not r["active"].any()


def test_untrusted_rear_cells_raise_nothing():
  scene = Scene(80 * KPH, 100 * KPH, rear=(12.0, 90 * KPH), hda=0)
  same(scene.run(), scene.baseline())


@pytest.mark.parametrize("nav_link", [0, 2, 5, 7, None])
def test_rear_cells_off_the_stock_highway_raise_nothing(nav_link):
  # kova_lcfollow_1129: on roads the car navigation does not report as controlled access the camera fills the cells only
  # for the highway copy (steering.stock_hda_road_override); no drive has measured them there, so the stock HDA icon
  # being on (the copy) does not let them raise the speed. None: no road class (stale, older logs)
  scene = Scene(80 * KPH, 100 * KPH, rear=(12.0, 90 * KPH), duration=15.0, hda=2, nav_link=nav_link)
  same(scene.run(), scene.baseline())


def test_side_front_still_slows_off_the_stock_highway():
  # the side front car comes from the radar, not the cells: it still slows on every road
  r = Scene(25.0, 25.0, front=(25.0, 20.0), duration=20.0, nav_link=0).run()
  assert r["v"][-1] <= 20.0 + 0.2 and r["front"].min() > STOP_DISTANCE


def test_stationary_side_objects_are_not_side_front_cars():
  scene = Scene(25.0, 25.0, stand=(40.0, 0.0), duration=1.5)
  same(scene.run(), scene.baseline())


def test_slower_car_being_passed_is_not_a_side_front_car():
  scene = Scene(25.0, 25.0, front=(1.0, 22.0), duration=1.0)
  r = scene.run()
  assert np.all(np.isnan(r["cap"]))


@pytest.mark.parametrize("event", ["gas_at", "blinker_off_at", "start_at"])
def test_stops_at_once(event):
  scene = Scene(25.0, 25.0, front=(25.0, 20.0), duration=8.0, **{event: 3.0})
  r = scene.run()
  i = int(round(3.0 / DT_MDL))
  assert r["active"][i - 1] and not r["active"][i:].any()
  assert r["reason"][i] == {"gas_at": "pedal", "blinker_off_at": "no_blinker", "start_at": "not_waiting"}[event]
  assert jerk_ok(r["a"])


def test_time_limit():
  scene = Scene(25.0, 25.0, front=(25.0, 20.0), duration=lcs.TIME_MAX + 2.0)
  r = scene.run()
  assert r["active"][int(5 / DT_MDL)] and not r["active"][-5:].any()
  assert r["reason"][-1] == "time"


# ---- pieces

def test_gap_laws():
  v = 20.0
  assert front_speed(STOP_DISTANCE + T_FOLLOW * v, v, T_FOLLOW) == pytest.approx(v)
  assert front_speed(0.0, v, T_FOLLOW) == pytest.approx(v - lcs.REL_SPEED_MAX)
  assert front_speed(200.0, v, T_FOLLOW) == pytest.approx(v + lcs.REL_SPEED_MAX)
  assert rear_speed(STOP_DISTANCE + lcs.REAR_GAP_TIME * v, v) == pytest.approx(v)
  assert rear_speed(0.0, v) == pytest.approx(v + lcs.REL_SPEED_MAX)


def test_stop_distance_is_the_mpc_one():
  assert lcs.STOP_DISTANCE == STOP_DISTANCE


def test_radar_freshness():
  tracks = car.RadarData()
  now = 10**12
  assert lcs.radar_tracks_usable(tracks, now - lcs.RADAR_FRESH_NS, now)
  assert lcs.radar_tracks_usable(tracks, now + 4_000_000, now)  # stamped a few ms after the model frame (IONIQ 9 rlog 000007ab)
  assert not lcs.radar_tracks_usable(tracks, now - lcs.RADAR_FRESH_NS - 1, now)
  assert not lcs.radar_tracks_usable(None, now, now)
  assert not lcs.radar_tracks_usable(car.RadarData(errors={"canError": True}), now, now)


def test_not_for_cars_without_radar_or_openpilot_longitudinal():
  assert not LaneChangeSpeed(make_cp(radar=False), enabled=True).supported
  CP = make_cp()
  CP.openpilotLongitudinalControl = False
  assert not LaneChangeSpeed(CP, enabled=True).supported
  assert LaneChangeSpeed(make_cp(), enabled=True).supported


def test_setting_in_catalog_and_reader_default():
  settings = {s["key"]: s for s in json.loads(CATALOG_PATH.read_text(encoding="utf-8"))["settings"]}
  s = settings[lcs.LANE_CHANGE_SPEED_KEY]
  # kova_paramstree_1208 (janpoo 12/08 12:48:24 5 A): drawn in the steering group under the lane change 1 or 2
  assert (s["groupId"], s["options"], s["defaultValue"], s["applyPolicy"]) == ("steering", [0, 1], 1, "immediate")
  # kova_settingsfix_1204: plannerd makes it only with radar tracks (not CP.radarUnavailable): a condition now
  assert [d["condition"] for d in s["dependencies"] if "condition" in d] == ["openpilotLongitudinalApplied", "radarTracks"]
  assert lcs.read_lane_change_speed(None) is lcs.SPEED_DEFAULT is True
