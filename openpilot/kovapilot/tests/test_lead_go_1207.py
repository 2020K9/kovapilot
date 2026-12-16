"""kova_leadgo_1207 (janpoo 2026-12-07 21:03:20 'D', 21:15:15 approved): following the lead off while the driving model still says
stop, else the 'lead departed' alert only (kovapilot/longitudinal/launch_profile.py with lead_restart.py LEAD_GO_DEPARTURE_*,
launch_runtime.py model_end_speed, longitudinal_planner.py candidates apart, selfdrived.py / events.py alerts, log.capnp
longitudinalPlan.kovaLeadGo @42, OnroadEvent kovaLeadDeparted @113 / kovaLeadGo @114).
The scene: log 000007ed 19:49:38, level 2: standing 13.3 m behind radar lead 3015, which left at 0.5 -> 2.4 m/s; the model said
stop for 33 s with its path 10 s ahead at 5.5-6.8 m/s from 0.5 s before the lead moved; the driver's accelerator after 9.1 s."""
from pathlib import Path
from types import SimpleNamespace

import pytest
from opendbc.car.interfaces import ACCEL_MIN
from opendbc.car.structs import car

import openpilot.kovapilot.bridges.launch_runtime as lr
from openpilot.kovapilot.tests.model_leads import no_model_leads  # kova_up10_1215 4부: comma 1.0 leadsV3 (model sees no lead)
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime, model_end_speed
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import (LEAD_GO_BLEND_NS, LEAD_GO_END_SPEED, LEAD_GO_MODEL_NS, LEAD_GO_MODEL_SPEED,
                                                             LaunchPhase, LaunchProfile, LeadGoInputs, LeadGoState, lead_go_event)
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS,
                                                           MIN_DEPARTURE_M, MIN_DEPARTURE_MPS, STABLE_STOP_NS, LeadDeparture,
                                                           LeadObservation)
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Alert, Priority

P = log.LongitudinalPersonality
EN = log.OnroadEvent.EventName
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
DT_NS = int(DT_MDL * 1e9)
T0 = 1_000_000_000
OP = Path(__file__).resolve().parents[2]

# the scene (log 000007ed 19:49:38 [기록]): the lead stands 13.3 m ahead, then leaves at 0.5 m/s rising 0.21 m/s^2
STAND_D = 13.3
T_DEP = 3.0
T_PATH = T_DEP - 0.5  # the model path 10 s ahead goes 0.5 s before the lead moves


def scene_lead(t, x=0.0, *, track=3015, accel=0.21, v0=0.5, y=0.0, prob=0.9):
  tau = max(0.0, t - T_DEP)
  v = v0 + accel * tau if t >= T_DEP else 0.0
  d = STAND_D + (v0 * tau + accel * tau ** 2 / 2 if t >= T_DEP else 0.0)
  return {"track": track, "x": d, "v": v, "y": y, "prob": prob}


def scene_model(t, v=0.0, *, end=None):
  """(should stop, acceleration, speed 10 s ahead): stop with 0.02 m/s^2 standing, the path going from T_PATH."""
  return True, 0.02, (6.2 if t >= T_PATH else 3.0) if end is None else end(t)


def first_confirmed_frame(lead=scene_lead, frames=400):
  """The frame the lead leaving is confirmed: LEAD_GO_DEPARTURE_M beyond where it stood at LEAD_GO_DEPARTURE_MPS, then 0.25 s."""
  for i in range(frames):
    ld = lead(i * DT_MDL)
    if ld["x"] - STAND_D >= LEAD_GO_DEPARTURE_M and ld["v"] >= LEAD_GO_DEPARTURE_MPS:
      return i + DEPARTURE_CONFIRM_NS // DT_NS
  raise AssertionError("never")


# --- the planner and the runtime (open loop: we stand unless `closed`) -------------------------------------------

class Inputs(dict):
  def all_checks(self, services=None):
    return True


def set_model(sm, stop, accel, end, v=0.0):
  m = sm["modelV2"]
  m.action.desiredAcceleration = accel
  m.action.shouldStop = stop
  t = ModelConstants.T_IDXS
  speeds = [v + (end - v) * ti / t[-1] for ti in t]
  zeros = [0.0] * len(t)
  m.velocity = {"x": speeds, "y": zeros, "z": zeros, "t": t}
  m.position = {"x": zeros, "y": zeros, "z": zeros, "t": t}
  m.orientationRate = {"x": zeros, "y": zeros, "z": zeros, "t": t}


def set_lead(sm, lead, x_ego, v_ego):
  ld = sm["radarState"].leadOne
  if lead is None:
    ld.present = False
    ld.radarTrackId = -1
    return
  ld.present = True
  ld.radar = lead.get("radar", True)
  ld.radarTrackId = lead["track"]
  ld.dRel = lead["x"] - x_ego
  ld.vLead = ld.vLeadK = lead["v"]
  ld.vRel = lead["v"] - v_ego
  ld.yRel = lead.get("y", 0.0)
  ld.modelProb = lead.get("prob", 0.9)
  ld.aLeadK = 0.0
  ld.aLeadTau = 1.5


def drive(level=P.standard, *, seconds=10.0, lead=scene_lead, model=scene_model, closed=False, pcm=False, dashcam=False,
          event=None, launch=True, old_call=False, planner_hook=None):
  """Per frame (20 Hz) the planner with LaunchRuntime; lead(t) -> dict(track, x from where we stand, v[, y, prob, radar]) or None,
  model(t, v) -> (stop, accel, speed 10 s ahead), event(t, sm) changes the inputs. Closed: the output is the car's acceleration
  0.2 s later (a stop request at least -0.5). old_call: LaunchRuntime.constrain without lead_go (the call before).
  Returns per frame dict(t, v, a, stop, src, lg, d)."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=pcm, dashcamOnly=dashcam, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp)
  if planner_hook is not None:
    planner_hook(planner)
  runtime = LaunchRuntime() if launch else None
  if runtime is not None and old_call:
    real = runtime.constrain
    runtime.constrain = lambda sm, **kw: real(sm, **{k: v for k, v in kw.items() if k != "lead_go"})
  sm = Inputs(planner_inputs(vEgo=0.0, vCruise=60.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = not pcm
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v = x = 0.0
  pipe = [0.0] * 4
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    now = T0 + i * DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    cs.gasPressed = cs.brakePressed = False
    cs.gearShifter = "drive"
    cs.buttonEvents = []
    sm["selfdriveState"].active = True
    ld = lead(t) if lead is not None else None
    set_lead(sm, ld, x, v)
    set_model(sm, *model(t, v), v=v)
    if event is not None:
      event(t, sm)
    if runtime is not None:
      runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    rows.append({"t": round(t, 3), "v": v, "a": a, "stop": stop, "src": planner.mpc.source, "lg": planner.kova_lead_go,
                 "d": None if ld is None else ld["x"] - x})
    if closed:
      pipe = [min(a, -0.5) if stop else a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
      x += v * DT_MDL
  return rows


def first(rows, cond):
  return next((k for k, r in enumerate(rows) if cond(r)), None)


@pytest.mark.parametrize("level", LEVELS)
def test_the_scene_follows_the_lead_off_when_confirmed(level):
  rows = drive(level)
  base = drive(level, old_call=True)
  k = first_confirmed_frame()
  # before: standing with the model's stop all along (the log: 9.1 s until the driver)
  assert all(r["stop"] and r["a"] < 0.1 for r in base)
  # now: the model candidate is left out from the frame the lead leaving is confirmed (3.1 m, 1.27 m/s, then 0.25 s)
  assert first(rows, lambda r: r["lg"] == LeadGoState.following) == k
  assert all(r["lg"] == LeadGoState.none for r in rows[:k]) and all(r["lg"] == LeadGoState.following for r in rows[k:])
  assert rows[:k] == base[:k]
  assert all(r["stop"] and r["src"] == LongitudinalPlanSource.e2e for r in rows[:k])
  # the stop request ends within the rise to the planner's 0.1 m/s^2 line (level jerk), the source is the lead MPC
  r = LAUNCH_PROFILE[level]
  frames_to_line = 0 if r.jerk is None else int(-(-(0.1 - 0.02) // (r.jerk * DT_MDL)))
  off = first(rows, lambda row: not row["stop"])
  # kova_standrelease_1208 (janpoo 2026-12-08 12:43:25 '1. A'): standing, the 0.5 s confirm first (10 frames)
  wait = r.stand_release_confirm_ns // DT_NS
  assert k + wait <= off <= k + wait + frames_to_line + 1
  assert all(row["src"] != LongitudinalPlanSource.e2e for row in rows[k:])
  assert max(row["a"] for row in rows[k:]) <= r.accel_cap + 1e-6
  assert rows[-1]["a"] > 0.5 and not rows[-1]["stop"]
  # the time [셈]: 3.5 s after the lead moved (3.04 m, 1.24 m/s), + 0.25 s (the log: 19:50:01.3 + about 2.5 s)
  assert rows[k]["t"] == pytest.approx(T_DEP + 3.75, abs=0.001)


def test_red_light_alert_only():
  # the model path 10 s ahead stays short (3 m/s): the lead leaving is only the alert, no departure
  rows = drive(model=lambda t, v: (True, 0.02, 3.0))
  base = drive(model=lambda t, v: (True, 0.02, 3.0), old_call=True)
  k = first_confirmed_frame()
  assert first(rows, lambda r: r["lg"] == LeadGoState.departed) == k
  assert all(r["lg"] == LeadGoState.departed for r in rows[k:])
  assert [(r["a"], r["stop"], r["src"]) for r in rows] == [(r["a"], r["stop"], r["src"]) for r in base]
  assert all(r["stop"] for r in rows)


def test_alert_first_then_the_path_goes_follows():
  k = first_confirmed_frame()
  t_go = (k + 10) * DT_MDL  # 0.5 s after the alert, the lead still within 20 m and leaving
  rows = drive(model=lambda t, v: (True, 0.02, 6.2 if t >= t_go - 1e-9 else 3.0))
  assert first(rows, lambda r: r["lg"] == LeadGoState.departed) == k
  go = first(rows, lambda r: r["lg"] == LeadGoState.following)
  assert go == k + 10 + LEAD_GO_MODEL_NS // DT_NS  # the path going 0.2 s
  assert rows[go]["d"] < 20.0
  assert all(r["lg"] == LeadGoState.departed for r in rows[k:go])


def test_path_going_too_short_or_at_5_mps_is_not_going():
  k = first_confirmed_frame()
  # exactly 5.0 m/s is not over it; 0.15 s over it is too short
  rows = drive(model=lambda t, v: (True, 0.02, 5.0))
  assert {r["lg"] for r in rows} == {LeadGoState.none, LeadGoState.departed}
  t_on = (k + 2) * DT_MDL
  rows = drive(model=lambda t, v: (True, 0.02, 6.0 if t_on - 1e-9 <= t < t_on + 0.15 - 1e-9 else 3.0), seconds=8.0)
  assert LeadGoState.following not in {r["lg"] for r in rows}
  # an unusable path (short list) never goes
  sm = {"modelV2": no_model_leads(log.ModelDataV2.new_message())}
  assert model_end_speed(sm) != model_end_speed(sm)  # nan
  m = sm["modelV2"]
  m.velocity = {"x": [6.0] * (ModelConstants.IDX_N - 1)}
  assert model_end_speed(sm) != model_end_speed(sm)
  m.velocity = {"x": [1.0] * (ModelConstants.IDX_N - 1) + [6.5]}
  assert model_end_speed(sm) == 6.5


# --- the departure evidence -------------------------------------------------------------------------------------------

def obs(i, d, v, track=1):
  return LeadObservation(track, d, v, T0 + i * DT_NS)


def run_departure(dep, samples):
  out = []
  for i, (d, v) in enumerate(samples):
    dep.observe(None if d is None else obs(i, d, v), True)
    out.append(dep.confirmed)
  return out


def test_departure_thresholds():
  assert (LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS) == (3.0, 1.0)
  assert (MIN_DEPARTURE_M, MIN_DEPARTURE_MPS) == (0.8, 0.35)  # the former use keeps its values
  stand = [(10.0, 0.0)] * 11  # 0.5 s standing: armed
  # 3.0 m and 1.0 m/s for 0.25 s: confirmed in the sixth sample
  go = [(13.0 + 0.05 * k, 1.0) for k in range(6)]
  assert run_departure(LeadDeparture(3.0, 1.0), stand + go)[-1]
  assert not run_departure(LeadDeparture(3.0, 1.0), stand + go[:5])[-1]  # 0.20 s (0.24 s is under the 0.25 s too)
  # 2.9 m, or 0.9 m/s: never
  assert not any(run_departure(LeadDeparture(3.0, 1.0), stand + [(12.9, 1.5)] * 20))
  assert not any(run_departure(LeadDeparture(3.0, 1.0), stand + [(13.0 + 0.045 * k, 0.9) for k in range(40)]))
  # armed after STABLE_STOP_NS only: 0.45 s standing never arms
  assert STABLE_STOP_NS == 500_000_000
  assert not any(run_departure(LeadDeparture(3.0, 1.0), [(10.0, 0.0)] * 10 + go * 3))
  # lost or another track: from the start
  dep = LeadDeparture(3.0, 1.0)
  run_departure(dep, stand + go[:3])
  dep.observe(None, True)
  assert not dep.moving and dep.baseline_distance is None


def test_default_departure_is_the_former_one():
  import random
  rnd = random.Random(7)
  for _ in range(30):
    samples = [(rnd.uniform(5, 15), rnd.choice((0.0, 0.1, 0.5, 1.2))) for _ in range(60)]
    assert run_departure(LeadDeparture(), samples) == run_departure(LeadDeparture(MIN_DEPARTURE_M, MIN_DEPARTURE_MPS), samples)


@pytest.mark.parametrize("change", ["lost", "track", "side", "prob", "far", "vision"])
def test_the_observed_lead_only(change):
  def lead(t):
    ld = scene_lead(t)
    if t >= T_DEP + 1.0:
      if change == "lost":
        return None
      if change == "track":
        ld["track"] = 3016 + int(t * 20) % 2  # a new track every frame
      if change == "side":
        ld["y"] = 1.05
      if change == "prob":
        ld["prob"] = 0.45
      if change == "far":
        ld["x"] = 20.5
      if change == "vision":
        ld["radar"] = False
    return ld
  rows = drive(lead=lead)
  assert {r["lg"] for r in rows} == {LeadGoState.none}


# --- ending --------------------------------------------------------------------------------------------------------

def test_path_stopping_again_ends_at_once_and_once_per_stop():
  k = first_confirmed_frame()
  t_end = (k + 10) * DT_MDL
  rows = drive(model=lambda t, v: (True, 0.02, 4.0 if t_end - 1e-9 <= t < t_end + 0.05 - 1e-9 else scene_model(t)[2]))
  assert all(r["lg"] == LeadGoState.following for r in rows[k:k + 10])
  # that frame: the model as it is (stop, its source); the lead still leaving and the path not going, the alert (once), and no
  # second following in this stop when the path goes again
  assert rows[k + 10]["stop"] and rows[k + 10]["src"] == LongitudinalPlanSource.e2e
  assert all(r["stop"] for r in rows[k + 10:])
  assert {r["lg"] for r in rows[k + 10:]} == {LeadGoState.departed}


def test_cut_in_ends_at_once():
  k = first_confirmed_frame()
  t_cut = (k + 6) * DT_MDL

  def lead(t):
    if t >= t_cut - 1e-9:
      return {"track": 4000, "x": 7.0, "v": 0.5}
    return scene_lead(t)
  rows = drive(lead=lead)
  assert rows[k + 5]["lg"] == LeadGoState.following
  assert rows[k + 6]["lg"] == LeadGoState.none and rows[k + 6]["stop"]


def test_losing_the_lead_after_it_left_keeps_following():
  k = first_confirmed_frame()
  rows = drive(lead=lambda t: None if t >= (k + 4) * DT_MDL - 1e-9 else scene_lead(t), seconds=12.0)
  assert all(r["lg"] == LeadGoState.following for r in rows[k:])
  assert not rows[-1]["stop"] and rows[-1]["a"] > 0.5 and rows[-1]["src"] == LongitudinalPlanSource.cruise


@pytest.mark.parametrize("driver", ["gas", "brake", "gear", "resume", "off"])
def test_driver_and_disengaging_end_at_once(driver):
  k = first_confirmed_frame()
  t_in = (k + 8) * DT_MDL

  def event(t, sm):
    if abs(t - t_in) < 1e-9:
      cs = sm["carState"]
      if driver == "gas":
        cs.gasPressed = True
      elif driver == "brake":
        cs.brakePressed = True
      elif driver == "gear":
        cs.gearShifter = "neutral"
      elif driver == "resume":
        cs.buttonEvents = [car.CarState.ButtonEvent.new_message(type="resumeCruise", pressed=True)]
      else:
        sm["selfdriveState"].active = False
  rows = drive(event=event)
  assert rows[k + 7]["lg"] == LeadGoState.following
  assert rows[k + 8]["lg"] == LeadGoState.none and rows[k + 8]["stop"]
  # the same stop: no new following, no alert (also over the reset)
  assert {r["lg"] for r in rows[k + 8:]} == {LeadGoState.none}


def test_brake_tap_then_moving_starts_a_new_stop():
  k = first_confirmed_frame()
  # a short brake press after the alert only (red light): no second alert; after moving the next stop alerts again
  t_brk = (k + 5) * DT_MDL

  def event(t, sm):
    if abs(t - t_brk) < 1e-9:
      sm["carState"].brakePressed = True
  rows = drive(model=lambda t, v: (True, 0.02, 3.0), event=event)
  states = [r["lg"] for r in rows]
  assert states[k] == LeadGoState.departed and states[k + 5] == LeadGoState.none
  assert all(s == LeadGoState.none for s in states[k + 5:])
  # a profile: the stop is over once we moved at MOVED_SPEED (0.3 m/s)
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  prof.lead_go_alerted = prof.lead_go_went = True
  inputs = LeadGoInputs(0.02, True, 0.6, False, 3.0)
  prof.constrain(None, allowed=False, standing=False, v_ego=0.29, should_stop=True, target_accel=0.02, previous_accel=0.0,
                 now_ns=T0, dt=DT_MDL, lead_go=inputs)
  assert prof.lead_go_alerted and prof.lead_go_went
  prof.constrain(None, allowed=False, standing=False, v_ego=0.3, should_stop=True, target_accel=0.02, previous_accel=0.0,
                 now_ns=T0 + DT_NS, dt=DT_MDL, lead_go=inputs)
  assert not prof.lead_go_alerted and not prof.lead_go_went


def catch_up_model(v_off):
  """The model of the scene that stops until we drive at v_off, then asks for 1.6 m/s^2 (its acceleration follows)."""
  def model(t, v):
    if v >= v_off:
      return False, 1.6, 8.0
    return True, 0.02, scene_model(t)[2]
  return model


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("v_off", [0.3, 1.0, 2.0])
def test_catching_up_ends_in_that_frame_without_a_step(level, v_off):
  rows = drive(level, model=catch_up_model(v_off), closed=True, seconds=14.0)
  k = first_confirmed_frame()
  end = first(rows[k:], lambda r: r["lg"] == LeadGoState.none) + k
  assert rows[end - 1]["v"] >= v_off - 0.05
  steps = [abs(rows[j]["a"] - rows[j - 1]["a"]) for j in (end, end + 1)]
  assert max(steps) <= 0.1 + 1e-6
  assert all(not r["stop"] for r in rows[end:])
  assert min(r["v"] for r in rows[end:]) > 0.0  # no standing again


@pytest.mark.parametrize("level", LEVELS)
def test_10_kph_brings_the_model_back_over_half_a_second(level):
  # the model keeps 0.05 m/s^2 (and its stop) while we drive: at 10 km/h it comes back over 0.5 s, never under it
  rows = drive(level, model=lambda t, v: (True, 0.05, scene_model(t)[2]), closed=True, seconds=16.0)
  k = first_confirmed_frame()
  blend = first(rows, lambda r: r["v"] >= LEAD_GO_END_SPEED)
  assert blend is not None and blend > k
  n = LEAD_GO_BLEND_NS // DT_NS
  assert all(r["lg"] == LeadGoState.following for r in rows[k:blend + n])
  assert all(r["lg"] == LeadGoState.none for r in rows[blend + n:])
  # the model's stop counts again only after 0.5 s
  assert not any(r["stop"] for r in rows[blend:blend + n]) and rows[blend + n]["stop"]
  at_end = rows[blend - 1]["a"]
  for j in range(n):
    expected = at_end + j / n * (0.05 - at_end)
    assert rows[blend + j]["a"] <= max(expected, 0.05) + 1e-6
    assert rows[blend + j]["a"] >= 0.05 - 1e-6
  # no step where it starts: the first frame keeps what we gave
  assert abs(rows[blend]["a"] - rows[blend - 1]["a"]) <= 0.1 + 1e-6


def test_profile_blend_values():
  prof = LaunchProfile(LAUNCH_PROFILE[P.aggressive])  # no rise limit: the blend alone shapes the target
  prof.lead_go_following, prof.lead_go_track = True, 1
  prof.phase, prof.moved = LaunchPhase.ramp, True
  outs = []
  for j in range(12):
    model = 0.2 if j < 6 else 1.5  # higher than the end value later: the model as it is
    out, stop = prof.constrain(obs(j, 30.0, 3.0), allowed=True, standing=False, v_ego=LEAD_GO_END_SPEED, should_stop=True,
                               target_accel=model, previous_accel=1.0 if j == 0 else outs[-1], now_ns=T0 + j * DT_NS, dt=DT_MDL,
                               lead_go=LeadGoInputs(model, True, 1.2, False, 7.0))
    outs.append(out)
    if j < 10:
      assert not stop
  # frame 0 = the end value 1.0 (min with the others 1.2), then towards the model 0.2 linearly, never under it
  assert outs[:6] == pytest.approx([1.0 + j / 10 * (0.2 - 1.0) for j in range(6)])
  assert outs[6:10] == pytest.approx([1.2] * 4)  # the model 1.5 over the others: the others
  assert prof.lead_go_state == LeadGoState.none  # 0.5 s


def test_other_candidates_still_win():
  k = first_confirmed_frame()
  # the lead stops again 7 m ahead: the MPC stops the car although the model is left out
  def lead(t):
    ld = scene_lead(t)
    if t >= (k + 4) * DT_MDL:
      return {"track": ld["track"], "x": 7.0 + 0.0 * t, "v": 0.0}
    return ld
  rows = drive(lead=lead, seconds=9.0)
  assert rows[k]["lg"] == LeadGoState.following
  assert rows[-1]["stop"] and rows[-1]["a"] < 0.1

  # the approach deceleration and E1 (planner candidates appended after the model) win as they are
  def approach(planner):
    planner.update_approach = lambda *a, **kw: -1.0
  rows = drive(planner_hook=approach)
  assert rows[k]["lg"] == LeadGoState.following and all(r["a"] <= -1.0 + 1e-6 for r in rows[k:])

  def e1(planner):
    planner.stopped_lead_brake.update = lambda *a, **kw: True
  rows = drive(planner_hook=e1)
  assert rows[k]["lg"] == LeadGoState.following and all(r["a"] == ACCEL_MIN for r in rows[k:])

  # a speed cap (camera) under the set speed: the lowest other candidate
  def capped(planner):
    real = planner.update

    def update(sm, **kw):
      kw.update(camera_speed_cap=0.4, camera_eligible=True)
      return real(sm, **kw)
    planner.update = update
  rows = drive(planner_hook=capped, seconds=12.0)
  base = drive(planner_hook=capped, seconds=12.0, model=lambda t, v: (False, 2.0, 8.0))  # no model in the way
  assert rows[k]["lg"] == LeadGoState.following
  assert max(r["a"] for r in rows[k:]) <= max(r["a"] for r in base) + 1e-6

  # a profile: the others' stop and deceleration pass as they are
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  prof.lead_go_following, prof.lead_go_track = True, 1
  prof.phase = LaunchPhase.stopped
  out, stop = prof.constrain(obs(0, 18.0, 1.5), allowed=True, standing=True, v_ego=0.0, should_stop=True, target_accel=0.02,
                             previous_accel=0.0, now_ns=T0, dt=DT_MDL, lead_go=LeadGoInputs(0.02, True, -0.8, True, 6.0))
  assert (out, stop) == (-0.8, True)


@pytest.mark.parametrize("model", ["stop_off_first", "never_stops", "no_departure"])
def test_ordinary_launch_and_other_stops_are_as_before(model):
  if model == "stop_off_first":  # the model stops until the lead moves, then goes (the usual 1.0-1.7 s departures)
    m = lambda t, v: (t < T_DEP + 0.5, 0.02 if t < T_DEP + 0.5 else 1.2, scene_model(t)[2])  # noqa: E731
    lead = scene_lead
  elif model == "never_stops":
    m = lambda t, v: (False, 1.0, 8.0)  # noqa: E731
    lead = scene_lead
  else:  # the lead never leaves
    m = scene_model
    lead = lambda t: {"track": 3015, "x": STAND_D, "v": 0.0}  # noqa: E731
  for level in LEVELS:
    for closed in (False, True):
      new = drive(level, model=m, lead=lead, closed=closed, seconds=12.0)
      old = drive(level, model=m, lead=lead, closed=closed, seconds=12.0, old_call=True)
      assert [(r["a"], r["stop"], r["src"]) for r in new] == [(r["a"], r["stop"], r["src"]) for r in old]
      assert {r["lg"] for r in new} == {LeadGoState.none}


@pytest.mark.parametrize("kind", ["pcm", "dashcam"])
def test_stock_longitudinal_and_dashcam_do_nothing(kind):
  rows = drive(pcm=kind == "pcm", dashcam=kind == "dashcam")
  base = drive(pcm=kind == "pcm", dashcam=kind == "dashcam", launch=False)
  assert [(r["a"], r["stop"], r["src"]) for r in rows] == [(r["a"], r["stop"], r["src"]) for r in base]
  assert {r["lg"] for r in rows} == {0}


def test_without_lead_go_the_profile_is_as_before():
  import random
  rnd = random.Random(11)
  for level in LEVELS:
    a, b = LaunchProfile(LAUNCH_PROFILE[level]), LaunchProfile(LAUNCH_PROFILE[level])
    prev_a = prev_b = 0.0
    for i in range(400):
      v = max(0.0, rnd.uniform(-1, 15)) if rnd.random() < 0.7 else 0.0
      kw = {"allowed": rnd.random() > 0.05, "standing": v < 0.1, "v_ego": v, "should_stop": rnd.random() < 0.3,
            "target_accel": rnd.uniform(-2, 2), "now_ns": T0 + i * DT_NS, "dt": DT_MDL, "lat_accel": rnd.uniform(-2, 2),
            "curvature": rnd.uniform(-0.03, 0.03)}
      ld = obs(i, rnd.uniform(3, 25), rnd.uniform(0, 3), track=rnd.choice((1, 2)))
      out_a = a.constrain(ld, previous_accel=prev_a, **kw)
      # the model not stopping: with lead_go the same
      out_b = b.constrain(ld, previous_accel=prev_b, lead_go=LeadGoInputs(kw["target_accel"], False, 2.0, kw["should_stop"], 6.0), **kw)
      assert out_a == out_b
      prev_a, prev_b = out_a[0], out_b[0]


def test_published_field_events_and_alerts():
  # kova_up10_1215 5부 B: kovaLongitudinalPlan's (was LongitudinalPlan @42)
  assert custom.KovaLongitudinalPlan.schema.fields["kovaLeadGo"].proto.ordinal.explicit == 1
  assert str(custom.KovaLongitudinalPlan.schema.fields["kovaLeadGo"].proto.slot.type.which()) == "uint8"
  assert EN.schema.enumerants["kovaLeadDeparted"] == 113 and EN.schema.enumerants["kovaLeadGo"] == 114
  for name, text in ((EN.kovaLeadDeparted, "Lead Car Departed"), (EN.kovaLeadGo, "Departing After Lead Car")):
    alert = EVENTS[name][ET.WARNING]
    assert isinstance(alert, Alert) and list(EVENTS[name]) == [ET.WARNING]
    assert (alert.alert_text_1, alert.alert_text_2) == (text, "")
    assert alert.alert_size == log.SelfdriveState.AlertSize.small
    assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.prompt
    assert alert.priority == Priority.LOW and alert.duration == int(3.0 / 0.01)
  # the planner publishes its state
  k = first_confirmed_frame()
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp)
  planner.kova_lead_go = LeadGoState.following
  sent = []
  sm = Inputs(planner_inputs())
  sm.logMonoTime = {"modelV2": 0}
  planner.publish(sm, SimpleNamespace(send=lambda name, msg: sent.append(msg)))
  assert sent[0].kovaLongitudinalPlan.kovaLeadGo == 2  # kova_up10_1215 5부 B: sent first, just before longitudinalPlan
  assert k > 0


def test_selfdrived_alerts_once_as_the_state_changes():
  assert lead_go_event(0, 1) == EN.kovaLeadDeparted and lead_go_event(0, 2) == EN.kovaLeadGo
  assert lead_go_event(1, 2) == EN.kovaLeadGo and lead_go_event(2, 1) == EN.kovaLeadDeparted
  assert all(lead_go_event(s, s) is None for s in (0, 1, 2))
  assert lead_go_event(1, 0) is None and lead_go_event(2, 0) is None
  # the alert first, then following: the planner states at 20 Hz, selfdrived at 100 Hz: each alert once
  k = first_confirmed_frame()
  t_go = (k + 10) * DT_MDL
  rows = drive(model=lambda t, v: (True, 0.02, 6.2 if t >= t_go - 1e-9 else 3.0))
  prev, events = LeadGoState.none, []
  for r in rows:
    for _ in range(5):
      if (e := lead_go_event(prev, r["lg"])) is not None:
        events.append(e)
      prev = r["lg"]
  assert events == [EN.kovaLeadDeparted, EN.kovaLeadGo]
  src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text() + (OP / "kovapilot/addon/selfdrived.py").read_text()  # kova_up10_1215 3부
  events_src = src[src.index("  def update_events(self, CS):"):src.index("  def update_dashcam_hold(self, CS)")]
  assert "lead_go_event(self.lead_go_prev, lead_go)" in events_src
  assert "lead_go = self.sm['kovaLongitudinalPlan'].kovaLeadGo" in events_src  # kova_up10_1215 5부 B


def test_runtime_passes_the_model_path():
  # LaunchRuntime fills the model path 10 s ahead in; without lead_go the call is the one of before
  runtime = LaunchRuntime()
  seen = []
  real = LaunchProfile.constrain

  def spy(self, lead, **kw):
    seen.append(kw.get("lead_go"))
    return real(self, lead, **kw)
  sm = Inputs(planner_inputs(vEgo=0.0, standstill=True, gearShifter="drive"))
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = dict.fromkeys(sm, T0)
  set_model(sm, True, 0.02, 6.4)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(lr.LaunchProfile, "constrain", spy)
    runtime.constrain(sm, now_ns=T0, reset_state=False, should_stop=True, target_accel=0.02, previous_accel=0.0, dt=DT_MDL)
    runtime.constrain(sm, now_ns=T0, reset_state=False, should_stop=True, target_accel=0.02, previous_accel=0.0, dt=DT_MDL,
                      lead_go=LeadGoInputs(0.02, True, 0.6, False))
  assert seen[0] is None and seen[1].model_end_speed == pytest.approx(6.4)
  assert LEAD_GO_MODEL_SPEED == 5.0 and LEAD_GO_MODEL_NS == 200_000_000 and LEAD_GO_END_SPEED == pytest.approx(10 / 3.6)
