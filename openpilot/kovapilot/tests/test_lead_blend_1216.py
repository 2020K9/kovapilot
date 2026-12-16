"""KOVA kova_up10_1215 4부 (janpoo 12/16 08:45:19 '4.켬'): comma 1.0 lead prediction blending (#39445 / #39525 — the model's lead
acceleration mixed into a radar lead whose modelProb is over 0.5, back to the radar when it must brake hard) with our planner on top.
Closed loop scenes at 20 Hz with a radar lead and a model lead (model_leads.model_lead), blending on against the radar lead only:
the lead pulling away, a lead staying stopped, a lead braking, our stopped SCC lead brake (E1) and our early approach to a slower lead
far ahead (먼 앞차 일찍 줄임). Each scene also runs where the model sees no lead (model_leads.no_model_leads).
KOVA: 앞차 예측 섞기 장면 — 앞차 출발·정지 유지·앞차 급제동·E1 정지차·먼 앞차 일찍 줄임.
"""
import pytest
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.tests.model_leads import model_lead, no_model_leads
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.kovapilot.tests.test_stopped_scc_lead_1206 import Inputs, a_lead, planner_sm
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
SEC = 1_000_000_000
DT_NS = int(DT_MDL * 1e9)


def radar_only(planner):
  """KOVA kova_up10_1215 5부: this planner as with blending off (the line of master-jh: its MPC gets no modelV2) - janpoo 12/16 13:02:16
  'A' turned blending on with no switch left (kovapilot/config/upstream_v10.py), so the scenes compare against this."""
  update = planner.mpc.update
  planner.mpc.update = lambda model, radarstate, personality=log.LongitudinalPersonality.standard: update(None, radarstate,
                                                                                                         personality=personality)


def drive(monkeypatch, *, blend, v0, d0, lead_v0, lead_a, seconds, model=True, model_bias=0.0, radar_lag=0.5, set_kph=100.0,
          personality=P.standard, delay=0.2):
  """Closed loop: the planner output acts after delay; the radar sees the lead's acceleration radar_lag late, the model at once
  (model_bias added: a wrong prediction). Rows per frame: (t, v, gap, a, fcw, should stop, approach candidate)."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=delay)
  plan = LongitudinalPlanner(cp, init_v=v0)
  if not blend:
    radar_only(plan)
  sm = planner_inputs(vEgo=v0, vCruise=set_kph)
  sm["selfdriveState"].personality = personality
  v, x, lx, lv = v0, 0.0, d0, lead_v0
  pipe = [0.0] * int(round(delay / DT_MDL))
  lag = int(round(radar_lag / DT_MDL))
  seen, rows = [], []
  for i in range(int(seconds / DT_MDL)):
    t = i * DT_MDL
    la = lead_a(t)
    if lv <= 0.0 and la < 0.0:
      la = 0.0
    seen.append(la)
    d = lx - x
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    set_model(sm, v, 2.0)  # the model's own acceleration never binds: the lead policy plans
    sm["radarState"].leadOne = {"dRel": d, "vLead": lv, "vLeadK": lv, "aLeadK": seen[max(0, len(seen) - 1 - lag)], "aLeadTau": 0.3,
                                "present": True, "radar": True, "modelProb": 1.0, "vRel": lv - v}
    if model:
      model_lead(sm["modelV2"], d=d, v=lv, a=la + model_bias)
    else:
      no_model_leads(sm["modelV2"])
    plan.update(sm, now_ns=SEC + i * DT_NS)
    a = float(plan.output_a_target)
    rows.append((t, v, d, a, bool(plan.fcw), bool(plan.output_should_stop), plan.a_approach))
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
    x += v * DT_MDL
    lv = max(0.0, lv + la * DT_MDL)
    lx += lv * DT_MDL
  return rows


def start_time(rows, after):
  return next(r[0] for r in rows if r[0] >= after and r[1] > 0.3)


def min_gap(rows):
  return min(r[2] for r in rows)


def test_lead_pulls_away_the_model_starts_sooner(monkeypatch):
  # stopped 6 m behind a stopped lead that pulls away at 1.5 m/s^2 from 2 s: the model sees it first, the car starts sooner
  # (3.35 s against 3.50 s with the radar only) and never comes closer than it stood
  kw = {"v0": 0.0, "d0": 6.0, "lead_v0": 0.0, "lead_a": lambda t: 1.5 if t >= 2.0 else 0.0, "seconds": 10.0}
  radar = drive(monkeypatch, blend=False, model=False, **kw)
  blended = drive(monkeypatch, blend=True, **kw)
  assert start_time(blended, 2.0) < start_time(radar, 2.0)
  assert min_gap(blended) >= min_gap(radar) - 0.01
  assert max(r[3] for r in blended) <= ACCEL_MAX
  assert not any(r[4] for r in blended)


def test_lead_stays_stopped_as_with_the_radar_only(monkeypatch):
  # a lead that stays stopped and a model that sees it so: every frame as with the radar lead only (the car stays stopped)
  kw = {"v0": 0.0, "d0": 6.0, "lead_v0": 0.0, "lead_a": lambda t: 0.0, "seconds": 10.0}
  blended = drive(monkeypatch, blend=True, **kw)
  assert blended == drive(monkeypatch, blend=False, model=False, **kw)
  assert all(r[5] for r in blended) and blended[-1][1] < 0.05


@pytest.mark.parametrize("model", (True, False))
def test_lead_braking_no_closer_than_with_the_radar_only(monkeypatch, model):
  # 72 km/h 35 m behind a lead braking at 3 m/s^2 for 3 s: the model sees it first and the gap stays larger (26.2 m against
  # 23.2 m); a model that sees no lead behind a radar lead of modelProb 1 plans the radar residual only (22.4 m) [both measured]
  kw = {"v0": 20.0, "d0": 35.0, "lead_v0": 20.0, "lead_a": lambda t: -3.0 if 2.0 <= t < 5.0 else 0.0, "seconds": 12.0}
  radar = drive(monkeypatch, blend=False, model=False, **kw)
  blended = drive(monkeypatch, blend=True, model=model, **kw)
  if model:
    assert min_gap(blended) > min_gap(radar)
  else:
    assert min_gap(blended) > min_gap(radar) - 1.0
  assert min(r[3] for r in blended) >= ACCEL_MIN
  assert not any(r[4] for r in blended)


@pytest.mark.parametrize("bias", (0.0, -1.0, 1.0))
def test_early_approach_to_a_slower_lead_far_ahead(monkeypatch, bias):
  # 90 km/h, a 54 km/h lead 120 m ahead: our early approach starts as without blending. The model seeing the lead as the radar
  # does (bias 0): every frame the same; predicting it slowing (-1): only more braking and a larger gap; predicting it speeding
  # up (+1, wrong here): less braking, the approach still runs and the gap stays over the following gap at the lead speed
  kw = {"v0": 25.0, "d0": 120.0, "lead_v0": 15.0, "lead_a": lambda t: 0.0, "seconds": 15.0}
  radar = drive(monkeypatch, blend=False, model=False, **kw)
  blended = drive(monkeypatch, blend=True, model_bias=bias, **kw)
  assert sum(r[6] is not None for r in blended) > 100
  if bias == 0.0:
    assert blended == radar
  elif bias < 0.0:
    assert min_gap(blended) > min_gap(radar)
    assert min(r[3] for r in blended) <= min(r[3] for r in radar)
  else:
    assert min_gap(blended) > get_T_FOLLOW(P.standard) * 15.0 + STOP_DISTANCE
  assert not any(r[4] for r in blended)


@pytest.mark.parametrize("pred", (0.0, 2.0))
def test_e1_stopped_scc_lead_with_a_model_lead(monkeypatch, pred):
  # our stopped SCC lead brake E1 (80 km/h, a standing SCC lead 60 m ahead, here modelProb 0.9 so the MPC blends): the model
  # predicting it standing (0) or pulling away (2 m/s^2, wrong) - E1 still warns and brakes at ACCEL_MIN on every frame
  for blend in (False, True):
    cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.5)
    v = 80 / 3.6
    planner = LongitudinalPlanner(cp, init_v=v)
    if not blend:
      radar_only(planner)
    sm = Inputs(planner_sm(a_lead(60.0, 0.0, prob=0.9), v))
    model_lead(sm["modelV2"], d=60.0, v=0.0, a=pred)
    sm.logMonoTime = dict.fromkeys(sm, 0)
    sm.valid = dict.fromkeys(sm, True)
    sm.alive = dict.fromkeys(sm, True)
    for _ in range(5):
      planner.update(sm)
      assert planner.output_a_target == pytest.approx(ACCEL_MIN)
      assert planner.fcw


def test_no_model_lead_fake_has_the_comma_shape():
  model = no_model_leads(log.ModelDataV2.new_message())
  assert len(model.leadsV3) == 3 and all(lead.prob == 0.0 and len(lead.a) == 6 for lead in model.leadsV3)
  model_lead(model, d=30.0, v=10.0, a=-5.0)
  lead = model.leadsV3[0]
  assert lead.prob == 1.0 and min(lead.v) == 0.0 and lead.x[0] == 30.0
