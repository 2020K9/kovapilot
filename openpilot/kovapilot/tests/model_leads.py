"""KOVA kova_up10_1215 4부 (janpoo 12/16 08:45:19 '4.켬'): comma 1.0 LongitudinalMpc.update reads modelV2.leadsV3[0] and [1] (the
lead prediction blending, #39445 / #39525). A real modelV2 always has them (modeld publishes LEAD_MHP_SELECTION leads); our planner
tests' fake modelV2 had none. no_model_leads(model) gives a fake modelV2 the leads of a model that sees no lead: prob 0, x / v / a 0
over LEAD_T_IDXS. The MPC blends a model lead only into a radar lead whose modelProb is over 0.5 (radard sets it from the model's
lead probability), so with these leads every scene whose radar lead keeps modelProb at or under 0.5 plans as before.
model_lead(...) is a model lead for the scenes that test the blending itself.
KOVA: 가짜 modelV2 에 순정 1.0 앞차 예측 칸 — '모델 앞차 없음'(확률 0) 꼴, 섞기 장면은 model_lead.
"""
from openpilot.selfdrive.modeld.constants import ModelConstants

LEAD_T = [float(t) for t in ModelConstants.LEAD_T_IDXS]
N_LEADS = ModelConstants.LEAD_MHP_SELECTION


def _lead(prob=0.0, x=None, v=None, a=None):
  zeros = [0.0] * len(LEAD_T)
  return {"t": LEAD_T, "x": list(x) if x is not None else zeros, "y": zeros, "v": list(v) if v is not None else zeros,
          "a": list(a) if a is not None else zeros, "xStd": zeros, "yStd": zeros, "vStd": zeros, "aStd": zeros, "prob": float(prob),
          "probTime": 0.0}


def no_model_leads(model):
  """The fake modelV2 (a builder) gets N_LEADS leads the model does not see (prob 0). Returns the model."""
  model.leadsV3 = [_lead() for _ in range(N_LEADS)]
  return model


def model_lead(model, *, d, v, a, prob=1.0, index=0):
  """One model lead at d m (as the radar sees it), v m/s, a constant a m/s^2 over LEAD_T_IDXS (the speed never under 0)."""
  if len(model.leadsV3) != N_LEADS:
    no_model_leads(model)
  xs, vs, accs = [], [], []
  for t in LEAD_T:
    vt = max(0.0, v + a * t)
    t_stop = t if v + a * t >= 0.0 or a >= 0.0 else -v / a
    xs.append(d + v * t_stop + 0.5 * a * t_stop ** 2)
    vs.append(vt)
    accs.append(a if vt > 0.0 else 0.0)
  leads = [model.leadsV3[i].to_dict() for i in range(N_LEADS)]
  leads[index] = _lead(prob, xs, vs, accs)
  model.leadsV3 = leads
  return model
