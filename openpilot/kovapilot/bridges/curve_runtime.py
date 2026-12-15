"""Turn fresh plannerd inputs into an optional curve speed ceiling."""

from math import isfinite

from openpilot.kovapilot.longitudinal.curve_slowdown import (MIN_MOVING_SPEED_MPS, CurveEstimate, CurveLimiter, CurveLimits,
                                                           estimate_model_curve, lane_change_active)
from openpilot.kovapilot.longitudinal.shadow import is_fresh


CURVE_INPUTS = ("carState", "carControl", "controlsState", "selfdriveState", "modelV2")


class CurveRuntime:
  def __init__(self, limits: CurveLimits):
    self.limits = limits
    self.limiter = CurveLimiter(jerk_mps3=limits.jerk_mps3)
    self.big_model: bool | None = None

  def eligible(self, sm, now_ns: int, cruise_mps: float | None) -> bool:
    """The carControl cruise cancel flag is not a condition (janpoo 12/01 12:52, the curve and the navigation turn like the
    launch, launch_runtime.py): controlsd sets it as `cruiseState.enabled and (not enabled or not pcmCruise)`, so on a car
    without PCM cruise it is true all the time openpilot longitudinal drives (log 7b5: 5,979 of 5,979 engaged frames) and the
    curve slowdown never ran there. cruise_mps (camera_runtime.camera_cruise_speed) is None unless openpilot longitudinal is
    active and enabled without override, gas, brake, a cancel press or forceDecel, so disengaged it still ends."""
    if cruise_mps is None or not all(is_fresh(now_ns, sm.logMonoTime[service]) for service in CURVE_INPUTS):
      return False
    state = sm["carState"]
    return (isfinite(state.vEgo) and isfinite(state.aEgo) and state.vEgo >= MIN_MOVING_SPEED_MPS and
            not state.standstill)

  def invalidate(self) -> None:
    self.limiter = CurveLimiter(jerk_mps3=self.limits.jerk_mps3)
    self.big_model = None

  def speed_cap(self, sm, cruise_mps: float) -> float | None:
    model = sm["modelV2"]
    if self.big_model is not None and self.big_model != bool(model.big):
      self.invalidate()
    self.big_model = bool(model.big)
    estimate = (CurveEstimate(None, False) if lane_change_active(model) else
                estimate_model_curve(model, sm["carState"], cruise_mps, self.limits))
    return self.limiter.update(sm.logMonoTime["modelV2"], estimate, cruise_mps)
