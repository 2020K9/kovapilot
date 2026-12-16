"""KOVA addon for selfdrive/controls/lib/latcontrol_angle.py: our angle steering checks (Hyundai CAN-FD angle cars, IONIQ 9).

The stock latcontrol_angle keeps one import (the names stay readable there for controlsd, selfdrived and the tests), the hold limit
in LatControlAngle.__init__ and the saturation lines in update. STEER_ANGLE_SATURATION_THRESHOLD stays the stock constant (read
from the stock module when a check runs, so a stock change applies here too). Same code as when it was inside latcontrol_angle.py.
KOVA: 각도 조향 우리 판단 — 순정 latcontrol_angle.py 는 가져오기 + 부르는 줄만.
"""
import numpy as np

from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.structs import car


def _saturation_threshold() -> float:
  from openpilot.selfdrive.controls.lib.latcontrol_angle import STEER_ANGLE_SATURATION_THRESHOLD
  return STEER_ANGLE_SATURATION_THRESHOLD


def angle_steer_limited(angle_command_deg, angle_sent_deg):
  # the car sent a different angle than the command it got: limited by its own limits (steer_limited_by_safety)
  return abs(angle_command_deg - angle_sent_deg) > _saturation_threshold()


class AngleCommandFilter:
  """kovapilot kova_takectlfix_1201: the command a Hyundai CAN-FD angle carcontroller limits.
  It smooths the request at low speed (opendbc carcontroller ANGLE_FILTER_RC_BP / ANGLE_FILTER_RC_V, 0.2 s at 5 m/s, none
  from 20 m/s) and sets the smoothing to the measured angle while it does not steer, then applies its limits. The sent
  angle trails the raw request by the smoothing alone, so it is compared with this smoothed request instead."""

  def __init__(self, rc_bp, rc_v, dt):
    self.rc_bp = rc_bp
    self.rc_v = rc_v
    self.filter = FirstOrderFilter(0.0, rc_v[1], dt)

  def update(self, lat_active, v_ego, steering_angle_deg, angle_request_deg):
    if not lat_active:
      self.filter.x = steering_angle_deg
      return float(steering_angle_deg)
    self.filter.update_alpha(float(np.interp(v_ego, self.rc_bp, self.rc_v)))
    return float(self.filter.update(angle_request_deg))


def get_angle_command_filter(CP, dt):
  # only Hyundai angle cars smooth the request in the carcontroller; the values come from opendbc, not copies
  if CP.brand == "hyundai" and CP.steerControlType == car.CarParams.SteerControlType.angle:
    from opendbc.car.hyundai.carcontroller import ANGLE_FILTER_RC_BP, ANGLE_FILTER_RC_V
    return AngleCommandFilter(ANGLE_FILTER_RC_BP, ANGLE_FILTER_RC_V, dt)
  return None


def get_angle_hold_limit(CP):
  # kovapilot: Hyundai CAN-FD angle cars (IONIQ 9) hold the command at the opendbc angle limit (175 degrees)
  # instead of releasing, so a request past it is saturation at any speed.
  if CP.brand == "hyundai" and CP.steerControlType == car.CarParams.SteerControlType.angle:
    from opendbc.car.hyundai.values import CarControllerParams
    return CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
  return None


def angle_held_at_limit(hold_limit, angle_steers_des):
  # the sent angle can not go past the limit, so a request this far past it is held at the limit
  return hold_limit is not None and abs(angle_steers_des) > hold_limit + _saturation_threshold()


def steer_saturated_alert(saturated, undershooting, turning, held_at_limit):
  # steerSaturated: held at the angle limit, or the usual undershooting while turning
  return saturated and (held_at_limit or (undershooting and turning))
