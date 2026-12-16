from math import isfinite

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile, LeadGoInputs, turn_entered
from openpilot.kovapilot.longitudinal.lead_restart import LeadObservation
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M  # KOVA kova_drive10_1216
from openpilot.selfdrive.modeld.constants import ModelConstants


def turn_curvature(sm) -> float:
  """The path curvature (1/m) of the turn the car is in: the larger of the steering angle through the vehicle model
  (controlsState.curvature, what the car is turning now, also while the model already plans straight on leaving the turn)
  and the model's planned curvature (modelV2 action, ahead of the wheel on entering it). Both are in plannerd already; the
  IMU yaw rate (deviceMotion) is not subscribed here. An unusable value is left out (none usable: no turn, as before)."""
  values = [abs(value) for value in (sm["controlsState"].curvature, sm["modelV2"].action.desiredCurvature) if isfinite(value)]
  return max(values, default=0.0)


def model_end_speed(sm) -> float:
  """kova_leadgo_1207: the speed the model plans 10 s ahead (modelV2.velocity.x[-1], m/s); nan unless the whole path is there."""
  speeds = sm["modelV2"].velocity.x
  if len(speeds) != ModelConstants.IDX_N or not isfinite(speeds[ModelConstants.IDX_N - 1]):
    return float('nan')
  return float(speeds[ModelConstants.IDX_N - 1])


class LaunchRuntime:
  """The launch from a standstill and leaving a turn (kovapilot/longitudinal/launch_profile.py) in plannerd: follows the
  driving personality every frame, and is allowed only while openpilot longitudinal drives in Drive without driver pedals.

  The carControl cruise cancel flag is not a condition (janpoo 11/30 21:57 1A): controlsd sets it as
  `cruiseState.enabled and (not enabled or not pcmCruise)`, so on a car without PCM cruise (the launch runs only there,
  longitudinal_planner) it is true while the car cruise state is on (log 7b5: 5,979 of 5,979 engaged frames), and the
  launch never ran (7b5 3043 s: 220 of 220 calls off by it alone). When openpilot is off, selfdriveState.active,
  carControl.enabled and longActive already end it."""
  def __init__(self):
    self.profile: LaunchProfile | None = None

  @property
  def lead_go_state(self) -> int:
    """kova_leadgo_1207: longitudinalPlan.kovaLeadGo as of the last constrain (launch_profile.LeadGoState)."""
    return int(self.profile.lead_go_state) if self.profile is not None else 0

  @property
  def lead_go_model_used(self) -> bool | None:
    """kova_leadgo_1207, the last constrain: None = the planner's own target; else it came from the candidates apart, True when
    the (returning) model candidate was the lowest (the plan source is the model's then, else the other candidates')."""
    return self.profile.lead_go_model_used if self.profile is not None else None

  @property
  def leaving_turn(self) -> bool:
    """In a turn or after it until the state is done, as of the last constrain (kova_launchaccelpush_1205, janpoo 12/05 17:00
    '2.B')."""
    return self.profile is not None and self.profile.after_turn

  def leaving_turn_now(self, sm, *, now_ns: int, reset_state: bool) -> bool:
    """The same for this frame, before constrain runs (the planner sets the MPC weights first): as of the last constrain, or a
    turn the state enters now (the inputs and the threshold of constrain), so the first frame of a turn counts too. The planner
    then keeps the cruise limits (personality_weights.TURN_CRUISE_ACCEL_LIMITS) and the MPC acceleration change weight
    (TURN_MPC_JERK_FACTOR) of before (kova_launchaccelpush2_1205, janpoo 12/05 18:40 '2.B')."""
    if self.leaving_turn:
      return True
    if self.profile is None or not self._allowed(sm, now_ns, reset_state):
      return False
    state = sm["carState"]
    if state.standstill and abs(state.vEgo) < 0.1:  # standing: no turn (constrain's `standing`)
      return False
    curvature = turn_curvature(sm)
    return turn_entered(state.vEgo ** 2 * curvature, curvature)

  def select(self, personality) -> None:
    reaction = personality_value(LAUNCH_PROFILE, personality)
    if self.profile is None:
      self.profile = LaunchProfile(reaction)
    else:
      self.profile.set_reaction(reaction)

  @staticmethod
  def _observation(sm, now_ns: int, max_distance_m: float = 20.0, max_lateral_m: float = 1.0) -> LeadObservation | None:
    # KOVA kova_drive10_1216: the distance and side limits as arguments (the launch and following: 20 m, 1.0 m as before; the alert
    # only: LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M). KOVA: 출발·따라 출발 20 m·1.0 m 그대로, 알림만 30 m·1.8 m.
    if not fresh_message(sm, now_ns, "radarState"):
      return None
    radar = sm["radarState"]
    if any(radar.radarErrors.to_dict().values()):
      return None
    lead = radar.leadOne
    if (not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(isfinite(value) for value in (lead.dRel, lead.yRel, lead.vLead, lead.modelProb)) or
        not 0.0 < lead.dRel <= max_distance_m or abs(lead.yRel) > max_lateral_m or lead.modelProb < 0.5):
      return None
    return LeadObservation(lead.radarTrackId, lead.dRel, lead.vLead, sm.logMonoTime["radarState"])

  @staticmethod
  def _allowed(sm, now_ns: int, reset_state: bool) -> bool:
    state, control = sm["carState"], sm["carControl"]
    manual_resume = any(button.pressed and str(button.type) in ("accelCruise", "resumeCruise", "setCruise") for button in state.buttonEvents)
    return (
      not reset_state and all(fresh_message(sm, now_ns, service) for service in ("carState", "carControl", "controlsState", "selfdriveState", "modelV2"))
      and sm["selfdriveState"].active and control.enabled and control.longActive
      and not sm["controlsState"].forceDecel and state.canValid and str(state.gearShifter) == "drive" and isfinite(state.vEgo)
      and not (state.brakePressed or state.regenBraking or state.parkingBrake or state.brakeHoldActive or state.gasPressed or state.accFaulted or manual_resume)
    )

  def constrain(self, sm, *, now_ns: int, reset_state: bool, should_stop: bool, target_accel: float,
                previous_accel: float, dt: float, lead_go: LeadGoInputs | None = None) -> tuple[float, bool]:
    """lead_go (kova_leadgo_1207): the planner's candidates apart, the model path 10 s ahead is added here; None: as before."""
    if self.profile is None:
      self.select(sm["selfdriveState"].personality)
    state = sm["carState"]
    allowed = self._allowed(sm, now_ns, reset_state)
    standing = state.standstill and abs(state.vEgo) < 0.1
    curvature = turn_curvature(sm) if allowed else 0.0
    if lead_go is not None:
      # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): + the lead seen for the 'lead departed' alert only
      alert_lead = self._observation(sm, now_ns, LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M) if allowed else None
      lead_go = lead_go._replace(model_end_speed=model_end_speed(sm), alert_lead=alert_lead)
    return self.profile.constrain(
      self._observation(sm, now_ns) if allowed else None, allowed=allowed, standing=standing, v_ego=state.vEgo,
      should_stop=should_stop, target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
      lat_accel=state.vEgo ** 2 * curvature, curvature=curvature, lead_go=lead_go,
    )
