#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.addon.longitudinal_planner import PlannerAddon, kova_cruise_target  # KOVA: kovapilot/addon/longitudinal_planner.py
from openpilot.kovapilot.addon.longitudinal_planner import AGGRESSIVE_ACCEL_BOOST, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME  # noqa: F401  # KOVA
from openpilot.kovapilot.addon.longitudinal_planner import SPEED_CAP_SETTLE_TIME, get_approach_decel  # noqa: F401  # KOVA
from openpilot.kovapilot.config import upstream_v10  # KOVA kova_up10_1215: comma 1.0 behaviours we ask janpoo about
from openpilot.kovapilot.longitudinal.limit_display import LimitDisplay  # KOVA kova_limithudimpl_1211: 제한 동안 콤마 화면 목표·까닭

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN, a_max=ACCEL_MAX):  # KOVA: a_max
  target_accel = kova_cruise_target(v_cruise, v_ego, a_cruise_prev, dt, a_min, a_max)  # KOVA: our smoothing while PREDICTED_CRUISE_ACCEL is off
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(PlannerAddon):  # KOVA
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False
    self._kova_init(CP, dt)  # KOVA: our candidates' state
    self.kova_limit_display = LimitDisplay(CP, dt)  # KOVA kova_limithudimpl_1211: the comma screen limit display (no plan value reads it)

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm, *, camera_speed_cap=None, camera_eligible=False, curve_speed_cap=None, curve_eligible=False,
             launch=None, now_ns=0, camera_decel_mps2=None, road_limit_speed_cap=None, road_limit_eligible=False,
             road_limit_decel_mps2=None, bump_speed_cap=None, bump_eligible=False, nav_turn_speed_cap=None, nav_turn_eligible=False,
             lane_change_speed=None, turn_ahead_m=None, nav_known=False, camera_recovery=False, road_limit_recovery=False,
             bump_recovery=False, limit_targets=None):  # KOVA kova_limitshow_1215: 상한 최종 목표(콤마 화면 숫자만, limit_display)
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN if upstream_v10.UNRESPONSIVE_BRAKE else A_CRUISE_MIN  # KOVA kova_up10_1215 (asked 5): off -0.5 as now

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      self.a_lane_change_raise = None  # KOVA
    lane_change_eligible = self._kova_lane_change_plan(sm, lane_change_speed, now_ns, v_cruise, personality, reset_state)  # KOVA

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    launch_runs, leaving_turn = self._kova_mpc_weights(sm, launch, now_ns, reset_state, prev_accel_constraint, personality)  # KOVA: set_weights
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'] if upstream_v10.LEAD_MODEL_BLEND else None, sm['radarState'], personality=personality)  # KOVA (asked 4)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    stopped_lead_brake = self._kova_stopped_lead_fcw(sm, v_ego)  # KOVA kova_stopaeb2_1206 E1
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_a_target_e2e = self._kova_aggressive_boost(personality, v_ego, output_a_target_e2e)  # KOVA (asked 1)
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    a_cruise_prev = self.a_cruise  # KOVA
    a_cruise_min, a_cruise_max, v_cruise_from = self._kova_cruise_limits(sm, v_ego, a_cruise_min, leaving_turn)  # KOVA: personality limits
    self.a_cruise = get_cruise_accel(v_cruise, v_cruise_from, a_cruise_prev, self.output_a_target, self.dt, a_cruise_min, a_cruise_max)  # KOVA
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    a_e2e_model = output_a_target_e2e  # KOVA: the model value before AccelBoost (free road raise hold reasons)
    if upstream_v10.ACCEL_BOOST:  # KOVA kova_up10_1215 (asked 1)
      output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    output_a_target_e2e = self.update_lane_change_raise(v_ego, output_a_target_e2e)  # KOVA: after AccelBoost

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]
    caps_enabled = self._kova_speed_caps(sm, candidates, v_ego, v_cruise, reset_state, a_cruise_prev, lane_change_eligible,  # KOVA
                                         camera_speed_cap=camera_speed_cap, camera_eligible=camera_eligible, curve_speed_cap=curve_speed_cap,
                                         curve_eligible=curve_eligible, road_limit_speed_cap=road_limit_speed_cap,
                                         road_limit_eligible=road_limit_eligible, bump_speed_cap=bump_speed_cap, bump_eligible=bump_eligible,
                                         nav_turn_speed_cap=nav_turn_speed_cap, nav_turn_eligible=nav_turn_eligible,
                                         camera_decel_mps2=camera_decel_mps2, road_limit_decel_mps2=road_limit_decel_mps2,
                                         camera_recovery=camera_recovery, road_limit_recovery=road_limit_recovery, bump_recovery=bump_recovery)
    self._kova_free_raise(sm, candidates, caps_enabled, curve_offset, a_e2e_model, output_a_target_e2e, output_should_stop_e2e,  # KOVA
                          turn_ahead_m, v_ego, v_cruise, personality, nav_known)
    self._kova_late_candidates(sm, candidates, v_ego, personality, reset_state, a_prev, stopped_lead_brake)  # KOVA: approach, E1, release

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    output_a_target = self._kova_launch(sm, candidates, launch_runs, launch, now_ns, reset_state, output_a_target, a_prev)  # KOVA: launch
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
    # KOVA kova_limithudimpl_1211: the speed cap followed this frame and the set speed, for the comma screen only
    # KOVA kova_limitshow_1215: and the caps' final targets (plannerd limit_targets). KOVA: 상한 최종 목표도.
    self.kova_limit_display.update(sm, followed=self.speed_cap_followed, source=self.speed_cap_source, recovery=self.speed_cap_recovery,
                                   v_cruise=v_cruise, caps={"camera": camera_speed_cap, "curve": curve_speed_cap, "bump": bump_speed_cap,
                                                            "road_limit": road_limit_speed_cap, "nav_turn": nav_turn_speed_cap},
                                   targets=limit_targets)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw
    longitudinalPlan.kovaStoppedLeadBrake = bool(self.stopped_lead_braking)
    longitudinalPlan.kovaLeadGo = int(self.kova_lead_go)  # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): 앞차 떠남 칸
    # KOVA kova_limithudimpl_1211: 제한 동안 콤마 화면 목표·까닭(현대·기아 도로 제한의 kovaRoadLimitSync 는 처음 낼 때부터 받음)
    longitudinalPlan.kovaLimitTargetKph, longitudinalPlan.kovaLimitReason = self.kova_limit_display.publish()

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
