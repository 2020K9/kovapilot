"""KOVA addon for selfdrive/controls/controlsd.py: what controlsd adds for kovapilot, as a mixin of the stock Controls class.

The stock controlsd keeps `class Controls(ControlsAddon)` and the calling lines marked # KOVA: our services in its SubMaster
(KOVA_SERVICES), our helpers after its PubMaster (_kova_init), the steering request (_kova_lat_active), our carControl flags
after longActive (_kova_cc_flags), the turn signals after the lane change blinkers (_kova_turn_signals), the standstill hold
(_kova_standstill_hold), the cluster fields after the stock lane departure lines (_kova_hud) and the angle request the safety
check compares (_kova_angle_command). Same code and order as when it was inside controlsd.py.
KOVA: controlsd 우리 몸통(믹스인) — 순정 controlsd.py 는 가져오기 + 부르는 줄만.
"""
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.bridges.always_lateral_runtime import steering_requested
from openpilot.kovapilot.hud.navigation import navigation_active
from openpilot.kovapilot.hud.lane_change_display import lane_change_display
from openpilot.kovapilot.hud.lane_display import LaneLineDisplay, lka_icon_lines_seen
from openpilot.kovapilot.hud.vw_meb_cluster import apply_cluster_fields, vw_meb_cluster_enabled
from openpilot.kovapilot.lateral.lane_centering import CenteringIcon
from openpilot.kovapilot.lateral.lane_departure_haptic import LaneDepartureHaptic
from openpilot.kovapilot.longitudinal.standstill_hold import StandstillHold, cut_in_speed, hold_available, hold_inputs
from openpilot.selfdrive.controls.lib.latcontrol_angle import get_angle_command_filter

# KOVA: kovaNavigation (cluster NAV icon, VW MEB cluster) and radarState (standstill hold cut-in, VW MEB lead distance)
# KOVA kova_up10_1215 5부 B: our fields of selfdriveState, modelV2, longitudinalPlan and driverMonitoringState, each sent just before it
KOVA_SERVICES = ['kovaNavigation', 'radarState', 'kovaSelfdriveState', 'kovaModelMeta', 'kovaLongitudinalPlan', 'kovaDriverMonitoring']


def no_response_force_decel(sm) -> bool:
  """KOVA: the stock driver monitoring force decel, not while our driver monitoring is off (bridges/driver_monitoring.py)."""
  return not monitoring_is_disabled(sm) and sm['driverMonitoringState'].noResponseForceDecel


class ControlsAddon:
  def _kova_init(self) -> None:
    """Right after the stock PubMaster (as it was in Controls.__init__)."""
    self.lane_lines = LaneLineDisplay()
    self.lane_centering_icon = CenteringIcon()
    # KOVA kova_ldwvib_1209: the lane departure haptic judgement, only with its flag in this start's CarParams. KOVA: 차선 이탈 진동
    self.lane_departure_haptic = LaneDepartureHaptic(self.CP)
    # KOVA VW MEB cluster (carrotpilot port): the speed sign, navigation events and lead distance on the ID.4 cluster
    self.vw_meb_cluster = vw_meb_cluster_enabled(self.CP)
    # KOVA kova_hillhold_fix_1201: comma holds the standing car on a slope (kovapilot/longitudinal/standstill_hold.py)
    self.standstill_hold = StandstillHold() if hold_available(self.CP) else None
    # KOVA: the angle request after the carcontroller's own low speed smoothing (None: the car does not smooth it)
    self.angle_command_filter = get_angle_command_filter(self.CP, DT_CTRL)

  def _kova_lat_active(self, CS, standstill: bool) -> bool:
    ss = self.sm['selfdriveState']
    # KOVA always-on lateral steers without openpilot engaged, never at standstill. Steering turned off with the LFA button
    # (alwaysOnLateralDriverOff) stays off while cruise is engaged: cruise drives without steering (janpoo 11/29 22:06)
    return steering_requested(ss, self.sm['kovaSelfdriveState']) and \
        not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
        (not standstill or (self.CP.steerAtStandstill and ss.active))

  def _kova_cc_flags(self, CC, long_plan) -> None:
    ss = self.sm['kovaSelfdriveState']  # KOVA kova_up10_1215 5부 B: our selfdriveState fields
    # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): always-on lateral is engaged (also paused) - the car controller
    # of an LFA-only car (CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY) treats the panda flag as always-on lateral only while this is set.
    # KOVA kova_lfabtn_1208: 항시 조향 켜짐(쉼 포함)을 차 쪽에 알림 — LFA 로만 켜는 차는 이 칸일 때만 항시 조향으로 봄.
    CC.kovaAlwaysOnLateralEngaged = bool(getattr(ss, "alwaysOnLateralEngaged", False))
    # KOVA kova_stopaeb2_1206 E1: the planner brakes for a standing lead it may hit; with longitudinal active (no accelerator, no
    # brake, engaged) the car controller sends that request down at jerk 10 (opendbc hyundaicanfd.py STOPPED_LEAD_JERK)
    CC.kovaStoppedLeadBrake = CC.longActive and bool(getattr(self.sm['kovaLongitudinalPlan'], "kovaStoppedLeadBrake", False))  # KOVA kova_up10_1215 5부 B

  def _kova_turn_signals(self, CC, model_v2) -> None:
    # KOVA steering.auto_blinker: the turn signal openpilot lights (kovapilot/navigation/nav_blinker.py), only from a live modeld
    if self.sm.alive['modelV2']:
      # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): leftHold / rightHold light that side too and mark it the
      # driver's (kovaTurnSignalHold: the car holds it by ADRV_0x1ea). KOVA kova_adrvhold2_1209: 유지 값도 그 쪽·운전자 것 표시.
      kova_meta = self.sm['kovaModelMeta']  # KOVA kova_up10_1215 5부 B: our modelV2.meta fields, sent just before it
      kova_turn_signal = kova_meta.kovaTurnSignal
      CC.kovaLeftTurnSignal = kova_turn_signal in (custom.KovaTurnSignal.left, custom.KovaTurnSignal.leftHold)
      CC.kovaRightTurnSignal = kova_turn_signal in (custom.KovaTurnSignal.right, custom.KovaTurnSignal.rightHold)
      CC.kovaTurnSignalHold = kova_turn_signal in (custom.KovaTurnSignal.leftHold, custom.KovaTurnSignal.rightHold)
      # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): the hold after a lane change the driver ended during the
      # Tesla steering pause (kovaModelMeta.kovaSteerHold), with comma steering only; the Tesla car controller keeps its pause,
      # every other car ignores it
      # KOVA kova_teslasoftovimpl_1211 4차: 붙듦 — 살아 있는 modeld·콤마 조향 중일 때만, 테슬라 쉼 비트 차만 씀
      CC.kovaSteerHold = CC.latActive and bool(getattr(kova_meta, "kovaSteerHold", False))

  def _kova_standstill_hold(self, CS, CC) -> None:
    if self.standstill_hold is not None:
      CC.kovaStandstillHold = self.standstill_hold.update(hold_inputs(
        self.sm.logMonoTime['carState'], CS, CC,
        stopping=self.LoC.long_control_state == car.CarControl.Actuators.LongControlState.stopping,
        has_lead=self.sm['longitudinalPlan'].hasLead,
        # KOVA kova_lead2_1202: the cut-in car (radarState leadTwo) for the standstill hold's start (decision 2 B)
        cut_in_v=cut_in_speed(self.sm, self.sm.logMonoTime['carState']),
      ))

  def _kova_hud(self, CS, CC, hudControl) -> None:
    """The cluster fields, right after the stock lane departure lines (as they were in publish)."""
    # KOVA: the cluster LFA icon is hidden while the driver keeps the steering off with the LFA button
    hudControl.lateralOff = self.sm['kovaSelfdriveState'].alwaysOnLateralDriverOff
    # KOVA: cluster NAV icon (green with openpilot longitudinal engaged, see kovapilot/hud/navigation.py)
    hudControl.navigationActive = navigation_active(self.sm['kovaNavigation'], self.sm.logMonoTime['kovaNavigation'],
                                                    self.sm.logMonoTime['carState'])

    # KOVA: cluster lane lines and lane change icons (kovapilot/hud/lane_display.py)
    model = self.sm['modelV2']
    hudControl.leftLaneLineSeen, hudControl.rightLaneLineSeen = self.lane_lines.update(model.laneLineProbs)
    hudControl.leftLaneChangeAvailable = self.sm['kovaModelMeta'].kovaLaneChangeAvailableLeft
    # KOVA kova_lkaicona_1203 (janpoo 12/03 10:35, plan A): the cluster LKA icon green while openpilot steers with both
    # lane lines seen (more than 1 s), gray otherwise, with steering.lane_centering on or off (kovapilot/hud/lane_display.py)
    hudControl.laneCentering = self.lane_centering_icon.update(
      CC.latActive, self.sm.alive['modelV2'] and lka_icon_lines_seen(model.laneLineProbs))
    hudControl.rightLaneChangeAvailable = self.sm['kovaModelMeta'].kovaLaneChangeAvailableRight
    # KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B', 16:13): the cluster lane change arrows and target lane while openpilot
    # steers, from the same lane change state as CC.left/rightBlinker above (kovapilot/hud/lane_change_display.py); the KovaLink
    # gateway sends these fields as they are (telemetry clusterLaneChange)
    (hudControl.leftLaneChangeArrow, hudControl.rightLaneChangeArrow,
     hudControl.leftLaneChangeTarget, hudControl.rightLaneChangeTarget) = lane_change_display(
      CC.latActive, CS.leftBlinker, CS.rightBlinker, model.meta.laneChangeState, model.meta.laneChangeDirection)
    # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): with the lane departure haptic flag
    # (this start, card) the lane departure fields come from the kova judgement (kovapilot/lateral/lane_departure_haptic.py: 30 km/h,
    # no turn signal for 5 s, no lane change, openpilot not steering or the driver turning the wheel; 1 s per side then 3 s rest) in
    # place of the stock values above, for the car's wheel vibration. Flag off: nothing here (as before).
    # KOVA kova_ldwvib_1209: 차선 이탈 진동 비트 켬이면 위 순정 값 대신 kova 판단 값(쪽마다 1초 울림·3초 쉼), 끔이면 아무것도 안 함.
    # (getattr: some tests build Controls without __init__. KOVA: __init__ 없이 만든 Controls 도 그대로)
    lane_departure_haptic = getattr(self, "lane_departure_haptic", None)
    if lane_departure_haptic is not None and lane_departure_haptic.enabled:
      hudControl.leftLaneDepart, hudControl.rightLaneDepart = lane_departure_haptic.update(CS, CC, model)

    # KOVA VW MEB cluster (carrotpilot port, kovapilot/hud/vw_meb_cluster.py): read only, opendbc draws it in ACC_19
    if getattr(self, "vw_meb_cluster", False):
      apply_cluster_fields(hudControl, self.sm['longitudinalPlan'], self.sm['radarState'], self.sm['kovaNavigation'],
                           self.sm.logMonoTime['kovaNavigation'], self.sm.logMonoTime['carState'], model,
                           self.sm['kovaLongitudinalPlan'])

  def _kova_angle_command(self, CS, CC) -> float:
    # KOVA kova_takectlfix_1201: the Hyundai angle carcontroller smooths the request at low speed before its limits, so
    # the sent angle is compared with the smoothed request; the smoothing delay alone is not limited by safety (7bf
    # segment 4, 'take control' turning at 36 km/h). Lateral accel, rate and 175 degree limits still count.
    angle_command = CC.actuators.steeringAngleDeg
    if self.angle_command_filter is not None:
      angle_command = self.angle_command_filter.update(CC.latActive, CS.vEgo, CS.steeringAngleDeg, angle_command)
    return angle_command
