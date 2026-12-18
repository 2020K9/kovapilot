"""KOVA addon for selfdrive/selfdrived/selfdrived.py: what selfdrived adds for kovapilot, as a mixin of the stock SelfdriveD class.

The stock selfdrived keeps `class SelfdriveD(SelfdriveDAddon)` and the calling lines marked # KOVA: our state after its
StateMachine (_kova_init), the dashcam hold before the dashcam return, our driver monitoring switch (_kova_dm_disabled), the
belt and door inputs of the car events, our lane change events (_kova_lane_change), the steering yield and panda checks
(_kova_panda_events), the cached readers (not_running, radar_fault), the angle hold saturation (_kova_steer_saturated), the
lead go alert (_kova_lead_go), our gap levels (update_personality), the carState time and panda steps in data_sample, the
quiet alerts, our selfdriveState fields and the automatic engagement around the state machine in step. Same code and order
as when it was inside selfdrived.py; a SelfdriveD made without __init__ (the tests) finds the class defaults below.
KOVA: selfdrived 우리 몸통(믹스인) — 순정 selfdrived.py 는 가져오기 + 부르는 줄만.
"""
import os
import time

import openpilot.cereal.messaging as messaging

from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.bridges.auto_engage_runtime import AutoEngageRuntime, without_brake_sounds, without_engage_sound
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.lateral.auto_lane_change import lane_change_blocked_alert
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState, lead_go_event  # KOVA kova_leadgo_1207: 앞차 떠남 알림
from openpilot.kovapilot.models.small_first import small_model_first_running  # KOVA kova_smallfirst_1217
from openpilot.kovapilot.bridges.steer_yield import steer_yield_alert, steer_yield_frames  # KOVA kova_teslasoftovimpl_1211
from openpilot.kovapilot.config.longitudinal_personality import (CruiseGapLevels, clamp_personality, get_longitudinal_personality,
                                                              normalize_longitudinal_personality)
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.engagement.settings_not_applied import boot_settings_not_applied  # KOVA kova_kovaweb_1216_fix3b (D9 A)
from openpilot.kovapilot.engagement.park_cancel_hold import (DASHCAM_MODE_PARAM, ParkCancelHold, ParkCancelHoldInputs,
                                                             dashcam_mode_after_hold)
from openpilot.selfdrive.controls.lib.latcontrol_angle import angle_held_at_limit, get_angle_hold_limit, steer_saturated_alert
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.selfdrive.selfdrived.events import ET

# KOVA kova_up10_1215 5부 B: our fields of modelV2, longitudinalPlan and driverMonitoringState arrive just before each; selfdrived reads them
# but checks only those (they are left out of its commIssue checks, so these add no new reason to disengage)
KOVA_CHECKED_WITH = ['kovaModelMeta', 'kovaLongitudinalPlan', 'kovaDriverMonitoring']

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type

# KOVA kova_lcfix_1203 (cruise fault B, janpoo 12/03 09:27): with openpilot longitudinal engaged, a fresh pandaStates (sent
# after the carState of the engagement) without controlsAllowed for this many steps ends cruise at once (cruiseDisabled,
# cruise only: always-on steering keeps steering), instead of controlsMismatch after 200 steps (2 s). Drive 000007cf
# segment 78: panda blocked our SCC_CONTROL from 4729.639 s (pandaStates 0 at 4729.657 s) and the car set TCS ACCEnable 3
# (accFaulted, 'Cruise Fault: Restart the Car') at 4730.137 s, 0.48 s later, while we still thought we were engaged.
# The steps leave the normal end first: at the brake press of 4722.06 s the pandaStates 0 came 0.002 s before the
# carState with brakePressed (pedalPressed ends it quietly in that step).
# KOVA: 켜져 있는데 판다가 허락 0이면(켠 뒤에 온 판다 상태로 5번 잇따라) 2초 기다리지 않고 바로 가감속을 끔. 조향은 그대로.
PANDA_DISALLOWED_STEPS = 5


def car_cruise_without_openpilot(CS, enabled: bool) -> bool:
  """KOVA kova_cpufix_1203 (B, janpoo 12/03 08:13, like carrot): the car's cruise is on while openpilot is off.
  The stock check also counted every step of openpilot longitudinal (pcmCruise False) while engaged, where the car's
  cruise state is our own request coming back (Hyundai TCS ACC_REQ), so cruiseMismatch was logged on every drive after
  6 s. The 6 s, the event and its (absent) alert stay as they are.
  KOVA: 차 크루즈는 켜져 있는데 우리는 꺼져 있을 때만 셈(6초·이벤트 이름 그대로)."""
  return bool(CS.cruiseState.enabled and not enabled)


def _ignored_safety_modes():
  from openpilot.selfdrive.selfdrived.selfdrived import IGNORED_SAFETY_MODES  # the stock constant (read once selfdrived is loaded)
  return IGNORED_SAFETY_MODES


class SelfdriveDAddon:
  # KOVA kova_cpufix_1203 (A1, janpoo 12/03 08:13): what update_events reads from managerState (2 a second), radarState
  # (20 a second) and pandaStates (10 a second) is looked at again only when SubMaster has a new message (a new reader
  # object); in between it is the same message, so the same values. The parameters (Params) are still read every time.
  # KOVA: 프로세스 목록·레이더 오류·판다 비교는 새 메시지가 왔을 때만 다시 봄(값은 전과 같음).
  _manager_state_msg = None
  _not_running_names: set[str] | frozenset[str] = frozenset()
  _radar_state_msg = None
  _radar_fault = False
  _panda_states_msg = None
  _panda_checks: tuple = ()
  # KOVA kova_lcfix_1203 (PANDA_DISALLOWED_STEPS); also set in __init__
  panda_disallowed_steps = 0
  car_state_mono = 0
  engaged_mono = 0
  # KOVA kova_cancel5sfix_1204 (update_dashcam_hold); also set in __init__
  dashcam_hold: ParkCancelHold | None = None
  dashcam_mode = False
  dashcam_mode_saved = False
  # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): longitudinalPlan.kovaLeadGo of the step before (update_events)
  # KOVA: 앞차 떠남 칸의 앞 걸음 값
  lead_go_prev = LeadGoState.none
  # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): carState steps in a row of the steering pause with comma steering (update_events)
  # KOVA: 쉼·콤마 조향이 이어진 걸음 수
  steer_yield_frames = 0
  # KOVA kova_up10_1215 7부 (#39566): the raw LongitudinalPersonality param params_thread saw last (also set in __init__)
  _personality_param = None
  # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): this boot's reserved settings were not applied - driving assistance refused (read once
  # in _kova_init). KOVA: 설정 반영 실패 부팅(시작 때 한 번 읽음)
  settings_not_applied = False
  # KOVA kova_smallfirst_1217 (janpoo 12/17 08:08:24 D1, D4): the small model first switch (read once in _kova_init, also set there) and
  # whether its small model was seen running while ChestnutLoading is set (from then on not loading, for this selfdrived)
  # KOVA: 작은 모델 먼저 스위치(시작 때 한 번) · 그 작은 모델이 도는 것을 봤나
  small_first_on = False
  small_first_running = False
  # KOVA kova_jetlink_1218: modeld chose a Jetson (JetLink) big model this start (KovaJetlinkBig param)
  kova_jetlink_big = False

  def _kova_init(self) -> None:
    """Right after the stock StateMachine (as these were in SelfdriveD.__init__)."""
    self.panda_disallowed_steps = 0  # PANDA_DISALLOWED_STEPS
    self.car_state_mono = 0  # logMonoTime of the carState of this step
    self.engaged_mono = 0  # logMonoTime of the carState of the step that engaged
    self.angle_hold_limit = get_angle_hold_limit(self.CP)
    self.gap_levels = CruiseGapLevels(self.params, self.CP.carFingerprint)
    self.personality = clamp_personality(get_longitudinal_personality(self.params), self.gap_levels.levels)
    self.dm_disabled_prev = False
    self.auto_engage = None if REPLAY or SIMULATION else AutoEngageRuntime(self.CP, self.params)
    self.always_lateral = None if self.CP.passive else AlwaysLateralRuntime(self.CP)
    # KOVA kova_cancel5sfix_1204: the dashcam mode this session started with (card read the same value) and its hold
    self.dashcam_mode = self.params.get_bool(DASHCAM_MODE_PARAM)
    self.dashcam_mode_saved = False
    self.dashcam_hold = None if REPLAY or SIMULATION else ParkCancelHold()
    # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A, 12/17 00:48:25 '추천대로해'): read once at the start (selfdrived starts after
    # manager_init's boot apply): a boot whose reserved settings were not applied refuses driving assistance - kovaSettingsNotApplied every
    # step (_kova_before_state); no apply journal (replay, tests, a PC, a finished apply): False (engagement/settings_not_applied.py)
    self.settings_not_applied = boot_settings_not_applied(self.params)
    # KOVA kova_smallfirst_1217: read once at the start, like modeld (the next start takes a change)
    self.small_first_on = small_model_first_running(self.params)
    self.small_first_running = False

  def _kova_small_first_loading(self, loading: bool) -> bool:
    """KOVA kova_smallfirst_1217 (janpoo 12/17 08:08:24 D1, D4): ChestnutLoading as update_events takes it. With the small model first
    switch on, modeld keeps ChestnutLoading set until the big model takes over (the screen), while its small model already sends
    modelV2: once that small model modelV2 is seen alive this selfdrived counts it as not loading - bigModelLoading no longer blocks
    the entry and the checks the load holds back (commIssue, modeldLagging, localizer) come back after the stock 5 s, as after a
    stock load; a later modelV2 loss is then a comm issue as at any time. Off: ChestnutLoading as it is.
    KOVA: 켜면 작은 모델 modelV2 가 살아 들어온 뒤로는 '불러오는 중 아님' — 진입 안 막고 5초 뒤 modeldLagging 등 다시 봄. 끄면 그대로."""
    if not self.small_first_on:
      return loading
    if (loading and not self.small_first_running and self.sm.seen['modelV2'] and self.sm.alive['modelV2'] and
        not self.sm['modelV2'].big):
      self.small_first_running = True
      cloudlog.event("kova_smallfirst", phase="selfdrived_small_running", error=True)
    return loading and not self.small_first_running

  def _kova_dm_disabled(self) -> bool:
    dm_disabled = monitoring_is_disabled(self.sm)
    if dm_disabled and not self.dm_disabled_prev:
      set_offroad_alert("Offroad_DriverMonitoringUncertain", False)
      self.dm_uncertain_alerted = False
    self.dm_disabled_prev = dm_disabled
    return dm_disabled

  def _kova_car_event_args(self) -> tuple:
    # KOVA: the belt and door events depend on openpilot steering, cruise engaged or always-on lateral on (janpoo 11/30)
    steering_engaged = self.enabled or (self.always_lateral is not None and self.always_lateral.engaged)
    return steering_engaged, self.enabled

  def _kova_lane_change(self, CS) -> None:
    """The stock lane change events with our automatic lane change (returning, waiting, edge lane) and blind spot judgement."""
    auto_lane_change = self.sm['kovaModelMeta'].kovaAutoLaneChange  # KOVA kova_up10_1215 5부 B: our modelV2.meta fields
    if auto_lane_change == custom.KovaAutoLaneChange.returning:
      self.events.add(EventName.autoLaneChange)
    elif self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      if lane_change_blocked_alert(CS, self.sm['modelV2'].meta, self.sm['kovaModelMeta']):
        self.events.add(EventName.laneChangeBlocked)
      elif auto_lane_change != custom.KovaAutoLaneChange.none:
        self.events.add(EventName.autoLaneChange)
      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

  def _kova_panda_events(self, CS) -> None:
    """The steering yield alert, then the stock panda checks (once per pandaStates message), then our panda steps."""
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): openpilot steering paused for the driver (carState.kovaSteerPause, Tesla HW4.5) more than
    # 3 s with comma steering on (carControl.latActive): the small silent "Yielding Steering" under every other alert
    # (kovapilot/bridges/steer_yield.py); false on every other car, carControl not read then
    # KOVA: 쉼이 콤마 조향 중 3초 넘으면 '핸들 양보 중'(다른 차는 늘 거짓)
    paused = bool(getattr(CS, "kovaSteerPause", False))
    lat_active = paused and bool(getattr(self.sm['carControl'], "latActive", False))
    self.steer_yield_frames = steer_yield_frames(self.steer_yield_frames, paused, lat_active)
    if steer_yield_alert(self.steer_yield_frames):
      self.events.add(EventName.kovaSteerYield)

    for safety_mismatch, rx_checks_invalid, relay_malfunction in self.panda_checks():
      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda
      if (safety_mismatch and self.sm.frame*DT_CTRL > 10.) or rx_checks_invalid or self.mismatch_counter >= 200:
        self.events.add(EventName.controlsMismatch)

      if relay_malfunction:
        self.events.add(EventName.relayMalfunction)

    # KOVA kova_lcfix_1203: panda took longitudinal control away while we are engaged (PANDA_DISALLOWED_STEPS)
    if self.panda_disallowed_steps >= PANDA_DISALLOWED_STEPS:
      self.events.add(EventName.cruiseDisabled)

  def _kova_steer_saturated(self, controlstate, lac, undershooting: bool, turning: bool) -> bool:
    # held at the angle limit (Hyundai CAN-FD angle): any speed, no lateral accel condition
    held_at_limit = (controlstate.lateralControlState.which() == 'angleState' and
                     angle_held_at_limit(self.angle_hold_limit, lac.steeringAngleDesiredDeg))
    return steer_saturated_alert(lac.saturated, undershooting, turning, held_at_limit)

  def _kova_lead_go(self) -> None:
    # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): the planner's state for a lead that left while the model said
    # stop (kovapilot/longitudinal/launch_profile.py) alerts once as it changes to 1 (the alert only) or to 2 (following it off);
    # the planner gives each at most once per stop. KOVA: 앞차 떠남 칸이 1·2로 바뀌는 순간에만 알림 한 번.
    lead_go = self.sm['kovaLongitudinalPlan'].kovaLeadGo  # KOVA kova_up10_1215 5부 B
    if (lead_go_alert := lead_go_event(self.lead_go_prev, lead_go)) is not None:
      self.events.add(lead_go_alert)
    self.lead_go_prev = lead_go

  def update_dashcam_hold(self, CS) -> None:
    """KOVA kova_cancel5sfix_1204 (janpoo 2026-12-04 15:41): cancel held 5 s in Park saves the other dashcam mode
    (DASHCAM_MODE_PARAM, kept until the same hold turns it off) and requests the onroad cycle, card applies it at the new
    start (engagement/park_cancel_hold.py). Both writes are non-blocking like DriverTooDistracted above (the 100 Hz loop
    goes on), and the one Params write thread puts them on disk in this order, so the new start reads the new value.
    KOVA: P에서 취소 5초 → 대시캠 저장값을 바꾸고 다시 띄움(약 1초). 이번 시동에 한 번만."""
    if self.dashcam_hold is None:
      return
    if self.sm.updated['carControl'] and self.sm['carControl'].cruiseControl.cancel:
      self.dashcam_hold.record_cancel_request(self.sm.logMonoTime['carControl'] / 1e9)
    held = self.dashcam_hold.update(ParkCancelHoldInputs(
      now=time.monotonic(), event_time=self.car_state_mono / 1e9, can_valid=CS.canValid,
      parked=stopped_in_park(CS) and not self.enabled, cruise_engaged=CS.cruiseState.enabled, brand=self.CP.brand,
      buttons=tuple((str(be.type), be.pressed) for be in CS.buttonEvents),
    ))
    if not held or self.dashcam_mode_saved:
      return
    value = dashcam_mode_after_hold(self.dashcam_mode, self.CP.passive)
    cloudlog.event("kova_dashcam_hold", dashcam_mode=self.dashcam_mode, passive=self.CP.passive, saved=value)
    if value is None:
      return
    self.params.put_bool(DASHCAM_MODE_PARAM, value)
    self.params.put_bool("OnroadCycleRequested", True)
    self.dashcam_mode_saved = True

  def not_running(self) -> set[str] | frozenset[str]:
    """The processes that should run and do not, from the current managerState (looked at once per message)."""
    msg = self.sm['managerState']
    if msg is not self._manager_state_msg:
      self._not_running_names = {p.name for p in msg.processes if not p.running and p.shouldBeRunning}
      self._manager_state_msg = msg
    return self._not_running_names

  def radar_fault(self) -> bool:
    """Any radar error of the current radarState (looked at once per message)."""
    msg = self.sm['radarState']
    if msg is not self._radar_state_msg:
      self._radar_fault = any(msg.radarErrors.to_dict().values())
      self._radar_state_msg = msg
    return self._radar_fault

  def panda_checks(self) -> tuple:
    """(safety mismatch, rx checks invalid, relay malfunction) of each panda of the current pandaStates (once per message)."""
    pandas = self.sm['pandaStates']
    if pandas is not self._panda_states_msg:
      checks = []
      for i, pandaState in enumerate(pandas):
        # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
        if i < len(self.CP.safetyConfigs):
          safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                            pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                            pandaState.alternativeExperience != self.CP.alternativeExperience
        else:
          safety_mismatch = pandaState.safetyModel not in _ignored_safety_modes()
        checks.append((safety_mismatch, pandaState.safetyRxChecksInvalid,
                       log.PandaState.FaultType.relayMalfunction in pandaState.faults))
      self._panda_checks = tuple(checks)
      self._panda_states_msg = pandas
    return self._panda_checks

  def update_personality(self, CS):
    # Decrement personality on distance button press. A car that reported its own gap level 4 has four levels and
    # follows the car's own level one to one; every other car keeps the three stock levels.
    if self.CP.openpilotLongitudinalControl:
      car_personality = self.gap_levels.update(CS.pcmCruiseGap)
      if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
        self.set_personality(self.gap_levels.next_personality(self.personality))
      elif car_personality is not None and car_personality != self.personality:
        self.set_personality(car_personality)

  def set_personality(self, personality):
    self.personality = personality
    self.params.put('LongitudinalPersonality', self.personality)
    self.events.add(EventName.personalityChanged)

  def _kova_personality_param(self, personality) -> None:
    """KOVA kova_up10_1215 7부 (janpoo 12/16 18:44:28 '성향 깜빡임 고침 A', comma #39566 3bf769c86): params_thread calls this only
    when the raw LongitudinalPersonality param changed (the stock two lines before the call), so a distance button press is not undone
    by a read from before its write. It takes the value as our level — a wrong value or moreRelaxed on a three level car as standard —
    never the raw value (the 100 Hz step reads LONGITUDINAL_PERSONALITY_MAP[self.personality]); the param is read once.
    KOVA: 파라미터 날 값이 바뀐 때만, 우리 칸 값으로(틀린 값·세 칸 차의 넷째 칸 → 표준)."""
    self._personality_param = personality
    self.personality = clamp_personality(normalize_longitudinal_personality(personality), self.gap_levels.levels)

  def _kova_car_state_mono(self, car_state_msg) -> None:
    if car_state_msg:
      self.car_state_mono = car_state_msg.logMonoTime

  def _kova_panda_steps(self, disallowed: bool) -> None:
    # KOVA kova_lcfix_1203 (PANDA_DISALLOWED_STEPS): only with our longitudinal active (not preEnabled) and a pandaStates
    # sent after the carState of the engagement (one sampled before it may still show the panda before the engagement)
    fresh = self.sm.logMonoTime['pandaStates'] > self.engaged_mono
    if disallowed and self.active and fresh and self.CP.openpilotLongitudinalControl:
      self.panda_disallowed_steps += 1
    else:
      self.panda_disallowed_steps = 0

  def _kova_quiet_alerts(self, alerts, quiet_brake: bool, quiet_engage: bool):
    if quiet_brake:
      alerts = without_brake_sounds(alerts)
    if quiet_engage:
      alerts = without_engage_sound(alerts)
    return alerts

  def _kova_selfdrive_state(self) -> None:
    """KOVA kova_up10_1215 5부 B: our selfdriveState fields in kovaSelfdriveState, made and sent just before selfdriveState (controlsd wakes on
    selfdriveState and reads this one of the same cycle)."""
    msg = messaging.new_message('kovaSelfdriveState', valid=True)
    ss = msg.kovaSelfdriveState
    ss.personalityLevels = self.gap_levels.levels
    if self.always_lateral is not None:
      ss.alwaysOnLateralEngaged = self.always_lateral.engaged
      ss.alwaysOnLateralActive = self.always_lateral.active
      ss.alwaysOnLateralDriverOff = self.always_lateral.driver_off
    ss.kovaPreparing = self.auto_engage is not None and self.auto_engage.preparing
    self.pm.send('kovaSelfdriveState', msg)

  def _kova_before_state(self, CS) -> tuple[bool, bool]:
    """After update_events, before the state machine: the automatic engagement and getting ready (step)."""
    # KOVA kova_kovaweb_1216_fix3b (D9 A): first, so the automatic engagement and the state machine see the entry block
    if self.settings_not_applied:
      self.events.add(EventName.kovaSettingsNotApplied)
    if self.auto_engage is not None:
      # set by params_thread; pedal resume does not start on an accelerator press when it disengages
      self.auto_engage.disengage_on_accelerator = getattr(self, "disengage_on_accelerator", False)
    # the car events' own enable (the driver SET/RES release, pcmEnable), before the automatic request is added
    driver_enable = self.events.contains(ET.ENABLE)
    if self.auto_engage is not None and self.auto_engage.update(
      CS, self.sm, self.events, initialized=self.initialized, enabled=self.enabled, now_ns=time.monotonic_ns(),
      lateral_engaged=self.always_lateral is not None and self.always_lateral.engaged,
    ):
      self.events.add(EventName.buttonEnable)
    # KOVA: comma is getting ready after ignition until it can engage (janpoo 11/30 08:45)
    if self.auto_engage is not None and self.auto_engage.preparing:
      self.events.add(EventName.commaPreparing)
    was_enabled = self.enabled
    return driver_enable, was_enabled

  def _kova_settings_refused_press(self) -> None:
    """KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): an LFA press refused in a boot whose reserved settings were not applied shows the
    entry block like a SET press (the state machine adds the entry block alerts only for an enable). Only in a step the state machine ran
    (its alert types are new each step). KOVA: 설정 반영 실패 부팅의 LFA 누름도 SET 처럼 거절 알림(소리 한 번)."""
    if (getattr(self.always_lateral, "refused_press", False) and not self.CP.passive and self.initialized and
        ET.NO_ENTRY not in self.state_machine.current_alert_types):
      self.state_machine.current_alert_types.append(ET.NO_ENTRY)

  def _kova_after_state(self, CS, driver_enable: bool, was_enabled: bool) -> tuple[bool, bool]:
    """After the state machine, before the alerts: the engagement time, always-on lateral and the quiet sounds (step)."""
    if self.enabled and not was_enabled:
      self.engaged_mono = self.car_state_mono  # PANDA_DISALLOWED_STEPS: pandaStates after this one count
    if self.always_lateral is not None:
      self.always_lateral.update(CS, self.sm, self.events, self.enabled)
      self._kova_settings_refused_press()  # KOVA kova_kovaweb_1216_fix3b (D9 A)
    # KOVA: with the automatic engagement on, the brake ending cruise plays no sound
    quiet_brake = self.auto_engage is not None and self.auto_engage.quiet_brake_disengage(
      CS, self.events, was_enabled=was_enabled, enabled=self.enabled)
    # KOVA: comma engaging by itself (brake release, accelerator, first start) plays no engage sound (janpoo 12/02 15:36)
    quiet_engage = self.auto_engage is not None and self.auto_engage.quiet_automatic_engage(
      driver_enable=driver_enable, was_enabled=was_enabled, enabled=self.enabled)
    return quiet_brake, quiet_engage
