from openpilot.cereal import custom
import openpilot.cereal.messaging as messaging

from openpilot.kovapilot.config.driver_monitoring import DriverMonitoringDisableReason


# KOVA kova_up10_1215 5부 B: the reason is in kovaDriverMonitoring (custom.KovaDriverMonitoring), sent just before driverMonitoringState
DisableReason = custom.KovaDriverMonitoring.DisableReason
_CEREAL_DISABLE_REASON = {
  DriverMonitoringDisableReason.NONE: DisableReason.none,
  DriverMonitoringDisableReason.SESSION: DisableReason.session,
  DriverMonitoringDisableReason.BUILD_CONFIG: DisableReason.buildConfig,
}


def reason_packet(reason: DriverMonitoringDisableReason, valid: bool = True):
  """kovaDriverMonitoring for this driverMonitoringState (made and sent just before it)."""
  packet = messaging.new_message("kovaDriverMonitoring", valid=valid)
  packet.kovaDriverMonitoring.disableReason = _CEREAL_DISABLE_REASON[reason]
  return packet


def disabled_state_packet(reason: DriverMonitoringDisableReason, rhd: bool, valid: bool = True):
  if reason == DriverMonitoringDisableReason.NONE:
    raise ValueError("disabled packet requires a disable reason")

  packet = messaging.new_message("driverMonitoringState", valid=valid)
  state = packet.driverMonitoringState
  state.lockout = False
  state.lockoutCount = 0
  state.lockoutMinutesRemaining = 0
  state.alert3Count = 0
  state.noResponseCount = 0
  state.noResponseForceDecel = False
  state.alwaysOn = False
  state.alwaysOnLockout = False
  state.alertLevel = "none"
  state.activePolicy = "wheeltouch"
  state.isRHD = rhd
  state.visionPolicyState.awarenessPercent = 100
  state.visionPolicyState.awarenessStep = 0
  state.visionPolicyState.isDistracted = False
  state.visionPolicyState.distractedTypes.pose = False
  state.visionPolicyState.distractedTypes.eye = False
  state.visionPolicyState.distractedTypes.phone = False
  state.visionPolicyState.distractedTypes.sleep = False
  state.visionPolicyState.uncertainOffroadAlertPercent = 0
  state.wheeltouchPolicyState.awarenessPercent = 100
  state.wheeltouchPolicyState.awarenessStep = 0
  state.wheeltouchPolicyState.driverInteracting = False
  return packet


def monitoring_is_disabled(sm) -> bool:
  """A fresh driverMonitoringState whose kovaDriverMonitoring (sent just before it) says our monitoring is off."""
  return (sm.all_checks(["driverMonitoringState"]) and
          sm["kovaDriverMonitoring"].disableReason != DisableReason.none)
