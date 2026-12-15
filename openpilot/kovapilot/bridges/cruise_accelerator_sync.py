from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.kovapilot.longitudinal.cluster_speed import cluster_speed
from openpilot.kovapilot.longitudinal.cruise_accelerator_sync import CruiseAcceleratorSync
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, VCruiseHelper, V_CRUISE_MAX


ButtonType = car.CarState.ButtonEvent.Type
CRUISE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise,
                  ButtonType.setCruise, ButtonType.resumeCruise, ButtonType.gapAdjustCruise)


def stopped_or_braking(CS) -> bool:
  """The car stands or is braked (brake pedal, regen, brake hold, parking brake): the set speed syncs do nothing then
  (also the road speed limit sync, kova_limitsync_1203)."""
  return bool(CS.standstill or CS.cruiseState.standstill or CS.brakePressed or CS.regenBraking or CS.brakeHoldActive or
              CS.parkingBrake)


class CruiseAcceleratorSyncBridge:
  def __init__(self, cruise: VCruiseHelper):
    self.cruise = cruise
    self.policy = CruiseAcceleratorSync()
    self.held_buttons: set[int] = set()
    # the current accelerator press has not been joined by a cruise button
    self.press_without_buttons = False
    self.gas_prev = False
    self.engaged_prev = False
    # cruise engaged while the accelerator press is still held (first start, pedal resume, or SET/RES)
    self.engaged_on_press = False

  def accelerator_alone(self, CS) -> bool:
    """On the step openpilot engages (CS from that step): the accelerator is held and no cruise button joined the press.

    Such an engagement (first start or pedal resume) takes its set speed from longitudinal/resume_set_speed.py (the
    current speed, or the kept set speed when lower; janpoo 11/30 19:09), and then the held pedal raises it
    (janpoo 11/27 23:12)."""
    return bool(CS.gasPressed and self.press_without_buttons and not self.held_buttons)

  def update(self, CS, CC, *, inputs_valid: bool, cruise_engaged: bool, enabled: bool, stock_shadow: bool,
             disengage_on_accelerator: bool, is_metric: bool) -> float | None:
    stock = self.cruise.CP.pcmCruise
    manual_input = bool(self.held_buttons)
    for button in CS.buttonEvents:
      button_type = button.type.raw
      if button_type in CRUISE_BUTTONS:
        manual_input = True
        if button.pressed:
          self.held_buttons.add(button_type)
        else:
          self.held_buttons.discard(button_type)

    if CS.gasPressed and not self.gas_prev:
      self.press_without_buttons = not manual_input
    elif not CS.gasPressed or manual_input:
      self.press_without_buttons = False
    if not CS.gasPressed or not cruise_engaged or manual_input:
      self.engaged_on_press = False
    elif not self.engaged_prev and not stock:
      # also when a SET/RES press engaged with the pedal held: the set speed follows the pedal (janpoo 11/27 23:12)
      self.engaged_on_press = True
    self.gas_prev = CS.gasPressed
    self.engaged_prev = cruise_engaged
    if self.engaged_on_press:
      self.policy.allow_held_press()

    if stock:
      mode_allowed = stock_shadow and CS.cruiseState.enabled and not CC.cruiseControl.cancel
    else:
      mode_allowed = enabled and self.cruise.CP.openpilotLongitudinalControl

    eligible = (mode_allowed and inputs_valid and cruise_engaged and not disengage_on_accelerator and
                CS.cruiseState.available and not stopped_or_braking(CS) and not CS.accFaulted and
                not (manual_input or CS.buttonEnable or CC.cruiseControl.resume))
    step_kph = 1.0 if is_metric else CV.MPH_TO_KPH
    target_kph = self.policy.update(
      eligible=eligible,
      can_arm=stock or CC.longActive,
      pressed=CS.gasPressed,
      speed_kph=CS.vEgo * CV.MS_TO_KPH,
      release_speed_kph=(CS.vEgoCluster if stock else cluster_speed(CS)) * CV.MS_TO_KPH,
      set_speed_kph=self.cruise.v_cruise_cluster_kph if stock else self.cruise.v_cruise_kph,
      step_kph=step_kph,
      max_speed_kph=V_CRUISE_MAX,
    )
    if target_kph is not None:
      if stock:
        return target_kph
      if not is_metric:
        # Match VCruiseHelper's imperial grid so a subsequent long SET/RES press advances correctly.
        target_kph = round(target_kph * CV.KPH_TO_MPH) * IMPERIAL_INCREMENT
      target_kph = round(target_kph, 1)
      if target_kph > self.cruise.v_cruise_kph:
        self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = target_kph
        # while the pedal is still held the set speed keeps following; this change is ours, not the driver's
        self.policy.follow_setpoint(self.cruise.v_cruise_kph, step_kph)
    return None
