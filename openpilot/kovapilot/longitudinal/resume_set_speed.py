"""Set speed when cruise engages (janpoo 11/30 19:04 / 19:09: "자동 크루즈에서 다시 활성화할 때는 현재 속도로 크루즈 속도가
설정 되야 돼, 그러지 않으면 갑자기 가속" and "브레이크와 악셀 둘 다 carrot의 정책이 좋아"; 20:25 SET and MAIN too: "지금 속도").

Before, an engagement without a cruise button and without the accelerator held (the brake release of pedal resume) took the
initial cruise speed, at least 40 km/h: released at 20 km/h, the car sped up to 40. carrot (selfdrive/car/cruise.py
_update_cruise_state and _update_cruise_buttons) sets the speed by the driver moment that engaged:

  moment that engaged                         set speed
  brake released while moving                 the current speed ("Cruise on (speed)")
  brake released at a stop (lead, traffic)    the set speed kept from before ("기존속도 유지"); without one the current speed
  accelerator (press, release, held)          the current speed ("Cruise on (gas pressed)": carrot takes the lower of
                                              the current and its set speed, but raises its set speed to the current
                                              speed while disengaged, so it is the current speed)
  RES / + button                              the higher of the kept set speed and the current speed; without a kept
                                              set speed (the first RES after starting, after MAIN off) the current
                                              speed (janpoo 11/30 21:57 2B; before: initialize_v_cruise, at least the
                                              initial cruise speed 40 km/h, so the first RES at 20 km/h sped up to 40)
  SET / - button, MAIN start, anything else   the current speed (janpoo 11/30 20:25; before: the initial cruise speed,
                                              at least 40 km/h, so SET at 20 km/h sped up to 40)

"Moving" is the pedal resume start rule (engagement/pedal_resume.py): the cluster speed rounded to km/h above
AUTO_GAS_TOK_SPEED_KPH at the brake release. The kept set speed is the set speed of the step before the engagement
(VCruiseHelper keeps it while disengaged with cruise available; MAIN off clears it). The current speed is the cluster speed
like every set speed (cluster_speed.py), on the button grid, at least V_CRUISE_MIN. After an accelerator engagement the
held pedal still raises the set speed (bridges/cruise_accelerator_sync.py, janpoo 11/27 23:12).

The moments come from carState in card, one table for all starts: pedal resume engages up to 0.5 s after its moment
(AUTHORITY_WAIT_NS), the first start waits up to 1.5 s with the pedal held, and controlsd adds a few steps, so a moment
counts for MOMENT_WINDOW_STEPS (rlog 79c 2026-11-27: a stop brake release engaged 1.19 s later). A cruise button press or
release after it, or a new pedal moment, replaces it.
"""
from enum import Enum

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.kovapilot.engagement.pedal_resume import AUTO_GAS_TOK_SPEED_KPH
from openpilot.kovapilot.longitudinal.cluster_speed import cluster_speed
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_MAX, V_CRUISE_MIN, V_CRUISE_UNSET

ButtonType = car.CarState.ButtonEvent.Type
RESUME_BUTTONS = (ButtonType.accelCruise, ButtonType.resumeCruise)
CRUISE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise,
                  ButtonType.setCruise, ButtonType.resumeCruise, ButtonType.gapAdjustCruise)
MOMENT_WINDOW_STEPS = 160  # 1.6 s at card's 100 Hz


class Start(Enum):
  OTHER = "other"
  BRAKE_MOVING = "brakeMoving"
  BRAKE_STOPPED = "brakeStopped"
  ACCELERATOR = "accelerator"
  RESUME_BUTTON = "resumeButton"


def resume_set_speed(start: Start, current_kph: float, kept_kph: float | None) -> float:
  """The table above. Every engagement takes a speed from it, so InitialCruiseSpeedKph (initialize_v_cruise) no longer
  sets the speed of a car without PCM cruise."""
  if start == Start.BRAKE_MOVING:
    return current_kph
  if start == Start.BRAKE_STOPPED:
    return current_kph if kept_kph is None else kept_kph
  if start == Start.ACCELERATOR:
    return current_kph
  if start == Start.RESUME_BUTTON:
    return current_kph if kept_kph is None else max(current_kph, kept_kph)
  return current_kph


def current_set_kph(CS, is_metric: bool) -> float:
  speed_kph = cluster_speed(CS) * CV.MS_TO_KPH
  if is_metric:
    target_kph = float(round(speed_kph))
  else:
    target_kph = round(speed_kph * CV.KPH_TO_MPH) * IMPERIAL_INCREMENT
  return float(min(max(target_kph, V_CRUISE_MIN), V_CRUISE_MAX))


def moving(CS) -> bool:
  return int(cluster_speed(CS) * CV.MS_TO_KPH + 0.5) > AUTO_GAS_TOK_SPEED_KPH


class ResumeSetSpeed:
  def __init__(self):
    self.step = 0
    self.moment: Start = Start.OTHER
    self.moment_step = -MOMENT_WINDOW_STEPS - 1
    self.brake_prev = False
    self.gas_prev = False
    self.last_start: Start = Start.OTHER

  def update(self, CS) -> None:
    """Every card step, after the engagement check (so the engaging step sees the moments up to CS_prev)."""
    self.step += 1
    moment = None
    if self.brake_prev and not CS.brakePressed:
      moment = Start.BRAKE_MOVING if moving(CS) else Start.BRAKE_STOPPED
    if CS.gasPressed != self.gas_prev:
      moment = Start.ACCELERATOR
    if any(b.type in CRUISE_BUTTONS for b in CS.buttonEvents):
      moment = Start.OTHER
    if moment is not None:
      self.moment, self.moment_step = moment, self.step
    self.brake_prev, self.gas_prev = CS.brakePressed, CS.gasPressed

  def start(self, CS, *, accelerator_alone: bool) -> Start:
    """What engaged, on the engaging step (CS: the carState of the step selfdrived engaged on, like initialize_v_cruise).

    accelerator_alone: the accelerator is held and no cruise button joined the press (CruiseAcceleratorSyncBridge)."""
    if any(b.type in RESUME_BUTTONS for b in CS.buttonEvents):
      return Start.RESUME_BUTTON
    if any(b.type in CRUISE_BUTTONS for b in CS.buttonEvents):
      return Start.OTHER
    if CS.gasPressed:
      return Start.ACCELERATOR if accelerator_alone else Start.OTHER
    if self.step - self.moment_step <= MOMENT_WINDOW_STEPS:
      return self.moment
    return Start.OTHER

  def initialize(self, CS, cruise, *, kept_kph: float, accelerator_alone: bool, is_metric: bool) -> None:
    """Call right after VCruiseHelper.initialize_v_cruise on the engaging step. kept_kph: the set speed before it."""
    self.last_start = Start.OTHER
    if cruise.CP.pcmCruise:
      return
    kept = kept_kph if 0 < kept_kph < V_CRUISE_UNSET else None
    self.last_start = self.start(CS, accelerator_alone=accelerator_alone)
    target_kph = resume_set_speed(self.last_start, current_set_kph(CS, is_metric), kept)
    cruise.v_cruise_kph = cruise.v_cruise_cluster_kph = float(min(max(target_kph, V_CRUISE_MIN), V_CRUISE_MAX))
