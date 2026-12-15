"""Standstill hold (kova_hillhold_fix_1201): comma keeps the standing car from rolling back on a slope.

janpoo 12/01 08:26: "밀림은 크루즈 상태, 종방향 제어 상태에 상관없이 경사에서는 안전을 위해 밀림 방지가 되었으면해";
08:31: the maker's standard, the safe side; 08:35: the car itself sets the parking brake (door open etc.), also on flat
ground. Hyundai CAN-FD angle steering with openpilot longitudinal only (hold_available): opendbc sends the hold frame
(SCC_CONTROL StopReq with a deceleration, opendbc/car/hyundai/standstill_hold.py) while CarControl.kovaStandstillHold is
set, and panda accepts it without controls only while the car stands or rolls slower than 1.0 m/s.

One state, the same for every cruise state (engaged, standby, off with the MAIN off): idle or holding.
Holding starts (all of them):
- Drive, an uphill of HOLD_MIN_PITCH_DEG or more (comma's calibrated pitch), neither pedal, no stock AUTO HOLD holding, no
  parking brake,
- the car stands, rolls back, or is stopping (slower than HOLD_START_SPEED and slowing down): before it rolls back,
- with openpilot longitudinal active, only while longcontrol stops (or the car rolls back): driving is the planner's.
Soft hold (decision 1 A, also on flat ground): openpilot engaged standing within SOFT_ENGAGE_WINDOW_NS after the brake was
released (pedal_resume's soft hold start, standing with the brake longer than 0.6 s) holds until the accelerator, or until
the planner starts behind a lead (a car ahead that drives off); without a lead it stays until the accelerator.
Holding ends:
- at once to the driver or the car: the brake, a gear other than Drive (P, R, N), the stock AUTO HOLD holding (decision 2 A:
  AUTO HOLD first), the parking brake (the car sets it, e.g. with a door open: comma does not let go first for a door or a
  long stop, the car decides),
- the accelerator held GAS_RELEASE_NS (the drive force builds while the brake still holds; flat soft hold: at once), or
  sooner (kova_holdrel_1202, janpoo 12/02 14:40 decision 1 B): the pedal as deep as the slope needs (gas_depth_needed:
  5 % up to 3 degrees, 10 % up to 6, 20 % above) for GAS_DEPTH_NS. A lighter press keeps the full GAS_RELEASE_NS.
- openpilot longitudinal starting (longcontrol out of stopping with an acceleration above 0) for GO_CONFIRM_NS: opendbc
  then keeps StopReq until the sent acceleration holds the slope (decision 3 B).
Holding again on the accelerator (kova_holdrel_1202 decision 2 A): after an uphill accelerator release with the car not
rolling back, while it has not driven off yet (HOLD_START_SPEED), rolling back faster than REGRAB_BACK_SPEED (and slower
than REGRAB_MAX_SPEED, within panda's hold limit) holds once more although the accelerator is still pressed; that launch
then lets go with the full GAS_RELEASE_NS (no pedal depth shortcut) and never holds again on the accelerator (once per
launch, no judder). While the held car still rolls back the pedal depth does not let go early. Releasing the accelerator
ends the launch (the normal hold start above applies again).
The cut-in car (kova_lead2_1202, janpoo 12/02 16:55 decision 2 B): radarState leadTwo present, nearer than leadOne or
without leadOne, within my lane (|yRel| <= CUT_IN_MAX_Y), from a fresh valid radarState (cut_in_speed). B-1: while it
stands (slower than CUT_IN_GO_SPEED, lead_restart's departure speed) the planner's start does not let go, also when the
far first lead drives off; once seen standing during a hold, losing it (leadTwo gone, radarState unusable) alone does not
let go: it has to be seen driving off. B-2: the soft hold without a first lead lets go on the planner's start like with
the first lead while the cut-in car is seen driving off. A car in the next lane is not a cut-in car. The accelerator,
the brake and the rest above are the same.
openpilot cruise is never engaged by the hold itself (cruise rule 7), and a cancelled cruise stays cancelled (rule 4).
"""
import math
from dataclasses import dataclass

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.car.kova_flags import kova_flags  # KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸에

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.longitudinal.lead_restart import MIN_DEPARTURE_MPS

HOLD_MIN_PITCH_DEG = 1.5               # janpoo 12/01 08:31 (the approved plan: uphill 1.5 degrees and up)
HOLD_START_SPEED = 0.5                 # m/s: stopping, slower than this and slowing down
HOLD_START_DECEL = -0.05               # m/s^2: aEgo below this is slowing down
GAS_RELEASE_NS = 1_000_000_000         # accelerator held this long before the hold lets go (see the report: no torque signal)
GAS_DEPTH_PITCH_DEG = (3.0, 6.0)       # kova_holdrel_1202 decision 1 B: gentle 1.5~3, middle 3~6, steep 6 degrees and up
GAS_DEPTH = (0.05, 0.10, 0.20)         # pedal depth (carState.gas 0..1) that lets go sooner on those slopes
GAS_DEPTH_NS = 100_000_000             # the pedal that deep this long lets go
REGRAB_BACK_SPEED = 0.05               # m/s backwards after the accelerator release: hold once more (decision 2 A)
REGRAB_MAX_SPEED = 0.8                 # m/s: only below panda's HYUNDAI_CANFD_HOLD_MAX_SPEED (1.0) with a margin
GO_CONFIRM_NS = 200_000_000            # longcontrol starting this long before the hold lets go (sunnypilot's 0.2 s)
SOFT_ENGAGE_WINDOW_NS = 1_000_000_000  # an engagement standing this soon after the brake release is a soft hold
CUT_IN_MAX_Y = 1.5                     # m: kova_lead2_1202 decision 2 B, the cut-in car is within my lane
CUT_IN_GO_SPEED = MIN_DEPARTURE_MPS    # m/s: the cut-in car this fast drives off (slower: it still stands)


def hold_available(CP) -> bool:
  return (CP.brand == "hyundai" and bool(CP.flags & HyundaiFlags.CANFD) and bool(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
          and CP.openpilotLongitudinalControl)


def pitch_deg(orientation_ned) -> float:
  """CarControl.orientationNED [roll, pitch, yaw] pitch in degrees (above 0 = nose up), nan without calibration."""
  if len(orientation_ned) != 3 or not math.isfinite(orientation_ned[1]):
    return math.nan
  return math.degrees(orientation_ned[1])


def gas_depth_needed(pitch: float) -> float:
  """The pedal depth that lets the uphill hold go after GAS_DEPTH_NS (decision 1 B, the plan's slope bands)."""
  if pitch < GAS_DEPTH_PITCH_DEG[0]:
    return GAS_DEPTH[0]
  if pitch < GAS_DEPTH_PITCH_DEG[1]:
    return GAS_DEPTH[1]
  return GAS_DEPTH[2]


@dataclass(frozen=True)
class StandstillHoldInputs:
  now_ns: int
  drive: bool
  pitch_deg: float          # nan when unknown
  v_ego: float
  a_ego: float
  standstill: bool
  rolling_backward: bool    # carState.kovaRollingBackward
  brake_pressed: bool
  gas_pressed: bool
  oem_hold: bool            # carState.brakeHoldActive (stock AUTO HOLD holding)
  parking_brake: bool
  enabled: bool             # openpilot engaged (selfdriveState.enabled)
  long_active: bool         # CarControl.longActive
  stopping: bool            # longcontrol in its stopping state
  accel: float              # actuators.accel
  has_lead: bool            # longitudinalPlan.hasLead
  gas: float = 0.0          # carState.kovaGasDepth 0..1 (0 when the car does not report it: the full GAS_RELEASE_NS)
  cut_in_v: float | None = None  # the cut-in car's speed (cut_in_speed), None without one this frame


def cut_in_speed(sm, now_ns: int) -> float | None:
  """kova_lead2_1202 decision 2 B: the speed (m/s) of the cut-in car, radarState leadTwo present, nearer than leadOne
  or without leadOne and within my lane (|yRel| <= CUT_IN_MAX_Y), from a valid, alive radarState at most 0.5 s old
  (this drive's); None without one."""
  if not fresh_message(sm, now_ns, "radarState"):
    return None
  one, two = sm["radarState"].leadOne, sm["radarState"].leadTwo
  if not two.present or not all(math.isfinite(x) for x in (two.dRel, two.yRel, two.vLead)) or abs(two.yRel) > CUT_IN_MAX_Y:
    return None
  if one.present and not two.dRel < one.dRel:
    return None
  return float(two.vLead)


def hold_inputs(now_ns: int, CS, CC, stopping: bool, has_lead: bool, cut_in_v: float | None = None) -> StandstillHoldInputs:
  """controlsd: the inputs from this frame's carState and the carControl it publishes (orientationNED already set)."""
  return StandstillHoldInputs(
    now_ns=now_ns, drive=str(CS.gearShifter) == "drive", pitch_deg=pitch_deg(list(CC.orientationNED)), v_ego=CS.vEgo,
    a_ego=CS.aEgo, standstill=CS.standstill, rolling_backward=CS.kovaRollingBackward, brake_pressed=CS.brakePressed,
    gas_pressed=CS.gasPressed, oem_hold=CS.brakeHoldActive, parking_brake=CS.parkingBrake, enabled=CC.enabled,
    long_active=CC.longActive, stopping=stopping, accel=CC.actuators.accel, has_lead=has_lead, gas=CS.kovaGasDepth,
    cut_in_v=cut_in_v,
  )


class StandstillHold:
  def __init__(self):
    self.holding = False
    self.soft = False
    self.gas_since: int | None = None
    self.deep_since: int | None = None
    self.go_since: int | None = None
    self.brake_release_ns: int | None = None
    self.brake_prev = False
    self.enabled_prev = False
    self.regrab_armed = False   # an uphill accelerator release, the car not driven off yet: rolling back holds once more
    self.regrabbed = False      # this launch (one accelerator press) already held once more
    self.cut_in_waiting = False  # decision 2 B-1: a standing cut-in car seen during this hold, not seen driving off yet

  def _reset(self) -> None:
    self.holding = False
    self.soft = False
    self.gas_since = None
    self.deep_since = None
    self.go_since = None
    self.regrab_armed = False
    self.regrabbed = False
    self.cut_in_waiting = False

  def update(self, i: StandstillHoldInputs) -> bool:
    if self.brake_prev and not i.brake_pressed:
      self.brake_release_ns = i.now_ns
    engaged_now = i.enabled and not self.enabled_prev
    self.brake_prev, self.enabled_prev = i.brake_pressed, i.enabled
    if (engaged_now and i.standstill and not i.gas_pressed and self.brake_release_ns is not None and
        i.now_ns - self.brake_release_ns <= SOFT_ENGAGE_WINDOW_NS):
      self.soft = True

    if not i.drive or i.brake_pressed or i.oem_hold or i.parking_brake:
      self._reset()
      return False
    if self.soft and not i.enabled:
      self.soft = False

    uphill = math.isfinite(i.pitch_deg) and i.pitch_deg >= HOLD_MIN_PITCH_DEG
    self.gas_since = (self.gas_since if self.gas_since is not None else i.now_ns) if i.gas_pressed else None
    rolling_back = i.rolling_backward and i.v_ego > REGRAB_BACK_SPEED
    # still rolling back while held (the brake not built up yet): no early release, it would only hold again (judder)
    deep = uphill and i.gas_pressed and not rolling_back and i.gas >= gas_depth_needed(i.pitch_deg) - 1e-6
    self.deep_since = (self.deep_since if self.deep_since is not None else i.now_ns) if deep else None
    go = i.long_active and not i.stopping and i.accel > 0.0
    self.go_since = (self.go_since if self.go_since is not None else i.now_ns) if go else None
    # decision 2 B: only this hold's cut-in car counts (seen before the hold it is forgotten); lost: still waiting
    if not self.holding:
      self.cut_in_waiting = False
    if i.cut_in_v is not None:
      self.cut_in_waiting = i.cut_in_v < CUT_IN_GO_SPEED
    lead_drives_off = i.has_lead or i.cut_in_v is not None   # B-2: the cut-in car seen driving off like the first lead

    if self.holding:
      if self.gas_since is not None and (not uphill or i.now_ns - self.gas_since >= GAS_RELEASE_NS or
                                         (not self.regrabbed and self.deep_since is not None and
                                          i.now_ns - self.deep_since >= GAS_DEPTH_NS)):
        regrabbed = self.regrabbed
        self._reset()
        self.regrabbed = regrabbed
        self.regrab_armed = uphill and not regrabbed and not rolling_back
      elif (self.go_since is not None and i.now_ns - self.go_since >= GO_CONFIRM_NS and not self.cut_in_waiting and
            (not self.soft or lead_drives_off)):
        self._reset()
      elif not uphill and not self.soft:
        self._reset()
      return self.holding

    if i.gas_pressed:
      if self.regrab_armed and uphill and rolling_back and i.v_ego < REGRAB_MAX_SPEED:
        # decision 2 A: let go too early, the car rolls back with the accelerator pressed: hold once more, then 1 s
        self.holding = True
        self.regrab_armed = False
        self.regrabbed = True
        self.gas_since = i.now_ns
        self.deep_since = None
      elif self.regrab_armed and not i.rolling_backward and i.v_ego >= HOLD_START_SPEED:
        self.regrab_armed = False   # driven off
      return self.holding
    self.regrab_armed = False       # the accelerator released: this launch is over
    self.regrabbed = False
    if self.soft and i.enabled and i.standstill:
      self.holding = True
    elif uphill:
      stopping_now = i.standstill or i.rolling_backward or (i.v_ego < HOLD_START_SPEED and i.a_ego < HOLD_START_DECEL)
      self.holding = stopping_now and (not i.long_active or i.stopping or i.rolling_backward)
    return self.holding
