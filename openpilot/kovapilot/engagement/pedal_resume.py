"""Pedal resume (engagement.auto_cruise, automatic cruise, on Hyundai CAN FD with openpilot longitudinal).

The comma-side start conditions follow carrot's automatic cruise start (selfdrive/car/cruise.py
_update_cruise_state) for the driver's pedal moments: the brake release, the accelerator press
(janpoo 11/27 21:35) and the accelerator release (janpoo 11/28: also checked when the pedal is let go).
Panda safety (ALT_EXP_PEDAL_RESUME) allows controls only on those same moments, seen on the car bus.

The accelerator press and release use carrot's accelerator-release conditions without its
AutoGasCancelSpeed floor (janpoo 11/28: no 30 km/h minimum): a lead too close for the speed starts
only when stopped (accelerator_start_allowed; the first start of engagement/auto_engage.py uses the same, janpoo
11/30 09:01). A turn signal no longer keeps the accelerator press, its release or the first start from starting
(kova_blinkerresume_1204, janpoo 12/04 20:46 "깜빡이가 켜져있을 때 제한 되는 조건만 우선 빼면"; carrot and kovapilot before
did not start with it on), nor the brake release, moving or standing (kova_brakeblinker_1204, janpoo 12/04 22:32
"브레이크를 뗄 때도 깜빡이랑 상관없이 악셀과 동일하게 크루즈가 켜지는게 좋겠어", 22:40 A: standing too). With the turn
signal on at the start the automatic lane change judges that signal as if it had just come on
(kovapilot/lateral/auto_lane_change.py, 20:47).
carrot's tap start (press shorter than 0.4 s) is covered by the press and the release. The accelerator never starts
when it disengages (DisengageOnAccelerator).
Like carrot (selfdrive/car/cruise.py autoCruiseControl_cancel_timer), nothing starts by itself in the first
DRIVE_AUTO_START_WAIT_NS (20 s) in Drive (janpoo 12/07 19:13 A, kova_drive20s_1207: cruise came on too early in parking
lots): any gear other than Drive (P, R, N, unknown) fills the wait again, also right after ignition, so every shift R/N
to D waits 20 s again (DriveStartWait, kept by bridges/auto_engage_runtime.py for this and the first start). The end of
the wait is no start moment: the next pedal moment after it starts as before. The driver's SET, RES and MAIN are not
held back. The wait for comma to be ready after ignition (the end of "Getting Ready", CommaStartUp) stays: both must
have passed. Before (janpoo 11/30 09:01 "D 넣고 20초 지나기 전은 준비중 메시지가 끝날 때부터는 켜지는것으로")
only the comma ready wait applied. Drive is still needed.
KOVA: D 넣고 20초 동안은 페달로 안 켜짐(R·N·P 거치면 다시 20초), 버튼은 됨 — janpoo 12/07 19:13 A(11/30 09:01 결정 바꿈).
Starts that carrot makes without a driver pedal moment (forward collision distance, desired speed, traffic light) are not
made here. carrot's soft hold is (kova_hillhold_fix_1201, janpoo 12/01 decision 1 A): standing in Drive with the brake
held longer than SOFT_HOLD_BRAKE_NS, the brake release starts cruise standing still also without a close lead or with the
wheel between 20 and 70 degrees; kovapilot/longitudinal/standstill_hold.py then keeps the car standing until the
accelerator, or until the planner starts behind a lead that drives off.
"""

from dataclasses import dataclass

GAS_TOK_NS = 400_000_000              # carrot _gas_tok_timer: accelerator held longer than 0.4 s
AUTO_GAS_TOK_SPEED_KPH = 0            # carrot AutoGasTokSpeed default
GAS_WHILE_BRAKING_NS = 5_000_000_000  # carrot "Cruise off (gas pressed while braking)" timer, with the brake pedal pressed too
MAX_STEERING_ANGLE_DEG = 70.0         # carrot AUTO_CRUISE_MAX_STEERING_ANGLE
LOW_SPEED_STEERING_ANGLE_DEG = 20.0   # carrot brake release below AutoGasTokSpeed
LOW_SPEED_LEAD_DISTANCE_M = 20.0      # carrot "Cruise on (lead car)"
AUTHORITY_WAIT_NS = 500_000_000       # wait for panda controlsAllowed after the release
SOFT_HOLD_BRAKE_NS = 600_000_000      # carrot soft hold: stood in Drive with the brake held longer than 0.6 s
# carrot autoCruiseControl_cancel_timer = 20 * 100 frames (selfdrive/car/cruise.py, 2c380c9be): no automatic start in the
# first 20 s in Drive (janpoo 12/07 19:13 A, kova_drive20s_1207)
DRIVE_AUTO_START_WAIT_NS = 20_000_000_000


@dataclass(frozen=True)
class PedalResumeInputs:
  now_ns: int
  enabled: bool
  driving: bool
  cruise_available: bool
  brake_pressed: bool
  gas_pressed: bool
  v_ego: float
  v_ego_cluster: float
  a_ego: float
  steering_angle_deg: float
  blinker: bool
  hold: bool                      # brake hold (AVH) or parking brake
  cancel_pressed: bool
  set_resume_released: bool
  lead_distance: float            # 0 when no lead
  disengage_on_accelerator: bool
  authority: bool                 # panda controls allowed
  entry_ok: bool                  # no NO_ENTRY and the existing entry checks pass
  comma_ready: bool = True        # comma is ready after ignition (the runtime passes CommaStartUp.ready)
  drive_wait: bool = False        # in the first 20 s in Drive (the runtime passes DriveStartWait, janpoo 12/07 19:13 A)


class DriveStartWait:
  """carrot autoCruiseControl_cancel_timer (janpoo 12/07 19:13 A): full while the gear is not Drive (P, R, N, unknown;
  also from the start), counting down only in Drive. update() returns True while the automatic starts wait.
  KOVA: D가 아니면 20초를 가득 채우고 D에서만 줌(carrot 꼴), 남아 있는 동안 자동으로 안 켬."""

  def __init__(self):
    self.drive_since: int | None = None

  def update(self, *, in_drive: bool, now_ns: int) -> bool:
    if not in_drive:
      self.drive_since = None
      return True
    if self.drive_since is None:
      self.drive_since = now_ns
    return now_ns - self.drive_since < DRIVE_AUTO_START_WAIT_NS


def steering_blocks(steering_angle_deg: float) -> bool:
  """carrot AUTO_CRUISE_MAX_STEERING_ANGLE: no automatic start with the wheel turned this far (both starts)."""
  return abs(steering_angle_deg) >= MAX_STEERING_ANGLE_DEG


def accelerator_start_allowed(*, v_ego: float, v_ego_cluster: float, lead_distance: float, blinker: bool) -> bool:
  """carrot's accelerator start conditions, at the accelerator moment (pedal resume and the first start).

  A lead too close for the speed (closer than 0.8 s) starts only below 1 m/s. lead_distance 0: no lead.
  blinker is not a condition any more (kova_blinkerresume_1204, janpoo 12/04 20:46; before, with a blinker it did not
  start, after the close lead check as in carrot); the callers still pass it."""
  if 0 < lead_distance < v_ego * 0.8:
    return v_ego < 1.0
  return int(v_ego_cluster * 3.6 + 0.5) >= AUTO_GAS_TOK_SPEED_KPH


class PedalResume:
  def __init__(self):
    self.cancel_state = False
    self.blocked_until = 0
    self.brake_prev = False
    self.gas_prev = False
    self.gas_since: int | None = None
    self.pending_until: int | None = None
    self.brake_stand_since: int | None = None  # brake held standing in Drive since (soft hold)

  def update(self, i: PedalResumeInputs) -> bool:
    if i.cancel_pressed:
      self.cancel_state = True
    if i.set_resume_released:
      self.cancel_state = False

    brake_released = self.brake_prev and not i.brake_pressed
    standing = int(i.v_ego_cluster * 3.6 + 0.5) == 0
    soft_hold = (brake_released and self.brake_stand_since is not None and
                 i.now_ns - self.brake_stand_since > SOFT_HOLD_BRAKE_NS)
    # carrot counts the soft hold only once its 20 s Drive wait is over (soft_hold_available, cancel timer 0)
    if i.brake_pressed and i.driving and standing and not i.drive_wait:
      if self.brake_stand_since is None:
        self.brake_stand_since = i.now_ns
    else:
      self.brake_stand_since = None
    gas_pressed = i.gas_pressed and not self.gas_prev
    gas_released = self.gas_prev and not i.gas_pressed
    if i.gas_pressed:
      if not self.gas_prev:
        self.gas_since = i.now_ns
      elif i.now_ns - self.gas_since > GAS_TOK_NS and i.a_ego < -0.5 and i.brake_pressed:
        # both pedals: the brake pressed while the accelerator is held (kova_drive2_1201). The deceleration alone also
        # comes with a light accelerator (000007c3 16:38:31-16:38:32.8 at 14-20 km/h, no brake): that blocked the next
        # accelerator press at 16:38:35.58 with every start condition met, while panda allowed controls at 16:38:35.57.
        # KOVA: 브레이크 없이 악셀만 살짝 밟아 느려진 것은 막지 않음(7c3 16:38:35.58 조건 다 맞는데 안 켜짐).
        self.blocked_until = i.now_ns + GAS_WHILE_BRAKING_NS
    self.brake_prev, self.gas_prev = i.brake_pressed, i.gas_pressed

    if i.enabled or i.brake_pressed or i.cancel_pressed or self._blocked(i):
      self.pending_until = None
      return False

    accelerator = gas_pressed or gas_released
    if (brake_released or accelerator) and self._starts(i, brake_released, accelerator, soft_hold):
      self.pending_until = i.now_ns + AUTHORITY_WAIT_NS
    if self.pending_until is None:
      return False
    if i.now_ns > self.pending_until:
      self.pending_until = None
      return False
    if not (i.authority and i.entry_ok):
      return False
    self.pending_until = None
    return True

  def _blocked(self, i: PedalResumeInputs) -> bool:
    return (not i.driving or i.drive_wait or not i.comma_ready or not i.cruise_available or self.cancel_state or i.hold or
            steering_blocks(i.steering_angle_deg) or i.now_ns < self.blocked_until)

  @staticmethod
  def _starts(i: PedalResumeInputs, brake_released: bool, accelerator: bool, soft_hold: bool = False) -> bool:
    v_kph = int(i.v_ego_cluster * 3.6 + 0.5)
    if accelerator:
      # the accelerator press or release, at any speed (no AutoGasCancelSpeed floor, janpoo 11/28), also with a turn
      # signal on (kova_blinkerresume_1204); the brake release below too (kova_brakeblinker_1204)
      # KOVA: 깜빡이를 켜도 악셀 밟기·떼기로 켜짐(브레이크 뗌도 같음).
      if i.disengage_on_accelerator:
        return False
      return accelerator_start_allowed(v_ego=i.v_ego, v_ego_cluster=i.v_ego_cluster, lead_distance=i.lead_distance,
                                       blinker=i.blinker)
    if brake_released:
      # also with a turn signal on, moving and standing (kova_brakeblinker_1204, janpoo 12/04 22:32 / 22:40 A; before
      # it did not start with the turn signal on, as in carrot)
      # KOVA: 깜빡이를 켜도 브레이크 뗌으로 켜짐(달릴 때·서 있을 때 모두, 나머지 조건은 그대로).
      if v_kph > AUTO_GAS_TOK_SPEED_KPH:
        return True
      if soft_hold:
        # soft hold: standing with the brake held longer than 0.6 s (the wheel limit stays in _blocked)
        return True
      return abs(i.steering_angle_deg) < LOW_SPEED_STEERING_ANGLE_DEG and 0 < i.lead_distance < LOW_SPEED_LEAD_DISTANCE_M
    return False

  def waiting(self) -> bool:
    return not self.cancel_state
