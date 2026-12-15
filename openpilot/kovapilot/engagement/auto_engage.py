"""One automatic start per departure, at the driver accelerator.

The start is requested at the moment the accelerator is pressed (janpoo 11/27 22:28): panda
(ALT_EXP_PEDAL_RESUME) allows controls on that press, and its heartbeat check ends the authority again
within about 3 s when openpilot does not engage. Engaging with the pedal still held starts in the normal
accelerator override, so openpilot takes over the speed after the release.

When the system is not ready yet at the press (start-up after ignition: 7b4 11/30, model and plan ready only
about 14 s after ignition), the start is made the moment the system becomes ready while the pedal is still held,
without waiting for the release (janpoo 11/30 07:52, decision 1); panda keeps allowing controls while the
accelerator is held. The accelerator release is a start moment too, like pedal resume (janpoo 11/30 07:52,
decision 2), so a press that missed its start (not ready, entry blocked in its window) starts at the release.
The first 20 s in Drive of pedal resume apply to this first start too (janpoo 12/07 19:13 A, kova_drive20s_1207, like
carrot's autoCruiseControl_cancel_timer: drive_wait from pedal_resume.DriveStartWait): a press, a press held when the
system becomes ready, or a release in that time does not start, and a press made in it does not start at the end of the
wait while still held; the next release or press after it starts. It does not use the start up (used). Before (janpoo
11/30 09:01) the 20 s did not apply to the first start.
KOVA: D 넣고 20초 안 페달은 첨 출발도 안 켬(잠기지도 않음), 20초 뒤 다음 뗌·누름에 켬.

The first start uses pedal resume's conditions (janpoo 11/30 09:01 "앞차, 깜빡이, 핸들조건은 첫 출발에도 적용하자"):
at the start moment (press, ready while held, release) a lead too close for the speed starts only when stopped
(pedal_resume.accelerator_start_allowed; a turn signal no longer blocks it since kova_blinkerresume_1204, janpoo 12/04
20:46); a wheel turned 70 degrees or more blocks it at every step (pedal_resume.steering_blocks). The brake-release
20 degree and 20 m lead rule is for pedal resume's brake release only.

From ignition on the start waits (gray cruise display) and is made on the first press in Drive, also when
pulling away from a stop (janpoo 11/27 23:12). Park must have been seen in this session; reversing or Neutral
before Drive keeps it waiting. Braking before or while stopped in Drive is normal driving and does not lock it;
the driver turning cruise off on purpose does (the runtime reports it as hard_stop).

Every new departure arms the start again (11/29 drive: of 5 shifts into Drive only the first after ignition
started, the others waited 20.5 to 21.9 s for pedal resume): the car standing still in P, R or N, with Park seen in
this session, ends the previous departure, also when it engaged or its engagement ended. The driver turning
cruise off on purpose (or a restarted process) stays locked until the car stands still in Park.

Driver monitoring is not an input (janpoo 11/28 00:23); the driver steering does not block the start, a large wheel
angle does (above). The system conditions must hold for 1 s before the start in any gear, so a press right after the
20 s in Drive starts.
"""

from dataclasses import dataclass


READY_NS = 1_000_000_000              # the system conditions are stable this long before the start
# After the press (or the system becoming ready while the pedal is held), the start waits this long while the
# pedal stays pressed for panda controlsAllowed and the moment conditions (brake released, no entry block, the plan
# no longer stopping once the car rolls). It stays below the panda heartbeat check (about 3 s), which ends the
# authority of a press that did not engage.
LAUNCH_WINDOW_NS = 1_500_000_000
# After the release, the start waits this long for panda controlsAllowed (panda allows it at the release) and the
# moment conditions, like pedal resume (AUTHORITY_WAIT_NS)
RELEASE_WINDOW_NS = 500_000_000


@dataclass(frozen=True)
class AutoEngageInputs:
  now_ns: int
  parked: bool = False                # standing still in Park
  stopped_off_drive: bool = False     # standing still in Park, Reverse or Neutral
  driving: bool = False
  ready: bool = False                 # system conditions, stable for READY_NS before the start (any gear)
  entry_ok: bool = False              # moment conditions (pedals, buttons, entry events, plan) at the start
  authority: bool = False             # panda controls allowed
  gas_pressed: bool = False
  manual_engage: bool = False
  hard_stop: bool = False
  enabled: bool = False
  accelerator_start_ok: bool = True   # pedal_resume.accelerator_start_allowed (lead, not the turn signal) at this moment
  steering_ok: bool = True            # not pedal_resume.steering_blocks (wheel angle) at this moment
  drive_wait: bool = False            # in the first 20 s in Drive (pedal_resume.DriveStartWait, janpoo 12/07 19:13 A)


class AutoEngage:
  def __init__(self, *, seen_session: bool):
    self.locked = seen_session
    self.driver_locked = seen_session  # cleared only standing still in Park
    self.park_observed = False
    self.driver_departed = False
    self.ready_since: int | None = None
    self.pending_until: int | None = None
    self.pending_release = False       # the pending start came from the accelerator release
    self.used = False
    self.was_enabled = False
    self.gas_pressed_prev = True
    # a start was already tried in this accelerator hold (a pedal held from the start of the session counts as tried)
    self.hold_tried = True

  def request(self, inputs: AutoEngageInputs) -> bool:
    if inputs.hard_stop:
      self.driver_locked = True
    if inputs.hard_stop or (self.was_enabled and not inputs.enabled):
      self.locked = True
    # a new departure: standing still out of Drive (Park seen before) arms the start again
    if inputs.stopped_off_drive and not inputs.enabled and (self.park_observed or inputs.parked):
      if inputs.parked:
        self.driver_locked = False
      self.locked = self.driver_locked
      self.used = False
    self.was_enabled = inputs.enabled
    if inputs.enabled or inputs.manual_engage:
      self.used = True
    gas_press = inputs.gas_pressed and not self.gas_pressed_prev
    gas_release = self.gas_pressed_prev and not inputs.gas_pressed
    self.gas_pressed_prev = inputs.gas_pressed
    if gas_press:
      self.hold_tried = False
    if self.locked or self.used:
      self.pending_until = None
      return False

    # Park seen in this session arms the start; Reverse or Neutral before Drive keep it armed
    if inputs.parked:
      self.park_observed = True
      self.driver_departed = False
    elif not inputs.driving:
      self.driver_departed = False
    elif self.park_observed and gas_press:
      self.driver_departed = True

    if inputs.drive_wait:
      # the first 20 s in Drive (janpoo 12/07 19:13 A): a pedal held now is spent, also before the system is ready (no
      # start at the end of the wait or when the system becomes ready while it stays held; its release starts)
      self.hold_tried = True

    # the system conditions count in any gear: shifting P, R, N, D does not restart the 1 s
    if not inputs.ready:
      self.ready_since = None
      self.pending_until = None
      return False
    if self.ready_since is None:
      self.ready_since = inputs.now_ns
    if inputs.drive_wait:
      self.pending_until = None
      return False
    if not inputs.driving or not self.park_observed:
      self.pending_until = None
      return False
    stable = inputs.now_ns - self.ready_since >= READY_NS
    # pedal resume's conditions at the start moment (janpoo 11/30 09:01)
    moment_ok = inputs.accelerator_start_ok and inputs.steering_ok
    if gas_release:
      # the press window ends at the release; the release itself is a start moment (decision 2)
      self.pending_until = inputs.now_ns + RELEASE_WINDOW_NS if stable and moment_ok else None
      self.pending_release = True
    if inputs.gas_pressed and stable and not self.hold_tried:
      # the press itself, or the system becoming ready while the pedal is held (decision 1): once per hold
      self.hold_tried = True
      self.pending_until = inputs.now_ns + LAUNCH_WINDOW_NS if moment_ok else None
      self.pending_release = False
    if self.pending_until is None:
      return False
    if inputs.now_ns > self.pending_until or (inputs.gas_pressed == self.pending_release):
      self.pending_until = None
      return False
    if not (inputs.authority and inputs.entry_ok and inputs.steering_ok):
      return False
    self.pending_until = None
    self.used = True
    return True

  def statuses(self, *, enabled: bool, lateral_active: bool, longitudinal_active: bool) -> tuple[str, str]:
    if enabled:
      return ("active" if lateral_active else "paused", "active" if longitudinal_active else "paused")
    if self.locked or self.used:
      return "manualRequired", "manualRequired"
    return "waiting", "waiting"
