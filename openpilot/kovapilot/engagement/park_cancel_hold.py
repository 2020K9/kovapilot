"""Cancel held 5 s in Park switches the dashcam mode (kova_cancel5sfix_1204, janpoo 2026-12-04 15:11, 15:41).

The driver holds CANCEL for HOLD_SECONDS while the car is stopped in Park and comma is not engaged (every car that reports
the cancel press, see below). selfdrived then saves the other value of DASHCAM_MODE_PARAM and requests the existing onroad cycle
(OnroadCycleRequested, about 1 s offroad); at the new start card makes the CarParams passive, so panda runs noOutput
and the car's own systems work as stock, with the existing "Dashcam mode" / "Dashcam Mode" alerts. The same hold turns
it off again. The saved value stays until then, across ignition cycles, reboots and updates (PERSISTENT, like
DriverMonitoringSessionDisabled). The openpilot switch (OpenpilotEnabledToggle) is separate: this never writes it,
and it never clears this.

A press counts only when the Park conditions have held for more than QUIET_SECONDS without a cancel press before it.
That keeps it apart from the parked three-cancel driver monitoring gesture (three presses within 3 s,
config/driver_monitoring.py): a counted press is alone in that gesture's window, the next press comes HOLD_SECONDS
later at the earliest. It also leaves out a press already held when the Park conditions start (shifting into Park
with the button held, or after the onroad cycle: card reports a held button as a new press at its start).

Tesla (kova_tesladashcamimpl_1211, janpoo 2026-12-11 12:14:17, 12:55:01 '1.A 2.A'): the same hold with the right scroll wheel
press. Only the Gen2 layout with vehicle CAN reports it, as the cancel button in Park at standstill (opendbc tesla carstate.py
gen2_park_cancel_events); other Teslas send no button events and stay as before.

Every car (kova_tesladashcamimpl_1211, janpoo 2026-12-11 14:33:09 'dashcam mode로 바뀌는 동작은 모든 차량에서 되야해.'): no brand
list. Every car whose opendbc carstate reports the cancel press in Park counts the same way (Hyundai/Kia/Genesis, GM, Honda,
Volkswagen and the Tesla above); a car that reports no cancel press stays at 0 until opendbc reports it.

KOVA: P에서 취소를 5초 누르면 대시캠 모드를 켜고(저장 + 다시 띄움 약 1초), 같은 동작으로 끔. 끌 때까지 시동·재부팅이
지나도 남음. 'openpilot 켜기' 설정과 따로. 운전자 감시 3번 누름과 안 섞이게, P 조건이 3초 넘게 이어지고 그동안 취소
누름이 없었을 때 새로 누른 것만 셈.
KOVA kova_tesladashcamimpl_1211: 테슬라도 같은 5초 — 오른쪽 휠 누름(Gen2·버스 1 차만 P 에서 취소 단추로 냄, 다른 테슬라는 단추 이벤트 0 그대로).
KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 모든 차량): 브랜드 가림 없음 — 차가 P 에서 cancel 누름을 알려 주는 차는 모두 됨,
안 알려 주는 차는 opendbc 가 알려 줄 때까지 0.
"""
import math
from collections import deque
from dataclasses import dataclass, field

DASHCAM_MODE_PARAM = "KovaDashcamMode"

HOLD_SECONDS = 5.0
# the window of the parked three-cancel gesture (DriverMonitoringConfig.cancel_window_seconds)
QUIET_SECONDS = 3.0
# an older carState ends the count (DriverMonitoringConfig.input_freshness_seconds)
INPUT_FRESHNESS_SECONDS = 0.25
# a cancel press this close to a cancel comma asked for is not the driver (DriverMonitoringConfig.cancel_echo_window_seconds)
CANCEL_ECHO_SECONDS = 0.15


@dataclass(frozen=True)
class ParkCancelHoldInputs:
  now: float  # monotonic time of this step (s)
  event_time: float  # logMonoTime of the carState of this step (s); the same value again means the same message
  can_valid: bool
  parked: bool  # stopped in Park (parked_setting.stopped_in_park) and comma not engaged
  cruise_engaged: bool  # carState.cruiseState.enabled
  brand: str  # CarParams.brand (selfdrived passes it; not a condition since kova_tesladashcamimpl_1211)
  buttons: tuple[tuple[str, bool], ...] = ()  # (type, pressed) of that carState's buttonEvents

  def allowed(self) -> bool:
    """Every condition of the count in one place: any of them missing starts it over."""
    # KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 '모든 차량'): no brand condition (was SUPPORTED_BRANDS): every car
    # that reports the cancel press in Park counts, one that reports none stays at 0 until opendbc reports it.
    # KOVA kova_tesladashcamimpl_1211: 브랜드 가림 없앰 — P 에서 cancel 누름을 알려 주는 차는 모두 됨, 안 알려 주면 0.
    return bool(self.parked and self.can_valid and not self.cruise_engaged and
                math.isfinite(self.now) and math.isfinite(self.event_time) and
                0 <= self.now - self.event_time < INPUT_FRESHNESS_SECONDS)


@dataclass
class ParkCancelHold:
  """True once when the same cancel press has been held HOLD_SECONDS under the Park conditions."""
  quiet_since: float | None = None  # the conditions have held since then without a cancel press
  press_time: float | None = None  # the counted press
  last_event_time: float | None = None
  cancel_requests: deque[float] = field(default_factory=lambda: deque(maxlen=64))

  def reset(self) -> None:
    self.quiet_since = None
    self.press_time = None

  def record_cancel_request(self, event_time: float) -> None:
    """carControl.cruiseControl.cancel: comma asked the car to cancel, its cancel frame may come back as a press."""
    if math.isfinite(event_time):
      self.cancel_requests.append(event_time)

  def _is_cancel_echo(self, event_time: float) -> bool:
    while self.cancel_requests and event_time - self.cancel_requests[0] > CANCEL_ECHO_SECONDS:
      self.cancel_requests.popleft()
    return any(abs(event_time - request_time) <= CANCEL_ECHO_SECONDS for request_time in self.cancel_requests)

  def update(self, inputs: ParkCancelHoldInputs) -> bool:
    t = inputs.event_time
    last = self.last_event_time
    new_message = last is None or t > last
    if math.isfinite(t):
      self.last_event_time = t
    if not inputs.allowed() or (last is not None and t < last):
      self.reset()
      return False

    if self.quiet_since is None:
      self.quiet_since = t
    if new_message:
      for button_type, pressed in inputs.buttons:
        if button_type != "cancel" or not pressed:
          # another button, or the release (also of a bounce, release then press): start over
          self.press_time = None
          continue
        quiet = t - self.quiet_since > QUIET_SECONDS
        self.quiet_since = t
        self.press_time = t if quiet and not self._is_cancel_echo(t) else None

    if self.press_time is not None and t - self.press_time >= HOLD_SECONDS:
      # once per press: held on, it does not count again until a new press
      self.press_time = None
      return True
    return False


def dashcam_mode_after_hold(dashcam_mode: bool, passive: bool) -> bool | None:
  """The DASHCAM_MODE_PARAM value to save after a completed hold, or None to change nothing.

  dashcam_mode is the saved value this vehicle session started with, passive the CarParams.passive card made with it.
  On turns it off, also when another reason keeps the dashcam mode (the openpilot switch off, a dashcam only car).
  Off while another reason already makes it a dashcam does nothing: saving it then would keep the dashcam mode once
  the openpilot switch is turned back on.
  KOVA: 켜져 있으면 끔(다른 까닭이 같이 있어도) / 꺼져 있고 다른 까닭으로 대시캠이면 아무것도 안 함 / 그 밖에는 켬.
  """
  if dashcam_mode:
    return False
  if passive:
    return None
  return True
