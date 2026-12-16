"""KOVA automatic turn signal (steering.auto_blinker): 0 off, 1 navigation turns and ramps, 2 that and lane changes.

1 (navigation turns and ramps): when the carrot-compatible navigation app (WebSocket v2, kovaNavigation from navcamd)
guides a turn or a ramp (TMAP turn codes as carrot carrot_serv._update_tbt; janpoo 2026-12-03 16:41, the same number of
codes on each side), the turn signal on that side comes on before the guide point:
- turns (TURN_CODES) about TURN_START_S before it: within the car speed (carState.vEgo) x TURN_START_S, but at least
  TURN_START_MIN_M and at most TURN_START_DISTANCE_M (60 km/h 100 m, 40 km/h 78 m, 20 km/h 39 m, 10 km/h and stopped 30 m);
- ramps (RAMP_CODES, entrances and exits) within TURN_START_DISTANCE_M (janpoo 2026-11-30 10:27: 100 m).
Forks a car often passes straight (Y forks, 'direction', beside an underpass or overpass), U-turns, rotaries, tollgates and
merges do not light it. Once on, it stays on when the car slows down. It goes off once the car turned that way and the
wheel came back within TURN_DONE_ANGLE_DEG while moving (faster than MOVING_MS), turned being the wheel
TURN_STEERED_ANGLE_DEG that way while the car's heading (carControl.orientationNED) had turned TURN_HEADING_DEG that way
since it came on (carrot blink_turn_journey: a bend before the point does not end it), or TURNED_PAST_DISTANCE_M past the
point (wheel distance since the last guide report), or after TURN_MAX_S. It comes on also in the outermost lane (janpoo
10:57): the outermost-lane block (kovapilot/lateral/auto_lane_change.py) stops only an automatic lane change, never this
turn signal, and this turn signal never starts a lane change (driver_blinkers below).
2 (and lane changes): also while openpilot moves into the next lane (DesireHelper laneChangeStarting), off when that ends;
a lane change that did not start (outermost lane, blind spot, ...) gets no turn signal (carrot desire_helper: never in
preLaneChange).

Both only in Drive with openpilot steering (carControl.latActive), with the driver's stalk at rest and known
(carState.blinkerStalkFresh): touching the stalk, the other side's turn signal, a cruise cancel (the cancel button or
openpilot disengaging) or lost navigation stops it at once, and the same guide point does not light it again (the driver's
hand on the wheel does not: before a turn it is common, janpoo 2026-11-30 10:57 stop list). Only a lane change's turn signal
goes on through openpilot disengaging by the cruise MAIN off: that lane change is finished (auto_lane_change.py), so its turn
signal stays on until it ends (janpoo 2026-12-01 12:52). A turn signal does not start
while a lane change is pending or running (it would end the driver's lane change).
Stopped at a light (janpoo 2026-12-03 16:41) the turn signal of a guide point stays on, and a turn whose point comes
within reach while stopped comes on: carControl.latActive drops at a stop (controlsd standstill, Hyundai at or below
0.3 m/s), which does not count while steering is requested (cruise engaged or always-on lateral, the selfdriveState values
of controlsd steering_requested) and the car reports no steering fault (carState.steerFaultTemporary / Permanent). Anything
else above still stops it at once. The lane change turn signal (2) still needs carControl.latActive.

The car lights it from CarControl.kovaLeftTurnSignal / kovaRightTurnSignal on Hyundai CAN-FD camera-SCC cars with the
parking ECU's SPAS frames (CarParams.kovaFlags SPAS_BLINKER, opendbc car/hyundai/spas_blinker.py) once card set the panda flag
for the session (kovapilot/vehicle/auto_blinker.py); on other cars the setting is unavailable (gateway condition
blinkerOutput) and nothing is requested. A session started without the flag (the setting was off at the start) requests
nothing either, the navigation and the lane change turn signal alike (kova_settingsapply_1203, janpoo 2026-12-03 21:50):
panda would pass no SPAS frame, the lamp would stay off while the request masked the driver's lamp on that side.

The lamp openpilot lights is not the driver's turn signal: DesireHelper and AutoLaneChange see driver_blinkers(), the lamp
without the side openpilot lights (and MASK_TAIL_S after, while the lamp still flashes), unless the driver touched the
stalk on that side, which hands the lamp back to the driver.

The one-touch hold (kova_lcfix_1206, steering.lane_change_one_touch_hold, AutoLaneChange.one_touch_hold read through
hold_source, which modeld sets): with 2, while an
automatic lane change waits (preLaneChange) after a one-touch towards it, that side is lit too (the 'hold', allowed as the
lane change turn signal is and not with the other side's lamp on) and the lamp stays the driver's for DesireHelper and
AutoLaneChange (the wait goes on). Once the hold ends without a lane change its dying lamp is openpilot's (MASK_TAIL_S, as
after a lane change); within ONE_TOUCH_LAMP_S of the hold's start the stock one-touch may still flash, and that lamp is the
driver's again, as without the hold (replay 000007db 16:36:39: a one-frame crossing sign ended a hold at 4.95 s and the
masked stock lamp ended a wait the code before went on with to a lane change at 5.7 s).

The cancel press (kova_blinkcancel_1209, janpoo 2026-12-09 19:52 and 23:24 decisions 1 A, 2 A, 3 A): while openpilot
lights a turn signal or within its tail (mask_side) driver_blinkers() also says which side (comma_lamp of the view, the
lamps as before), and AutoLaneChange takes the driver's stalk then as a cancel press (auto_lane_change.py: the wait of that
turn signal is cancelled and no automatic lane change or one-touch hold starts until the lamps are off; the other way during
a lane change before crossing cancels it). The turn signal itself stops for the stalk as before.
KOVA: 콤마 깜빡이를 켠 동안·꼬리에 운전자 눈의 carState 에 그 쪽을 실어 줌(취소 누름은 auto_lane_change.py 가 판단).
"""
import math
from dataclasses import dataclass

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.car.kova_flags import kova_flags  # KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸에
from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.navigation.guidance import guidance_reported

AUTO_BLINKER_KEY = "steering.auto_blinker"
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3: the driver's turn signal openpilot keeps ('hold' and its 'lane') is
# lit as leftHold / rightHold on a session whose panda flag CANFD_ADRV_BLINK_HOLD card set (the car holds it by the camera
# ADRV_0x1ea byte 3 bits 5-6, opendbc spas_blinker.py), 'turn' stays SPAS. No switch any more (the labs switch
# steering.driver_blinker_adrv_hold of kova_adrvhold2_1209 is retired): card sets the flag where the car takes it
# (vehicle/auto_blinker.py adrv_blinker_hold_supported: the start fingerprint showed the camera 0x1EA) with the automatic turn
# signal running 2; elsewhere 'hold' and 'lane' do not run (the one-touch hold unsupported, the automatic turn signal runs 1).
# KOVA kova_adrvonly2_1210: 0x1EA 유지 세션(판다 비트 4096)이면 'hold'·'lane' 은 유지 값, 'turn' 은 SPAS — 실험실 스위치 은퇴.
ADRV_HOLD_FLAG = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value
MODE_OFF, MODE_TURN, MODE_LANE = 0, 1, 2
MODE_DEFAULT = MODE_OFF
LEFT, RIGHT = "left", "right"
# TMAP turnType, carrot _update_tbt numbers (janpoo 2026-12-03 16:41): turns at an intersection and ramps, 6 and 4 a side.
# Not lit: Y forks 6 7, 'direction' 117 118, beside an underpass or overpass 123 124 (lit as forks before 12/03), the
# U-turn 14, rotaries 131-142, tollgates, merges and any other code.
TURN_CODES = {
  **dict.fromkeys((12, 16, 17, 44, 75, 76), LEFT),  # left, 8 o'clock, 10 o'clock, left, 1st and 2nd left road
  **dict.fromkeys((13, 19, 18, 43, 73, 74), RIGHT),  # right, 4 o'clock, 2 o'clock (new 12/03), right, 1st and 2nd right road
}
RAMP_CODES = {
  **dict.fromkeys((102, 105, 112, 115), LEFT),  # expressway and urban expressway entrances and exits on the left
  **dict.fromkeys((101, 104, 111, 114), RIGHT),
}
TURN_TYPES = {**TURN_CODES, **RAMP_CODES}
NAVIGATION_TIMEOUT_NS = 2_000_000_000  # kovaNavigation comes every 0.2 s; older is lost navigation
MAX_GUIDANCE_DISTANCE_M = 5000
TURN_START_DISTANCE_M = 100.0  # ramps, and the most for turns (janpoo 2026-11-30 10:27)
TURN_START_S = 7.0  # turns come on about this long before the point (janpoo 2026-12-03 16:41)
TURN_START_MIN_M = 30.0  # turns come on at least this far before the point, also slow or stopped (janpoo 2026-12-03 16:41)
TURNED_PAST_DISTANCE_M = 30.0  # carrot blink_turn_journey: the turn point + 30 m
TURN_STEERED_ANGLE_DEG = 30.0  # carrot blink_turn_journey: steered that way this far, with TURN_HEADING_DEG = turned
TURN_HEADING_DEG = 20.0  # carrot blink_turn_journey: the car's heading turned that way this far since the turn signal came on
TURN_HEADING_RAD = math.radians(TURN_HEADING_DEG)
TURN_DONE_ANGLE_DEG = 20.0  # carrot: back within 20 degrees after turning
MOVING_MS = 1.0 / 3.6  # carrot blink_turn_journey: the heading counts and the wheel back ends a turn only moving (above 1 km/h)
HEADING_JUMP_RAD = math.radians(30.0)  # more in one model frame (0.05 s) is a pose reset, not the car turning
STANDSTILL_MS = 0.3  # controlsd: latActive is false at or below max(CarParams.minSteerSpeed, 0.3 m/s)
SAME_POINT_M = 50.0  # a guide point within this of the previous one is the same point (the guide distance jumps a little)
TURN_MAX_S = 300.0  # carrot blink_turn_journey
MASK_TAIL_S = 3.0  # the lamp may keep flashing after the request ends [unverified on the car]
# kova_lcfix_1206: the stock one-touch lamp lasts 5.64-5.70 s in carState (received rlogs, kova_lcclear2_1206 RESULT2 6);
# a hold begins within 0.5 s of the press: one ending sooner than this after it began hands the lamp back to the driver
ONE_TOUCH_LAMP_S = 6.0
SETTING_POLL_FRAMES = int(1.0 / DT_MDL)

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnSignal = custom.KovaTurnSignal


def nav_blinker_output_supported(CP) -> bool:
  """Vehicles where openpilot can turn the turn signal on (opendbc spas_blinker.py, CarParams.kovaFlags SPAS_BLINKER).
  KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the Hyundai KOVA flag (was CarParams.kovaSpasBlinker),
  meaningful with the brand only. KOVA kova_adrvonly2_1210: 현대 우리 표시칸 kovaFlags 의 SPAS 깜빡이(브랜드도 봄)."""
  return getattr(CP, "brand", "") == "hyundai" and bool(kova_flags(CP) & HyundaiKovaFlags.SPAS_BLINKER)


SESSION_FLAG = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value  # card sets it at the start (vehicle/auto_blinker.py)


def nav_blinker_session_output(CP) -> bool:
  """This vehicle session can light the turn signal: the car can, and card set the panda flag on the Hyundai CAN-FD
  safety config at this start (vehicle/auto_blinker.py apply_auto_blinker; without it panda passes no SPAS frame)."""
  if not nav_blinker_output_supported(CP):
    return False
  configs = list(getattr(CP, "safetyConfigs", ()))
  return bool(configs) and str(configs[-1].safetyModel) == "hyundaiCanfd" and bool(configs[-1].safetyParam & SESSION_FLAG)


def read_auto_blinker(params) -> int:
  """Runtime reader: never raises, a missing or broken store means off."""
  try:
    # KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): one cache per Params (kova_params_cache.kova_values), same values
    # KOVA: Params 하나에 캐시 하나(설정 목록은 한 번, 저장 값은 바뀔 때만 풂), 값은 앞과 같음
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[AUTO_BLINKER_KEY]
    return value if type(value) is int and value in (MODE_OFF, MODE_TURN, MODE_LANE) else MODE_DEFAULT
  except Exception:
    return MODE_DEFAULT


def nav_blinker_adrv_hold_session(CP) -> bool:
  """KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3: this vehicle session holds the driver's turn signal by the camera
  ADRV_0x1ea: card set the panda flag CANFD_ADRV_BLINK_HOLD with the turn signal flag at this start (vehicle/auto_blinker.py).
  KOVA kova_adrvonly2_1210: 이 시동에 card 가 판다 비트 4096 을 세웠나(0x1EA 유지 세션)."""
  if not nav_blinker_session_output(CP):
    return False
  configs = list(getattr(CP, "safetyConfigs", ()))
  return bool(configs[-1].safetyParam & ADRV_HOLD_FLAG)


def read_auto_blinker_running(params, CP) -> int:
  """KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 2·(f): the automatic turn signal the car runs with this start's
  CarParams, by the one judgement of the definition (config/setting_conditions.py car_effective): 2 needs the lane change
  'On steering input' or 'Automatic' and the driver turn signal hold by 0x1EA (condition adrvBlinkerHold), else 1. Never
  raises: then the saved value, at most 1. KOVA kova_adrvonly2_1210: 차가 실제로 도는 값(저장 2 라도 0x1EA 없는 차는 1)."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    value = car_effective(bundled_setting(AUTO_BLINKER_KEY), kova_values(params), CP, params)
    return value if type(value) is int and value in (MODE_OFF, MODE_TURN, MODE_LANE) else MODE_DEFAULT
  except Exception:
    return min(read_auto_blinker(params), MODE_TURN)


@dataclass(frozen=True)
class Guidance:
  side: str  # LEFT or RIGHT
  distance_m: float
  turn_type: int


def navigation_live(navigation, received_ns: int, now_ns: int) -> bool:
  # received_ns is the message's logMonoTime: never later than now in modeld (a replay may order it a few ms after)
  try:
    # KOVA kova_navfill_1215: an app reporting guidance (navigation/guidance.py), not only the v2 one
    return (guidance_reported(navigation) and not navigation.offRoute and received_ns > 0 and
            now_ns - received_ns <= NAVIGATION_TIMEOUT_NS)
  except (AttributeError, TypeError):
    return False


def guidance_from_navigation(navigation) -> Guidance | None:
  """Turn or ramp guidance from kovaNavigation (the current guide distance there follows wheel distance between
  reports); None for anything else."""
  try:
    if not guidance_reported(navigation) or navigation.offRoute or not navigation.current.valid:  # KOVA kova_navfill_1215
      return None
    turn_type = int(navigation.current.turnType)
    side = TURN_TYPES.get(turn_type)
    distance = float(navigation.current.distanceM)
  except (AttributeError, TypeError, ValueError):
    return None
  if side is None or not 0 <= distance <= MAX_GUIDANCE_DISTANCE_M:
    return None
  return Guidance(side, distance, turn_type)


def turn_start_distance(turn_type: int, v_ego: float) -> float:
  """How far before the guide point the turn signal comes on: ramps TURN_START_DISTANCE_M, turns about TURN_START_S at
  the speed now, between TURN_START_MIN_M and TURN_START_DISTANCE_M (janpoo 2026-12-03 16:41)."""
  if turn_type in RAMP_CODES:
    return TURN_START_DISTANCE_M
  return min(max(v_ego * TURN_START_S, TURN_START_MIN_M), TURN_START_DISTANCE_M)


def car_heading(CC) -> float | None:
  """The car's heading now (rad, NED yaw: turning right raises it) from carControl.orientationNED, the calibrated pose
  controlsd builds from deviceMotion; None while it is unknown."""
  try:
    orientation = CC.orientationNED
    if len(orientation) < 3:
      return None
    yaw = float(orientation[2])
  except (AttributeError, TypeError, ValueError, IndexError):
    return None
  return yaw if math.isfinite(yaw) else None


def steering_requested(ss, kss=None) -> bool:
  """selfdriveState asks for steering, as kovapilot/bridges/always_lateral_runtime.steering_requested that controlsd
  checks before the standstill and the steering faults for carControl.latActive (the same in the tests): cruise engaged
  unless the driver turned the steering off with the LFA button, or always-on lateral active. kss: kovaSelfdriveState
  (kova_up10_1215 5부 B), ss when None."""
  kss = ss if kss is None else kss
  return bool((ss.active and not kss.alwaysOnLateralDriverOff) or kss.alwaysOnLateralActive)


def nav_lane(navigation, received_ns: int, now_ns: int) -> tuple[int, int] | None:
  """(lane count, current lane, 1 the leftmost) while navcamd reports fresh lane info (kova_navi_v2 LANE_TIMEOUT_NS and
  the message itself within NAVIGATION_TIMEOUT_NS); None otherwise."""
  try:
    if not navigation_live(navigation, received_ns, now_ns) or not navigation.laneValid:
      return None
    count, current = int(navigation.laneCount), int(navigation.currentLane)
  except (AttributeError, TypeError, ValueError):
    return None
  return (count, current) if 1 <= current <= count else None


def nav_edge(lane, direction) -> bool:
  """The navigation lane says there is no lane on that side: the leftmost lane going left, the rightmost going right."""
  if lane is None:
    return False
  count, current = lane
  return (direction == LaneChangeDirection.left and current == 1) or (direction == LaneChangeDirection.right and current == count)


def _direction_side(direction) -> str | None:
  return LEFT if direction == LaneChangeDirection.left else RIGHT if direction == LaneChangeDirection.right else None


def _signal(side) -> int:
  return TurnSignal.left if side == LEFT else TurnSignal.right if side == RIGHT else TurnSignal.none


class _DriverBlinkerState:
  """carState with the lamp openpilot lights taken out (attribute access forwards to carState). kova_blinkcancel_1209:
  kova_comma_lamp is the side of openpilot's lamp, lit now or within its tail (None: none)."""

  def __init__(self, CS, left: bool, right: bool, comma_lamp: str | None = None):
    self._cs = CS
    self.leftBlinker = left
    self.rightBlinker = right
    # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): the side of openpilot's lamp for AutoLaneChange
    # KOVA: 콤마 램프 쪽(켠 동안·꼬리)을 자동 차선 변경에 알려 줌.
    self.kova_comma_lamp = comma_lamp

  def __getattr__(self, name):
    return getattr(self._cs, name)


def comma_lamp(CS) -> str | None:
  """KOVA kova_blinkcancel_1209: LEFT / RIGHT while the view NavBlinker.driver_blinkers() gave says openpilot's lamp is lit on
  that side or within its tail (MASK_TAIL_S); None for carState itself (openpilot lights nothing) and anything else."""
  return CS.kova_comma_lamp if isinstance(CS, _DriverBlinkerState) else None


class NavBlinker:
  """Which turn signal openpilot lights. update() once per model frame after DesireHelper.update(); driver_blinkers()
  before it."""

  def __init__(self, CP, params=None, mode: int | None = None, adrv_hold: int | None = None):
    self.supported = nav_blinker_output_supported(CP)
    # the panda flag of this session (kova_settingsapply_1203): without it nothing is requested, the setting applies from
    # the next start (gateway/apply_states.py says so to KovaLink)
    self.session_output = nav_blinker_session_output(CP)
    self.standstill_ms = max(float(getattr(CP, "minSteerSpeed", 0.0)), STANDSTILL_MS)  # controlsd standstill
    self.params = params
    self.CP = CP  # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가'): the running value is judged with this start's CarParams
    self.fixed = mode
    self.mode = mode if mode is not None else (read_auto_blinker_running(params, CP) if params is not None else MODE_DEFAULT)
    self.poll_frame = 0
    # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3: this session holds the driver's turn signal by 0x1EA (the panda
    # flag card set at the start); adrv_hold fixes it (tests, replays: 1 on). KOVA kova_adrvonly2_1210: 이 시동 0x1EA 유지(판다 비트).
    self.adrv_fixed = adrv_hold
    self.adrv_hold_on = (adrv_hold == 1) if adrv_hold is not None else nav_blinker_adrv_hold_session(CP)
    self.odo = 0.0  # m of wheel distance since start
    self.side: str | None = None  # the side lit now
    self.reason = ""  # 'turn' or 'lane' while lit
    self.mask_side: str | None = None  # the side whose lamp is openpilot's (lit now or MASK_TAIL_S after)
    self.mask_frames = 0
    self.driver_took = False  # the driver touched the stalk on the masked side: the lamp is the driver's
    self.hold_lit = 0  # model frames lit in a row for a one-touch hold (kova_lcfix_1206)
    self.hold_source = None  # AutoLaneChange.one_touch_hold (modeld sets it; None: no hold)
    self.enabled_prev = False
    self.v_prev = math.inf  # carState.vEgo at the previous model frame
    # the turn journey
    self.turn_side: str | None = None
    self.turn_point = 0.0  # odo at the guide point
    self.turn_frames = 0
    self.turn_rotation = 0.0  # rad the car's heading turned toward turn_side since it came on (moving only)
    self.heading_prev: float | None = None  # car_heading at the previous model frame while lit
    self.turned = False
    self.done_side: str | None = None  # the last guide point lit (or stopped): not again
    self.done_point = 0.0
    self.lane_stopped = False  # the driver stopped the turn signal of this lane change
    # KOVA kova_adrvhold2_1209 (janpoo 12/10 00:58 '동작을 다시 정리하자'): on a 0x1EA hold session, the side whose lane change
    # hold goes on after the driver's same stalk stopped 'lane' (to the end of that lane change; None: none)
    # KOVA kova_adrvhold2_1209: 스위치 켬 — 같은 쪽 레버로 'lane' 이 멈춘 뒤에도 그 차선 변경 끝까지 유지하는 쪽.
    self.adrv_lane_side: str | None = None
    self.stop_reason = ""  # why the last turn signal for a guide point went off
    self.wait_reason = ""  # why a guide point within its start distance is not lit now ('' lit or none)

  # ---- the setting
  def poll_setting(self) -> None:
    if self.fixed is not None or self.params is None:
      return
    self.poll_frame += 1
    if self.poll_frame >= SETTING_POLL_FRAMES:
      self.poll_frame = 0
      self.mode = read_auto_blinker_running(self.params, self.CP)  # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가'): the value the car runs

  # ---- the lamp seen by DesireHelper and AutoLaneChange
  def hold_dir(self):
    """kova_lcfix_1206: the side of the one-touch hold now (hold_source), None without one."""
    return self.hold_source() if self.hold_source is not None else None

  def driver_blinkers(self, CS):
    """carState with openpilot's lamp taken out; carState itself when openpilot lights nothing. kova_lcfix_1206: the lamp of
    a one-touch hold (hold_dir) stays the driver's. kova_blinkcancel_1209: while openpilot's lamp is lit or in its tail the
    view also says which side (comma_lamp), the lamps as before."""
    side = self.mask_side
    if side is None:
      return CS
    # KOVA kova_blinkcancel_1209 (janpoo 12/09 19:52 취소 로직, 23:24 ①A·②A·③A): the lamps given back to the driver as before, with the side of openpilot's lamp
    # KOVA: 운전자 램프로 돌려줄 때도 램프 값은 그대로, 콤마 램프 쪽만 더 실음.
    if _direction_side(self.hold_dir()) == side:
      return _DriverBlinkerState(CS, bool(CS.leftBlinker), bool(CS.rightBlinker), side)
    stalk = CS.leftBlinkerStalk if side == LEFT else CS.rightBlinkerStalk
    if stalk or self.driver_took:
      self.driver_took = True
      return _DriverBlinkerState(CS, bool(CS.leftBlinker), bool(CS.rightBlinker), side)
    left = bool(CS.leftBlinker) and side != LEFT
    right = bool(CS.rightBlinker) and side != RIGHT
    return _DriverBlinkerState(CS, left, right, side)

  # ---- one model frame
  def update(self, sm, now_ns: int, lane_change_state, lane_change_direction) -> int:
    """The turn signal to light now (custom.KovaTurnSignal)."""
    self.poll_setting()
    CS = sm["carState"]
    CC = sm["carControl"]
    v_ego = float(CS.vEgo)
    self.odo += max(v_ego, 0.0) * DT_MDL
    try:
      navigation, nav_ns = sm["kovaNavigation"], sm.logMonoTime["kovaNavigation"]
    except (KeyError, AttributeError):
      navigation, nav_ns = None, 0
    live = navigation is not None and navigation_live(navigation, nav_ns, now_ns)

    enabled = bool(CC.enabled)
    disengaged = self.enabled_prev and not enabled
    cancel_pressed = any(be.type == "cancel" and be.pressed for be in CS.buttonEvents)
    cancelled = disengaged or cancel_pressed
    self.enabled_prev = enabled
    stalk = bool(CS.leftBlinkerStalk) or bool(CS.rightBlinkerStalk)
    # why nothing may be lit now ('' = allowed)
    turn_blocked = blocked = ("unsupported" if not self.supported else "off" if self.mode < MODE_TURN else
                              "no_panda_flag" if not self.session_output else "")
    if not blocked:
      rest = ("gear" if str(CS.gearShifter) != "drive" else "stalk_unknown" if not CS.blinkerStalkFresh else
              "stalk" if stalk else "cancel" if cancelled else "")
      blocked = "lat_off" if not CC.latActive else rest
      # stopped at a light (janpoo 2026-12-03 16:41): latActive false only for the stop does not stop the navigation turn signal
      turn_blocked = rest if blocked == "lat_off" and self._stopped_steering(sm, CS, v_ego) else blocked
    self.v_prev = v_ego
    # The cruise MAIN off during a lane change (janpoo 12/01 12:52): the lane change is finished (AutoLaneChange.abort_reason,
    # decision 12/01 00:52 2 A) and its turn signal stays on until it ends, then goes off; no new lane change starts with the
    # MAIN off (AutoLaneChange.lane_change_disabled). Only the disengagement by the MAIN off: the cancel button, a disengagement
    # with the MAIN on and the navigation turn signal stop as before.
    main_off_disengage = blocked == "cancel" and not cancel_pressed and not CS.cruiseState.available
    lane_blocked = "" if main_off_disengage else blocked

    adrv_prev = (self.side, self.reason)  # KOVA kova_adrvhold2_1209: the side and reason lit in the frame before
    side = self._turn(CS, CC, navigation if live else None, turn_blocked, lane_change_state, v_ego)
    reason = "turn" if side is not None else ""
    if side is None:
      side = self._lane(CS, lane_blocked == "" and self.mode >= MODE_LANE, lane_change_state, lane_change_direction)
      reason = "lane" if side is not None else ""
    hold = self.hold_dir()  # kova_lcfix_1206
    if side is None and hold is not None:
      side = self._hold(CS, blocked == "" and self.mode >= MODE_LANE, lane_change_state, lane_change_direction, hold)
      reason = "hold" if side is not None else ""
    self.side, self.reason = side, reason

    # the lamp of this side is openpilot's while lit and MASK_TAIL_S after
    if side is not None:
      if side != self.mask_side or (reason == "hold" and not self.hold_lit):
        self.driver_took = False
      self.hold_lit = self.hold_lit + 1 if reason == "hold" else 0
      self.mask_side, self.mask_frames = side, 0
    elif self.mask_side is not None:
      if self.hold_lit:  # kova_lcfix_1206: a hold just ended; while the stock one-touch may still flash its lamp is the driver's
        self.driver_took = self.driver_took or self.hold_lit * DT_MDL < ONE_TOUCH_LAMP_S
        self.hold_lit = 0
      self.mask_frames += 1
      lamp = CS.leftBlinker if self.mask_side == LEFT else CS.rightBlinker
      if self.mask_frames * DT_MDL >= MASK_TAIL_S or (not lamp and self.mask_frames * DT_MDL >= 1.0):
        self.mask_side, self.mask_frames, self.driver_took = None, 0, False
    # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): on a 0x1EA hold session (kova_adrvonly2_1210: no switch) the driver's turn signal openpilot
    # keeps (the one-touch hold and its lane change) is the hold value; the navigation turn signal ('turn') as before.
    # KOVA kova_adrvhold2_1209: 스위치 켬이면 'hold'·'lane' 은 유지 값(차가 0x1EA 로), 'turn' 은 그대로.
    if side is not None and self.adrv_hold_on and reason in ("hold", "lane"):
      self.adrv_lane_side = None
      return TurnSignal.leftHold if side == LEFT else TurnSignal.rightHold
    # KOVA kova_adrvhold2_1209 (janpoo 12/10 00:58 '동작을 다시 정리하자'): on a 0x1EA hold session the driver's same stalk during
    # openpilot's lane change ('lane' lit in the frame before, stopped now by that stalk alone) keeps the hold to the end of that
    # lane change (laneChangeStarting, as 'lane' would have); the other stalk, its lamp, a cancel, leaving Drive, steering off or
    # an unknown stalk end it. Only the value sent: DesireHelper and AutoLaneChange see the same as with the switch off.
    # KOVA kova_adrvhold2_1209: 스위치 켬 — 차선 변경 중 같은 쪽 레버는 그 차선 변경 끝까지 유지, 반대쪽 레버·램프·취소 등은 끝(값만).
    adrv_side = self._adrv_lane(CS, adrv_prev, side, lane_blocked, cancelled, lane_change_state, lane_change_direction)
    if adrv_side is not None:
      return TurnSignal.leftHold if adrv_side == LEFT else TurnSignal.rightHold
    return _signal(side)

  def _adrv_lane(self, CS, prev, side, lane_blocked: str, cancelled: bool, lane_change_state, lane_change_direction) -> str | None:
    """KOVA kova_adrvhold2_1209 (janpoo 12/10 00:58 '동작을 다시 정리하자'): the side of the lane change hold the driver's same
    stalk does not end (a 0x1EA hold session only), None otherwise; it starts in the frame 'lane' stops by that stalk alone."""
    keep = self.adrv_lane_side
    if not self.adrv_hold_on or side is not None:
      self.adrv_lane_side = None
      return None
    if keep is None and prev[1] == "lane" and prev[0] is not None:
      own = CS.leftBlinkerStalk if prev[0] == LEFT else CS.rightBlinkerStalk
      keep = prev[0] if own else None
    if keep is not None:
      other = CS.rightBlinkerStalk if keep == LEFT else CS.leftBlinkerStalk
      if (lane_change_state != LaneChangeState.laneChangeStarting or _direction_side(lane_change_direction) != keep or
          lane_blocked not in ("", "stalk") or other or cancelled or self.mode < MODE_LANE or self._opposite(CS, keep)):
        keep = None
    self.adrv_lane_side = keep
    return keep

  def _opposite(self, CS, side) -> str:
    """'opposite_lamp' while the other side's lamp is on, '' otherwise."""
    lamp = CS.rightBlinker if side == LEFT else CS.leftBlinker
    return "opposite_lamp" if lamp else ""

  def _stopped_steering(self, sm, CS, v_ego: float) -> bool:
    """carControl.latActive is false only because the car stands (controlsd): at or below standstill_ms now or at the
    previous model frame (carControl comes from controlsd a little before this carState, also when pulling away), with
    steering requested (selfdriveState) and no steering fault."""
    if not (min(v_ego, self.v_prev) <= self.standstill_ms or CS.standstill):
      return False
    try:
      ss = sm["selfdriveState"]
    except KeyError:
      return False
    try:
      kss = sm["kovaSelfdriveState"]  # KOVA kova_up10_1215 5부 B: our selfdriveState fields
    except KeyError:
      kss = None  # a test sm with selfdriveState carrying them
    return steering_requested(ss, kss) and not CS.steerFaultTemporary and not CS.steerFaultPermanent

  def _stop_turn(self, why: str) -> None:
    self.done_side, self.done_point = self.turn_side, self.turn_point
    self.turn_side, self.turned, self.turn_frames, self.turn_rotation = None, False, 0, 0.0
    self.stop_reason = why

  def _turn(self, CS, CC, navigation, blocked: str, lane_change_state, v_ego: float) -> str | None:
    guidance = guidance_from_navigation(navigation) if navigation is not None else None
    if self.turn_side is not None:
      # the same guide point: follow its distance; another one (or none) leaves the point where it was
      if guidance is not None and guidance.side == self.turn_side and guidance.distance_m > 0.0:
        point = self.odo + guidance.distance_m
        if abs(point - self.turn_point) < SAME_POINT_M:
          self.turn_point = point
      self.turn_frames += 1
      # the car's heading toward turn_side since it came on, moving only (carrot blink_turn_journey)
      moving = v_ego > MOVING_MS
      heading = car_heading(CC)
      if moving and heading is not None and self.heading_prev is not None:
        step = math.atan2(math.sin(heading - self.heading_prev), math.cos(heading - self.heading_prev))
        if abs(step) <= HEADING_JUMP_RAD:
          self.turn_rotation += step if self.turn_side == RIGHT else -step
      self.heading_prev = heading
      angle = float(CS.steeringAngleDeg) * (1.0 if self.turn_side == LEFT else -1.0)  # left positive
      if angle >= TURN_STEERED_ANGLE_DEG and self.turn_rotation >= TURN_HEADING_RAD:
        self.turned = True
      why = (blocked or ("nav_lost" if navigation is None else "") or self._opposite(CS, self.turn_side) or
             ("turned" if self.turned and moving and abs(float(CS.steeringAngleDeg)) < TURN_DONE_ANGLE_DEG else "") or
             ("passed" if self.odo - self.turn_point >= TURNED_PAST_DISTANCE_M else "") or
             ("time" if self.turn_frames * DT_MDL > TURN_MAX_S else ""))
      if why:
        self._stop_turn(why)
        return None
      return self.turn_side
    self.wait_reason = ""
    if guidance is None or not 0.0 < guidance.distance_m <= turn_start_distance(guidance.turn_type, v_ego):
      return None
    point = self.odo + guidance.distance_m
    if guidance.side == self.done_side and abs(point - self.done_point) < SAME_POINT_M:
      return None  # this guide point was lit or stopped already
    self.wait_reason = (blocked or ("lane_change" if lane_change_state != LaneChangeState.off else "") or
                        self._opposite(CS, guidance.side))
    if self.wait_reason:
      return None
    self.turn_side, self.turn_point, self.turned, self.turn_frames = guidance.side, point, False, 0
    self.turn_rotation, self.heading_prev = 0.0, car_heading(CC)
    return self.turn_side

  def _hold(self, CS, allowed: bool, lane_change_state, lane_change_direction, hold) -> str | None:
    """kova_lcfix_1206: the side of a one-touch hold while the lane change waits towards it (preLaneChange), allowed as the
    lane change turn signal (Drive, steering, the stalk at rest and known, no cancel) and not with the other side's lamp on."""
    side = _direction_side(hold)
    if side is None or lane_change_state != LaneChangeState.preLaneChange or lane_change_direction != hold:
      return None
    if not allowed or (CS.rightBlinker if side == LEFT else CS.leftBlinker):
      return None
    return side

  def _lane(self, CS, allowed: bool, lane_change_state, lane_change_direction) -> str | None:
    if lane_change_state != LaneChangeState.laneChangeStarting or lane_change_direction == LaneChangeDirection.none:
      self.lane_stopped = False
      return None
    side = LEFT if lane_change_direction == LaneChangeDirection.left else RIGHT
    if self.lane_stopped:
      return None
    if not allowed or (CS.rightBlinker if side == LEFT else CS.leftBlinker):
      # stopped for this lane change, also when allowed again later in it
      self.lane_stopped = self.side == side and self.reason == "lane"
      return None
    return side
