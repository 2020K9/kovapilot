"""Free road raise (janpoo 2026-12-02 10:34, 11:12, 11:17, 12:37): climb to the set speed when nothing ahead slows the car.

The planner takes the smallest of the lead MPC, the cruise, the driving model (e2e) and the speed caps
(longitudinal_planner.py). The model does not know the set speed, so with no lead and the model only holding its
speed (about 0 m/s^2) the car stayed 7 to 16 km/h under the set speed (drives 7c8, 7ca, 7cb: 13 stretches).

Here the model candidate alone is lifted to the raise acceleration of the driving personality, never past what is
left to the set speed; the cruise candidate stays in the minimum, so the car never goes over the set speed. It is one
state (off / waiting / raising) over one set of hold reasons; any reason keeps the model value as before at once:
  model     the model asks for more than 0.3 m/s^2 of braking, or to stop;
  plan      the model speed plan drops more than 3 km/h within the next 6 s;
  lead      a lead car (radarState leadOne or leadTwo);
  cap       a curve slowdown, a speed cap (camera, road limit, bump, navigation turn, lane change) or a lane change; not
            the recovery ramp back to the set speed after a road limit, speed camera or bump (kova_limitsync2_1203,
            janpoo 12/03 23:45), which stays in the planner minimum as the upper limit;
  turn      the next navigation turn is within 12 s at the current speed;
  slow      under 3 m/s or standing (the launch profile drives the start).
With no reason for more than 3 s the raise starts at the cruise jerk limit of 0.6 m/s^3 and settles on the set speed, the
same with or without navigation guidance (kova_accelup_push_1207, janpoo 2026-12-07 14:01:23 decision 5 = A: the
acceleration of a driving personality does not depend on the navigation). The guidance (guidance_known) only gives the
turn reason, the next navigation turn within 12 s; without guidance there is no turn reason. From 12/02 (janpoo 12:37 and
12:51) the raise without guidance waited 5 s, climbed at half the acceleration and at most 0.15 m/s^3 and faded out over
the last 5 km/h, and a guidance change was held 1 s and moved at 0.15 m/s^2 per second; that is gone.
The cruise states (engage, standby, SET) are not touched: this only changes one acceleration candidate.
"""
from enum import IntEnum
from math import isfinite

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.curve_slowdown import MIN_MOVING_SPEED_MPS
from openpilot.kovapilot.longitudinal.nav_turn import GUIDANCE_TIMEOUT_NS, turn_points
from openpilot.kovapilot.longitudinal.shadow import MAX_INPUT_AGE_NS
from openpilot.kovapilot.navigation.guidance import guidance_reported

Personality = log.LongitudinalPersonality
# m/s^2 by driving personality, levels 1-4 (kova_accelup_1207, janpoo 2026-12-07 11:58:11 'raise the acceleration of every
# driving personality a little; even level 4 is too slow to reach the target speed', answer 1 A): 1.0 / 0.7 / 0.55 / 0.45
# (before 0.8 / 0.5 / 0.3 / 0.3, janpoo 2026-12-02 11:12 A); unknown: standard. The same with or without navigation
# guidance (kova_accelup_push_1207, janpoo 2026-12-07 14:01:23 decision 5 = A; before, half of it without guidance).
# KOVA: 빈 길 올림 1~4칸 1.0 / 0.7 / 0.55 / 0.45 m/s²(12/07 kova_accelup_1207, 전 0.8 / 0.5 / 0.3 / 0.3), 내비 안내와 관계없이 같음
# (12/07 정할 것 5 = A, 전엔 안내 없으면 그 절반).
RAISE_ACCEL = {Personality.aggressive: 1.0, Personality.standard: 0.7, Personality.relaxed: 0.55, Personality.moreRelaxed: 0.45}
RAISE_ACCEL_DEFAULT = 0.7
RAISE_JERK = 0.6  # m/s^3, the lowest cruise jerk (longitudinal_planner.J_CRUISE_VALS)
SETTLE_TIME_S = 2.0  # what is left to the set speed is removed in this time at most, so the raise fades out on the set speed
MODEL_DECEL_MIN = -0.3  # m/s^2
PLAN_TIME_S = 6.0
PLAN_DROP_MPS = 3.0 / 3.6
WAIT_S = 3.0
TURN_TIME_S = 12.0  # janpoo 11:17 A: 40 km/h about 130 m, 80 km/h about 270 m


def raise_accel(personality) -> float:
  # the selfdriveState field reads as a capnp enum: compare, do not hash
  return next((accel for level, accel in RAISE_ACCEL.items() if personality == level), RAISE_ACCEL_DEFAULT)


class RaiseState(IntEnum):
  off = 0
  waiting = 1
  raising = 2


def model_plan_drop(model) -> float | None:
  """How much the model speed plan falls under its current speed within PLAN_TIME_S, m/s; None without a plan."""
  try:
    speeds = list(model.velocity.x)
    times = list(model.velocity.t) or list(model.position.t)
  except AttributeError:
    return None
  if not speeds or len(times) < len(speeds) or not all(map(isfinite, speeds)):
    return None
  ahead = [v for t, v in zip(times, speeds, strict=False) if t <= PLAN_TIME_S]
  return speeds[0] - min(ahead) if ahead else None


def hold_reasons(*, a_e2e: float, should_stop_e2e: bool, model, radar_state, capped: bool, turn_ahead_m: float | None,
                 v_ego: float, standstill: bool) -> tuple[str, ...]:
  """The reasons to keep the model value (an empty tuple: the car may climb to the set speed)."""
  reasons = []
  if should_stop_e2e or not isfinite(a_e2e) or a_e2e < MODEL_DECEL_MIN:
    reasons.append("model")
  drop = model_plan_drop(model)
  if drop is None or drop > PLAN_DROP_MPS:
    reasons.append("plan")
  if radar_state.leadOne.present or radar_state.leadTwo.present:
    reasons.append("lead")
  if capped:
    reasons.append("cap")
  if turn_ahead_m is not None and turn_ahead_m <= max(v_ego, 0.0) * TURN_TIME_S:
    reasons.append("turn")
  if standstill or not isfinite(v_ego) or v_ego < MIN_MOVING_SPEED_MPS:
    reasons.append("slow")
  return tuple(reasons)


def guidance_known(navigation) -> bool:
  """The navigation guidance the turn reason relies on: an app reporting guidance (navigation/guidance.py: the WebSocket v2
  app, or from kova_navfill_1215 another with its guide values), guiding, on the route, with a current guide point (navcamd
  drops it 4 s after the last report, kova_navi_v2.ITEM_TIMEOUT_NS). Not guiding, no app (or one without guide values), no
  guide point, off route, no message: no guidance."""
  try:
    return (guidance_reported(navigation) and bool(navigation.guidanceActive) and not navigation.offRoute and
            bool(navigation.current.valid))
  except AttributeError:
    return False


class FreeRoadRaise:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.state = RaiseState.off
    self.wait_s = 0.0
    self.a_raise: float | None = None
    self.reasons: tuple[str, ...] = ("off",)

  def update(self, *, enabled: bool, reasons: tuple[str, ...], a_e2e: float, v_ego: float, v_cruise: float,
             personality, nav_known: bool = False) -> float:
    """The model candidate: a_e2e, or lifted towards the set speed while raising. nav_known (the navigation guidance from
    plannerd) does not change the raise since kova_accelup_push_1207 (janpoo 2026-12-07 decision 5 = A); it stays for the
    callers, and the guidance acts only through the turn hold reason."""
    if not enabled or reasons:
      self.reset()
      self.reasons = reasons if enabled else ("off",)
      return a_e2e
    self.reasons = ()
    if self.state == RaiseState.off:
      self.state, self.wait_s = RaiseState.waiting, 0.0
    elif self.state == RaiseState.waiting:
      self.wait_s += self.dt
      if self.wait_s > WAIT_S:
        self.state = RaiseState.raising
    if self.state != RaiseState.raising:
      return a_e2e
    left = v_cruise - v_ego if isfinite(v_cruise) and isfinite(v_ego) else 0.0
    target = min(raise_accel(personality), left / SETTLE_TIME_S)
    if target <= 0.0:
      self.a_raise = None  # on or over the set speed: the model value as before
      return a_e2e
    prev = self.a_raise if self.a_raise is not None else a_e2e
    self.a_raise = min(target, prev + RAISE_JERK * self.dt)
    return max(a_e2e, self.a_raise)


class TurnAhead:
  """Distance to the next navigation turn (nav_turn.turn_points: turns, U-turns, roundabouts) from kovaNavigation,
  counted down with the wheel distance between guidance messages (navcamd publishes every 200 ms)."""
  def __init__(self):
    self.invalidate()

  def invalidate(self) -> None:
    self.navigation = None
    self.received_ns: int | None = None
    self.odo_m = 0.0
    self.anchor_odo_m = 0.0
    self.last_ns: int | None = None

  def receive(self, navigation, received_ns: int) -> None:
    self.navigation, self.received_ns = navigation, received_ns
    self.anchor_odo_m = self.odo_m

  def fresh(self, now_ns: int) -> bool:
    return self.received_ns is not None and 0 <= now_ns - self.received_ns <= GUIDANCE_TIMEOUT_NS

  def known(self, now_ns: int) -> bool:
    """Navigation guidance within 1 s (guidance_known); a missing or older kovaNavigation is no guidance."""
    return self.navigation is not None and self.fresh(now_ns) and guidance_known(self.navigation)

  def distance(self, now_ns: int, v_ego: float) -> float | None:
    if self.last_ns is not None and 0 < now_ns - self.last_ns <= MAX_INPUT_AGE_NS and isfinite(v_ego) and v_ego > 0:
      self.odo_m += v_ego * (now_ns - self.last_ns) / 1e9
    self.last_ns = now_ns
    points = turn_points(self.navigation) if self.fresh(now_ns) else None
    if not points:
      return None
    travelled = self.odo_m - self.anchor_odo_m
    return max(0.0, min(distance for distance, _ in points) - travelled)
