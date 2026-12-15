"""KOVA lane change speed (cruise.lane_change_speed): while the turn signal waits for a lane change, fit the speed to the
gap in the target lane.

janpoo 2026-11-29 18:24 (#kovapilot-core): on cars with radar tracks, adjust the speed to the distance of the car ahead in
the target lane (side front) and of the car behind in it (side rear); with both, to a speed that fits between them; slow
down when the side front car closes in fast, speed up when the side rear car closes in fast; the side front car is always
checked.

It runs in plannerd, openpilot longitudinal control only, while
  * the setting is on, the planner is not reset (cruise off, driver override) and cruise is engaged,
  * the driver presses neither pedal,
  * one turn signal is on and DesireHelper waits in preLaneChange to that side (modelV2.meta),
  * the radar tracks are current (RADAR_FRESH_NS) and report no error.
Otherwise it gives nothing and the speed is planned as without it.

Side front: radar tracks in the target lane (auto_lane_change.side_radar_objects, the lane test of the lane change check),
seen SEEN_FRAMES in a row, ahead of the front bumper up to FRONT_MAX_DIST and not standing still. A slower car the car
cannot fall in behind (being_passed: within STOP_DISTANCE, or more than ACCEL_MIN needed to reach its speed before
STOP_DISTANCE, or slower than the lowest speed allowed below) is being passed: it does not set the side front speed and the
lane change waits until it is behind (2026-11-29 IONIQ 9 drive 000007ab segment 18: the driver signalled with a car 4 m
ahead in the left lane 3.2 m/s slower and passed it). Each other one gives gap_speed: its speed plus the error to the gap
STOP_DISTANCE + following time (driving personality, as the lead) at its speed, removed over GAP_CLOSE_TIME, within
REL_SPEED_MAX of its speed. The lowest is the side front speed, an upper limit.

Side rear: the stock rear cell on that side (carState.sideCells, trusted only with the stock HDA on, as the lane change
check, and only on a road the car's own navigation reports as controlled access, side_cells_on_stock_highway) once it
closes in at REAR_CLOSING_MIN or more, then while the cell holds it. The closing speed is the distance
change over at least REAR_CELL_RATE_FRAMES of trusted frames within REAR_HISTORY_FRAMES; untrusted frames in between are
skipped, not a reset (the stock HDA icon flickers 0/3 every few tenths of a second, drive 000007ab), and the car is dropped
after REAR_STALE_FRAMES without a trusted frame or when a trusted frame has the cell empty. Its speed plus the
missing gap to STOP_DISTANCE + REAR_GAP_TIME at its speed, the same way: a lower limit. The front radar does not see behind
the car: without trusted cells there is no side rear car and nothing is raised. On other roads (LINK_CLASS 0 / 2 / 5)
the camera fills the cells only while the highway copy (steering.stock_hda_road_override) turns its HDA on; no drive
has been recorded with that copy yet (comma rlogs 000007aa~000007af, 2026-11-29: the setting was off in all of them), so
there the cells may still block a lane change but never raise the speed (fail-safe, kova_lcfollow_1129).

Target: side front only: at most the side front speed. Side rear only: at least the side rear speed, only when that is
above the side rear car speed (the gap behind is short) and the limits below still allow more than that speed (the car can
get ahead of it); otherwise the side rear car is let pass, the speed does not change. Both: the middle of
the two (the centre of the gap at the speed between the two cars), or the side front speed when the gap is too short for
both (the side front car always wins). A higher speed never goes above the cruise set speed, the side front speed, the
speed that keeps the following gap to the own lead (radarState.leadOne, gap_speed) or RISE_MAX over the speed when the turn
signal came on; a lower one never below DROP_MAX under it or MIN_SPEED.

The planner applies the upper limit as one more speed cap (at most ACCEL_MIN, the cruise jerk limits) and a higher target
by lifting only the model (e2e) candidate to at most RAISE_ACCEL_MAX while the model does not ask for less than
RAISE_E2E_MIN; the lead MPC, cruise, the other speed caps and the approach deceleration stay in the minimum, so it never
accelerates past them. It stops at once when a condition ends; the acceleration goes back at the cruise jerk limit.

Whether a lane change may start does not change (auto_lane_change.side_lane_clear: blind-spot monitor, radar, rear
cells): the speed only makes the gap, the lane change waits for it as before.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import (REAR_CELL_RATE_FRAMES, radar_object_stationary, rear_cell,
                                                          side_cells_on_stock_highway, side_cells_trusted, side_radar_objects)

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_KEY = "cruise.lane_change_speed"
SPEED_DEFAULT = True  # the catalog default, also when the store cannot be read
SETTING_POLL_NS = 1_000_000_000

STOP_DISTANCE = 6.0  # m, the lead MPC stop distance (longitudinal_mpc_lib.long_mpc.STOP_DISTANCE)
REAR_GAP_TIME = 1.0  # s the side rear car is behind us at its speed after the change
GAP_CLOSE_TIME = 4.0  # s to remove a gap error
REL_SPEED_MAX = 3.0  # m/s a target is at most this far from the other car speed
SEEN_FRAMES = 3  # model frames (0.15 s) a side front track must be seen in a row (auto_lane_change RADAR_HOLD_FRAMES)
FRONT_MAX_DIST = 100.0  # m
REAR_CLOSING_MIN = 1.0  # m/s the side rear car must close in at least this fast
REAR_HISTORY_FRAMES = 2 * REAR_CELL_RATE_FRAMES  # model frames (1.0 s) of rear cell distances kept
REAR_STALE_FRAMES = REAR_CELL_RATE_FRAMES  # model frames (0.5 s) without a trusted frame drop the side rear car
DROP_MAX = 20 * CV.KPH_TO_MS  # under the speed when the turn signal came on
RISE_MAX = 15 * CV.KPH_TO_MS  # over it
MIN_SPEED = 35 * CV.KPH_TO_MS
RAISE_DEADBAND = 0.5  # m/s a higher target must be over the speed
ACCEL_MIN = -1.0  # m/s^2, lowering
RAISE_ACCEL_MAX = 0.8  # m/s^2, raising
RAISE_E2E_MIN = -0.3  # m/s^2: the model candidate is lifted only while it asks for at least this
TIME_MAX = 20.0  # s of one turn signal
RADAR_FRESH_NS = 300_000_000


def gap_speed(v_other: float, gap: float, gap_wanted: float) -> float:
  """The other car speed plus the gap error removed over GAP_CLOSE_TIME, within REL_SPEED_MAX."""
  return v_other + float(np.clip((gap - gap_wanted) / GAP_CLOSE_TIME, -REL_SPEED_MAX, REL_SPEED_MAX))


def front_speed(d_rel: float, v_other: float, t_follow: float) -> float:
  """Speed for a car ahead (side front or own lead): following at STOP_DISTANCE + t_follow at its speed."""
  return gap_speed(v_other, d_rel, STOP_DISTANCE + t_follow * v_other)


def rear_speed(distance: float, v_other: float) -> float:
  """Speed for the side rear car: ahead of it by STOP_DISTANCE + REAR_GAP_TIME at its speed."""
  return v_other - float(np.clip((distance - (STOP_DISTANCE + REAR_GAP_TIME * v_other)) / GAP_CLOSE_TIME,
                                 -REL_SPEED_MAX, REL_SPEED_MAX))


def being_passed(d_rel: float, v_rel: float, v_other: float, v_low: float) -> bool:
  """A slower side front car the car cannot fall in behind: within STOP_DISTANCE, more than -ACCEL_MIN needed to reach
  its speed before STOP_DISTANCE, or slower than v_low (the lowest speed allowed)."""
  if v_rel >= 0.0:
    return False
  return d_rel <= STOP_DISTANCE or v_rel ** 2 / (2.0 * (d_rel - STOP_DISTANCE)) > -ACCEL_MIN or v_other < v_low


def rear_closing(history) -> float | None:
  """m/s the rear cell car closes in, from (frame, distance) pairs: the newest against the newest one at least
  REAR_CELL_RATE_FRAMES older; None before there is one."""
  if not history:
    return None
  frame, distance = history[-1]
  for old_frame, old_distance in reversed(history):
    if frame - old_frame >= REAR_CELL_RATE_FRAMES:
      return (old_distance - distance) / ((frame - old_frame) * DT_MDL)
  return None


def read_lane_change_speed(params) -> bool:
  """Never raises: a missing or broken store means SPEED_DEFAULT."""
  try:
    from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values()[LANE_CHANGE_SPEED_KEY]
    return value == 1 if type(value) is int and value in (0, 1) else SPEED_DEFAULT
  except Exception:
    return SPEED_DEFAULT


def radar_tracks_usable(tracks, tracks_ns: int, now_ns: int) -> bool:
  """The radar tracks are within RADAR_FRESH_NS of now (either side: in a log a radar frame can be stamped a few ms after
  the model frame that comes after it) and report no error."""
  if tracks is None or abs(now_ns - tracks_ns) > RADAR_FRESH_NS:
    return False
  errors = tracks.errors
  return not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)


@dataclass(frozen=True)
class LaneChangeSpeedPlan:
  active: bool = False
  cap: float | None = None  # m/s, upper limit for the speed cap
  floor: float | None = None  # m/s, a higher speed to raise to
  front: float | None = None  # side front speed
  rear: float | None = None  # side rear speed
  reason: str = "off"


class LaneChangeSpeed:
  """One per plannerd. receive_radar() with each radarTracks message, update() once per model frame from the planner."""

  def __init__(self, CP, params=None, enabled: bool | None = None):
    self.supported = (bool(CP.openpilotLongitudinalControl) and not CP.dashcamOnly and not CP.notCar and
                      not getattr(CP, "radarUnavailable", True))
    self.params = params
    self.fixed = enabled
    self.enabled = enabled if enabled is not None else (read_lane_change_speed(params) if params is not None else SPEED_DEFAULT)
    self.next_poll_ns = 0
    self.tracks = None
    self.tracks_ns = 0
    self.plan = LaneChangeSpeedPlan()
    self.reset()

  def reset(self) -> None:
    self.direction = LaneChangeDirection.none
    self.v_start = None
    self.frames = 0
    self.seen: dict[int, int] = {}
    self.rear_history: deque[tuple[int, float]] = deque()  # (frame, distance) of trusted frames with the cell held
    self.rear_counted = False  # the side rear car closed in at REAR_CLOSING_MIN; kept while the cell holds it

  def receive_radar(self, tracks, mono_ns: int) -> None:
    self.tracks = tracks
    self.tracks_ns = int(mono_ns)

  def poll_setting(self, now_ns: int) -> None:
    """A change applies outside a turn signal wait."""
    if self.fixed is not None or self.params is None or self.v_start is not None or now_ns < self.next_poll_ns:
      return
    self.next_poll_ns = now_ns + SETTING_POLL_NS
    self.enabled = read_lane_change_speed(self.params)

  def stop(self, reason: str) -> LaneChangeSpeedPlan:
    self.reset()
    self.plan = LaneChangeSpeedPlan(reason=reason)
    return self.plan

  def update(self, sm, now_ns: int, *, v_cruise: float, t_follow: float, reset_state: bool) -> LaneChangeSpeedPlan:
    self.poll_setting(now_ns)
    if not self.supported or not self.enabled:
      return self.stop("off")
    CS = sm["carState"]
    if reset_state or not CS.cruiseState.enabled:
      return self.stop("not_engaged")
    if CS.gasPressed or CS.brakePressed:
      return self.stop("pedal")
    if CS.leftBlinker == CS.rightBlinker:
      return self.stop("no_blinker")
    direction = LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right
    meta = sm["modelV2"].meta
    if meta.laneChangeState != LaneChangeState.preLaneChange or meta.laneChangeDirection != direction:
      return self.stop("not_waiting")
    if not radar_tracks_usable(self.tracks, self.tracks_ns, now_ns):
      return self.stop("no_radar")
    v_ego = float(CS.vEgo)
    if self.v_start is None or direction != self.direction:
      self.reset()
      self.direction = direction
      self.v_start = v_ego
    self.frames += 1
    if self.frames * DT_MDL > TIME_MAX:
      self.plan = LaneChangeSpeedPlan(reason="time")
      return self.plan
    side = 0 if direction == LaneChangeDirection.left else 1
    low = max(self.v_start - DROP_MAX, MIN_SPEED)

    # side front: radar tracks in the target lane
    seen, front = {}, None
    for track_id, d_rel, v_rel, _ in side_radar_objects(self.tracks.points, sm["modelV2"], side):
      seen[track_id] = self.seen.get(track_id, 0) + 1
      if seen[track_id] < SEEN_FRAMES or not 0.0 <= d_rel <= FRONT_MAX_DIST or radar_object_stationary(v_rel, v_ego):
        continue
      v_other = max(v_ego + v_rel, 0.0)
      if being_passed(d_rel, v_rel, v_other, low):
        continue
      speed = front_speed(d_rel, v_other, t_follow)
      front = speed if front is None else min(front, speed)
    self.seen = seen

    # side rear: the stock rear cell
    rear = v_rear = None
    if side_cells_trusted(CS) and side_cells_on_stock_highway(CS):
      if rear_cell(CS, side).detected:
        self.rear_history.append((self.frames, float(rear_cell(CS, side).distance)))
      else:
        self.rear_history.clear()
    while self.rear_history and self.frames - self.rear_history[0][0] > REAR_HISTORY_FRAMES:
      self.rear_history.popleft()
    if not self.rear_history or self.frames - self.rear_history[-1][0] > REAR_STALE_FRAMES:
      self.rear_history.clear()
      self.rear_counted = False
    closing = rear_closing(self.rear_history)
    if closing is not None:
      self.rear_counted = self.rear_counted or closing >= REAR_CLOSING_MIN
      if self.rear_counted:
        v_rear = v_ego + closing
        rear = rear_speed(self.rear_history[-1][1], v_rear)

    if front is not None and rear is not None:
      target = (front + rear) / 2.0 if rear <= front else front
      cap, floor, ahead_of = target, target, v_ego
    else:
      # side rear only: raise only to get ahead of it (the gap behind is short and the speed can go above its speed)
      cap, floor, ahead_of = front, rear, v_rear
    if cap is not None:
      cap = max(cap, low)
    if floor is not None:
      limit = min(v_cruise, self.v_start + RISE_MAX)
      if front is not None:
        limit = min(limit, front)
      lead = sm["radarState"].leadOne
      if lead.present:
        limit = min(limit, front_speed(float(lead.dRel), float(lead.vLead), t_follow))
      floor = min(floor, limit)
      if floor <= max(v_ego, ahead_of) + RAISE_DEADBAND:
        floor = None
    reason = "both" if front is not None and rear is not None else "front" if front is not None else "rear" if rear is not None else "none"
    self.plan = LaneChangeSpeedPlan(True, cap, floor, front, rear, reason)
    return self.plan
