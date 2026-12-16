"""Launch from a standstill and leaving a turn (openpilot longitudinal), by driving personality (janpoo 2026-11-30).

One state for every departure, with or without a lead ahead, and for every turn:
  stopped -> hold -> ramp -> done (idle), and turn -> ramp -> done.
- stopped: the car stands while engaged. Nothing changes until the planner wants to move (target > 0, no stop).
- hold: the planner wants to move. The stop request is kept (no roll back) for the personality's start hold and,
  when a stopped lead stood ahead (lead_restart.LeadDeparture armed), until its departure is confirmed and
  lead_hold has passed. Personalities without holds leave this state at once.
- ramp: acceleration rises at most `jerk` m/s^3, is at most `creep_accel` until the car moves and at most
  `accel_cap`, released linearly to ACCEL_MAX between RELEASE_SPEED_BP (20 to 40 km/h). While the car still stands the
  stop request stays on until the command reaches `creep_accel` (without it the planner's 0.1 m/s^2 stop line).
- turn (janpoo 2026-11-30 1A, 2A): the car drives through a turn (lateral acceleration or path curvature, at any speed,
  also from idle). The ramp limits hold and the acceleration is also at most sqrt(TURN_TOTAL_ACCEL^2 - lateral^2), so
  acceleration and lateral acceleration together stay within TURN_TOTAL_ACCEL. Straight again for TURN_EXIT_NS: ramp
  (janpoo 3: as after a launch, the personality cap up to 20 km/h, released to ACCEL_MAX by 40 km/h, done at 40 km/h).
  From the turn on until done the rise and the cap are the reaction's `turn` ones (TurnReaction) when it has them
  (kova_launchaccelpush_1205, janpoo 2026-12-05 17:00 '2.B': leaving a turn keeps the values of before, apart from the
  launch); the start hold, the lead hold and the creep cap stay the launch ones.
- done: at RELEASE_SPEED_BP[-1] when not turning (after a turn: once the rise is no longer limited, no step at the end);
  again at the next standstill or turn.

The result only ever lowers the planner target (min); the planner's stop decision, every deceleration and the lead
MPC win as they are. Driver pedals, gear, disengaging and stale inputs end it at once (kovapilot/bridges/launch_runtime.py).
The table is kovapilot/config/personality_weights.py LAUNCH_PROFILE; its `turn` parts are TURN_PROFILE there (until
kova_launchaccelpush_1205 launches and turns had the same rise and cap).

Following the lead off (kova_leadgo_1207, janpoo 2026-12-07 21:03:20 'D', 21:15:15 approved; constrain with `lead_go`, the
planner's model candidate and the other candidates apart): the driving model may keep saying stop at a standstill (its
acceleration under 0.1 m/s^2) while the lead ahead drives off (log 000007ed 19:49:38, 9.1 s until the driver's accelerator).
- the lead left: standing and allowed, the observed lead (launch_runtime._observation) stood still and then went
  LEAD_GO_DEPARTURE_M beyond where it stood at LEAD_GO_DEPARTURE_MPS or more for 0.25 s (its own LeadDeparture; lost or
  replaced: from the start), and the model candidate says stop.
- the model path goes: its planned speed 10 s ahead (modelV2.velocity.x[-1]) over LEAD_GO_MODEL_SPEED for LEAD_GO_MODEL_NS
  (carrot's green light, carrot_functions.py, without its 'or now + 2').
- both: the launch state takes the lowest other candidate and their stop (lead MPC, cruise, speed caps, approach, E1, its
  release) instead of the planner's own: the model candidate alone is left out, the other stops and decelerations win as they
  are, the target is never raised; LeadGoState.following, the alert once. Only the lead left: LeadGoState.departed, the alert
  once, no departure; the model path going later in the same stop, with the lead still seen leaving, follows then.
- it ends: (1) the model does not stop and asks for at least what we give: in that frame, the same value, no step; (2) at
  LEAD_GO_END_SPEED at the latest: the model candidate comes back over LEAD_GO_BLEND_NS, from what we gave towards it and
  never under it, its stop from then on; (3) at once, the model as it is: its path 10 s ahead at or under LEAD_GO_MODEL_SPEED
  in one frame, another observed lead (a car comes in), the launch state ending (not allowed) or standing again after moving.
  Losing the lead after it left (20 m away, off to the side) does not end it.
- once per stop each, also over a reset (a short brake press); a stop is over once the car moves at MOVED_SPEED.
- the alert only (kova_drive10_1216, janpoo 2026-12-16 21:35:54 '2. A'): LeadGoState.departed also comes from its own evidence -
  lead_go.alert_lead (the lead seen up to LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M aside) leaving LEAD_GO_DEPARTURE_M at
  LEAD_GO_ALERT_DEPARTURE_MPS or more, over a new track number at or beyond the last one (lead_restart.py). Following the lead off,
  its ends and the launch take the evidence above only, so the target and the stop are as before.
Without `lead_go` (None) constrain is as it was.

Standing release confirm (kova_standrelease_1208, janpoo 2026-12-08 10:43:14 decision 1 A, 11:17:09 approved): standing and
allowed, the stop that comes in (the planner's; while following the lead off the other candidates') must stay off for the
reaction's stand_release_confirm_ns before the launch state lets the brakes go. Until then it gives the target as it comes in with
the stop request, as in a frame that stops (never 0: the plan feeds back as the next a_prev); the target at or under 0 too. On again
sooner, a reset (not allowed) or the car moving (MOVED_SPEED, the next standstill is a new stop): from the start; the standstill
flag flickering as the wheels start to turn neither holds again nor starts it over. The frame it lets go rises from where the stop
first went off, so the launch is the one without the wait, only later. The model's wish to go wavering about the 0.1 m/s^2 stop
line (log 000007f0 2026-12-08 08:23:11 / 08:25:19: off for 0.05-0.39 s) no longer lets the brakes go and grip again. 0 (the
default): as before. Rolling (not standing) and not allowed are as before.
KOVA: 서 있을 때 들어오는 '서라'가 이어서 칸의 시간(1~4칸 0.5초) 넘게 꺼져야 브레이크를 놓음(그동안 목표는 그대로·서라 참),
놓는 프레임은 처음 꺼진 때 값에서 칸별 오름 — 0.5초 늦게 같은 출발, 굴러가는 중·출발 상태 꺼짐은 그대로.
Since janpoo 2026-12-08 12:43:25 ('1. A 2. C'): the car moving at MOVED_SPEED while the stop is held lets go rising from where the
stop first went off as well (not from the held frame's target). A reaction with stand_release_jerk (level 1, without a rise limit)
rises at it after a held stop (every way above, also the target at or under 0, following the lead off and moving while held) until
it reaches what it gives without it, as before from then on; a launch without a held frame (rolling) is as before. None: as before.
KOVA: (12/08 12:43:25 1 A·2 C) 잡아 둔 동안 시속 1 km 넘게 움직여 놓아도 처음 꺼진 때 값에서 오름. 1칸은 잡아 둔 뒤 놓을 때
2칸 빠르기(2.0 m/s³)로 계획기 목표를 따라잡고, 따라잡은 뒤로는 지금 그대로(잡아 둔 프레임이 없던 출발은 지금 그대로).

Stopping creep hold (kova_creephold_1208, janpoo 2026-12-08 20:46:21 'A', 21:26:51 'A' = approved with decision 1 A): rolling
under CREEP_HOLD_SPEED (2 km/h) after CREEP_HOLD_SPEED or more in an allowed frame (since the last standstill, a reset or a let
go), the stop that comes in, once on, is held as at a standstill: it must stay off for the reaction's stand_release_confirm_ns
before it goes off (until then the target as it comes in with the stop request, never 0; on again sooner: from the start). One
clock with the standing release: standing in between goes on counting from where the stop first went off (no second wait) and
lets go rising from there as the standing release does; the standstill flag flickering neither ends nor restarts it. It ends
letting go after the confirm, at CREEP_HOLD_SPEED or more (as before) or with a reset (not allowed); the next one needs
CREEP_HOLD_SPEED again. Rolling all the way, the frame that lets go is the one without the hold, only later (no rise limit, no
catch-up). Launching (rolling after a standstill, CREEP_HOLD_SPEED not passed since) and a confirm of 0 are as before. The model's
stop wavering at 1 km/h (log 000007f2 2026-12-08 20:15:29.6-30.8: on 0.44 s, off 0.15 s, on 0.59 s, then off) no longer drops
the stop request while the car creeps on.
KOVA: (kova_creephold_1208) 시속 2 넘게 달리다 세우는 중 시속 2 밑에서 '서라'가 한 번 켜지면 0.5초 넘게 이어서 꺼져야 놓음(그동안
목표 그대로·서라 참), 서 있을 때 0.5초와 같은 시계(굴러가다 서도 처음 꺼진 때부터), 출발하는 중·시속 2 이상·출발 상태 꺼짐은 그대로.
"""
from dataclasses import dataclass
from enum import IntEnum
from math import isfinite, sqrt
from typing import NamedTuple

import numpy as np
from opendbc.car.interfaces import ACCEL_MAX

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, LeadDeparture, LeadObservation
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_ALERT_DEPARTURE_MPS  # KOVA kova_drive10_1216: 알림만의 출발 속도
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop as should_stop_at

RELEASE_SPEED_BP = (20.0 / 3.6, 40.0 / 3.6)  # m/s: the acceleration cap opens to ACCEL_MAX between these, done above
# The start hold counts from the planner's first wish to move; a target at or under 0 for this long starts it over (a
# shorter dip, radar noise behind a rolling lead, keeps it, so the hold is not restarted again and again).
GO_FORGET_NS = 500_000_000
# The car has moved (the creep cap ends, the next standstill is a new launch) from this speed, the planner's stop speed:
# the standstill flag flickers while the wheels start to turn, which must not start the hold again.
MOVED_SPEED = 0.3  # m/s
# KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A, 21:26:51 A): stopping from this speed or more, under it the stop that came in
# once is held until it has stayed off for stand_release_confirm_ns (the module text). KOVA: 시속 2 밑 세우는 중 '서라' 붙잡기 문턱.
CREEP_HOLD_SPEED = 2.0 / 3.6  # m/s
# Turns (janpoo 2026-11-30 2A): acceleration and lateral acceleration together at most this (m/s^2).
TURN_TOTAL_ACCEL = 2.0
# A turn starts from this lateral acceleration (m/s^2) or this path curvature (1/m, a 50 m radius: slow intersection
# turns have little lateral acceleration), and is over after TURN_EXIT_NS under both straight values.
TURN_ENTER_LAT_ACCEL = 1.0
TURN_ENTER_CURVATURE = 1.0 / 50.0
TURN_STRAIGHT_LAT_ACCEL = 0.5
TURN_STRAIGHT_CURVATURE = 1.0 / 100.0
TURN_EXIT_NS = 500_000_000
# Following the lead off (kova_leadgo_1207, see above): the model path goes from this planned speed 10 s ahead (m/s, over) for
# this long; it ends by this speed at the latest, the model candidate coming back over this time.
# KOVA: 앞차가 떠나고 모델 10초 뒤 속도 > 5 m/s 0.2초면 모델 후보만 빼고 출발, 늦어도 시속 10 km에 0.5초 걸쳐 모델로 돌아옴.
LEAD_GO_MODEL_SPEED = 5.0
LEAD_GO_MODEL_NS = 200_000_000
LEAD_GO_END_SPEED = 10.0 / 3.6
LEAD_GO_BLEND_NS = 500_000_000


@dataclass(frozen=True)
class TurnReaction:
  jerk: float | None            # m/s^3 at most while rising in a turn and after it until done; None: no limit
  accel_cap: float              # m/s^2 at most below RELEASE_SPEED_BP[0] in a turn and after it until done


@dataclass(frozen=True)
class LaunchReaction:
  start_hold_ns: int            # keep standing this long after the planner first wants to move
  lead_hold_ns: int | None      # after a stopped lead's confirmed departure; None: no wait on the lead
  creep_accel: float | None     # m/s^2 at most until the car moves; None: no limit
  jerk: float | None            # m/s^3 at most while rising (launch, and turn without `turn`); None: no limit
  accel_cap: float              # m/s^2 at most below RELEASE_SPEED_BP[0] (launch, and turn without `turn`)
  turn: TurnReaction | None = None  # the rise and cap from a turn on until done; None: the launch ones
  # KOVA kova_standrelease_1208 (janpoo 12/08 10:43:14 정할 것 1 A, 11:17:09 승인): standing, the stop that comes in must stay
  # off this long (ns) before the brakes go; 0: at once, as before. KOVA: 서 있을 때 서라가 이만큼 이어서 꺼져야 놓음(0 = 바로).
  stand_release_confirm_ns: int = 0
  # KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 2 C): m/s^3 at most after a held stop until the rise reaches what it
  # gives without it (level 1, no `jerk`); None: as before. KOVA: 잡아 둔 뒤 놓을 때 이 빠르기로 따라잡음(None = 지금 그대로).
  stand_release_jerk: float | None = None


class LaunchPhase(IntEnum):
  idle = 0
  stopped = 1
  hold = 2
  ramp = 3
  turn = 4


class LeadGoState(IntEnum):
  """longitudinalPlan.kovaLeadGo (kova_leadgo_1207)."""
  none = 0
  departed = 1   # the lead left while the model says stop and its path does not go: the alert only
  following = 2  # following the lead off without the model candidate (also while it comes back)


def lead_go_event(before: int, now: int):
  """kova_leadgo_1207: the onroad event selfdrived adds as longitudinalPlan.kovaLeadGo goes from `before` to `now` (its step
  before and this one): only as it changes to departed or to following, so each alert sounds once (the planner gives each state
  at most once per stop); None otherwise."""
  if now == before:
    return None
  if now == LeadGoState.departed:
    return log.OnroadEvent.EventName.kovaLeadDeparted
  if now == LeadGoState.following:
    return log.OnroadEvent.EventName.kovaLeadGo
  return None


class LeadGoInputs(NamedTuple):
  """The planner's candidates of this frame apart (kova_leadgo_1207): the model one and the lowest of the others."""
  model_accel: float           # the model candidate (after the free road and lane change raises)
  model_should_stop: bool
  others_accel: float          # the lowest other candidate: lead MPC, cruise, speed caps, approach, E1, E1 release
  others_should_stop: bool     # any of them stops
  model_end_speed: float = float('nan')  # modelV2.velocity.x[-1], m/s 10 s ahead (launch_runtime fills it; nan: unusable)
  # KOVA kova_drive10_1216: the lead seen for the 'lead departed' alert only (launch_runtime fills it; None: no alert evidence of its own)
  alert_lead: LeadObservation | None = None


def turn_accel_limit(lat_accel: float) -> float:
  """The acceleration left for speeding up while the car takes `lat_accel` m/s^2 sideways (never negative)."""
  lat = abs(lat_accel) if isfinite(lat_accel) else 0.0
  return sqrt(max(0.0, TURN_TOTAL_ACCEL ** 2 - lat ** 2))


def turn_entered(lat_accel: float, curvature: float) -> bool:
  """A turn starts (or goes on) at this lateral acceleration (m/s^2) or path curvature (1/m); an unusable value is none."""
  lat = abs(lat_accel) if isfinite(lat_accel) else 0.0
  curv = abs(curvature) if isfinite(curvature) else 0.0
  return lat >= TURN_ENTER_LAT_ACCEL or curv >= TURN_ENTER_CURVATURE


class LaunchProfile:
  def __init__(self, reaction: LaunchReaction):
    self.reaction = reaction
    self.departure = LeadDeparture()
    # kova_leadgo_1207: the lead leaving while the model says stop, and the marks that keep each alert to once per stop
    self.lead_go_departure = LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
    # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the alert's own evidence (slower, wider, further, over a renumbered lead)
    self.lead_go_alert_departure = LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS, follow_farther=True)
    self.lead_go_alerted = self.lead_go_went = False
    self.reset()

  def set_reaction(self, reaction: LaunchReaction) -> None:
    self.reaction = reaction

  def reset(self) -> None:
    self.phase = LaunchPhase.idle
    self.go_since: int | None = None
    self.idle_since: int | None = None
    self.lead_clear_since: int | None = None
    self.moved = False
    self.turning = False
    self.after_turn = False
    self.straight_since: int | None = None
    self.departure.reset()
    self._lead_go_reset()
    # KOVA kova_standrelease_1208: the standing release confirm from the start (since: the stop came in off, from: the rise base)
    # KOVA: 서 있을 때 놓기 확인을 처음부터(언제부터 꺼졌나·놓을 때 오름의 출발값).
    self.stand_release_since: int | None = None
    self.stand_release_from: float | None = None
    self.stand_released = False
    # KOVA kova_standrelease_1208 (12/08 12:43:25 정할 것 2 C): rising at stand_release_jerk after a held stop. KOVA: 따라잡는 중.
    self.stand_catch_up = False
    # KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A·21:26:51 A): the creep hold from the start (armed: CREEP_HOLD_SPEED passed in an
    # allowed frame since the last standstill, a reset or a let go; holding: the stop came in under it while stopping; stood: the car
    # stood since the stop went off). KOVA: 세우는 중 붙잡기를 처음부터(시속 2 지남·붙잡는 중·꺼진 뒤 섰나).
    self.creep_armed = False
    self.creep_holding = False
    self.creep_stood = False

  def _lead_go_end(self) -> None:
    """kova_leadgo_1207: no longer following the lead off (the model candidate as it is from now on)."""
    self.lead_go_following = False
    self.lead_go_track: int | None = None
    self.lead_go_blend_since: int | None = None
    self.lead_go_blend_from: float | None = None

  def _lead_go_reset(self) -> None:
    """kova_leadgo_1207: ended, the evidence forgotten; the once per stop marks stay (over a short brake press)."""
    self._lead_go_end()
    self.lead_go_alert = False
    self.lead_go_path_since: int | None = None
    self.lead_go_departure.reset()
    self.lead_go_alert_departure.reset()  # KOVA kova_drive10_1216
    self.lead_go_state = LeadGoState.none
    self.lead_go_model_used: bool | None = None  # None: the planner's own target; else from the candidates apart, the model lowest

  def _stop(self) -> None:
    self.phase = LaunchPhase.stopped
    self.go_since = self.idle_since = self.lead_clear_since = None
    self.moved = False
    self.turning = False
    self.after_turn = False
    self.straight_since = None
    self.departure.reset()
    self.stand_catch_up = False  # KOVA kova_standrelease_1208 (2 C): a new stop. KOVA: 새 정차면 따라잡기 끝.

  def _update_turn(self, lat_accel: float, curvature: float, now_ns: int) -> bool:
    lat = abs(lat_accel) if isfinite(lat_accel) else 0.0
    curv = abs(curvature) if isfinite(curvature) else 0.0
    if turn_entered(lat, curv):
      self.turning, self.straight_since = True, None
    elif self.turning and lat < TURN_STRAIGHT_LAT_ACCEL and curv < TURN_STRAIGHT_CURVATURE:
      self.straight_since = now_ns if self.straight_since is None else self.straight_since
      if now_ns - self.straight_since >= TURN_EXIT_NS:
        self.turning, self.straight_since = False, None
    else:
      self.straight_since = None
    return self.turning

  def rise_and_cap(self) -> tuple[float | None, float]:
    """(jerk, accel_cap) now: the reaction's `turn` ones from a turn on until done (after_turn), else the launch ones."""
    r = self.reaction
    if self.after_turn and r.turn is not None:
      return r.turn.jerk, r.turn.accel_cap
    return r.jerk, r.accel_cap

  def accel_limit(self, v_ego: float, previous_accel: float, dt: float, lat_accel: float | None = None) -> float:
    r = self.reaction
    jerk, accel_cap = self.rise_and_cap()
    limit = float(np.interp(v_ego, RELEASE_SPEED_BP, (accel_cap, ACCEL_MAX)))
    if r.creep_accel is not None and not self.moved:
      limit = min(limit, r.creep_accel)
    if lat_accel is not None:
      limit = min(limit, turn_accel_limit(lat_accel))
    if jerk is not None:
      limit = min(limit, max(previous_accel, 0.0) + jerk * dt)
    return limit

  def _released(self, now_ns: int) -> bool:
    r = self.reaction
    if now_ns - self.go_since < r.start_hold_ns:
      return False
    if r.lead_hold_ns is None or not self.departure.armed:
      return True
    return self.lead_clear_since is not None and now_ns - self.lead_clear_since >= r.lead_hold_ns

  def _stand_release(self, standing: bool, should_stop: bool, v_ego: float, previous_accel: float,
                     now_ns: int) -> tuple[bool, float | None]:
    """kova_standrelease_1208 (the module text): (the stop to go on with, the rise base of the frame that lets go or None).
    Standing with the stop off for less than stand_release_confirm_ns: the stop stays on. On again sooner, the car moving
    (MOVED_SPEED, as a new launch) or a reset (not allowed, before this): from the start. Once let go it stays so while the
    standstill flag flickers as the wheels start to turn (rolling under MOVED_SPEED is no new stop). A confirm of 0 changes nothing.
    Since 12/08 12:43:25 (1 A) moving at MOVED_SPEED while held lets go from where the stop first went off too; (2 C) letting go
    after a held frame starts the catch-up of a reaction with stand_release_jerk, the stop on again ends it.
    KOVA: 서 있고 서라가 꺼진 지 칸의 시간이 안 됐으면 서라 참 그대로, 됐으면 그 프레임에 놓고 처음 꺼진 때 값에서 오름,
    놓은 뒤 바퀴가 구르며 정차 표시가 깜빡여도 다시 안 잡음(서라 다시 참·시속 1 km 넘게 움직임·reset 이면 처음부터).
    (12:43:25) 잡아 둔 동안 시속 1 km 넘게 움직여 놓아도 처음 꺼진 때 값에서, 잡아 둔 뒤 놓으면 1칸 따라잡기 시작(서라 다시 참이면 끝).
    kova_creephold_1208: stopping under CREEP_HOLD_SPEED the creep hold decides first (_creep_hold), else as above.
    KOVA: (kova_creephold_1208) 세우는 중 시속 2 밑이면 붙잡기가 먼저 정하고, 아니면 위 그대로."""
    confirm = self.reaction.stand_release_confirm_ns
    # KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A·21:26:51 A): the stop held while stopping under 2 km/h (also over MOVED_SPEED).
    # KOVA: 세우는 중 시속 2 밑 '서라' 붙잡기(시속 1 km 넘어도) — 안 걸리면 아래 지금 그대로.
    creep = self._creep_hold(standing, should_stop, v_ego, previous_accel, now_ns, confirm)
    if creep is not None:
      return creep
    if confirm <= 0 or should_stop or v_ego >= MOVED_SPEED:
      # KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 1 A): moving while held lets go from where the stop first went off.
      # KOVA: 잡아 둔 동안 시속 1 km 넘게 움직여 놓을 때도 처음 꺼진 때 값에서 오름(앞 프레임 목표가 아님).
      base = None if should_stop else self.stand_release_from
      self.stand_release_since = self.stand_release_from = None
      self.stand_released = False
      if should_stop:
        self.stand_catch_up = False  # (2 C) the stop on again: the planner as it is. KOVA: 서라 다시 참이면 따라잡기 끝.
      self._catch_up_from(base)
      return should_stop, base
    if self.stand_released:
      return False, None
    if standing:
      if self.stand_release_since is None:
        # the frame before stopped (or the confirm starts here): the launch without the wait would rise from its output
        self.stand_release_since, self.stand_release_from = now_ns, float(previous_accel)
      if now_ns - self.stand_release_since < confirm:
        return True, None
    # confirmed standing, or rolling (no confirm while not standing): let go, this frame rising from where the stop went off
    self.stand_released = True
    base, self.stand_release_from = self.stand_release_from, None
    self._catch_up_from(base)
    return False, base

  def _catch_up_from(self, base: float | None) -> None:
    """KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 2 C): letting go after a held frame (base not None), a reaction with
    stand_release_jerk rises at it until it reaches what it gives without it. KOVA: 잡아 둔 뒤 놓으면 1칸은 2칸 빠르기로 따라잡기 시작."""
    if base is not None and self.reaction.stand_release_jerk is not None:
      self.stand_catch_up = True

  def _creep_hold(self, standing: bool, should_stop: bool, v_ego: float, previous_accel: float, now_ns: int,
                  confirm: int) -> tuple[bool, float | None] | None:
    """KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A, 21:26:51 A; the module text): (the stop to go on with, the rise base of the
    frame that lets go or None) while the creep hold decides this frame; None: not holding, the standing release as before.
    Armed at CREEP_HOLD_SPEED (allowed frames only: a reset ends it all), disarmed by a standstill without a hold and by letting go.
    Holding (it started rolling under CREEP_HOLD_SPEED with the stop on): the stop on keeps it on and starts the wait over, off it
    waits `confirm` from where it first went off, standing or rolling (MOVED_SPEED does not end it), then lets go: rising from where
    it went off when the car stood since (as the standing release, its catch-up too), else as the rolling frame without the hold.
    At CREEP_HOLD_SPEED or more it ends as before. A confirm of 0: nothing (as before).
    KOVA: 시속 2 이상을 지나면 준비, 서거나 놓으면 풀림. 준비된 채 시속 2 밑 굴러가며 '서라'가 켜지면 붙잡음 — 켜지면 처음부터,
    꺼지면 처음 꺼진 때부터 0.5초(서 있든 굴러가든 한 시계) 뒤 놓음. 사이에 섰으면 서 있을 때처럼, 내내 굴렀으면 그 프레임 그대로 놓음."""
    if confirm <= 0:
      self.creep_armed = self.creep_holding = self.creep_stood = False
      return None
    if v_ego >= CREEP_HOLD_SPEED:
      # 2 km/h or more: as before; a hold under way ends (rising from where the stop went off only if the car stood since, as the
      # standing release when the car moves). KOVA: 시속 2 이상은 지금 그대로, 붙잡던 것은 끝.
      self.creep_armed = True
      if self.creep_holding:
        self.creep_holding = False
        if not self.creep_stood:
          self.stand_release_from = None
        self.creep_stood = False
      return None
    if not self.creep_holding:
      if standing:
        self.creep_armed = False  # a standstill: launching is as before, the next hold needs 2 km/h again. KOVA: 서면 풀림.
        return None
      if not (self.creep_armed and should_stop):
        return None
      self.creep_holding = True  # stopping under 2 km/h and the stop came in. KOVA: 세우는 중 시속 2 밑 서라 → 붙잡음.
    if should_stop:
      # on (again): the stop goes on and the wait starts over. KOVA: 서라 참이면 그대로 참, 기다림은 처음부터.
      self.stand_release_since = self.stand_release_from = None
      self.stand_released = self.stand_catch_up = self.creep_stood = False
      return True, None
    if self.stand_release_since is None:
      self.stand_release_since, self.stand_release_from = now_ns, float(previous_accel)
    self.creep_stood = self.creep_stood or standing
    if now_ns - self.stand_release_since < confirm:
      return True, None
    # off for the confirm: let go; the next hold needs 2 km/h again. KOVA: 0.5초 채우면 놓음(다음 붙잡기는 시속 2 다시 지난 뒤).
    self.creep_holding = self.creep_armed = False
    self.stand_released = True
    base = self.stand_release_from if self.creep_stood else None
    self.stand_release_from = None
    self.creep_stood = False
    self._catch_up_from(base)
    return False, base

  def _lead_go_inputs(self, lead: LeadObservation | None, inputs: LeadGoInputs, *, allowed: bool, standing: bool, v_ego: float,
                      should_stop: bool, target_accel: float, previous_accel: float, now_ns: int) -> tuple[float, bool]:
    """kova_leadgo_1207: the target and stop the launch state takes in this frame (the module text, following the lead off)."""
    self.lead_go_model_used = None
    if v_ego >= MOVED_SPEED:  # the stop is over: the next one alerts and follows again
      self.lead_go_alerted = self.lead_go_went = self.lead_go_alert = False
    if not allowed:
      self._lead_go_reset()
      return target_accel, should_stop
    if standing and (self.phase == LaunchPhase.idle or (self.phase in (LaunchPhase.ramp, LaunchPhase.turn) and self.moved)):
      # standing anew (constrain stops the state below): what came before does not count
      self._lead_go_end()
      self.lead_go_departure.reset()
      self.lead_go_alert_departure.reset()  # KOVA kova_drive10_1216
    if standing:
      self.lead_go_departure.observe(lead, standing)
      self.lead_go_alert_departure.observe(inputs.alert_lead, standing)  # KOVA kova_drive10_1216: 알림만의 관찰
    end_speed = inputs.model_end_speed
    path_goes_now = isfinite(end_speed) and end_speed > LEAD_GO_MODEL_SPEED
    if not path_goes_now:
      self.lead_go_path_since = None
    elif self.lead_go_path_since is None:
      self.lead_go_path_since = now_ns
    path_goes = path_goes_now and now_ns - self.lead_go_path_since >= LEAD_GO_MODEL_NS
    if ((self.lead_go_following or self.lead_go_blend_since is not None) and
        (not path_goes_now or (lead is not None and lead.track_id != self.lead_go_track))):
      self._lead_go_end()  # (3) the model path stops again or another car came in: the model as it is, at once
    if not self.lead_go_following and self.lead_go_blend_since is None and standing and inputs.model_should_stop:
      if path_goes and not self.lead_go_went and self.lead_go_departure.confirmed:
        self.lead_go_following, self.lead_go_went, self.lead_go_alert = True, True, False
        self.lead_go_track = self.lead_go_departure.track.track_id
      # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the alert only also from its own evidence (never a departure)
      # KOVA: 알림만은 옛 증거 또는 알림 증거(0.5 m/s·옆 1.8 m·30 m·이어 봄)로 — 따라 출발은 위 옛 증거만
      elif not path_goes and not self.lead_go_alerted and (self.lead_go_departure.confirmed or self.lead_go_alert_departure.confirmed):
        self.lead_go_alerted = self.lead_go_alert = True
    if self.lead_go_following and v_ego >= LEAD_GO_END_SPEED:
      # (2) the model candidate comes back over LEAD_GO_BLEND_NS from what we gave in the frame before
      self.lead_go_following = False
      self.lead_go_blend_since, self.lead_go_blend_from = now_ns, float(previous_accel)
    if self.lead_go_blend_since is not None and now_ns - self.lead_go_blend_since >= LEAD_GO_BLEND_NS:
      self._lead_go_end()
    if self.lead_go_following:
      self.lead_go_state = LeadGoState.following
      self.lead_go_model_used = False
      return inputs.others_accel, inputs.others_should_stop
    if self.lead_go_blend_since is not None:
      self.lead_go_state = LeadGoState.following
      model, at_end = inputs.model_accel, self.lead_go_blend_from
      if model < at_end:
        model = at_end + (now_ns - self.lead_go_blend_since) / LEAD_GO_BLEND_NS * (model - at_end)
      self.lead_go_model_used = model < inputs.others_accel
      return min(inputs.others_accel, model), inputs.others_should_stop
    self.lead_go_state = LeadGoState.departed if self.lead_go_alert else LeadGoState.none
    return target_accel, should_stop

  def constrain(self, lead: LeadObservation | None, *, allowed: bool, standing: bool, v_ego: float, should_stop: bool,
                target_accel: float, previous_accel: float, now_ns: int, dt: float,
                lat_accel: float = 0.0, curvature: float = 0.0, lead_go: LeadGoInputs | None = None) -> tuple[float, bool]:
    """The launch state on the planner's target and stop; with `lead_go` also following the lead off (kova_leadgo_1207)."""
    if lead_go is None:
      return self._constrain(lead, allowed=allowed, standing=standing, v_ego=v_ego, should_stop=should_stop,
                             target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
                             lat_accel=lat_accel, curvature=curvature)
    target_accel, should_stop = self._lead_go_inputs(lead, lead_go, allowed=allowed, standing=standing, v_ego=v_ego,
                                                     should_stop=should_stop, target_accel=target_accel,
                                                     previous_accel=previous_accel, now_ns=now_ns)
    out, stop = self._constrain(lead, allowed=allowed, standing=standing, v_ego=v_ego, should_stop=should_stop,
                                target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
                                lat_accel=lat_accel, curvature=curvature)
    if self.lead_go_model_used is not None and not lead_go.model_should_stop and lead_go.model_accel >= out:
      self._lead_go_end()  # (1) the model asks for at least what we give: it is back from the next frame with the same value
    return out, stop

  def _constrain(self, lead: LeadObservation | None, *, allowed: bool, standing: bool, v_ego: float, should_stop: bool,
                 target_accel: float, previous_accel: float, now_ns: int, dt: float,
                 lat_accel: float = 0.0, curvature: float = 0.0) -> tuple[float, bool]:
    if not allowed:
      self.reset()
      return target_accel, should_stop
    # KOVA kova_standrelease_1208 (janpoo 12/08 10:43:14 정할 것 1 A, 11:17:09 승인): standing, the stop that comes in counts as on
    # until it has been off for the reaction's confirm (every way to let the brakes go below, the target as it comes in).
    # KOVA: 서 있을 때 서라가 0.5초 넘게 이어서 꺼져야 아래 놓는 길로 감(그전엔 서라 참·목표 그대로).
    should_stop, release_from = self._stand_release(standing, should_stop, v_ego, previous_accel, now_ns)
    if standing and (self.phase == LaunchPhase.idle or (self.phase in (LaunchPhase.ramp, LaunchPhase.turn) and self.moved)):
      self._stop()
    elif not standing:
      turning = self._update_turn(lat_accel, curvature, now_ns)
      if self.phase == LaunchPhase.idle:
        if not turning:
          return target_accel, should_stop
        self.moved = True  # a turn while driving: no launch hold or creep cap
      elif not turning and v_ego >= RELEASE_SPEED_BP[-1] and (not self.after_turn or should_stop or
                                                               target_accel <= self.accel_limit(v_ego, previous_accel, dt)):
        # after a turn, done once nothing is cut any more: no step from a rise still limited (a turn left above 40 km/h);
        # a launch ends at 40 km/h as approved
        self.reset()
        return target_accel, should_stop
      self.phase = LaunchPhase.turn if turning else LaunchPhase.ramp
      self.after_turn = self.after_turn or turning
      if v_ego >= MOVED_SPEED:
        self.moved = True

    waits_on_lead = self.reaction.lead_hold_ns is not None
    if not waits_on_lead:
      self.departure.reset()
      self.lead_clear_since = None
    elif standing:
      self.departure.observe(lead, standing)
      if not self.departure.moving:
        self.lead_clear_since = None

    # standing (also released but not yet rolling): hold while the planner wants to move and a hold is not over. The
    # holds count while the target stays positive, also when the planner's own stop flickers (a target under 0.1 m/s^2
    # at a standstill is a stop): otherwise holding at 0 would keep the next plan under 0.1 and restart the hold.
    if standing:
      if target_accel <= 0.0:
        if self.go_since is not None:
          self.idle_since = now_ns if self.idle_since is None else self.idle_since
          if now_ns - self.idle_since >= GO_FORGET_NS:
            self.go_since = self.idle_since = None
        self.phase = LaunchPhase.stopped if self.go_since is None else LaunchPhase.hold
        self.lead_clear_since = None
        # a stopped lead stands ahead: keep the stop request as the lead restart response did
        return target_accel, should_stop or (waits_on_lead and self.departure.armed)
      self.idle_since = None
      if self.go_since is None:
        self.go_since = now_ns
      if self.departure.confirmed and self.lead_clear_since is None:
        self.lead_clear_since = now_ns
      if not self._released(now_ns):
        self.phase = LaunchPhase.hold
        return 0.0, True
      self.phase = LaunchPhase.ramp

    if should_stop:
      return target_accel, should_stop
    turn_lat = lat_accel if self.phase == LaunchPhase.turn else None
    # KOVA kova_standrelease_1208: the frame that lets go after the confirm rises from where the stop first went off (as without it).
    # KOVA: 0.5초 채워 놓는 프레임은 서라가 처음 꺼진 때 값에서 칸별 오름(확인 없을 때와 같은 출발).
    rise_from = previous_accel if release_from is None else release_from
    out = min(target_accel, self.accel_limit(v_ego, rise_from, dt, turn_lat))
    # KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 2 C): after a held stop at most stand_release_jerk (level 1: level 2's
    # pace) until the rise reaches what it gives without it, then as before. KOVA: 1칸도 2칸 빠르기로 따라잡고 따라잡은 뒤로는 그대로.
    if self.stand_catch_up:
      caught = max(rise_from, 0.0) + self.reaction.stand_release_jerk * dt
      if caught >= out:
        self.stand_catch_up = False
      else:
        out = caught
    # lowered under the stop line: keep the stop request like the planner does for its own candidates (0.1 m/s^2 below
    # 0.3 m/s); before the car moves the line is the creep cap, so the brakes go only with the full creep acceleration
    # and a slow rise never stands on the slope with almost no acceleration (no roll back)
    r = self.reaction
    line = r.creep_accel if r.creep_accel is not None and not self.moved else None
    stop = out < target_accel and (should_stop_at(v_ego, out) or (line is not None and v_ego < 0.3 and out < line))
    return out, stop
