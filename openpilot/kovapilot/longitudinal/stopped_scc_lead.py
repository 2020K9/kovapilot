"""KOVA kova_sccport_1206 (janpoo 2026-12-06 13:29:52 '1. C / 2. A / 3. A', thread 정지차 인식·앞차 감속 안 함): C and E1.

Ported from carrot (ajouatom/openpilot) b32b2dc4 openpilot/selfdrive/carrot/radar_motion/primary.py:3561-3678 (_match_moving,
its SCC judgement: a), primary.py:1597-1627 (_stationary_vision_base_cost: b), controller.py:280-432 and :1449-1509 (the SCC
leadTwo: b) and controller.py:1076-1094 (the SCC fill: a) — MIT License, Copyright (c) 2018, Comma.ai, Inc.
c and d are KOVA's (kova_carrot23b_1206 (나) and (나')), not carrot's.

C — the stock camera SCC object as a lead, one path (no mode, no setting). Hyundai CAN-FD cars that build their SCC_CONTROL from
the camera frame publish the stock camera SCC object as one more radar point (opendbc hyundai/radar_interface.py SCC_TRACK_ID:
ACC_ObjDist and ACC_ObjRelSpd read with 12 bits). radard uses that point only through SccLead; the model match, the cut-in, the
low speed lead and the ordinary leadTwo never see it (without_scc). The camera lead is the model's leadsV3[0].
While radard has no lead matched to a radar track (a vision-only lead or no lead), the SCC point is leadOne, with its SCC
distance and speed,
  a  when it is slower than SCC_MAX_VLEAD and agrees with the camera lead in distance and speed (SccFill: carrot's fill), or
  c  when it stands (|vLead| under CLOSING_MAX_VLEAD) and a camera lead at least CLOSING_MIN_PROB likely and slower than vEgo by
     CLOSING_SPEED_MARGIN (a car closing in) is within max(CLOSING_DIST_REL x its distance, CLOSING_DIST_MIN) for SCC_LEAD_HOLD
     in a row, and from then on
  d  while it continues (within HOLD_MAX_JUMP of the frame before, standing), with or without that camera lead, until radard
     matches a radar track to the model lead, a takes it or the SCC point goes (ClosingScc) — gone for up to HOLD_MISS_FRAMES
     frames in a row it is held as last seen (kova_hold_1206).
  b  The SCC point slower than SCC_MAX_VLEAD with the camera lead supporting it for TWO_CONFIRM_FRAMES (gaps of up to
     TWO_SUPPORT_HOLD_FRAMES held, SccLeadTwo: carrot's SCC leadTwo) is leadTwo when it is more than TWO_CLOSER_MARGIN nearer than
     leadOne and not leadOne itself, unless leadTwo is nearer already.
c and d: the camera can read a standing car as a moving one, so a never matches it — Ioniq 9 drive 000007df (2026-12-05
20:23:35.65): the camera SCC object had a standing car 77.5 m ahead that group 3 did not report while the model saw it at 40-58
km/h (prob 0.1-0.6); the driver braked at 57 m with -5.0 m/s^2.
KOVA: 레이더로 맞춘 앞차가 없을 때만 순정 카메라 SCC 물체를 — 카메라 앞차와 거리·속도가 맞으면(a, carrot 2번) 또는 서 있는데 카메라가
다가오는 차로 보면(c, KOVA) 첫째 앞차, c로 잡은 뒤엔 이어지는 동안 쥠(d, KOVA), 카메라가 받쳐 주면 둘째 앞차(b, carrot 2번).
d 는 SCC 점이 0.1초(2프레임)까지 빠져도 마지막 값으로 쥠(kova_hold_1206, 정할 것 1 B).

E1 — braking for that lead when it is close to a collision. With the SCC lead (leadOne from a, c or d), the deceleration that
stops the car BRAKE_STOP_MARGIN before it, (vEgo - vLead)^2 / (2 (dRel - BRAKE_STOP_MARGIN)), at BRAKE_ON_DECEL or more starts
it; it ends when that stays under BRAKE_OFF_DECEL for BRAKE_OFF_TIME, the lead is no SCC lead any more, or the car stands
(StoppedLeadBrake). While it is on, the planner raises the existing forward collision warning (longitudinalPlan.fcw: the
same alert and rules as the MPC warning) and puts ACCEL_MIN (-3.5 m/s^2) into its candidates, and with longitudinal active
controlsd sets carControl.kovaStoppedLeadBrake: the Hyundai CAN-FD SCC request then goes down at jerk 10 with
JerkLowerLimit 10 (opendbc hyundaicanfd.py). When it ends, the warning and that flag go at once and the plan goes from its E1
value to the ordinary plan in a straight line over BRAKE_RELEASE_TIME, never above the ordinary plan (BrakeRelease). Limits, panda,
the MPC warning, the MPC and the settings are unchanged.
kova_e1side_1206 (janpoo 2026-12-06 15:06:03 '5. B'): BrakeRelease (before, the plan went up
by 0.9-1.2 m/s^2 in the frame E1 ended, kova_stopaeb2_1206 simulation).
KOVA: SCC 앞차(첫째 앞차) 2 m 앞에 서는 데 2.5 m/s² 넘게 필요하면 기존 충돌 경고 + -3.5 후보 + 그때만 저크 10(2.0 밑 0.5초·SCC 앞차
아님·섬이면 풀림). 풀리면 경고·깃발은 그 프레임에 끄고 계획은 0.2초에 걸쳐 보통 계획으로(보통 계획보다 덜 줄이지 않음). 둘째
앞차(b)로는 안 켬, 시속 10 km 밑에서도 켬.
"""
import math
from typing import NamedTuple

from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from openpilot.common.realtime import DT_MDL

RADAR_TO_CAMERA = 1.52  # m, the radar is ahead of the model frame origin (selfdrive/controls/radard.py)

SCC_MAX_VLEAD = 5.0  # m/s, a and b take the SCC point only under this (carrot LOW_SPEED_SCC_MAX_VLEAD_MPS, SCC_LEAD_TWO_MAX_VLEAD_MPS)

# a — the fill (carrot primary.py:22-31 and _match_moving)
FILL_MIN_PROB = 0.40  # camera lead prob (VISION_LEAD_MIN_PROB)
FILL_HOLD_MIN_PROB = 0.35  # above this a matched SCC point stays (VISION_LEAD_HOLD_MIN_PROB) ...
FILL_HOLD_MAX_FRAMES = 10  # ... for this many frames in a row (VISION_LEAD_HOLD_MAX_FRAMES)
FILL_DIST_MIN = 5.0  # m
FILL_DIST_REL = 0.25  # of the camera distance
FILL_XSTD_SIGMA = 2.5  # VISION_MATCH_XSTD_SIGMA
FILL_XSTD_MAX = 15.0  # m, VISION_MATCH_XSTD_MAX_M
FILL_DIST_HYSTERESIS = 2.0  # m more for a matched SCC point (VISION_MATCH_DISTANCE_HYSTERESIS_M)
FILL_MAX_DIST_ERROR = 15.0  # m, never more (VISION_RADAR_MAX_DISTANCE_ERROR_M)
FILL_SPEED_MIN = 5.0  # m/s
FILL_MOVING_VLEAD = 3.0  # m/s: an SCC point faster than this may be off by max(3 x the speed tolerance, 20 m/s)
FILL_MOVING_SPEED_FACTOR = 3.0
FILL_MOVING_SPEED_MIN = 20.0  # m/s
FILL_MIN_SCORE = 1.0e-4  # for a new match (VISION_MATCH_FRESH_MIN_SCORE)
FILL_MIN_DREL = 0.5  # m
FILL_MAX_DREL = 180.0  # m

# b — leadTwo (carrot controller.py:80-105, primary.py:45·76-77·124-127, lead_selection.py:23-24)
TWO_MIN_DREL = 0.8  # m
TWO_MAX_DREL = 150.0  # m
TWO_MIN_PROB = 0.40  # camera lead prob (STATIONARY_VISION_MIN_PROB)
TWO_MAX_SPEED_DELTA = 20.0  # m/s (STATIONARY_TRUSTED_MAX_VISION_SPEED_DELTA_MPS, SCC)
TWO_DIST_MIN = 6.0  # m
TWO_DIST_REL = 0.30  # of the camera distance (STATIONARY_VISION_DISTANCE_FRACTION)
TWO_DIST_MAX = 15.0  # m (STATIONARY_VISION_DISTANCE_MAX_M)
TWO_XSTD_SIGMA = 3.0
TWO_CONFIRM_FRAMES = 3  # 0.15 s after the first supported frame (SCC_LEAD_TWO_CONFIRMATION_S at 20 Hz)
TWO_SUPPORT_HOLD_FRAMES = 2  # 0.10 s without support held once confirmed (SCC_LEAD_TWO_SUPPORT_HOLD_S)
TWO_MAX_POSITION_ERROR = 3.0  # m from the frame before, moved by its vRel (SCC_LEAD_TWO_MAX_POSITION_ERROR_M)
TWO_MAX_SPEED_JUMP = 2.0  # m/s (SCC_LEAD_TWO_MAX_SPEED_JUMP_MPS)
TWO_PRIMARY_DREL = 5.0  # m: a camera lead on a radar leadOne this far away (or ...) supports no SCC leadTwo,
TWO_PRIMARY_VLEAD = 3.0  # m/s ... this much faster or slower; also the overlap with leadOne (SCC_PRIMARY_DUPLICATE_MAX_*)
TWO_DUPLICATE_DREL = 3.5  # m and ...
TWO_DUPLICATE_YREL = 1.8  # m: the same object as leadOne (PRIMARY_DUPLICATE_MAX_*)
TWO_CLOSER_MARGIN = 1.0  # m nearer than leadOne (SCC_PRIMARY_CLOSER_MARGIN_M)

# c, d — KOVA (kova_carrot23b_1206 carrot_v.diff _kova_closing_scc, carrot_v2.diff)
CLOSING_MAX_VLEAD = 4.0  # m/s |vLead|: standing or slow
CLOSING_MIN_DREL = 0.8  # m
CLOSING_MIN_PROB = 0.3  # camera lead prob
CLOSING_SPEED_MARGIN = 3.0  # m/s: the camera lead slower than vEgo by this (closing in)
CLOSING_DIST_REL = 0.25  # of the SCC distance
CLOSING_DIST_MIN = 10.0  # m
SCC_LEAD_HOLD = 0.25  # s in a row (radard frames)
HOLD_MAX_JUMP = 3.0  # m from the frame before
HOLD_MISS_FRAMES = 2  # d holds through this many frames in a row without its SCC point (0.10 s; kova_hold_1206, 정할 것 1 B)

# E1
BRAKE_STOP_MARGIN = 2.0  # m before the lead
BRAKE_ON_DECEL = 2.5  # m/s^2
BRAKE_OFF_DECEL = 2.0  # m/s^2
BRAKE_OFF_TIME = 0.5  # s
BRAKE_RELEASE_TIME = 0.2  # s from the E1 plan to the ordinary plan once E1 ends (kova_e1side_1206, janpoo 15:06:03 '5. B')


def is_scc_track(track_id) -> bool:
  return int(track_id) == SCC_TRACK_ID


def without_scc(tracks: dict) -> dict:
  """radard tracks without the SCC point (the same dict when there is none)."""
  if SCC_TRACK_ID not in tracks:
    return tracks
  return {k: v for k, v in tracks.items() if k != SCC_TRACK_ID}


def without_scc_points(points):
  """radarTracks points without the SCC point (the same list when there is none)."""
  if not any(is_scc_track(p.trackId) for p in points):
    return points
  return [p for p in points if not is_scc_track(p.trackId)]


class CameraLead(NamedTuple):
  prob: float
  d_rel: float  # m, radar distance (x - RADAR_TO_CAMERA)
  v: float  # m/s over the ground
  x_std: float
  v_std: float


def _first(values, default=None):
  if not len(values) or not math.isfinite(values[0]):
    return default
  return float(values[0])


def camera_lead(lead_msg) -> CameraLead | None:
  """The model lead (leadsV3[0]) as carrot reads it (primary.py vision_lead_from_model); None past the bumper or without values."""
  x, v = _first(lead_msg.x), _first(lead_msg.v)
  if x is None or v is None or not len(lead_msg.y) or x - RADAR_TO_CAMERA <= 0.5:
    return None
  prob = float(lead_msg.prob) if math.isfinite(lead_msg.prob) else 0.0
  return CameraLead(prob, x - RADAR_TO_CAMERA, v, _first(lead_msg.xStd, 1.0), _first(lead_msg.vStd, 1.0))


def _laplacian(value: float, mean: float, scale: float) -> float:
  scale = max(abs(scale), 0.1)
  return math.exp(-abs(value - mean) / scale) / (2.0 * scale)


def fill_matches(track, cam: CameraLead, matched: bool) -> bool:
  """a: carrot's _match_moving for the SCC point — distance under max(FILL_DIST_MIN, FILL_DIST_REL x the camera distance,
  min(FILL_XSTD_MAX, FILL_XSTD_SIGMA x xStd)) (FILL_DIST_HYSTERESIS more when matched) and FILL_MAX_DIST_ERROR at most, speed under
  max(FILL_SPEED_MIN, |camera speed| x (0.3 + 0.2 x clip((prob - 0.8) / 0.18, 0, 1))), a new match scoring FILL_MIN_SCORE."""
  if not (track.vLead < SCC_MAX_VLEAD and FILL_MIN_DREL < track.dRel < FILL_MAX_DREL):
    return False
  speed_tolerance = max(FILL_SPEED_MIN, abs(cam.v) * (0.3 + 0.2 * min(max((cam.prob - 0.8) / 0.18, 0.0), 1.0)))
  distance_tolerance = max(FILL_DIST_MIN, cam.d_rel * FILL_DIST_REL, min(FILL_XSTD_MAX, abs(cam.x_std) * FILL_XSTD_SIGMA))
  distance_error = abs(track.dRel - cam.d_rel)
  speed_error = abs(track.vLead - cam.v)
  if not matched and _laplacian(track.dRel, cam.d_rel, cam.x_std) * _laplacian(track.vLead, cam.v, cam.v_std) < FILL_MIN_SCORE:
    return False
  if distance_error > FILL_MAX_DIST_ERROR or distance_error >= distance_tolerance + (FILL_DIST_HYSTERESIS if matched else 0.0):
    return False
  return speed_error < speed_tolerance or (track.vLead > FILL_MOVING_VLEAD and
                                           speed_error < max(speed_tolerance * FILL_MOVING_SPEED_FACTOR, FILL_MOVING_SPEED_MIN))


class SccFill:
  """a: the SCC point leads while it matches the camera lead at FILL_MIN_PROB (once matched above FILL_HOLD_MIN_PROB for
  FILL_HOLD_MAX_FRAMES frames)."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.matched = False
    self.hold_frames = 0

  def update(self, track, cam: CameraLead | None) -> bool:
    high = cam is not None and cam.prob >= FILL_MIN_PROB
    holding = (cam is not None and not high and cam.prob > FILL_HOLD_MIN_PROB and self.matched and
               self.hold_frames < FILL_HOLD_MAX_FRAMES)
    if not (high or holding) or track is None or not fill_matches(track, cam, self.matched):
      self.reset()
      return False
    self.hold_frames = self.hold_frames + 1 if holding else 0
    self.matched = True
    return True


class ClosingScc:
  """c and d (KOVA): a standing SCC point the camera sees a car closing in near, SCC_LEAD_HOLD in a row; then held while it continues,
  also through up to HOLD_MISS_FRAMES frames in a row without it: leadOne as last seen (as SccLeadTwo goes on with its object through
  up to TWO_SUPPORT_HOLD_FRAMES frames without support), the c count kept (kova_hold_1206)."""

  def __init__(self, dt: float = DT_MDL):
    self.need = max(1, round(SCC_LEAD_HOLD / dt))
    self.reset()

  def reset(self):
    self.frames = 0
    self.held = None  # dRel of the held SCC point the frame before
    self.track = None  # the held SCC point (as last seen while it is missing)
    self.missed = 0  # frames in a row without the held SCC point

  def update(self, track, cam: CameraLead | None, v_ego: float) -> bool:
    if track is None and self.held is not None and self.missed < HOLD_MISS_FRAMES:
      self.missed += 1
      return True
    self.missed = 0
    standing = track is not None and track.dRel > CLOSING_MIN_DREL and abs(track.vLead) < CLOSING_MAX_VLEAD
    ok = (standing and cam is not None and cam.prob >= CLOSING_MIN_PROB and cam.v < v_ego - CLOSING_SPEED_MARGIN and
          abs(track.dRel - cam.d_rel) <= max(CLOSING_DIST_REL * track.dRel, CLOSING_DIST_MIN))
    self.frames = self.frames + 1 if ok else 0
    if self.held is not None and standing and abs(track.dRel - self.held) <= HOLD_MAX_JUMP:
      self.held = float(track.dRel)
      self.track = track
      return True
    self.held = None
    self.track = None
    if ok and self.frames >= self.need:
      self.held = float(track.dRel)
      self.track = track
      return True
    return False


def two_supported(track, cam: CameraLead | None, lead_one: dict) -> bool:
  """b: carrot's camera support for the SCC leadTwo (_stationary_vision_base_cost; SCC has no lateral) that a camera lead on a
  distinct radar leadOne does not give."""
  if cam is None or cam.prob < TWO_MIN_PROB or abs(track.vLead - cam.v) > TWO_MAX_SPEED_DELTA:
    return False
  gate = max(TWO_DIST_MIN, min(TWO_DIST_MAX, cam.d_rel * TWO_DIST_REL), min(TWO_DIST_MAX, abs(cam.x_std) * TWO_XSTD_SIGMA))
  if abs(track.dRel - cam.d_rel) > gate:
    return False
  return not (lead_one.get('present') and lead_one.get('radar') and lead_one.get('modelProb', 0.0) >= TWO_MIN_PROB and
              (abs(track.dRel - lead_one['dRel']) > TWO_PRIMARY_DREL or abs(track.vLead - lead_one['vLead']) > TWO_PRIMARY_VLEAD))


def two_can_compete(track, lead_one: dict) -> bool:
  """b: not leadOne itself (same track, or within TWO_DUPLICATE_DREL and TWO_DUPLICATE_YREL), no overlap with it
  (TWO_PRIMARY_DREL and TWO_PRIMARY_VLEAD) and more than TWO_CLOSER_MARGIN nearer."""
  if not lead_one.get('present'):
    return True
  if is_scc_track(lead_one.get('radarTrackId', -1)) or (abs(track.dRel - lead_one['dRel']) < TWO_DUPLICATE_DREL and
                                                       abs(track.yRel - lead_one['yRel']) < TWO_DUPLICATE_YREL):
    return False
  if abs(track.dRel - lead_one['dRel']) <= TWO_PRIMARY_DREL and abs(track.vLead - lead_one['vLead']) <= TWO_PRIMARY_VLEAD:
    return False
  return track.dRel + TWO_CLOSER_MARGIN < lead_one['dRel']


class SccLeadTwo:
  """b: the SCC point with camera support for TWO_CONFIRM_FRAMES (continuous: TWO_MAX_POSITION_ERROR, TWO_MAX_SPEED_JUMP); once
  confirmed, up to TWO_SUPPORT_HOLD_FRAMES without support are held."""

  def __init__(self):
    self.frame = 0
    self.reset()

  def reset(self):
    self.since = None
    self.last = None
    self.last_support = None
    self.confirmed = False

  def update(self, track, cam: CameraLead | None, lead_one: dict) -> bool:
    self.frame += 1
    if track is None or not (TWO_MIN_DREL < track.dRel <= TWO_MAX_DREL and track.vLead < SCC_MAX_VLEAD):
      self.reset()
      return False
    if self.last is not None:
      d_rel, v_rel, v_lead = self.last
      if abs(track.dRel - (d_rel + v_rel * DT_MDL)) > TWO_MAX_POSITION_ERROR or abs(track.vLead - v_lead) > TWO_MAX_SPEED_JUMP:
        self.reset()
    if two_supported(track, cam, lead_one):
      self.last_support = self.frame
    elif not self.confirmed or self.last_support is None or self.frame - self.last_support > TWO_SUPPORT_HOLD_FRAMES:
      self.reset()
      return False
    if self.since is None:
      self.since = self.frame
    self.last = (float(track.dRel), float(track.vRel), float(track.vLead))
    if self.frame - self.since < TWO_CONFIRM_FRAMES:
      return False
    self.confirmed = True
    return True


class SccLead:
  """C for radard: lead_one (a, c, d) once per frame in get_lead, lead_two (b) once per frame after it."""

  def __init__(self, dt: float = DT_MDL):
    self.fill = SccFill()
    self.closing = ClosingScc(dt)
    self.two = SccLeadTwo()

  def lead_one(self, track, lead_msg, v_ego: float, radar_lead: bool):
    """The SCC track as leadOne or None; radar_lead: radard matched a radar track to the model lead (that lead stays)."""
    if radar_lead:
      self.fill.reset()
      self.closing.reset()
      return None
    cam = camera_lead(lead_msg)
    if self.fill.update(track, cam):
      self.closing.reset()
      return track
    return self.closing.track if self.closing.update(track, cam, v_ego) else None

  def lead_two(self, track, lead_msg, lead_one: dict) -> bool:
    """True when the SCC track may be leadTwo (radard keeps a nearer leadTwo)."""
    return self.two.update(track, camera_lead(lead_msg), lead_one) and two_can_compete(track, lead_one)


def is_scc_lead(lead) -> bool:
  """radarState lead from the SCC point (it leads only through SccLead)."""
  return bool(lead.present and lead.radar and is_scc_track(lead.radarTrackId))


def stop_decel(v_ego: float, v_lead: float, d_rel: float) -> float:
  """m/s^2 to stop BRAKE_STOP_MARGIN before the lead: (vEgo - vLead)^2 / (2 (dRel - margin)), 0 when not closing."""
  closing = v_ego - v_lead
  if closing <= 0.0:
    return 0.0
  room = d_rel - BRAKE_STOP_MARGIN
  return math.inf if room <= 0.0 else closing ** 2 / (2.0 * room)


class StoppedLeadBrake:
  """E1: on at BRAKE_ON_DECEL with the SCC lead; off under BRAKE_OFF_DECEL for BRAKE_OFF_TIME, without the SCC lead, standing."""

  def __init__(self, dt: float = DT_MDL):
    self.off_frames = max(1, round(BRAKE_OFF_TIME / dt))
    self.active = False
    self.below = 0
    self.decel = 0.0

  def update(self, lead, v_ego: float, standstill: bool) -> bool:
    scc = is_scc_lead(lead)
    self.decel = stop_decel(v_ego, lead.vLead, lead.dRel) if scc else 0.0
    if not scc or standstill:
      self.active = False
      self.below = 0
    elif self.active:
      self.below = self.below + 1 if self.decel < BRAKE_OFF_DECEL else 0
      if self.below >= self.off_frames:
        self.active = False
        self.below = 0
    elif self.decel >= BRAKE_ON_DECEL:
      self.active = True
      self.below = 0
    return self.active


class BrakeRelease:
  """kova_e1side_1206 (janpoo 2026-12-06 15:06:03 '5. B'): E1 released over BRAKE_RELEASE_TIME. From the frame E1 ends (time 0)
  the plan is min(ordinary, at_end + time / BRAKE_RELEASE_TIME x (ordinary - at_end)) — at_end the plan of the last E1 frame,
  ordinary the lowest other planner candidate of the frame — and from BRAKE_RELEASE_TIME on the ordinary plan: never less braking
  than the ordinary plan, E1 again at once (its ACCEL_MIN candidate), on to the end without a lead. Nothing without openpilot
  longitudinal or with the planner reset (E1 puts no candidate then either).
  KOVA: E1 이 풀린 프레임(0초)부터 0.2초 동안 계획 = min(보통 계획, 풀릴 때 값 + 지난 시간 / 0.2초 x (보통 계획 - 풀릴 때 값))."""

  def __init__(self, dt: float = DT_MDL):
    self.frames = max(1, round(BRAKE_RELEASE_TIME / dt))
    self.braking = False
    self.at_end = None  # the plan of the last E1 frame, while releasing
    self.frame = 0  # frames since E1 ended

  def update(self, braking: bool, a_prev: float, a_ordinary: float, planned: bool) -> float | None:
    """braking: E1 puts ACCEL_MIN in this frame; a_prev: the plan of the frame before; a_ordinary: the lowest other candidate;
    planned: openpilot longitudinal without a planner reset. The release candidate, None without one."""
    if braking or not planned:
      self.at_end = None
    elif self.braking:  # E1 ended this frame
      self.at_end, self.frame = float(a_prev), 0
    elif self.at_end is not None:
      self.frame += 1
      if self.frame >= self.frames:
        self.at_end = None
    self.braking = braking and planned
    if self.at_end is None:
      return None
    return min(a_ordinary, self.at_end + self.frame / self.frames * (a_ordinary - self.at_end))
