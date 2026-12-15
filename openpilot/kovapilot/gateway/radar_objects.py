"""Radar vehicles around the car for the KovaLink road view (telemetry `objects`).

The comma screen draws nothing new; the app road view already draws `objects` as vehicles. Only cars whose radar
tracks are current and error free send them: no radarTracks, stale tracks or a radar error leave `objects` out of the
frame, as before. Cars without radar publish empty radarTracks, so their list stays empty. The checks are the ones the
radar lane change block (kovapilot/lateral/auto_lane_change.py) and the radar cut-in
(kovapilot/longitudinal/radar_cut_in.py) already use, no new thresholds:
- the radard leads (radarState leadOne, leadTwo) matched to a radar track: own lane, always sent, leadOne as the lead
- other tracks only within CUT_IN_MAX_DIST (40 m), where the radar lateral position is good to a lane, moving over
  the ground (not radar_object_stationary, 2.0 m/s) and in RADAR_HOLD_FRAMES radarTracks messages in a row (0.15 s)
- lane: left or right as side_radar_objects (0.5 m past the current lane line up to the lane width plus 1.0 m), own
  lane between the current lane lines; tracks in neither (on a line) or without lane lines are not sent
Coordinates as the app frame: distanceMeters = radar dRel (front bumper to the vehicle rear), leftMeters = radar yRel
(left positive), relativeSpeedMps = radar vRel.

Confirmed non-lead crossings can be displayed outside the lane filter. Their optional motion fields describe estimated
ground heading and speed for the renderer, while the lane field keeps the legacy values.

On cars that send the stock rear cells (carState.sideCells, Hyundai CAN-FD CCNC_0x162) a car in the left or right rear
cell is added while the cells are trusted (side_cells_trusted: stock HDA on, frames fresh; janpoo 2026-11-28 "4. 응").
The cell distance is approximate (no speed, ends at 25.0 m), so these are marked approximate and placed simply: one
REAR_CELL_VEHICLE_LENGTH car whose front is the cell distance behind an REAR_CELL_EGO_LENGTH ego, in the middle of the
next lane (REAR_CELL_LEFT), relative speed 0, no moving flag. Their ids are negative (radar track ids never are).

Blind-spot car (kova_surround_1130, janpoo 2026-11-30 07:28 "측후방 감지 표시와 측후방 칸에 객체가 잡혔을 때부터 차량이 보이지
않고 지나쳐 갈때 보였고"): the front radar does not see a car beside or behind, and on roads where the stock camera leaves
the rear cells empty nothing else reports it, so the car left the road view while the blind-spot monitor was on and came
back only when it passed (rlog 000007b5 2026-11-30: 843 left and 740 right blind-spot frames in motion, rear cells
empty in every frame; segment 2 39.8 s to 45.3 s left warning on, no left object until the car appeared at radar dRel 0).
While the car's blind-spot monitor is fresh and on for a side and no radar track of that side is beside or behind the ego
(distanceMeters <= BLIND_SPOT_BESIDE), one approximate car of that side is sent: front BLIND_SPOT_FRONT behind the
ego front bumper (beside the ego's rear half), REAR_CELL_VEHICLE_LENGTH long, in the middle of the next lane, relative
speed 0, ids BLIND_SPOT_IDS. The warning has no position: the place is fixed, inside the zone the app highlights (scene
director blindSpotObject: 7 m behind the ego to its front bumper) and within the 6 m behind the ego the chase view still
draws. A rear cell car of that side within that zone (cell distance <= BLIND_SPOT_ZONE_BEHIND) is the same car and is
left out then; farther rear cell cars stay.
"""
import math

import numpy as np

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.gateway.cross_traffic import CrossTraffic
from openpilot.kovapilot.lateral.auto_lane_change import (RADAR_HOLD_FRAMES, RADAR_TO_CAMERA, radar_object_stationary,
                                                          radar_points, rear_cell, side_cells_trusted, side_radar_objects)
from openpilot.kovapilot.longitudinal.radar_cut_in import CUT_IN_MAX_DIST

LANE_EGO, LANE_LEFT, LANE_RIGHT = "ego", "left", "right"
SIDE_LANES = ((0, LANE_LEFT), (1, LANE_RIGHT))  # auto_lane_change side order
REAR_CELL_IDS = (-1, -2)  # left, right rear cell
REAR_CELL_EGO_LENGTH = 5.0  # m, approximate: the app measures from the front bumper, the cell from the rear
REAR_CELL_VEHICLE_LENGTH = 4.6  # m, the app's default vehicle length
REAR_CELL_LEFT = 3.5  # m from the ego centre to the middle of the next lane (the raw cell lateral is not used)
BLIND_SPOT_IDS = (-3, -4)  # left, right blind-spot car
BLIND_SPOT_FRONT = 1.0  # m, its front behind the ego front bumper: rear at -5.6 m, inside the chase view's 6 m
BLIND_SPOT_BESIDE = 0.5  # m: a radar track at or behind this distanceMeters is the car beside (radar dRel 0 there)
BLIND_SPOT_ZONE_BEHIND = 7.0  # m behind the ego rear: the app's blind-spot zone; a rear cell car within it is the same car


def rear_cell_objects(sm, now_ns) -> list[dict]:
  """Cars in the stock rear cells for `objects`; empty without fresh carState or trusted cells."""
  if not fresh_message(sm, now_ns, "carState"):
    return []
  car = sm["carState"]
  if not side_cells_trusted(car):
    return []
  objects = []
  for side, lane in SIDE_LANES:
    cell = rear_cell(car, side)
    distance = float(cell.distance)
    if not cell.detected or not math.isfinite(distance) or distance < 0.0:
      continue
    objects.append({"id": REAR_CELL_IDS[side], "kind": "vehicle",
                    "distanceMeters": round(-(REAR_CELL_EGO_LENGTH + distance + REAR_CELL_VEHICLE_LENGTH), 2),
                    "leftMeters": REAR_CELL_LEFT if side == 0 else -REAR_CELL_LEFT, "relativeSpeedMps": 0.0,
                    "lengthMeters": REAR_CELL_VEHICLE_LENGTH, "lane": lane, "isLead": False, "approximate": True})
  return objects


def blind_spot_sides(sm, now_ns) -> tuple[bool, bool]:
  """(left, right): the car's blind-spot monitor is fresh and on for that side; False without fresh carState."""
  if not fresh_message(sm, now_ns, "carState"):
    return False, False
  car = sm["carState"]
  if not bool(getattr(car, "blindspotFresh", False)):
    return False, False
  return bool(car.leftBlindspot), bool(car.rightBlindspot)


def blind_spot_objects(objects: list[dict], sides: tuple[bool, bool]) -> list[dict]:
  """objects with one approximate car per side whose blind-spot monitor is on and that has no radar track beside or behind
  the ego; rear cell cars of that side within BLIND_SPOT_ZONE_BEHIND are the same car and are left out."""
  out = list(objects)
  for side, lane in SIDE_LANES:
    if not sides[side]:
      continue
    side_objects = [o for o in out if o.get("lane") == lane]
    if any(o["id"] >= 0 and o["distanceMeters"] <= BLIND_SPOT_BESIDE for o in side_objects):
      continue
    zone_rear = -(REAR_CELL_EGO_LENGTH + BLIND_SPOT_ZONE_BEHIND + REAR_CELL_VEHICLE_LENGTH)
    out = [o for o in out if not (o.get("lane") == lane and o["id"] == REAR_CELL_IDS[side] and o["distanceMeters"] >= zone_rear)]
    out.append({"id": BLIND_SPOT_IDS[side], "kind": "vehicle",
                "distanceMeters": round(-(BLIND_SPOT_FRONT + REAR_CELL_VEHICLE_LENGTH), 2),
                "leftMeters": REAR_CELL_LEFT if side == 0 else -REAR_CELL_LEFT, "relativeSpeedMps": 0.0,
                "lengthMeters": REAR_CELL_VEHICLE_LENGTH, "lane": lane, "isLead": False, "approximate": True,
                "blindSpot": True})
  return out


def _lane_lines(model):
  lines = getattr(model, "laneLines", None) if model is not None else None
  if lines is None or len(lines) < 4 or len(lines[1].x) == 0 or len(lines[2].x) == 0:
    return None
  return lines


def point_lane(point, model) -> str | None:
  """ego, left, right or None (on a lane line, or no current lane lines)."""
  lines = _lane_lines(model)
  if lines is None:
    return None
  x = point.dRel + RADAR_TO_CAMERA
  left, right = float(np.interp(x, lines[1].x, lines[1].y)), float(np.interp(x, lines[2].x, lines[2].y))
  if min(left, right) <= -point.yRel <= max(left, right):  # radar yRel grows to the left, modelV2 y to the right
    return LANE_EGO
  for side, name in SIDE_LANES:
    if side_radar_objects([point], model, side):
      return name
  return None


def radar_lead_tracks(sm, now_ns) -> dict[int, bool]:
  """trackId -> True for leadOne, False for leadTwo, of the radard leads matched to a radar track."""
  if not fresh_message(sm, now_ns, "radarState"):
    return {}
  state = sm["radarState"]
  leads = {}
  for lead, is_lead in ((state.leadTwo, False), (state.leadOne, True)):
    if lead.present and lead.radar and lead.radarTrackId >= 0:
      leads[int(lead.radarTrackId)] = is_lead or leads.get(int(lead.radarTrackId), False)
  return leads


class RadarObjects:
  def __init__(self):
    self.seen: dict[int, int] = {}  # trackId -> radarTracks messages in a row
    self.cross_traffic = CrossTraffic()

  def reset(self) -> None:
    self.seen = {}
    self.cross_traffic.reset()

  def __call__(self, sm, now_ns) -> list[dict] | None:
    """The `objects` list, or None to leave it out (no current, error free radar tracks, no rear cell car and no blind-spot
    car). Never raises."""
    try:
      objects = self._objects(sm, now_ns)
    except Exception:
      self.reset()
      objects = None
    try:
      rear = rear_cell_objects(sm, now_ns)
    except Exception:
      rear = []
    try:
      sides = blind_spot_sides(sm, now_ns)
    except Exception:
      sides = (False, False)
    if not rear and not any(sides):
      return objects
    merged = blind_spot_objects((objects or []) + rear, sides)
    if objects is None and not merged:
      return None
    return sorted(merged, key=lambda o: o["distanceMeters"])

  def _objects(self, sm, now_ns):
    points = radar_points(sm) if fresh_message(sm, now_ns, "radarTracks") else None
    if points is None:
      self.reset()
      return None
    updated = getattr(sm, "updated", None)
    if updated is None or updated.get("radarTracks", False):  # the telemetry loop may read one message twice
      self.seen = {int(p.trackId): self.seen.get(int(p.trackId), 0) + 1 for p in points}

    model = sm["modelV2"] if fresh_message(sm, now_ns, "modelV2") else None
    leads = radar_lead_tracks(sm, now_ns)
    car = sm["carState"]
    v_ego = car.vEgo
    yaw_rate = getattr(car, "yawRate", math.nan)
    # A missing yaw measurement on a curve is not evidence of cross traffic.
    if yaw_rate == 0 and abs(getattr(car, "steeringAngleDeg", 0)) > 5 and abs(v_ego) > 1:
      yaw_rate = math.nan
    crossings = self.cross_traffic.update(points, sm.logMonoTime["radarTracks"], v_ego, yaw_rate)
    objects = []
    for point in points:
      track_id = int(point.trackId)
      d_rel, y_rel, v_rel = float(point.dRel), float(point.yRel), float(point.vRel)
      if not (math.isfinite(d_rel) and math.isfinite(y_rel) and math.isfinite(v_rel)):
        continue
      moving = not radar_object_stationary(v_rel, v_ego)
      crossing = crossings.get(track_id) if track_id not in leads and 0 <= d_rel <= CUT_IN_MAX_DIST and abs(y_rel) <= 18 else None
      if track_id in leads:
        lane, is_lead = LANE_EGO, leads[track_id]
      elif crossing is not None:
        lane = point_lane(point, model) or (LANE_LEFT if y_rel >= 0 else LANE_RIGHT)
        is_lead, moving = False, True
      else:
        if self.seen.get(track_id, 0) < RADAR_HOLD_FRAMES or d_rel > CUT_IN_MAX_DIST or not moving:
          continue
        lane, is_lead = point_lane(point, model), False
        if lane is None:
          continue
      objects.append({"id": track_id, "kind": "vehicle", "distanceMeters": round(d_rel, 2), "leftMeters": round(y_rel, 2),
                      "relativeSpeedMps": round(v_rel, 2), "lane": lane, "moving": moving, "isLead": is_lead})
      if crossing is not None:
        heading, speed = crossing
        objects[-1].update(motionHeadingRadians=round(heading, 3), motionSpeedMps=round(speed, 2))
    objects.sort(key=lambda o: o["distanceMeters"])
    return objects
