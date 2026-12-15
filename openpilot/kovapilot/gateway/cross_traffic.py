"""Estimate display-only cross-traffic motion from consecutive radar positions."""

import math
from dataclasses import dataclass


@dataclass
class _Sample:
  x: float
  y: float
  ego_speed: float
  yaw_rate: float
  hits: int = 0
  lateral: float = 0.0
  forward: float = 0.0


class CrossTraffic:
  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = None
    self.tracks: dict[int, _Sample] = {}
    self.motion: dict[int, tuple[float, float]] = {}

  def update(self, points, stamp, ego_speed, yaw_rate):
    if not math.isfinite(ego_speed) or not math.isfinite(yaw_rate):
      self.reset()
      return {}
    if stamp == self.stamp:
      return self.motion
    dt = 0.0 if self.stamp is None else (stamp - self.stamp) / 1e9
    self.stamp = stamp
    current = {}
    motion = {}
    for point in points:
      track = int(point.trackId)
      x, y = float(point.dRel), float(point.yRel)
      if track < 0 or not getattr(point, "measured", True) or not (math.isfinite(x) and math.isfinite(y)):
        continue
      sample = current[track] = _Sample(x, y, ego_speed, yaw_rate)
      previous = self.tracks.get(track)
      if previous is None or not 0.02 <= dt <= 0.25:
        continue
      # Express the old observation in the current ego frame before taking
      # its derivative. Axes are forward and left, yaw is positive left.
      angle = (previous.yaw_rate + yaw_rate) * dt / 2
      travel = (previous.ego_speed + ego_speed) * dt / 2
      c, s = math.cos(angle), math.sin(angle)
      old_x = c * previous.x + s * previous.y - travel * math.cos(angle / 2)
      old_y = -s * previous.x + c * previous.y + travel * math.sin(angle / 2)
      forward, lateral = (x - old_x) / dt, (y - old_y) / dt
      if not 2 <= abs(lateral) <= 25 or abs(lateral) < 2.5 * abs(forward):
        continue
      if lateral * previous.lateral > 0:
        sample.hits = previous.hits + 1
        sample.lateral = (lateral + previous.lateral) / 2
        sample.forward = (forward + previous.forward) / 2
      else:
        sample.hits, sample.lateral, sample.forward = 1, lateral, forward
      if sample.hits >= 3:
        motion[track] = (math.atan2(sample.lateral, sample.forward), math.hypot(sample.forward, sample.lateral))
    self.tracks, self.motion = current, motion
    return motion
