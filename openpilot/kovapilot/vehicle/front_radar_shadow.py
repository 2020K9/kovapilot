"""Opt-in Group 2 diagnostics alongside the existing radarTracks publisher."""

from time import monotonic_ns

from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags
from openpilot.cereal import messaging
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.vehicle.front_radar_group2 import CONFIRM_SWEEPS, STALE_NS, Detection, FrontRadarGroup2


def group2_bus(CP) -> int | None:
  if CP.brand == "hyundai" and CP.flags & HyundaiFlags.CANFD and CP.radarUnavailable:
    return CanBus(CP).ACAN
  return None


class Group2Shadow:
  @classmethod
  def create(cls, CP):
    bus = group2_bus(CP)
    return cls(bus) if bus is not None else None

  def __init__(self, bus: int):
    self.radar = FrontRadarGroup2(bus)
    self.sm = messaging.SubMaster(["carState", "radarState"])
    self.last_log_ns = 0
    self.previous = (False, False)

  def step(self, packets):
    self.radar.update(packets)
    self.sm.update(0)
    now = monotonic_ns()
    candidate = None
    if all(self.sm.valid.values()) and 0 <= now - self.sm.logMonoTime["carState"] <= STALE_NS:
      lead = self.sm["radarState"].leadOne
      if lead.present and not lead.radar:
        vision = Detection(lead.dRel, lead.yRel, lead.vRel, 0)
        candidate = self.radar.vision_match(now, vision_time_ns=self.sm.logMonoTime["radarState"],
                                           ego_speed=self.sm["carState"].vEgo, vision=vision)

    last_sweep = self.radar.last_sweep_ns
    detected = (self.radar.confirmed_sweeps >= CONFIRM_SWEEPS and last_sweep is not None
                and 0 <= now - last_sweep <= STALE_NS)
    state = (detected, candidate is not None)
    if state != self.previous or (detected and now - self.last_log_ns >= 1_000_000_000):
      cloudlog.event("kova_group2_shadow", detected=detected, hud_candidate=state[1],
                     tracks=len(self.radar.fresh_tracks(now)))
      self.last_log_ns = now
      self.previous = state
