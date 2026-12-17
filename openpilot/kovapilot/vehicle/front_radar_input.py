"""Provide a vision-confirmed Group 2 point to the regular radarTracks publisher."""

from time import monotonic_ns

from opendbc.car import structs
from opendbc.car.hyundai.values import CAR
from openpilot.cereal import messaging
from openpilot.kovapilot.vehicle.front_radar_group2 import STALE_NS, Detection, FrontRadarGroup2
from openpilot.kovapilot.vehicle.front_radar_shadow import group2_bus
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, V_EGO_STATIONARY

VALIDATED_RADAR_FW = {
  CAR.KIA_EV9: b"\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO000",
}


def validated_group2_bus(CP) -> int | None:
  expected_fw = VALIDATED_RADAR_FW.get(CP.carFingerprint)
  if expected_fw is None:
    return None
  bus = group2_bus(CP)
  if bus is None or bus < 0:
    return None
  if any(fw.ecu == "fwdRadar" and bytes(fw.fwVersion).rstrip() == expected_fw for fw in CP.carFw):
    return bus
  return None


class Group2TrackInput:
  def __init__(self, bus: int):
    self.radar = FrontRadarGroup2(bus)
    self.sm = messaging.SubMaster(["modelV2", "carState"])

  def update(self, packets):
    self.radar.update(packets)

  def point(self):
    self.sm.update(0)
    now = monotonic_ns()
    if not all(self.sm.valid.values()) or not 0 <= now - self.sm.logMonoTime["carState"] <= STALE_NS:
      return None
    ego_speed = self.sm["carState"].vEgo
    # Group 2 stationary returns have not been validated for the radar-only low-speed override.
    if ego_speed < V_EGO_STATIONARY:
      return None
    model = self.sm["modelV2"]
    if not len(model.velocity.x) or not len(model.leadsV3):
      return None
    lead = model.leadsV3[0]
    if not lead.prob > .5 or not (len(lead.x) and len(lead.y) and len(lead.v)):
      return None

    vision = Detection(lead.x[0] - RADAR_TO_CAMERA, -lead.y[0], lead.v[0] - model.velocity.x[0], 0)
    candidate = self.radar.vision_match(now, vision_time_ns=self.sm.logMonoTime["modelV2"], ego_speed=ego_speed, vision=vision)
    if candidate is None:
      return None
    point = candidate.detection
    return structs.RadarData.RadarPoint(trackId=candidate.track_id, dRel=point.distance,
                                       yRel=point.lateral, vRel=point.relative_speed)
