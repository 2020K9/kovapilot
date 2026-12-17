#!/usr/bin/env python3
"""KOVA kova_cpu50impl_1202 (janpoo 12/02 21:50): radar CAN decoding out of card, in its own process on core 4 with card
(kova_cpufix_1203 배치 C, janpoo 12/03 08:13; card FIFO 53 runs first).

It does what card did with the radar, the same way: drain the CAN socket (wait for one, 20 ms timeout), give that list to
the car's RadarInterface made from CarParams, publish radarTracks when it returns data (valid unless a CAN error).
card keeps the radar only for a passive (dashcam) car: card replaced that car's safety configs in CarParams, and the radar
bus is chosen from them (radar_in_card).
"""
import os
import time

import openpilot.cereal.messaging as messaging
from opendbc.can import native as can_native
from opendbc.can.parser import CANParser
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.pandad import can_capnp_to_list

RADAR_CORE = 4
NO_TRAVERSAL_LIMIT = 2**64 - 1
_FRAME_FIELDS = None  # (address, dat, src) schema fields of a CAN frame, as selfdrive/pandad/pandad_api_impl.py


def radar_in_card(CP) -> bool:
  """card decodes the radar itself (as before) only for a passive car."""
  return bool(CP.passive)


def radar_buses(RI) -> frozenset[int] | None:
  """KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): the buses the CAN parsers of this RadarInterface read (made in its
  __init__), None without one. CANParser.update skips every frame of another bus (opendbc can/parser.py update_python and
  can_native_pyx.pyx update: `if src != bus: continue`), so the frames of those buses alone give it the same values.
  KOVA: 레이더 파서가 읽는 버스(이 차 두 개). 다른 버스 프레임은 파서가 어차피 건너뜀."""
  buses = frozenset(int(p.bus) for p in getattr(RI, "__dict__", {}).values() if isinstance(p, CANParser))
  return buses or None


def can_list_on_buses(strings, buses) -> list:
  """KOVA kova_cpuopt4_1207: can_capnp_to_list (selfdrive/pandad) with only the frames whose src is in buses. Every packet
  stays with its logMonoTime (the parsers keep their times from them), and each frame is the same (address, dat, src).
  KOVA: 레이더가 읽는 버스 프레임만 푼다(카드와 같은 전부 풀기를 한 번 더 하던 것의 대부분이 없어짐), 패킷·시각은 그대로."""
  global _FRAME_FIELDS
  result = []
  for s in strings:
    with log.Event.from_bytes(s, traversal_limit_in_words=NO_TRAVERSAL_LIMIT) as event:
      frames = event.can
      if _FRAME_FIELDS is None and len(frames) > 0:
        fields = frames[0].schema.fields
        _FRAME_FIELDS = (fields['address'], fields['dat'], fields['src'])
      if _FRAME_FIELDS is not None:
        addr_f, dat_f, src_f = _FRAME_FIELDS
        frame_list = [(f._get_by_field(addr_f), f._get_by_field(dat_f), src) for f in frames
                      if (src := f._get_by_field(src_f)) in buses]
      else:
        frame_list = []
      result.append((event.logMonoTime, frame_list))
  return result


def publish_radar_tracks(pm: messaging.PubMaster, RD) -> None:
  tracks_msg = messaging.new_message('radarTracks')
  # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
  tracks_msg.valid = not RD.errors.canError
  tracks_msg.radarTracks = RD
  pm.send('radarTracks', tracks_msg)


class RadarTracks:
  def __init__(self, CP, RI=None, can_sock=None, pm=None) -> None:
    self.RI = RI if RI is not None else interfaces[CP.carFingerprint].RadarInterface(CP)
    self.can_sock = can_sock if can_sock is not None else messaging.sub_sock('can', timeout=20)
    self.pm = pm if pm is not None else messaging.PubMaster(['radarTracks'])
    # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): only the frames of the radar parsers' buses are decoded (radar_buses);
    # without a parser (no radar) the whole list as before
    self.buses = radar_buses(self.RI)
    self.observer = None
    self.group2 = None
    if self.buses is None and not radar_in_card(CP):
      try:
        if CP.brand == "hyundai" and os.environ.get("KOVA_RADAR_GROUP2_INPUT", "1") == "1":
          from openpilot.kovapilot.vehicle.front_radar_input import Group2TrackInput, validated_group2_bus
          if (bus := validated_group2_bus(CP)) is not None:
            self.group2 = Group2TrackInput(bus)
        if self.group2 is None and os.environ.get("KOVA_RADAR_GROUP2_SHADOW") == "1":
          from openpilot.kovapilot.vehicle.front_radar_shadow import Group2Shadow
          self.observer = Group2Shadow.create(CP)
      except Exception:
        cloudlog.exception("radartracksd: could not start Group 2")

  def step(self):
    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    packets = can_capnp_to_list(can_strs) if self.buses is None else can_list_on_buses(can_strs, self.buses)
    RD = self.RI.update(packets)
    if self.group2 is not None:
      try:
        self.group2.update(packets)
        if (RD is not None and not RD.points and not RD.errors.canError and not RD.errors.radarFault and not RD.errors.wrongConfig
            and not RD.errors.radarUnavailableTemporary and (point := self.group2.point()) is not None):
          RD.points = [point]
      except Exception:
        self.group2 = None
        cloudlog.exception("radartracksd: disabled Group 2 track input")
    if RD is not None:
      publish_radar_tracks(self.pm, RD)
    if self.observer is not None:
      try:
        self.observer.step(packets)
      except Exception:
        self.observer = None
        cloudlog.exception("radartracksd: disabled Group 2 observer")
    return RD


def main() -> None:
  config_realtime_process(RADAR_CORE, Priority.CTRL_LOW)

  cloudlog.info("radartracksd is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  if radar_in_card(CP):
    cloudlog.info("radartracksd: passive car, card decodes the radar")
    while True:
      time.sleep(10.)

  radar = RadarTracks(CP)
  cloudlog.event("radartracksd_started", can_backend=can_native.BACKEND)
  while True:
    radar.step()


if __name__ == "__main__":
  main()
