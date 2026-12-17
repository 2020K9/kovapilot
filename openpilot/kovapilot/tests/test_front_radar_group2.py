from binascii import crc_hqx
from math import isfinite
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.vehicle.front_radar_group2 import FIRST, LAST, STALE_NS, Detection, FrontRadarGroup2


RECORDED_RADAR_FW = b"\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO000         "


def frame(address, counter, *, distance=0, lateral=-0.5, speed=-2):
  bits = (counter << 16) | (2 << 24) | (21 << 40)
  bits |= round(distance / .05) << 63
  bits |= (round(lateral / .05) & 0xFFF) << 76
  bits |= (round(speed / .01) & 0x3FFF) << 88
  payload = bits.to_bytes(24, "little")[2:]
  crc = crc_hqx(payload + address.to_bytes(2, "little"), 0) ^ 0x819D
  return address, crc.to_bytes(2, "little") + payload, 1


def sweep(counter, observations=None):
  observations = {FIRST: 28} if observations is None else observations
  return [frame(address, counter, distance=observations.get(address, 0)) for address in range(FIRST, LAST + 1)]


def confirm(radar):
  for i, counter in enumerate((254, 255, 0)):
    radar.update([(i * 50_000_000, sweep(counter, {FIRST + i: 28}))])
  return 100_000_000


def test_signed_fields_counter_wrap_and_slot_migration():
  radar = FrontRadarGroup2(1)
  t = confirm(radar)
  track, = radar.fresh_tracks(t)
  assert track.track_id == 0
  assert track.detection == Detection(28, -.5, -2, 21)
  assert radar.vision_match(t, vision_time_ns=t, ego_speed=10, vision=Detection(27, -.4, -1.8, 0)) == track
  assert radar.vision_match(t, vision_time_ns=t, ego_speed=0, vision=track.detection) is None
  assert radar.vision_match(t, vision_time_ns=t - STALE_NS - 1, ego_speed=10, vision=track.detection) is None
  assert not radar.fresh_tracks(t + STALE_NS + 1)


@pytest.mark.parametrize("fault", ["missing", "size", "bus", "crc", "duplicate", "counter", "group3", "restart"])
def test_format_loss_retires_tracks(fault):
  radar = FrontRadarGroup2(1)
  t = confirm(radar) + 50_000_000
  frames = sweep(1)
  address, data, bus = frames[0]
  if fault == "missing":
    frames.pop(0)
  elif fault == "size":
    frames[0] = address, data[:8], bus
  elif fault == "bus":
    frames[0] = address, data, 0
  elif fault == "crc":
    frames[0] = address, data[:-1] + b"\x01", bus
  elif fault == "duplicate":
    frames.insert(1, frames[0])
  elif fault == "counter":
    frames = sweep(3)
  elif fault == "group3":
    frames.insert(0, frame(0x400, 1))
  else:
    t = 0
  radar.update([(t, frames)])
  assert not radar.fresh_tracks(t)


def test_ambiguous_association_does_not_extend_an_existing_track():
  radar = FrontRadarGroup2(1)
  t = confirm(radar) + 50_000_000
  radar.update([(t, sweep(1, {FIRST: 28, FIRST + 1: 29}))])
  assert not radar.fresh_tracks(t)


def test_radartracks_follow_cut_in_and_track_loss(monkeypatch):
  from opendbc.car.hyundai.values import CAR, HyundaiFlags
  from opendbc.car.structs import car
  from openpilot.kovapilot.tests.test_limit_display_1211 import inputs
  from openpilot.kovapilot.vehicle import front_radar_input
  from openpilot.selfdrive.car import radartracksd
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD
  from openpilot.selfdrive.modeld.constants import ModelConstants
  from openpilot.selfdrive.pandad import can_list_to_can_capnp

  CP = car.CarParams.new_message(brand="hyundai", carFingerprint=str(CAR.KIA_EV9), flags=int(HyundaiFlags.CANFD),
                                 radarUnavailable=True, openpilotLongitudinalControl=True, longitudinalActuatorDelay=.2,
                                 safetyConfigs=[{"safetyModel": "hyundaiCanfd"}])
  assert front_radar_input.validated_group2_bus(CP) is None
  CP.carFw = [{"ecu": "fwdRadar", "fwVersion": RECORDED_RADAR_FW}]
  CP.radarUnavailable = False
  assert front_radar_input.validated_group2_bus(CP) is None
  CP.radarUnavailable = True
  assert front_radar_input.validated_group2_bus(CP) == 1
  sm = inputs(v_ego=20, v_cruise_kph=95)
  sm.valid = {"modelV2": True, "carState": True}
  sm.seen = {"modelV2": True}
  sm.recv_frame = {"carState": 0}
  sm.update = lambda _: None
  monkeypatch.delenv("KOVA_RADAR_GROUP2_INPUT", raising=False)
  monkeypatch.delenv("KOVA_RADAR_GROUP2_SHADOW", raising=False)
  monkeypatch.setattr(front_radar_input.messaging, "SubMaster", lambda _: sm)

  def fail(*args):
    pytest.fail("Group 2 input raised an exception")

  monkeypatch.setattr(radartracksd.cloudlog, "exception", fail)
  raw, sent = [], []
  monkeypatch.setattr(radartracksd.messaging, "drain_sock_raw", lambda *args, **kwargs: raw)
  worker = radartracksd.RadarTracks(CP, can_sock=object(), pm=SimpleNamespace(send=lambda _, msg: sent.append(msg)))
  assert worker.buses is None
  assert isinstance(worker.group2, front_radar_input.Group2TrackInput)
  fusion = RadarD()
  planner = LongitudinalPlanner(CP, init_v=20.)
  counter = 0

  def tick(distance, speed, *, lateral=-.5, model_prob=.95, can=True, ego=20.):
    nonlocal counter
    now = counter * 50_000_000
    sm.recv_frame["carState"] = counter
    sm.logMonoTime = {"modelV2": now, "carState": now}
    sm["carState"].vEgo = ego
    lead = sm["modelV2"].init("leadsV3", 2)[0]
    lead.prob = model_prob
    horizon = ModelConstants.LEAD_T_IDXS
    lead.x = [distance + RADAR_TO_CAMERA + speed * t for t in horizon]
    lead.y, lead.v, lead.a = ([-lateral] * len(horizon), [20 + speed] * len(horizon), [0.] * len(horizon))
    lead.xStd, lead.yStd, lead.vStd = ([2.] * len(horizon), [1.] * len(horizon), [2.] * len(horizon))
    monkeypatch.setattr(front_radar_input, "monotonic_ns", lambda: now)
    frames = [frame(address, counter, distance=distance if address == FIRST else 0, lateral=lateral, speed=speed)
              for address in range(FIRST, LAST + 1)] if can else []
    sent.clear()
    for i in range(5):
      msg = radartracksd.messaging.log_from_bytes(can_list_to_can_capnp(frames if i == 0 else [])).as_builder()
      msg.logMonoTime = now
      raw[:] = [msg.to_bytes()]
      worker.step()
    message, = sent
    assert message.valid
    fusion.update(sm, message.radarTracks)
    sm["radarState"] = fusion.radar_state
    planner.update(sm, now_ns=now)
    assert isfinite(planner.output_a_target)
    assert sm["carState"].vCruise == 95
    counter += 1
    return fusion.radar_state.leadOne, float(planner.output_a_target)

  for _ in range(12):
    lead, following = tick(52, -2)
  assert lead.present and lead.radar and lead.dRel == 52

  for _ in range(4):
    lead, _ = tick(24, -6, lateral=-3.0, model_prob=0.)
    assert not lead.radar
  for _ in range(6):
    lead, cut_in = tick(24, -6)
  assert lead.present and lead.radar and lead.dRel == 24
  assert cut_in < min(0, following)

  for _ in range(4):
    lead, fallback = tick(24, -6, can=False)
  assert not fusion.tracks and lead.present and not lead.radar
  assert fallback < 0

  for _ in range(20):
    lead, recovered = tick(24, -6, can=False, model_prob=0.)
  assert not lead.present and recovered > fallback

  for _ in range(4):
    lead, _ = tick(12, -2, ego=3.)
    assert not lead.radar


@pytest.mark.parametrize("case", ["other_platform", "other_firmware", "group3", "passive", "opt_out"])
def test_default_group2_startup_preserves_other_radar_paths(case, monkeypatch):
  from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiKovaFlags
  from opendbc.car.structs import car
  from openpilot.selfdrive.car import radartracksd

  monkeypatch.delenv("KOVA_RADAR_GROUP2_INPUT", raising=False)
  monkeypatch.delenv("KOVA_RADAR_GROUP2_SHADOW", raising=False)
  CP = car.CarParams.new_message(brand="hyundai", carFingerprint=str(CAR.KIA_EV9), flags=int(HyundaiFlags.CANFD),
                                 radarUnavailable=True, safetyConfigs=[{"safetyModel": "hyundaiCanfd"}],
                                 carFw=[{"ecu": "fwdRadar", "fwVersion": RECORDED_RADAR_FW}])
  if case == "other_platform":
    CP.carFingerprint = str(CAR.HYUNDAI_IONIQ_9)
  elif case == "other_firmware":
    CP.carFw[0].fwVersion = RECORDED_RADAR_FW.replace(b"1.04", b"1.02")
  elif case == "group3":
    CP.carFingerprint = str(CAR.HYUNDAI_IONIQ_9)
    CP.radarUnavailable = False
    CP.kovaFlags = int(HyundaiKovaFlags.CANFD_RADAR_GROUP3)
  elif case == "passive":
    CP.passive = True
  else:
    monkeypatch.setenv("KOVA_RADAR_GROUP2_INPUT", "0")

  worker = radartracksd.RadarTracks(CP, can_sock=object(), pm=object())
  assert worker.group2 is None
  if case == "group3":
    assert worker.RI.group3 and worker.buses == {1}
