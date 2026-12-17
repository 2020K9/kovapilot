from binascii import crc_hqx

import pytest

from openpilot.kovapilot.vehicle.front_radar_group2 import FIRST, LAST, STALE_NS, Detection, FrontRadarGroup2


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
  assert radar.hud_candidate(t, vision_time_ns=t, ego_speed=10, vision=Detection(27, -.4, -1.8, 0)) == track
  assert radar.hud_candidate(t, vision_time_ns=t, ego_speed=0, vision=track.detection) is None
  assert radar.hud_candidate(t, vision_time_ns=t - STALE_NS - 1, ego_speed=10, vision=track.detection) is None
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
