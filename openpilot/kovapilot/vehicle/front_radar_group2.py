"""Receive-only Hyundai CAN-FD Group 2 sweeps, tracks and vision-backed HUD candidates."""

from binascii import crc_hqx
from dataclasses import dataclass
from math import isfinite


FIRST, LAST = 0x3A5, 0x3C4
SLOTS = LAST - FIRST + 1
SWEEP_NS = 75_000_000
STALE_NS = 120_000_000
CONFIRM_SWEEPS = 3


@dataclass(frozen=True, slots=True)
class Detection:
  distance: float
  lateral: float
  relative_speed: float
  age: int


@dataclass(frozen=True, slots=True)
class Track:
  track_id: int
  detection: Detection
  hits: int


def valid_crc(address: int, data: bytes) -> bool:
  return len(data) == 24 and int.from_bytes(data[:2], "little") == (crc_hqx(data[2:] + address.to_bytes(2, "little"), 0) ^ 0x819D)


def _decode_detection(data: bytes) -> Detection | None:
  def scaled(start: int, width: int, scale: float, *, signed: bool = False) -> float:
    value = (bits >> start) & ((1 << width) - 1)
    if signed and value & (1 << (width - 1)):
      value -= 1 << width
    return value * scale

  # Group 2 has no verified object identifier. VALID_CNT is an age/validity gate, not an ID.
  age = data[5]
  if age <= 10 or (data[3] & 0x3) not in (2, 3):
    return None
  bits = int.from_bytes(data, "little")
  distance = scaled(63, 13, .05)
  if not 0.2 < distance < 200:
    return None
  return Detection(distance, scaled(76, 12, .05, signed=True), scaled(88, 14, .01, signed=True), age)


def compatible(old: Detection, new: Detection, seconds: float) -> bool:
  return (new.age >= old.age and abs(new.distance - old.distance - old.relative_speed * seconds) <= 5
          and abs(new.lateral - old.lateral) <= 2.5 and abs(new.relative_speed - old.relative_speed) <= 3)


class FrontRadarGroup2:
  def __init__(self, bus: int):
    self.bus = bus
    self.next_id = 0
    self.last_frame_ns: int | None = None
    self.last_group3_ns: int | None = None
    self.sweep_start_ns: int | None = None
    self.sweep: dict[int, bytes] = {}
    self.counters: dict[int, int] = {}
    self.last_sweep_ns: int | None = None
    self.confirmed_sweeps = 0
    self.tracks: tuple[Track, ...] = ()

  def _lose_tracking(self):
    self.sweep.clear()
    self.sweep_start_ns = None
    self.counters.clear()
    self.last_sweep_ns = None
    self.confirmed_sweeps = 0
    self.tracks = ()

  def _track(self, detections: list[Detection], seconds: float) -> None:
    matches = [[i for i, track in enumerate(self.tracks) if compatible(track.detection, point, seconds)] for point in detections]
    owners = [0] * len(self.tracks)
    for indexes in matches:
      for i in indexes:
        owners[i] += 1
    tracks = []
    for point, indexes in zip(detections, matches, strict=True):
      if len(indexes) == 1 and owners[indexes[0]] == 1:
        previous = self.tracks[indexes[0]]
        tracks.append(Track(previous.track_id, point, previous.hits + 1))
      else:
        tracks.append(Track(self.next_id, point, 1))
        self.next_id += 1
    self.tracks = tuple(tracks)

  def _finish(self, now_ns: int):
    counters = {slot: frame[2] for slot, frame in self.sweep.items()}
    if len(counters) != SLOTS:
      self._lose_tracking()
      return
    if self.counters and any((count - self.counters[slot]) % 256 != 1 for slot, count in counters.items()):
      self._lose_tracking()
      return
    seconds = (now_ns - self.last_sweep_ns) / 1e9 if self.last_sweep_ns is not None else 0.0
    self._track([point for frame in self.sweep.values() if (point := _decode_detection(frame)) is not None], seconds)
    self.last_sweep_ns = now_ns
    self.counters = counters
    self.sweep.clear()
    self.sweep_start_ns = None
    self.confirmed_sweeps = min(self.confirmed_sweeps + 1, CONFIRM_SWEEPS)

  def update(self, packets) -> None:
    for timestamp, frames in packets:
      if self.last_frame_ns is not None and timestamp < self.last_frame_ns:
        self._lose_tracking()
        self.last_group3_ns = None
      self.last_frame_ns = timestamp
      if self.last_sweep_ns is not None and timestamp - self.last_sweep_ns > STALE_NS:
        self._lose_tracking()
      for address, data, bus in frames:
        if bus != self.bus or len(data) != 24:
          continue
        if 0x400 <= address <= 0x41D and valid_crc(address, data):
          self.last_group3_ns = timestamp
          self._lose_tracking()
          continue
        if not FIRST <= address <= LAST:
          continue
        if self.last_group3_ns is not None and timestamp - self.last_group3_ns <= STALE_NS:
          continue
        if self.sweep_start_ns is not None and timestamp - self.sweep_start_ns > SWEEP_NS:
          self._lose_tracking()
        if address in self.sweep or not valid_crc(address, data):
          self._lose_tracking()
          continue
        if self.sweep_start_ns is None:
          self.sweep_start_ns = timestamp
        self.sweep[address] = data
        if address == LAST:
          self._finish(timestamp)

  def fresh_tracks(self, now_ns: int) -> tuple[Track, ...]:
    if self.confirmed_sweeps < CONFIRM_SWEEPS or self.last_sweep_ns is None or not 0 <= now_ns - self.last_sweep_ns <= STALE_NS:
      return ()
    return tuple(track for track in self.tracks if track.hits >= CONFIRM_SWEEPS)

  def hud_candidate(self, now_ns: int, *, vision_time_ns: int, ego_speed: float, vision: Detection) -> Track | None:
    """A unique corroboration of a fresh vision lead, never an independent lead decision."""
    if not (0 <= now_ns - vision_time_ns <= STALE_NS and isfinite(ego_speed) and ego_speed > 2
            and 0.2 < vision.distance < 200 and abs(vision.lateral) < 1.75 and isfinite(vision.relative_speed)):
      return None
    matches = [track for track in self.fresh_tracks(now_ns)
               if abs(track.detection.distance - vision.distance) <= 2
               and abs(track.detection.lateral - vision.lateral) <= 1.2
               and abs(track.detection.relative_speed - vision.relative_speed) <= 1]
    return matches[0] if len(matches) == 1 else None
