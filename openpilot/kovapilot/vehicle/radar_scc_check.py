"""Radar rewiring check (kova_sorentolongimpl_1207), once per start, in card.

janpoo 2026-12-07 12:08:32 / 12:59:21 (a Kia Sorento rewired so the radar cruise messages come on bus 2 can take openpilot
longitudinal, the user turns it on in KovaLink), 14:04:50 '1. A 2. A 3. A' (only the CAN cars comma keeps from
longitudinal; the first drive with longitudinal off), 15:11:13 '나' (the automatic cruise after the first logs).

A Hyundai/Kia CAN car comma keeps from longitudinal, whose radar was moved to the camera side of the harness, sends its
cruise messages on bus 2 (opendbc car/hyundai/radar_scc_moved.py). While pandad fingerprints (elm327) the two buses are
joined and tell nothing (8ed5 12/05: every radar frame on both), so this counts only after panda took the car safety mode
(the relay connects the harness in it), for the first 10 s: the frames received on bus 0 and bus 2 (not the copies panda
forwarded, src 128 / 130) of SCC11 0x420, SCC12 0x421 and FCA11 0x38D. Over the last 2 s, decided more than 2 s after the
start:
- moved: SCC11 and SCC12 each at least 40 Hz on bus 2 and under 1 Hz on bus 0, and FCA11 at least 40 Hz on bus 2
- stock: SCC11 and SCC12 each at least 40 Hz on bus 0 and under 1 Hz on bus 2
- otherwise (both buses: the relay did not connect, as 8ed5; neither; a move without FCA11) the saved result stays.
Without the car safety mode for 120 s of CAN it gives up (the saved result stays).
The result is kept (KovaRadarSccCheck, PERSISTENT) when it changes; card passes 'moved' to get_car at the next start, where
the interface turns on the camera SCC path and offers openpilot longitudinal (the existing setting turns it on). The check
never changes anything in the drive it runs in. A decision is logged (cloudlog radar_scc_check).

KOVA: 레이더 개조 확인. 판다가 차 모드로 바뀐 뒤 10초 동안 버스 0·2에서 받은 SCC11·SCC12·FCA11 장 수(판다가 넘긴 사본 128·130 뺌)를
세어, 마지막 2초가 '버스 2만'(FCA11도)이면 개조됨, '버스 0만'이면 개조 안 됨, 그 밖은 그대로 둠. 바뀔 때만 저장하고 다음 시동에
card가 get_car에 넘김. 이번 주행의 제어는 바꾸지 않음.
"""
from collections import deque

from opendbc.car.hyundai.radar_scc_moved import FCA11_ADDR, SCC11_ADDR, SCC12_ADDR, radar_scc_check_candidate
from openpilot.common.swaglog import cloudlog

PARAM = "KovaRadarSccCheck"
VERSION = 1
WINDOW_NS = 10_000_000_000   # counts for the first 10 s after panda took the car safety mode
SPAN_NS = 2_000_000_000      # rates over the last 2 s, decided more than 2 s after the start
NO_CAR_MODE_NS = 120_000_000_000  # gives up when panda did not take the car safety mode in 120 s of CAN
HIGH_HZ = 40.0
LOW_HZ = 1.0
HIGH = HIGH_HZ * SPAN_NS / 1e9   # frames in the last 2 s: at least 80
LOW = LOW_HZ * SPAN_NS / 1e9     # under 2
NAMES = {SCC11_ADDR: "scc11", SCC12_ADDR: "scc12", FCA11_ADDR: "fca11"}
# a frame's counter slot: (address, received bus) -> index; the copies panda forwarded (src 128 / 130) are not counted
SLOTS = {(addr, bus): i for i, (addr, bus) in enumerate((a, b) for a in (SCC11_ADDR, SCC12_ADDR, FCA11_ADDR) for b in (0, 2))}
ADDRS = frozenset(NAMES)


def read_saved(params) -> dict | None:
  """The kept result, or None (never checked, or not one this version wrote)."""
  try:
    data = params.get(PARAM)
  except Exception:  # a params library without the key: as never checked
    return None
  return data if isinstance(data, dict) and data.get("version") == VERSION and isinstance(data.get("moved"), bool) else None


def read_radar_scc_moved(params) -> bool:
  """For card before get_car: the radar was found on bus 2 at an earlier start."""
  saved = read_saved(params)
  return bool(saved is not None and saved["moved"])


def radar_scc_check_supported(CP) -> bool:
  """Decision 1 A: a Hyundai/Kia CAN car comma keeps from longitudinal, not LEGACY, with FCA11 (radar_scc_moved.py), that
  runs panda's hyundai mode this start (not passive, dashcam or noOutput)."""
  if CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0:
    return False
  return str(CP.safetyConfigs[-1].safetyModel) == "hyundai" and radar_scc_check_candidate(CP.flags)


class RadarSccCheck:
  def __init__(self, CP, params):
    self.CP = CP
    self.params = params
    self.saved = read_saved(params)
    self.start_ns: int | None = None
    self.first_ns: int | None = None
    self.window: deque = deque()   # (packet time, counts) of the packets in the last 2 s that had a counted frame
    self.sums = [0] * len(SLOTS)
    self.done = False
    self.result: str | None = None  # "moved", "stock", "unchanged"
    self.writes = 0

  def car_mode(self, pandas) -> bool:
    """panda runs the car safety mode of these CarParams (pandad set it after the fingerprint; the relay connects then)."""
    index = len(self.CP.safetyConfigs) - 1
    return len(pandas) > index and str(pandas[index].safetyModel) == str(self.CP.safetyConfigs[index].safetyModel)

  def update(self, can_list, pandas) -> bool:
    """One card step: its CAN packets [(nanos, [(address, dat, src), ...]), ...] and pandaStates. True once the check is
    over (card drops it)."""
    if self.done:
      return True
    if self.start_ns is None:
      if not can_list:
        return False
      if self.first_ns is None:
        self.first_ns = can_list[0][0]
      if not self.car_mode(pandas):
        if can_list[-1][0] - self.first_ns > NO_CAR_MODE_NS:
          self.done = True
          self.result = "noCarMode"
          cloudlog.event("radar_scc_check", result=self.result, changed=False)
          return True
        return False
      self.start_ns = can_list[0][0]
    for t, frames in can_list:
      counts = None
      for address, _, src in frames:
        if address in ADDRS:
          slot = SLOTS.get((address, src))
          if slot is not None:
            if counts is None:
              counts = [0] * len(SLOTS)
            counts[slot] += 1
      if counts is not None:
        self.window.append((t, counts))
        for i, n in enumerate(counts):
          self.sums[i] += n
      while self.window and self.window[0][0] <= t - SPAN_NS:
        _, old = self.window.popleft()
        for i, n in enumerate(old):
          self.sums[i] -= n
      if t - self.start_ns > SPAN_NS:
        result = self.decide()
        if result is not None:
          return self.finish(result, t)
      if t - self.start_ns >= WINDOW_NS:
        return self.finish("unchanged", t)
    return False

  def count(self, addr: int, bus: int) -> int:
    return self.sums[SLOTS[(addr, bus)]]

  def decide(self) -> str | None:
    scc = (SCC11_ADDR, SCC12_ADDR)
    if all(self.count(a, 2) >= HIGH and self.count(a, 0) < LOW for a in scc) and self.count(FCA11_ADDR, 2) >= HIGH:
      return "moved"
    if all(self.count(a, 0) >= HIGH and self.count(a, 2) < LOW for a in scc):
      return "stock"
    return None

  def rates(self) -> dict:
    hz = SPAN_NS / 1e9
    return {NAMES[a]: [round(self.count(a, 0) / hz, 1), round(self.count(a, 2) / hz, 1)] for a in NAMES}

  def finish(self, result: str, t: int) -> bool:
    self.done = True
    self.result = result
    rates = self.rates()
    changed = False
    if result != "unchanged":
      moved = result == "moved"
      record = {"version": VERSION, "car": str(self.CP.carFingerprint), "moved": moved, "hz": rates}
      changed = self.saved is None or self.saved["moved"] != moved or self.saved.get("car") != record["car"]
      if changed:
        self.params.put(PARAM, record)
        self.writes += 1
        self.saved = record
    cloudlog.event("radar_scc_check", result=result, changed=changed, seconds=round((t - self.start_ns) / 1e9, 2), hz=rates)
    return True
