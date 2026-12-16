"""KOVA kova_frontcell_1209 (janpoo 2026-12-09 14:01 '작업이 끝나면 자동 차로 변경 차단 조건에 차로의 차량 존재 여부를 더하자.
그리고 우리가 작업했던 차선 판단을 위한 차선 카메라 모델 처리 작업은 제거해서 더이상 사용하지 않는 것으로'):

1 the stock front cell of the target side (carState.sideCells leftFront / rightFront, kovapilot/lateral/auto_lane_change.py
  FrontCellSource) keeps a lane change start, automatic or by the nudge, waiting like the radar side front gap
  (kova_sidegap_1205): a car there nearer than max(10 m, 1.0 s x own speed) now or 2 s from now at the closing speed from
  the cell distance, for 0.15 s, then 1.0 s after; trusted cells only (stock HDA on, fresh frames); never occupied (no
  laneChangeBlocked alert, no cancel, not the DesireHelper blind-spot input); the screen and cluster state is the one of
  the radar side front gap wait; an empty cell, a status other than 1, untrusted cells, cars without the cells and cars
  whose radar is not used are as before; the lane change speed does not read the front cells.
2 the lane line camera (kovalaned, steering.lane_camera_nav_edge) is removed: the navigation outermost lane always blocks the
  automatic start (also with a dashed kovaLaneLine), no kovalaned process, and a saved store with the retired key (the
  janpoo comma has 2) reads the other settings as they are.
KOVA: 순정 옆앞 칸 시작 기다림(레이더 간격과 같은 기준·경고·취소·감속 0) + 차선 카메라 뺌(내비 끝 차로 늘 차단·옛 저장값 무시)."""
import importlib.util
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.kova_params import KovaParamsStore, RETIRED_KEYS, load_bundled_catalog
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import (MODE_AUTO, MODE_NUDGE, RADAR_CLEAR_TIME, REAR_CELL_HOLD_FRAMES,
                                                         AutoLaneChange, AutoState, FrontCellSource, RadarTrackSource,
                                                         front_cell_gap_short)
from openpilot.kovapilot.tests import test_lane_change_speed as lcs_test
from openpilot.kovapilot.tests.test_auto_blinker import FRAME_NS, SM, NavDrive
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, car_params, model, no_tracks
from openpilot.kovapilot.tests.test_kova_params import MemoryBackend
from openpilot.kovapilot.tests.test_radar_lane_change import LEFT_LANE_Y, RadarDrive, point

REPO = Path(__file__).resolve().parents[3]
LANE_CAMERA_KEY = "steering.lane_camera_nav_edge"  # the retired key (kova_params.LANE_CAMERA_RETIRED_KEY)


def gap_limit(kph):
  return max(10.0, 1.0 * kph / 3.6)


def cell(distance=25.0, detected=None, status=None):
  """A stock cell: status 1 (detected) with a distance; detected False / status 0 without one."""
  if status is None:
    status = 1 if detected or (detected is None and distance is not None) else 0
  return SimpleNamespace(status=status, detected=status == 1 if detected is None else detected,
                         distance=25.0 if distance is None else distance, lateral=2.9)


def empty():
  return cell(None)


def side_cells(left=None, right=None, available=True, fresh=True, hda=2):
  return SimpleNamespace(available=available, fresh=fresh, hdaIcon=hda, leftFront=left or empty(), rightFront=right or empty(),
                         leftRear=empty(), rightRear=empty(), navValid=True, navLinkClass=1)


def drive(kph, mode=None, radar=True):
  d = RadarDrive(mode=mode, radar=radar)
  d.cs.vEgo = kph / 3.6
  return d


def run_cell(d, distance, seconds, closing=0.0, side="left", **cells_kw):
  """The front cell car at distance (m), closing at `closing` m/s, for `seconds`; returns its distance then."""
  for _ in range(round(seconds / DT_MDL)):
    c = cell(distance)
    d.cs.sideCells = side_cells(left=c, **cells_kw) if side == "left" else side_cells(right=c, **cells_kw)
    d.step()
    distance -= closing * DT_MDL
  return distance


def frames(d, seconds, set_frame=None):
  """(lane change state, direction, reason, display state, laneChangeBlocked, side reason, available left/right) per frame."""
  out = []
  for i in range(round(seconds / DT_MDL)):
    if set_frame is not None:
      set_frame(d, i)
    d.step()
    a = d.alc
    out.append((d.dh.lane_change_state, d.dh.lane_change_direction, a.block_reason(a.blinker_dir), a.state, d.blocked[-1],
                a.side_reason(LCD.left), a.side_reason(LCD.right), lane_change_available(a, d.cs, LCD.left),
                lane_change_available(a, d.cs, LCD.right), round(float(a.assist_out), 12)))
  return out


# ---- 1 the rule ------------------------------------------------------------------------------------------------------
def test_the_same_constants_as_the_radar_side_front_gap():
  assert (alc_mod.RADAR_FRONT_GAP_TIME, alc_mod.RADAR_FRONT_GAP_MIN, alc_mod.RADAR_FRONT_GAP_HORIZON) == (1.0, 10.0, 2.0)
  assert (alc_mod.REAR_CELL_RATE_FRAMES, alc_mod.REAR_CELL_JUMP, REAR_CELL_HOLD_FRAMES, RADAR_CLEAR_TIME) == (10, 2.0, 3, 1.0)
  assert REAR_CELL_HOLD_FRAMES * DT_MDL == pytest.approx(0.15)
  # 80 km/h 22.2 m, 100 km/h 27.8 m, 10 m at 36 km/h and below
  assert [round(gap_limit(k), 1) for k in (30, 36, 50, 80, 100)] == [10.0, 10.0, 13.9, 22.2, 27.8]


@pytest.mark.parametrize("distance,kph,short", [
  (8.0, 80, True), (22.0, 80, True), (22.3, 80, False), (0.0, 80, True),  # beside the front of the car
  (5.0, 100, True), (27.7, 100, True), (27.9, 100, False),
  (9.5, 35, True), (10.5, 35, False), (9.9, 20, True), (10.1, 20, False),
])
def test_gap_now(distance, kph, short):
  assert front_cell_gap_short(deque([distance]), kph / 3.6) is short
  assert front_cell_gap_short(deque([distance] * 11), kph / 3.6) is short  # not closing


@pytest.mark.parametrize("start,closing,kph,short", [
  (26.0, 3.0, 80, True),  # 24.5 m now (past 22.2 m), 18.5 m 2 s from now
  (29.5, 3.0, 80, True),  # 28.0 m now, 22.0 m 2 s from now
  (30.0, 3.0, 80, False),  # 28.5 m now, 22.5 m 2 s from now
  (40.0, 3.0, 80, False),
  (8.0, -2.6, 80, True),  # moving away: the gap now (9.3 m)
  (30.0, -2.0, 80, False),
])
def test_gap_two_seconds_ahead_at_the_cell_closing_speed(start, closing, kph, short):
  distances = deque([start - closing * DT_MDL * i for i in range(11)], maxlen=11)
  assert alc_mod.rear_cell_closing(distances) == pytest.approx(closing)
  assert front_cell_gap_short(distances, kph / 3.6) is short


def test_the_closing_speed_needs_ten_readings_and_restarts_after_a_jump():
  v = 80 / 3.6
  ten = deque([26.0 - 0.15 * i for i in range(10)], maxlen=11)  # 24.65 m, closing 3 m/s not known yet
  assert alc_mod.rear_cell_closing(ten) == 0.0 and not front_cell_gap_short(ten, v)
  src = FrontCellSource(True)
  cs = SimpleNamespace(vEgo=v, sideCells=side_cells(left=cell(30.0)))
  for i in range(11):
    cs.sideCells = side_cells(left=cell(30.0 - 0.15 * i))
    src.update(cs)
  assert len(src.distances[0]) == 11
  cs.sideCells = side_cells(left=cell(24.0))  # a jump of 4.5 m: a new reading
  src.update(cs)
  assert list(src.distances[0]) == [24.0]


def test_0_15_s_to_wait_and_1_0_s_after():
  src = FrontCellSource(True)
  near = SimpleNamespace(vEgo=80 / 3.6, sideCells=side_cells(left=cell(8.0)))
  gone = SimpleNamespace(vEgo=80 / 3.6, sideCells=side_cells())
  for _ in range(REAR_CELL_HOLD_FRAMES - 1):
    src.update(near)
    assert not src.waiting[0] and src.report(near, 0) == alc_mod.SideReport("front_cells", False)
  src.update(gone)  # two frames are not enough
  for _ in range(30):
    src.update(gone)
    assert not src.waiting[0]
  for _ in range(REAR_CELL_HOLD_FRAMES):
    src.update(near)
  assert src.waiting[0] and not src.waiting[1]
  assert src.report(near, 0) == alc_mod.SideReport(RadarTrackSource.name, True, False, False)
  after = 0
  while True:
    src.update(gone)
    if not src.waiting[0]:
      break
    after += 1
  # ready again at the 20th frame after the last short one (1.0 s), as RadarTrackSource gap_clear_frames
  assert after + 1 == round(RADAR_CLEAR_TIME / DT_MDL)


@pytest.mark.parametrize("cells_kw", [{"hda": 0}, {"fresh": False}, {"available": False}])
def test_a_wait_runs_out_also_when_the_cells_stop_being_trusted(cells_kw):
  src = FrontCellSource(True)
  for _ in range(5):
    src.update(SimpleNamespace(vEgo=22.0, sideCells=side_cells(left=cell(8.0))))
  assert src.waiting[0]
  untrusted = SimpleNamespace(vEgo=22.0, sideCells=side_cells(left=cell(8.0), **cells_kw))
  n = 0
  while src.waiting[0]:
    src.update(untrusted)
    n += 1
  assert n == round(RADAR_CLEAR_TIME / DT_MDL)  # 19 waiting frames + the ready one


# ---- 1 the drive -----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("kph,near", [(50, 8.0), (80, 8.0), (100, 5.0), (80, 0.0)])
def test_the_automatic_start_waits_until_the_cell_car_is_past_the_gap(kph, near):
  d = drive(kph)
  limit = gap_limit(kph)
  d.blinker("left")
  run_cell(d, near, 3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  assert d.alc.block_reason(LCD.left) == "radar_tracks_wait" and d.alc.state == AutoState.waiting
  assert not any(d.blocked) and not d.alc.radar_occupied(LCD.left) and not d.alc.rear_cell_occupied(LCD.left)
  run_cell(d, limit - 0.3, 2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  run_cell(d, limit + 0.3, RADAR_CLEAR_TIME - 0.1)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.waiting
  run_cell(d, limit + 0.3, 0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_a_closing_cell_car_counts_its_gap_two_seconds_ahead():
  # 80 km/h: 28 m ahead closing at 3 m/s is past 22.2 m now but within it 2 s from now (after the 0.5 s for the speed)
  d = drive(80)
  d.blinker("left")
  out = []
  dist = 28.0
  for _ in range(round(2.0 / DT_MDL)):
    d.cs.sideCells = side_cells(left=cell(dist))
    d.step()
    out.append((d.dh.lane_change_state, d.alc.block_reason(LCD.left)))
    dist -= 3.0 * DT_MDL
  assert all(s == LCS.preLaneChange for s, _ in out) and out[-1][1] == "radar_tracks_wait" and not any(d.blocked)
  # the same car not closing (28 m, past the gap): it starts after the start delay
  d2 = drive(80)
  d2.blinker("left")
  out2 = frames(d2, 2.0, lambda d, i: setattr(d.cs, "sideCells", side_cells(left=cell(28.0))))
  assert any(f[0] == LCS.laneChangeStarting for f in out2)


def test_the_nudge_waits_the_same_way():
  # the car is in the cell 0.5 s before the turn signal and the nudge (the nudge starts at once, without a start delay)
  d = drive(80, mode=MODE_NUDGE)
  run_cell(d, 8.0, 0.5)
  d.blinker("left")
  d.nudge("left")
  run_cell(d, 8.0, 2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "radar_tracks_wait"
  assert not any(d.blocked)
  out = frames(d, RADAR_CLEAR_TIME + 0.2, lambda d, i: setattr(d.cs, "sideCells", side_cells(left=cell(30.0))))
  start = next(i for i, f in enumerate(out) if f[0] == LCS.laneChangeStarting)
  assert start == round(RADAR_CLEAR_TIME / DT_MDL) - 1  # 1.0 s after the cell car is past the gap (the 20th frame)


def test_the_other_side_cell_changes_nothing():
  a, b = drive(80), drive(80)
  for d in (a, b):
    d.blinker("left")
  out_a = frames(a, 3.0, lambda d, i: setattr(d.cs, "sideCells", side_cells(right=cell(5.0))))
  out_b = frames(b, 3.0)
  left = [f[:6] + (f[7], f[9]) for f in out_a]  # the left (blinker) side; the right side waits on its own
  assert left == [f[:6] + (f[7], f[9]) for f in out_b] and any(f[0] == LCS.laneChangeStarting for f in out_a)
  assert out_a[-1][6] == "radar_tracks_wait" and out_a[-1][8] is False


def test_no_alert_no_cancel_no_blind_spot_input():
  d = drive(80)
  d.blinker("left")
  d.cs.sideCells = side_cells()
  for _ in range(round(3.0 / DT_MDL)):
    d.step()
    if d.dh.lane_change_state == LCS.laneChangeStarting:
      break
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.lane_change_prob = 0.5  # the model keeps the lane change going (DesireHelper stays in laneChangeStarting)
  # a car appears in the left front cell 2 m ahead during the lane change: it goes on (no return), no alert
  for _ in range(round(1.0 / DT_MDL)):
    d.cs.sideCells = side_cells(left=cell(2.0))
    d.step()
    assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
    assert d.alc.abort_reason(LCD.left) == "" and not d.blocked[-1]
    assert not d.alc.radar_occupied(LCD.left) and not d.alc.rear_cell_occupied(LCD.left)


@pytest.mark.parametrize("kph", [50, 80, 100])
def test_the_screen_and_cluster_show_the_radar_side_front_gap_wait(kph):
  # the same car 8 m ahead in the left lane, seen by the radar only (as kova_sidegap_1205) or by the front cell only
  radar, cells = drive(kph), drive(kph)
  for d in (radar, cells):
    d.blinker("left")
  out_radar = frames(radar, 3.0, lambda d, i: setattr(d, "points", [point(7, 8.0, LEFT_LANE_Y, 0.0)]))
  out_cells = frames(cells, 3.0, lambda d, i: setattr(d.cs, "sideCells", side_cells(left=cell(8.0))))
  assert out_radar == out_cells
  assert out_cells[-1][2] == "radar_tracks_wait" and out_cells[-1][3] == AutoState.waiting and out_cells[-1][7] is False


@pytest.mark.parametrize("case", ["hda0", "stale", "no_flag", "status30", "status2", "empty", "no_cells_field", "no_radar"])
def test_untrusted_empty_status_no_cells_and_no_radar_are_as_before(case):
  radar = case != "no_radar"
  base, new = drive(80, radar=radar), drive(80, radar=radar)
  for d in (base, new):
    d.blinker("left")
  kw = {"hda0": {"hda": 0}, "stale": {"fresh": False}, "no_flag": {"available": False}}.get(case, {})
  left = {"status30": cell(5.0, status=30), "status2": cell(5.0, status=2), "empty": empty()}.get(case, cell(5.0))

  def set_cells(d, i):
    if case == "no_cells_field":
      d.cs.__dict__.pop("sideCells", None)
    else:
      d.cs.sideCells = side_cells(left=left, **kw)

  out_new = frames(new, 4.0, set_cells)
  out_base = frames(base, 4.0)
  assert out_new == out_base
  assert any(s == LCS.laneChangeStarting for s, *_ in out_new)
  if case == "no_radar":
    assert not new.alc.front_cells.has_radar


def test_the_lane_change_speed_does_not_read_the_front_cells(monkeypatch):
  text = (REPO / "openpilot/kovapilot/longitudinal/lane_change_speed.py").read_text(encoding="utf-8")
  assert "leftFront" not in text and "rightFront" not in text and "front_cell" not in text

  class CarWithFrontCells:
    def __init__(self, real, distance):
      self._real, self._distance = real, distance

    def __getattr__(self, name):
      return getattr(self._real, name)

    def CarState(self, **kw):
      cells = dict(kw.get("sideCells", {}))
      cells["leftFront"] = cells["rightFront"] = {"status": 1, "detected": True, "distance": self._distance}
      return self._real.CarState(**{**kw, "sideCells": cells})

  scenes = [{"v0": 80 / 3.6, "cruise": 100, "front": (25.0, 80 / 3.6 - 3)},  # a radar side front car: the speed fits behind it
            {"v0": 80 / 3.6, "cruise": 100}]  # only the cell sees a car: nothing changes
  base = [lcs_test.Scene(**s).run() for s in scenes]
  monkeypatch.setattr(lcs_test, "car", CarWithFrontCells(lcs_test.car, 6.0))
  new = [lcs_test.Scene(**s).run() for s in scenes]
  for a, b in zip(base, new, strict=True):
    for k in ("v", "a", "cap", "floor"):
      np.testing.assert_array_equal(a[k], b[k])
    assert list(a["active"]) == list(b["active"]) and list(a["reason"]) == list(b["reason"])
  assert np.isfinite(base[0]["cap"]).any()  # the radar side front car slows it (as before)
  assert not np.isfinite(new[1]["cap"]).any()  # a car only the cell sees: no slowing


# ---- 2 the lane line camera is gone -----------------------------------------------------------------------------------
class EdgeDrive(NavDrive):
  """NavDrive with a recorded-like kovaLaneLine in sm (dashed on both sides): nothing reads it any more."""

  def step(self, n=1):
    for _ in range(n):
      self.now += FRAME_NS
      m = model(self.offset, left_lane=self.left_lane)
      line = SimpleNamespace(valid=True, leftType=0, rightType=0, leftDashedCount=5, rightDashedCount=5)
      sm = SM({"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "kovaNavigation": self.nav,
               "kovaLaneLine": line}, {"kovaNavigation": self.now, "kovaLaneLine": self.now})
      if self.radar:
        sm["radarTracks"] = no_tracks()
      driver_cs = self.nb.driver_blinkers(self.cs) if hasattr(self.cs, "blinkerStalkFresh") else self.cs
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob, driver_cs, self.now)
      self.dh.update(driver_cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      if hasattr(self.cs, "blinkerStalkFresh"):
        self.signal = self.nb.update(sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
    return self.dh.lane_change_state


@pytest.mark.parametrize("lanes,side", [((3, 1), "left"), ((3, 3), "right"), ((1, 1), "left"), ((1, 1), "right")])
def test_the_navigation_outermost_lane_always_blocks_also_with_a_dashed_line(lanes, side):
  d = EdgeDrive(lanes=lanes, mode=MODE_AUTO)
  d.blinker(side)
  d.seconds(5.0)
  assert not any(s[0] == LCS.laneChangeStarting for s in d.states)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.edgeLane and d.alc.reason == "nav_edge"
  other = "right" if side == "left" else "left"
  if lanes == (3, 1) or lanes == (3, 3):
    d2 = EdgeDrive(lanes=lanes, mode=MODE_AUTO)
    d2.blinker(other)
    d2.seconds(3.0)
    assert any(s[0] == LCS.laneChangeStarting for s in d2.states)  # the inner side as before


def test_no_lane_camera_code_process_or_setting():
  assert importlib.util.find_spec("openpilot.kovapilot.vision") is None
  assert not hasattr(AutoLaneChange, "lane_camera_lifts") and not hasattr(AutoLaneChange, "read_lane_camera")
  alc = AutoLaneChange(car_params(True), mode=MODE_AUTO)
  assert not hasattr(alc, "lane_camera_release") and not hasattr(alc, "lane_camera_mode")
  with pytest.raises(TypeError):
    AutoLaneChange(car_params(True), mode=MODE_AUTO, lane_camera=2)
  from openpilot.system.manager.process_config import managed_processes
  assert "kovalaned" not in managed_processes and "navcamd" in managed_processes
  # kova_up10_1215 5부: with modeld's addon (kovapilot/addon/modeld.py)
  modeld = (REPO / "openpilot/selfdrive/modeld/modeld.py").read_text(encoding="utf-8") + \
    (REPO / "openpilot/kovapilot/addon/modeld.py").read_text(encoding="utf-8")
  assert "kovaLaneLine" not in modeld and "kovaLaneCameraRelease" not in modeld
  assert not (REPO / "openpilot/system/manager/lane_camera_startup.py").exists()
  assert LANE_CAMERA_KEY in RETIRED_KEYS
  assert LANE_CAMERA_KEY not in {s["key"] for s in load_bundled_catalog()["settings"]}


@pytest.mark.parametrize("saved", [2, 1, 0])
def test_an_old_store_with_the_lane_camera_key_reads_the_other_settings(saved):
  # the janpoo comma 12/07-12/09: lane change 2, turn signal 2, lane camera 2, lane centering 1
  values = {"steering.lane_change_mode": 2, "steering.auto_blinker": 2, LANE_CAMERA_KEY: saved, "steering.lane_centering": 1,
            "steering.always_on": 1}
  backend = MemoryBackend({"schemaVersion": 1, "revision": 7, "values": dict(values)})
  store = KovaParamsStore(backend)
  got = store.values()
  assert LANE_CAMERA_KEY not in got
  for key, value in values.items():
    if key != LANE_CAMERA_KEY:
      assert got[key] == value, key
  store.initialize_storage()
  assert len(backend.put_calls) == 1 and LANE_CAMERA_KEY not in backend.value["values"]
  assert {k: backend.value["values"][k] for k in values if k != LANE_CAMERA_KEY} == {k: v for k, v in values.items() if k != LANE_CAMERA_KEY}
  KovaParamsStore(backend).initialize_storage()
  assert len(backend.put_calls) == 1  # dropped once


def test_the_settings_import_skips_the_lane_camera_key(tmp_path):
  from openpilot.kovapilot.tests import test_kova_params_share as share
  path = share.share_file(tmp_path, {LANE_CAMERA_KEY: 2, "steering.lane_change_mode": 2})
  b = share.Params({"steering.lane_change_mode": 1})
  plan = share.imp.plan_import(share.store(b), share.imp.read_share_file(path))
  assert LANE_CAMERA_KEY not in plan.changes and plan.changes == {"steering.lane_change_mode": 2}
  assert share.imp.main([str(path), "--apply"], params=b) == 0
  assert LANE_CAMERA_KEY not in share.store(b).values() and share.store(b).values()["steering.lane_change_mode"] == 2
