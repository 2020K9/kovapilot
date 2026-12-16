"""KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31 '1. A 2. A 3. A 4. A'): the CPU cuts of step 4 give the same values as before.

- radartracksd decodes only the frames of the buses its radar parsers read (radar_buses, can_list_on_buses): the frames,
  the packets and their times, and the radar output (radarTracks bytes) are the same as with the whole list.
- lane_centering works the lane centre, the path point and whether a grid increases out once per model frame (Sample.memo,
  Inputs.memo): with a memo every value and the whole LaneCentering state are the same as without one (the code before).
- auto_lane_change side_lane_width / side_radar_objects make the line arrays once: the same as the code before (kept below).
- card asks _cruise_inputs_valid once per step (both set speed syncs asked it), and params_thread reads the saved settings
  once per pass for its three readers (OnceValues): the same values, the same errors.
KOVA: 레이더는 읽는 버스만 풀기, 가운데 맞춤은 한 프레임에 같은 보간 한 번, 옆 차로 계산은 선 배열 한 번 — 모두 앞 꼴과 같은 값."""
import dataclasses
import math
import random
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.addon import card as kova_card  # kova_up10_1215 3부: card's KOVA part moved there
from openpilot.cereal import log
from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_interface import GROUP3_DBC, GROUP3_MSG_COUNT, GROUP3_START_ADDR, SCC_TRACK_ID, RadarInterface
from opendbc.car.hyundai.tests.test_hyundai_radar_group3 import EMPTY, ioniq9_fingerprint, ioniq9_params, obj
from openpilot.common.params import Params
from openpilot.kovapilot.bridges.road_limit_sync import read_road_limit_sync
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise
from openpilot.kovapilot.config.cruise_sync_settings import read_cruise_sync_settings
from openpilot.kovapilot.config.kova_params import (AUTO_CRUISE_KEY, CRUISE_SYNC_KEY, CRUISE_SYNC_SHADOW_KEY, KOVA_PARAMS_KEY,
                                                    ROAD_LIMIT_SYNC_KEY, KovaParamsError, KovaParamsStore, ParamsKovaParamsBackend)
from openpilot.kovapilot.lateral import auto_lane_change as alc
from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car import radartracksd as rtd
from openpilot.selfdrive.pandad import can_capnp_to_list

GROUP3_ADDRS = range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT)
LOOP_NS = 10_000_000


# ***** radartracksd *****

def pack(t, frames):
  """A 'can' event with this logMonoTime (card and radartracksd get them from pandad like this)."""
  dat = log.Event.new_message(valid=True, logMonoTime=t)
  can = dat.init('can', len(frames))
  for i, (address, data, src) in enumerate(frames):
    can[i].address, can[i].dat, can[i].src = address, data, src
  return dat.to_bytes()


class RadarFeed:
  """Group 3 frames every 5 loops, the camera SCC_CONTROL every other loop and other buses' frames (also radar
  addresses on them), packed as card gets them; sometimes two packets in one drain, sometimes an empty one."""

  def __init__(self, CP, seed):
    self.rng = random.Random(seed)
    self.g3 = CANPacker(GROUP3_DBC)
    self.pt = CANPacker("hyundai_canfd_generated")
    self.acan, self.cam = CanBus(CP).ACAN, CanBus(CP).CAM
    self.t = 1_000_000_000
    self.loop = 0

  def frames(self):
    r = self.rng
    self.loop += 1
    out = []
    if self.loop % 5 == 0:
      objects = [obj(k + 1, r.uniform(5., 120.), r.uniform(-6., 6.), r.uniform(-20., 5.)) for k in range(r.randrange(0, 8))]
      slots = objects + [EMPTY] * (GROUP3_MSG_COUNT - len(objects))
      out += [tuple(self.g3.make_can_msg(addr, self.acan, slot)) for addr, slot in zip(GROUP3_ADDRS, slots, strict=True)
              if r.random() > 0.02]
    if self.loop % 2 == 0 and r.random() > 0.1:
      out.append(tuple(self.pt.make_can_msg("SCC_CONTROL", self.cam, {"ACC_ObjDist": r.choice([0., r.uniform(1., 160.)]),
                                                                       "ACC_ObjRelSpd": r.uniform(-20., 5.)})))
    for _ in range(r.randrange(20, 90)):  # the rest of the bus: other buses, echoes, radar addresses elsewhere
      bus = r.choice([0, 1, 2, 128, 129, 130, self.acan, self.cam])
      addr = r.choice([0x1A0, 0x400, 0x41D, 0xEA, 0x160, r.randrange(0x10, 0x7FF)])
      out.append((addr, bytes(r.randrange(256) for _ in range(r.choice([8, 24, 32]))), bus))
    r.shuffle(out)
    return out

  def drain(self):
    raws = []
    for _ in range(self.rng.choice([1, 1, 1, 2])):
      self.t += LOOP_NS
      raws.append(pack(self.t, self.frames() if self.rng.random() > 0.03 else []))
    return raws


def test_radar_buses_are_the_parsers_buses():
  CP = ioniq9_params(ioniq9_fingerprint())
  RI = RadarInterface(CP)
  assert rtd.radar_buses(RI) == {CanBus(CP).ACAN, CanBus(CP).CAM} == {RI.rcp.bus, RI.rcp_scc.bus}
  # without a parser (no radar, a stand-in): the whole list as before
  assert rtd.radar_buses(SimpleNamespace(update=lambda _: None)) is None
  assert rtd.radar_buses(object()) is None
  CP_none = ioniq9_params(ioniq9_fingerprint(group3=False))
  RI_none = RadarInterface(CP_none)
  assert rtd.radar_buses(RI_none) == (frozenset(p.bus for p in (RI_none.rcp, RI_none.rcp_scc) if p is not None) or None)


def test_can_list_on_buses_is_the_whole_list_filtered():
  feed = RadarFeed(ioniq9_params(ioniq9_fingerprint()), 1)
  for buses in (frozenset({1}), frozenset({1, 2}), frozenset({0, 128, 130}), frozenset({7})):
    for _ in range(300):
      raws = feed.drain()
      whole = can_capnp_to_list(raws)
      assert rtd.can_list_on_buses(raws, buses) == [(t, [f for f in frames if f[2] in buses]) for t, frames in whole]
  assert rtd.can_list_on_buses([], frozenset({1})) == []
  assert rtd.can_list_on_buses([pack(5, [])], frozenset({1})) == [(5, [])]


def test_radar_output_same_with_the_buses_alone():
  """Two radar interfaces of the drive's car, one with the whole list (before), one with radartracksd's list now."""
  CP = ioniq9_params(ioniq9_fingerprint())
  before, now = RadarInterface(CP), RadarInterface(CP)
  buses = rtd.radar_buses(now)
  outs = 0
  for seed in (2, 3):
    feed = RadarFeed(CP, seed)
    for _ in range(1500):  # past the 5 s startup grace
      raws = feed.drain()
      a = before.update(can_capnp_to_list(raws))
      b = now.update(rtd.can_list_on_buses(raws, buses))
      assert (a is None) == (b is None)
      if a is not None:
        outs += 1
        assert a.to_bytes() == b.to_bytes()
  assert outs > 500
  assert now.rcp.can_valid == before.rcp.can_valid and now.rcp.bus_timeout == before.rcp.bus_timeout
  assert now.rcp_scc.vl == before.rcp_scc.vl and now.rcp.vl == before.rcp.vl


class FakePM:
  def __init__(self):
    self.sent = []

  def send(self, s, msg):
    self.sent.append((s, msg.to_bytes()))


def test_radar_tracks_step_sends_the_same(monkeypatch):
  CP = ioniq9_params(ioniq9_fingerprint())
  feed = RadarFeed(CP, 4)
  drains = [feed.drain() for _ in range(1200)]
  pending = list(drains)
  monkeypatch.setattr(messaging, "drain_sock_raw", lambda sock, wait_for_one=False: pending.pop(0))
  pm = FakePM()
  r = rtd.RadarTracks(CP, can_sock=object(), pm=pm)
  assert r.buses == {CanBus(CP).ACAN, CanBus(CP).CAM}
  ref, ref_pm = RadarInterface(CP), FakePM()
  for raws in drains:
    r.step()
    RD = ref.update(can_capnp_to_list(raws))
    if RD is not None:
      rtd.publish_radar_tracks(ref_pm, RD)
  strip = [(s, messaging.log_from_bytes(b).radarTracks.as_builder().to_bytes()) for s, b in pm.sent]
  assert len(pm.sent) > 200
  assert strip == [(s, messaging.log_from_bytes(b).radarTracks.as_builder().to_bytes()) for s, b in ref_pm.sent]


# ***** lane_centering *****

def old_at(xs, ys, x):
  """lane_centering.at before kova_cpuopt4_1207."""
  if len(xs) < 2 or len(xs) != len(ys) or not math.isfinite(x):
    return None
  if x < xs[0] or x > xs[-1]:
    return None
  if not np.all(np.diff(xs) > 0.):
    return None
  value = float(np.interp(x, xs, ys))
  return value if math.isfinite(value) else None


def grid(r, n=33, far=100., odd=0.05):
  xs = np.linspace(0., far, n) if r.random() > odd else np.array(sorted(r.uniform(-5., far) for _ in range(n)))
  if r.random() < odd / 2:
    xs[r.randrange(1, n)] = xs[0]  # does not increase
  return xs


class Road:
  """Lane lines and the model path that move a little every frame (now and then a jump, a lost line, an odd grid)."""

  def __init__(self, r, odd=0.05):
    self.r = r
    self.odd = odd  # how often a frame is odd (grid, NaN, a weak line)
    self.centre, self.bend, self.width = 0., 0., 3.5

  def inputs(self, kph=None):
    r = self.r
    self.centre = float(np.clip(self.centre + r.gauss(0., 0.01) + (r.uniform(-1., 1.) if r.random() < 0.005 else 0.), -0.7, 0.7))
    self.bend = float(np.clip(self.bend + r.gauss(0., 5e-6), -5e-4, 5e-4))
    self.width = float(np.clip(self.width + r.gauss(0., 0.005), 2.4, 4.6))
    xs = grid(r, odd=self.odd)
    left = np.array([self.centre - self.width / 2 + self.bend * x * x / 2 + r.gauss(0., 0.01) for x in xs])
    right = left + self.width + np.array([r.gauss(0., 0.01) for _ in xs])
    if r.random() < self.odd / 5:
      left[r.randrange(len(xs))] = float("nan")
    path_x = grid(r, far=120., odd=self.odd)
    path_y = np.array([self.bend * x * x / 2 + r.gauss(0., 0.05) for x in path_x])
    speed = (kph if kph is not None else r.choice([r.uniform(0., 30.), r.uniform(30., 130.)])) / 3.6
    prob = (lambda: r.uniform(0.75, 1.)) if r.random() > self.odd else (lambda: r.uniform(0.2, 0.8))
    return lc.Inputs(lat_active=r.random() > 0.002, v_ego=speed, steering_pressed=r.random() < 0.002,
                     driver_blinker=r.random() < 0.001, lane_change=False, auto_lane_change=False, returning=False,
                     nav_turn_signal=False, desire=0.3 if r.random() < 0.002 else 0., model_curvature=self.bend + r.gauss(0., 1e-4),
                     lane_x=xs, left_y=left, right_y=right, left_prob=prob(), right_prob=prob(), path_x=path_x, path_y=path_y)


def lane_inputs(r, kph=None):
  return Road(r).inputs(kph)


def test_at_with_and_without_memo_like_before():
  r = random.Random(11)
  for _ in range(400):
    i = lane_inputs(r)
    memo = {}
    for x in (0., 5., 0.5, r.uniform(-10., 130.), float("nan"), float("inf"), 100., 120.):
      for xs, ys, name in ((i.lane_x, i.left_y, "lane_x"), (i.lane_x, i.right_y, "lane_x"), (i.path_x, i.path_y, "path_x")):
        want = old_at(xs, ys, x)
        assert repr(lc.at(xs, ys, x)) == repr(want)
        assert repr(lc.at(xs, ys, x, memo, name)) == repr(want)
  assert lc.at([0.], [1.], 0.) is None and lc.at([0., 1.], [1.], 0.5) is None


def test_centre_and_path_point_once_per_frame_same_values():
  r = random.Random(12)
  for _ in range(400):
    i = lane_inputs(r)
    plain = lc.Sample(1.0, True, i.v_ego, i.model_curvature, i.lane_x, i.left_y, i.right_y, i.left_prob, i.right_prob, i.path_x,
                      i.path_y)
    memo = lc.Sample(1.0, True, i.v_ego, i.model_curvature, i.lane_x, i.left_y, i.right_y, i.left_prob, i.right_prob, i.path_x,
                     i.path_y, memo={})
    for x in (lc.CAR_POINT, lc.lookahead(i.v_ego), 0., lc.CAR_POINT, lc.lookahead(i.v_ego)):
      want_left, want_right = old_at(i.lane_x, i.left_y, x), old_at(i.lane_x, i.right_y, x)
      want = None if want_left is None or want_right is None else ((want_left + want_right) / 2., want_right - want_left)
      assert repr(lc.centre(plain, x)) == repr(want) == repr(lc.centre(memo, x))
      assert repr(lc.path_at(plain, x)) == repr(old_at(i.path_x, i.path_y, x)) == repr(lc.path_at(memo, x))
    for f in (lc.car_offset, lc.offsets):
      assert repr(f(plain)) == repr(f(memo))
    assert repr(lc.geometry_low(plain, 0.1)) == repr(lc.geometry_low(memo, 0.1))


def state(c: lc.LaneCentering):
  ce, le = c.centering, c.learner
  return repr((c.state, c.accel, c.reason, c.low_dk, ce.blend, ce.integral, ce.last_car, ce.hold, ce.accel, ce.acting, ce.cut,
               ce.integral_held, le.s, le.n, le.g, le.s_use, le.p_f, le.on, le.on_t, le.lost_t, le.e0, le.dk, le.learning,
               le.clamped, le.held))


def test_lane_centering_frames_same_with_the_frame_memo():
  """LaneCentering.step as modeld runs it (one memo per frame, update_modeld) against no memo (the code before): every
  correction and the whole state, frame by frame, at high and low speed, with the lines coming and going."""
  r = random.Random(13)
  road = Road(r, odd=0.002)
  a = lc.LaneCentering(setting=lc.SETTING_ON, low=lc.SETTING_ON, car="HYUNDAI_IONIQ_9")
  b = lc.LaneCentering(setting=lc.SETTING_ON, low=lc.SETTING_ON, car="HYUNDAI_IONIQ_9")
  for c in (a, b):
    c.set_model_key("local:" + "0" * 64)
  active = low = 0
  for k in range(6000):
    kph = 15. + 8. * math.sin(k / 300.) if (k // 1500) % 2 else 70. + 30. * math.sin(k / 200.)
    i = road.inputs(kph)
    out_a = a.step(i)
    out_b = b.step(dataclasses.replace(i, memo={}))
    assert repr(out_a) == repr(out_b), k
    assert state(a) == state(b), k
    active += a.centering.acting
    low += a.low_dk != 0.
  assert active > 500 and low > 500


def test_update_modeld_takes_a_new_memo_every_frame():
  c = lc.LaneCentering(setting=lc.SETTING_ON, low=lc.SETTING_ON, car="HYUNDAI_IONIQ_9")
  memos = []
  c.step = lambda i: memos.append(i.memo) or 0.

  def model(offset):
    m = log.ModelDataV2.new_message()
    lines = m.init("laneLines", 4)
    for n, y in enumerate((-5.4, -1.8 + offset, 1.8 + offset, 5.4)):
      lines[n].x = [float(x) for x in np.linspace(0., 100., 33)]
      lines[n].y = [y] * 33
    m.laneLineProbs = [0.9] * 4
    m.position.x = [float(x) for x in np.linspace(0., 120., 33)]
    m.position.y = [0.] * 33
    return m
  sm = {"carControl": SimpleNamespace(latActive=True)}
  cs = SimpleNamespace(steeringPressed=False, leftBlinker=False, rightBlinker=False)
  for offset in (0., 0.3):
    c.update_modeld(sm, model(offset), cs, log.LaneChangeState.off, None, 20.)
  assert len(memos) == 2 and memos[0] == {} and memos[1] == {} and memos[0] is not memos[1]


# ***** auto_lane_change *****

def old_side_lane_width(model, side, v_ego):
  """auto_lane_change.side_lane_width before kova_cpuopt4_1207."""
  lines, edges = model.laneLines, model.roadEdges
  if len(lines) < 4 or len(edges) < 2:
    return 0.0, 0.0, 0.0
  inner, outer, edge = (lines[1], lines[0], edges[0]) if side == 0 else (lines[2], lines[3], edges[1])
  if len(inner.x) == 0 or len(outer.x) == 0 or len(edge.x) == 0:
    return 0.0, 0.0, 0.0
  x = max(v_ego * alc.SIDE_LANE_LOOKAHEAD, 5.0)
  y_inner = float(np.interp(x, inner.x, inner.y))
  to_edge = abs(y_inner - float(np.interp(x, edge.x, edge.y)))
  width = min(abs(y_inner - float(np.interp(x, outer.x, outer.y))), to_edge)
  x_far = max(v_ego * alc.SIDE_EDGE_LOOKAHEAD, 10.0)
  to_edge_far = abs(float(np.interp(x_far, inner.x, inner.y)) - float(np.interp(x_far, edge.x, edge.y)))
  return width, to_edge, to_edge_far


def old_side_radar_objects(points, model, side):
  """auto_lane_change.side_radar_objects before kova_cpuopt4_1207."""
  lines = model.laneLines
  if len(lines) < 4 or len(lines[1].x) == 0 or len(lines[2].x) == 0:
    return []
  towards = -1.0 if side == 0 else 1.0
  objects = []
  for point in points:
    if alc.is_scc_track(point.trackId):
      continue
    x = point.dRel + alc.RADAR_TO_CAMERA
    left, right = float(np.interp(x, lines[1].x, lines[1].y)), float(np.interp(x, lines[2].x, lines[2].y))
    width = float(np.clip(abs(right - left), alc.RADAR_LANE_WIDTH_MIN, alc.RADAR_LANE_WIDTH_MAX))
    lateral = towards * (-point.yRel - (left if side == 0 else right))
    if alc.RADAR_LANE_MIN <= lateral <= width + alc.RADAR_LANE_EXTRA:
      objects.append((point.trackId, point.dRel, point.vRel, lateral))
  return objects


def random_model(r):
  """A modelV2 like the driving model's (capnp, float32 lists): 4 lane lines, 2 road edges; sometimes short or odd."""
  m = log.ModelDataV2.new_message()
  n = r.choice([33, 33, 33, 0, 2])
  lines = m.init("laneLines", r.choice([4, 4, 4, 3]))
  edges = m.init("roadEdges", 2)
  xs = sorted(r.uniform(0., 190.) for _ in range(n))
  for k, line in enumerate(list(lines) + list(edges)):
    line.x = xs
    base = (-5.4, -1.8, 1.8, 5.4)[k] if k < len(lines) else (-7.5, 7.5)[k - len(lines)]
    line.y = [base + r.uniform(-0.5, 0.5) + (float("nan") if r.random() < 0.002 else 0.) for _ in xs]
  return m


def random_points(r):
  pts = []
  for k in range(r.randrange(0, 30)):
    pts.append(SimpleNamespace(trackId=SCC_TRACK_ID if r.random() < 0.05 else k, dRel=r.choice([r.uniform(-5., 200.), 0.]),
                               yRel=r.uniform(-12., 12.), vRel=r.uniform(-30., 10.)))
  return pts


def test_side_radar_objects_and_lane_width_like_before():
  r = random.Random(14)
  seen = 0
  for _ in range(1500):
    m, pts = random_model(r), random_points(r)
    for side in (0, 1):
      want = old_side_radar_objects(pts, m, side)
      assert repr(alc.side_radar_objects(pts, m, side)) == repr(want)
      seen += len(want)
      v = r.choice([0., r.uniform(0., 40.)])
      assert repr(alc.side_lane_width(m, side, v)) == repr(old_side_lane_width(m, side, v))
  assert seen > 1000
  # the width clip as np.clip, also NaN and infinities
  for width in (float("nan"), float("inf"), -0.0, 0.0, alc.RADAR_LANE_WIDTH_MIN, alc.RADAR_LANE_WIDTH_MAX, 1e9, 3.3):
    assert repr(float(min(max(abs(width), alc.RADAR_LANE_WIDTH_MIN), alc.RADAR_LANE_WIDTH_MAX))) == \
      repr(float(np.clip(abs(width), alc.RADAR_LANE_WIDTH_MIN, alc.RADAR_LANE_WIDTH_MAX)))


# ***** card *****

def old_inputs_valid(c, CS, can_rcv_valid):
  """card._cruise_inputs_valid before kova_cpuopt4_1207."""
  return (can_rcv_valid and CS.canValid and not c.CP.passive and c.initialized_prev and
          c.sm.all_checks(['carControl', 'onroadEvents']) and
          not any(e.userDisable or e.softDisable or e.immediateDisable for e in c.sm['onroadEvents']))


class CountingSM(dict):
  def __init__(self, checks, events, frame=None):
    super().__init__(onroadEvents=events)
    if frame is not None:
      self.frame = frame
    self.checks, self.calls = checks, 0

  def all_checks(self, services):
    assert services == ['carControl', 'onroadEvents']
    self.calls += 1
    return self.checks


def disable_event(user=False, soft=False, immediate=False):
  return SimpleNamespace(userDisable=user, softDisable=soft, immediateDisable=immediate)


def test_cruise_inputs_valid_once_per_step_same_value():
  for bits in range(256):
    can_rcv, can_valid, passive, init, checks, frame_on, user, immediate = (bool((bits >> k) & 1) for k in range(8))
    events = [disable_event(), disable_event(user=user, immediate=immediate)]
    c = object.__new__(card.Car)
    c.CP = SimpleNamespace(passive=passive)
    c.initialized_prev = init
    CS = SimpleNamespace(canValid=can_valid)
    c.sm = CountingSM(checks, events, frame=7 if frame_on else None)
    want = old_inputs_valid(c, CS, can_rcv)
    asks = c.sm.calls
    c.sm.calls = 0
    assert c._cruise_inputs_valid(CS, can_rcv) == want
    assert c._cruise_inputs_valid(CS, can_rcv) == want  # the second sync of the same step
    assert c.sm.calls == (asks if frame_on else 2 * asks)
    # the next step, another CS or another CAN state work it out again
    c.sm.checks = not checks
    if frame_on:
      c.sm.frame = 8
    assert c._cruise_inputs_valid(CS, can_rcv) == old_inputs_valid(c, CS, can_rcv)
    CS2 = SimpleNamespace(canValid=not can_valid)
    assert c._cruise_inputs_valid(CS2, can_rcv) == old_inputs_valid(c, CS2, can_rcv)
    assert c._cruise_inputs_valid(CS2, not can_rcv) == old_inputs_valid(c, CS2, not can_rcv)


class CountingStore:
  def __init__(self, values=None, error=None):
    self._values, self.error, self.calls = values, error, 0

  def values(self):
    self.calls += 1
    if self.error is not None:
      raise self.error
    return dict(self._values)


def test_once_values_one_read_new_dicts_same_error():
  s = CountingStore({"a": 1, "b": [2]})
  once = kova_params_cache.OnceValues(s)
  first, second = once.values(), once.values()
  assert first == second == {"a": 1, "b": [2]} and first is not second and s.calls == 1
  first["a"] = 5
  assert once.values()["a"] == 1
  for error in (RuntimeError("r"), OSError("o"), KovaParamsError("k"), KeyError("x")):
    s = CountingStore(error=error)
    once = kova_params_cache.OnceValues(s)
    for _ in range(3):
      with pytest.raises(type(error)) as raised:
        once.values()
      assert raised.value is error
    assert s.calls == 1


def make_params(tmp_path, values, name):
  p = Params((tmp_path / name).as_posix())
  KovaParamsStore(ParamsKovaParamsBackend(p)).initialize_storage()
  state = p.get(KOVA_PARAMS_KEY)
  state["values"].update(values)
  state["revision"] += 1
  p.put(KOVA_PARAMS_KEY, state, block=True)
  return p


def old_pass(c):
  """card params_thread one pass before kova_cpuopt4_1207 (each of the three readers read the saved settings)."""
  c.is_metric = c.params.get_bool("IsMetric")
  c.initial_cruise_speed = c.params.get("InitialCruiseSpeedKph", return_default=True)
  enabled, stock_shadow = read_cruise_sync_settings(c.kova_params)
  if enabled != c.cruise_sync_settings[0] and c._accelerator_pressed():
    enabled = c.cruise_sync_settings[0]
  c.cruise_sync_settings = enabled, stock_shadow, c.params.get_bool("DisengageOnAccelerator")
  c.road_limit_sync_mode = read_road_limit_sync(c.kova_params) if c.road_limit_sync is not None else 0
  controller = getattr(c.CI, "CC", None)
  if controller is not None and hasattr(controller, "stock_auto_cruise_allowed"):
    controller.stock_auto_cruise_allowed = read_auto_cruise(c.params) and not c.cruise_sync_settings[2]


class Once:
  def __init__(self):
    self.n = 0

  def is_set(self):
    self.n += 1
    return self.n > 1


def card_for(p, gas, sync0, road=True):
  c = object.__new__(card.Car)
  c.params = p
  c.kova_params = kova_params_cache.CachedKovaValues(p)
  c.cruise_sync_settings = (sync0, False, False)
  c.CS_prev = SimpleNamespace(gasPressed=gas)
  c.road_limit_sync = object() if road else None
  c.CI = SimpleNamespace(CC=SimpleNamespace(stock_auto_cruise_allowed=None))
  return c


def test_params_thread_reads_the_settings_once_same_values(tmp_path, monkeypatch):
  monkeypatch.setattr(kova_card, "REPLAY", True)  # no applied-setting file
  monkeypatch.setattr(card.time, "sleep", lambda s: None)
  reads = []
  saved_bytes = kova_params_cache.CachedKovaValues._saved_bytes
  monkeypatch.setattr(kova_params_cache.CachedKovaValues, "_saved_bytes", lambda self: reads.append(1) or saved_bytes(self))
  cases = 0
  for k, (sync, shadow, road_mode, auto) in enumerate((s, sh, m, a) for s in (0, 1) for sh in (0, 1) for m in (0, 1, 2) for a in (0, 1)):
    p = make_params(tmp_path, {CRUISE_SYNC_KEY: sync, CRUISE_SYNC_SHADOW_KEY: shadow, ROAD_LIMIT_SYNC_KEY: road_mode,
                               AUTO_CRUISE_KEY: auto}, f"p{k}")
    p.put_bool("DisengageOnAccelerator", k % 3 == 0, block=True)
    for gas in (False, True):
      for sync0 in (False, True):
        for road in (True, False):
          monkeypatch.setattr(kova_params_cache, "_shared", None)
          old, new = card_for(p, gas, sync0, road), card_for(p, gas, sync0, road)
          del reads[:]
          old_pass(old)
          old_reads = len(reads)
          del reads[:]
          new.params_thread(Once())
          assert len(reads) == 1 and old_reads == (3 if road else 2)
          assert (new.cruise_sync_settings, new.road_limit_sync_mode, new.CI.CC.stock_auto_cruise_allowed, new.is_metric,
                  new.initial_cruise_speed) == (old.cruise_sync_settings, old.road_limit_sync_mode,
                                                old.CI.CC.stock_auto_cruise_allowed, old.is_metric, old.initial_cruise_speed)
          cases += 1
  # broken saved settings: each reader falls back as before
  p = make_params(tmp_path, {}, "broken")
  Path(p.get_param_path(KOVA_PARAMS_KEY)).write_bytes(b"\xff\x00{")
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  old, new = card_for(p, False, True), card_for(p, False, True)
  old_pass(old)
  new.params_thread(Once())
  assert (new.cruise_sync_settings, new.road_limit_sync_mode, new.CI.CC.stock_auto_cruise_allowed) == \
    (old.cruise_sync_settings, old.road_limit_sync_mode, old.CI.CC.stock_auto_cruise_allowed)
  assert cases == 24 * 8


def test_read_auto_cruise_with_the_pass_values(tmp_path, monkeypatch):
  for k, auto in enumerate((0, 1)):
    p = make_params(tmp_path, {AUTO_CRUISE_KEY: auto}, f"a{k}")
    monkeypatch.setattr(kova_params_cache, "_shared", None)
    assert read_auto_cruise(p) == (auto == 1) == read_auto_cruise(p, kova_params_cache.OnceValues(kova_params_cache.CachedKovaValues(p)))
  assert read_auto_cruise(None, CountingStore(error=OSError("o"))) is False
  assert read_auto_cruise(None, CountingStore(error=KovaParamsError("k"))) is False
