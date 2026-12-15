"""KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): the six settings modeld reads every second (lane centering 2, automatic
lane change 3, navigation turn signal 1) go through one cache per Params (kova_params_cache.kova_values) instead of a new
KovaParamsStore at every read (the catalog loaded and checked twice each time: 36.7 ms in one frame on the comma, 12/07
06:20:02). With a real Params in a temporary folder:
  1 the same values as KovaParamsStore(ParamsKovaParamsBackend(params)).values() with each reader's own check (the old way,
    computed here), for every value of the six, the defaults, a missing key and broken saved settings (broken bytes, another
    schemaVersion, a wrong value type, an unknown key, no file)
  2 the three features with one Params over 100 s (2,000 model frames): the store made once (the catalog loaded once for it
    and once for bundled_setting); a changed kova_params.json makes it again once
  3 a saved change applies at the next read frame of all three, not in a frame before it
  4 the read frames stay: every SETTING_POLL_FRAMES (20) model frames, 3 times in 60 frames for each of the six readers
  5 the six reads of one frame decode the saved values once when they changed, not at all when they did not (the old way: 6)
KOVA: 매초 여섯 번 설정 읽기를 Params 하나에 캐시 하나로 — 값·읽는 프레임·1초 안 적용 그대로, 설정 목록은 한 번."""
import os
import threading
from pathlib import Path

import pytest

from openpilot.common.params import Params
from openpilot.kovapilot.config import kova_params, kova_params_cache
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsStore, ParamsKovaParamsBackend, bundled_setting
from openpilot.kovapilot.config.setting_conditions import car_effective
from openpilot.kovapilot.lateral import auto_lane_change as alc
from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.kovapilot.lateral.auto_lane_change import AutoLaneChange
from openpilot.kovapilot.lateral.lane_centering import LaneCentering
from openpilot.kovapilot.navigation import nav_blinker as nb
from openpilot.kovapilot.navigation.nav_blinker import NavBlinker
from openpilot.kovapilot.tests.test_one_touch_hold_1206 import capnp_cp

CP = capnp_cp()  # IONIQ 9 like: the blind-spot monitor and turn signal output (the one-touch hold can run)
# kova_frontcell_1209: CAM is the retired lane camera key, still saved on the janpoo comma (ignored when read)
LCM, AB, CAM, HOLD = alc.LANE_CHANGE_MODE_KEY, nb.AUTO_BLINKER_KEY, "steering.lane_camera_nav_edge", alc.ONE_TOUCH_HOLD_KEY
LCN, LOW = lc.LANE_CENTERING_KEY, lc.LOW_KEY
SIX = (LCN, LOW, LCM, HOLD, AB)  # kova_frontcell_1209: five now (the lane camera reader removed)
JANGPOO = {LCM: 2, AB: 2, CAM: 2, HOLD: 0, LCN: 1, LOW: 1}  # the janpoo comma 12/07 (kova_lc2lane_1207 RESULT)
ALL_ON = {LCM: 2, AB: 2, CAM: 2, HOLD: 1, LCN: 1, LOW: 1}
ALL_OFF = {LCM: 1, AB: 0, CAM: 0, HOLD: 0, LCN: 0, LOW: 0}


def store_values(params):
  return KovaParamsStore(ParamsKovaParamsBackend(params)).values()


def old_read(params, key, ok, default):
  """A reader before kova_setlite_1207: a new store at every read, the same check and the same default."""
  try:
    value = store_values(params)[key]
    return value if ok(value) else default
  except Exception:
    return default


def old_hold(params):
  try:
    return car_effective(bundled_setting(HOLD), store_values(params), CP, params) == 1
  except Exception:
    return False


def _is(options):
  return lambda value: type(value) is int and value in options


READERS = {  # the reader as modeld calls it: (now, the old way)
  "lane_centering.read_setting": (lc.read_setting, lambda p: old_read(p, LCN, _is((0, 1)), lc.SETTING_DEFAULT)),
  "lane_centering.read_low_setting": (lc.read_low_setting, lambda p: old_read(p, LOW, _is((0, 1)), lc.LOW_DEFAULT)),
  "auto_lane_change.read_lane_change_mode": (alc.read_lane_change_mode,
                                             lambda p: old_read(p, LCM, _is((alc.MODE_OFF, alc.MODE_NUDGE, alc.MODE_AUTO)), alc.MODE_DEFAULT)),
  "auto_lane_change.running_one_touch_hold": (lambda p: alc.running_one_touch_hold(p, CP), old_hold),
  "nav_blinker.read_auto_blinker": (nb.read_auto_blinker, lambda p: old_read(p, AB, _is((nb.MODE_OFF, nb.MODE_TURN, nb.MODE_LANE)), nb.MODE_DEFAULT)),
}


@pytest.fixture
def params(tmp_path, monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  return Params((tmp_path / "params").as_posix())


def put_state(params, values, revision=1, schema=1):
  params.put(KOVA_PARAMS_KEY, {"schemaVersion": schema, "revision": revision, "values": dict(values)}, block=True)


def put_bytes(params, data):
  Path(params.get_param_path(KOVA_PARAMS_KEY)).write_bytes(data)


def saved_states():
  """(name, write) for the comparison: every value of the six, the defaults, a missing key, broken saved settings."""
  states = [("no file", lambda p: p.remove(KOVA_PARAMS_KEY)),
            ("initialize_storage", lambda p: KovaParamsStore(ParamsKovaParamsBackend(p)).initialize_storage()),
            ("empty values", lambda p: put_state(p, {})),
            ("janpoo comma", lambda p: put_state(p, JANGPOO)),
            ("all on", lambda p: put_state(p, ALL_ON)),
            ("all off", lambda p: put_state(p, ALL_OFF))]
  for key in SIX:
    for value in bundled_setting(key)["options"]:
      states.append((f"{key}={value}", lambda p, key=key, value=value: put_state(p, {**JANGPOO, key: value})))
  for lcm, ab in ((2, 2), (2, 1), (1, 2), (0, 2)):  # the one-touch hold 1 runs only with the lane change 2 and the turn signal 2
    states.append((f"hold 1 lcm {lcm} ab {ab}", lambda p, lcm=lcm, ab=ab: put_state(p, {**ALL_ON, LCM: lcm, AB: ab})))
  states += [
    ("key missing", lambda p: put_state(p, {k: v for k, v in JANGPOO.items() if k != LCM})),
    ("retired key", lambda p: put_state(p, {"steering.auto_lane_change": 1})),  # moves to the lane change 2
    ("broken bytes", lambda p: put_bytes(p, b'{"schemaVersion": 1, "revision": ')),
    ("not text", lambda p: put_bytes(p, b"\xff\xfe\x00 broken")),
    ("empty file", lambda p: put_bytes(p, b"")),
    ("a list", lambda p: put_bytes(p, b"[1, 2]")),
    ("schemaVersion 2", lambda p: put_state(p, JANGPOO, schema=2)),
    ("bad revision", lambda p: put_state(p, JANGPOO, revision=-1)),
    ("unknown key", lambda p: put_state(p, {**JANGPOO, "steering.no_such_setting": 1})),
    ("string value", lambda p: put_state(p, {**JANGPOO, LCM: "2"})),
    ("float value", lambda p: put_state(p, {**JANGPOO, AB: 2.0})),
    ("bool value", lambda p: put_state(p, {**JANGPOO, LCN: True})),
    ("out of range", lambda p: put_state(p, {**JANGPOO, AB: 3})),  # kova_frontcell_1209: CAM retired
    ("no file again", lambda p: p.remove(KOVA_PARAMS_KEY)),
  ]
  return states


def features(params):
  """modeld's three with its one Params, made in modeld's order (modeld.py: ALC, NB, LCN)."""
  a = AutoLaneChange(CP, params)
  n = NavBlinker(CP, params)
  n.hold_source = getattr(a, "one_touch_hold", None)
  c = LaneCentering(params, car="HYUNDAI_IONIQ_9")
  return a, n, c


def frame(a, n, c):
  """The setting reads of one model frame in modeld's order: AutoLaneChange.update (outside a lane change), NavBlinker.update,
  LaneCentering.update_modeld; each starts with its poll_setting()."""
  a.poll_setting(True)
  n.poll_setting()
  c.poll_setting()


def seen(a, n, c):
  return a.setting, a.mode, a.hold_on, n.mode, c.setting, c.low  # kova_frontcell_1209: - a.lane_camera_mode


# ---- 1 the same values ---------------------------------------------------------------------------------------------
def test_the_six_readers_give_the_old_values_for_every_saved_state(params):
  states = saved_states()
  results = {name: set() for name in READERS}
  for order in (states, states[::-1]):
    for name, write in order:
      write(params)
      for fresh in (False, True):
        if fresh:
          kova_params_cache._shared = None
        for reader, (now, old) in READERS.items():
          want = old(params)
          assert now(params) == want, (name, reader, fresh)
          results[reader].add(want)
  # the states reach the default and other values of every reader (the comparison is not of defaults only)
  assert results == {
    "lane_centering.read_setting": {0, 1}, "lane_centering.read_low_setting": {0, 1},
    "auto_lane_change.read_lane_change_mode": {0, 1, 2},  # kova_frontcell_1209: - lane_camera.read_lane_camera_mode
    "auto_lane_change.running_one_touch_hold": {False, True}, "nav_blinker.read_auto_blinker": {0, 1, 2}}


def test_each_params_reads_its_own_saved_values(tmp_path, monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  a, b = Params((tmp_path / "a").as_posix()), Params((tmp_path / "b").as_posix())
  put_state(a, {**JANGPOO, LCM: 0})
  put_state(b, ALL_ON)
  for _ in range(3):
    assert (alc.read_lane_change_mode(a), alc.running_one_touch_hold(a, CP)) == (0, False)
    assert (alc.read_lane_change_mode(b), alc.running_one_touch_hold(b, CP)) == (2, True)


def test_params_none_is_read_the_old_way(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  assert lc.read_setting(None) == lc.SETTING_DEFAULT and lc.read_low_setting(None) == lc.LOW_DEFAULT
  assert kova_params_cache._shared is None  # a new Params() at every read keeps no cache


# ---- 2 the catalog once ----------------------------------------------------------------------------------------------
def test_the_catalog_is_loaded_once_for_the_three_features_over_100_s(params, tmp_path, monkeypatch):
  catalog = tmp_path / "catalog" / "kova_params.json"
  catalog.parent.mkdir()
  catalog.write_bytes(kova_params.CATALOG_PATH.read_bytes())
  monkeypatch.setattr(kova_params, "CATALOG_PATH", catalog)
  monkeypatch.setattr(kova_params_cache, "CATALOG_PATH", catalog)
  monkeypatch.setattr(kova_params, "_bundled_cache", None)
  loads, stores = [], []
  real_load, real_store = kova_params.load_bundled_catalog, kova_params_cache.KovaParamsStore
  monkeypatch.setattr(kova_params, "load_bundled_catalog", lambda: loads.append(1) or real_load())
  monkeypatch.setattr(kova_params_cache, "KovaParamsStore", lambda backend: stores.append(1) or real_store(backend))
  put_state(params, ALL_ON)
  a, n, c = features(params)
  assert seen(a, n, c) == (2, 2, True, 2, 1, 1)  # kova_frontcell_1209: - the lane camera mode
  for _ in range(2000):  # 100 s of model frames: 100 read frames of six reads
    frame(a, n, c)
  assert (len(stores), len(loads)) == (1, 2)  # the store's catalog and bundled_setting's
  st = catalog.stat()
  os.utime(catalog, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000_000))  # kova_params.json changed (an update)
  for _ in range(2000):
    frame(a, n, c)
  assert (len(stores), len(loads)) == (2, 4)
  assert seen(a, n, c) == (2, 2, True, 2, 1, 1)  # kova_frontcell_1209: - the lane camera mode


# ---- 3 a change at the next read frame -----------------------------------------------------------------------------------
def test_a_saved_change_applies_at_the_next_read_frame_of_all_three(params):
  put_state(params, ALL_ON)
  a, n, c = features(params)
  on, off = (2, 2, True, 2, 1, 1), (1, 1, False, 0, 0, 0)  # kova_frontcell_1209: - the lane camera mode
  for _ in range(30):  # read at frame 20
    frame(a, n, c)
  assert seen(a, n, c) == on
  put_state(params, ALL_OFF, revision=2)
  for f in range(31, 40):
    frame(a, n, c)
    assert seen(a, n, c) == on, f  # not before the next read frame (40)
  frame(a, n, c)
  assert seen(a, n, c) == off
  put_state(params, ALL_ON, revision=3)
  for _ in range(19):
    frame(a, n, c)
  assert seen(a, n, c) == off
  frame(a, n, c)  # 60
  assert seen(a, n, c) == on


# ---- 4 the read frames -------------------------------------------------------------------------------------------------
def test_the_read_frames_stay_every_20_model_frames(params, monkeypatch):
  assert lc.SETTING_POLL_FRAMES == alc.SETTING_POLL_FRAMES == nb.SETTING_POLL_FRAMES == 20
  put_state(params, JANGPOO)
  a, n, c = features(params)
  calls = {}
  now = [0]
  for module, name in ((lc, "read_setting"), (lc, "read_low_setting"), (alc, "read_lane_change_mode"),  # kova_frontcell_1209: - camera
                       (alc, "running_one_touch_hold"), (nb, "read_auto_blinker_running")):  # KOVA kova_adrvonly2_1210 '가': the value the car runs
    real = getattr(module, name)
    calls[name] = []
    monkeypatch.setattr(module, name, lambda *args, real=real, name=name: calls[name].append(now[0]) or real(*args))
  for f in range(1, 61):
    now[0] = f
    frame(a, n, c)
  assert calls == dict.fromkeys(calls, [20, 40, 60])


# ---- 5 one decode when the saved values changed ----------------------------------------------------------------------
def test_the_six_reads_of_a_frame_decode_the_saved_values_once_when_they_changed(params):
  put_state(params, JANGPOO)
  a, n, c = features(params)
  gets = []
  real_get = params.get
  params.get = lambda key, *args, **kwargs: (gets.append(1) if key == KOVA_PARAMS_KEY else None) or real_get(key, *args, **kwargs)
  for _ in range(20):  # the read frame 20, nothing changed since the features were made
    frame(a, n, c)
  assert len(gets) == 0
  put_state(params, {**JANGPOO, LCM: 1}, revision=2)
  for _ in range(20):  # 40: six reads, one decode
    frame(a, n, c)
  assert len(gets) == 1 and a.setting == 1
  for _ in range(20):  # 60: unchanged
    frame(a, n, c)
  assert len(gets) == 1
  for _, old in READERS.values():  # the old way: one decode per read
    old(params)
  assert len(gets) == 1 + 5  # kova_frontcell_1209: five readers (the lane camera removed)


# ---- (f) reads from threads while the values are saved -----------------------------------------------------------------
def test_reads_from_threads_while_saving_give_saved_values_only(params):
  put_state(params, {LCM: 0})
  got, errors = set(), []

  def read():
    try:
      for _ in range(200):
        got.add(alc.read_lane_change_mode(params))
    except Exception as e:  # the reader never raises; a failure would show here or as the default 1
      errors.append(e)

  threads = [threading.Thread(target=read) for _ in range(4)]
  for t in threads:
    t.start()
  for i in range(40):
    put_state(params, {LCM: 2 if i % 2 == 0 else 0}, revision=i + 2)
  for t in threads:
    t.join()
  assert not errors and got <= {0, 2}  # never the default 1 of a failed read
