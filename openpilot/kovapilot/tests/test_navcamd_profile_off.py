"""A navigation profile turned off while driving: navcamd stops its inputs once plannerd runs that kind no more
(kova_settingsapply2_1203 (마), janpoo 2026-12-03 23:53: the navcamd work of a profile turned off ran until the next start).

A point slowing the car now keeps its inputs until it is finished (plannerd profile_switches, as 1c757c5cd); a profile
turned on again gets them at once; kovaNavigation is the same either way. The main loop tests import nothing new, so they
also run on the code before (1c757c5cd), where they fail."""
import json
import os
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.structs import car
from openpilot.kovapilot.bridges import camera_runtime
from openpilot.kovapilot.addon import plannerd as kova_plannerd  # kova_up10_1215 3부: plannerd's KOVA body moved there
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_KIND, CAMERA_EVENT_SERVICE, ROAD_LIMIT_KIND, CameraRuntime
from openpilot.kovapilot.navigation import navcamd
from openpilot.kovapilot.navigation.navcamd import NAVIGATION_SERVICE, NavCamera, camera_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_navcamd import can_event, hda_info

SEC = 1_000_000_000
STEP = navcamd.STEP_NS
BUS = 1
START = (11, 22, 33)
ROAD_ON = {CAMERA_KIND: 0, BUMP_KIND: 0, ROAD_LIMIT_KIND: 2}
ROAD_OFF = {CAMERA_KIND: 0, BUMP_KIND: 0, ROAD_LIMIT_KIND: 0}


def _write_plannerd(path, profiles, start):
  # what plannerd writes (camera_runtime.publish_plannerd_profiles: a new file put in place), written here so the main loop
  # tests import nothing new
  temporary = path.with_suffix(".tmp")
  temporary.write_text(json.dumps({"start": list(start), "profiles": dict(profiles)}), encoding="utf-8")
  os.replace(temporary, path)


def _car_params(path, **fields):
  path.write_bytes(car.CarParams.new_message(**fields).to_bytes())
  st = os.stat(path)
  return st.st_ino, st.st_mtime_ns, st.st_size


def _nav(profiles):
  return NavCamera((BUS, HDA_INFO_4A3_ADDR), session="s1", road_limit=bool(profiles.get(ROAD_LIMIT_KIND)),
                   vehicle_cameras=bool(profiles.get(CAMERA_KIND) or profiles.get(ROAD_LIMIT_KIND)))


def _step(nav, now_ns, limit=60, camera=False):
  nav.update_speed(now_ns, 20.0)
  nav.handle_can(can_event(HDA_INFO_4A3_ADDR, hda_info(limit, 2 if camera else 1), BUS, now_ns))
  return nav.step(now_ns)


def _road(events):
  return [event for event in events if event["source"] == camera_runtime.ROAD_LIMIT_SOURCE]


# ---- navcamd's side, step by step
def test_a_point_slowing_the_car_keeps_its_inputs_until_it_is_finished(tmp_path):
  from openpilot.kovapilot.bridges.camera_runtime import ProvidedProfiles, profile_switches, publish_plannerd_profiles
  from openpilot.kovapilot.navigation.navcamd import provide_inputs

  path = tmp_path / "plannerd.json"
  publish_plannerd_profiles(ROAD_ON, START, path)  # plannerd at its start
  provided = ProvidedProfiles(ROAD_ON, START, path=path)
  nav = _nav(ROAD_ON)
  assert _road(_step(nav, SEC))
  # turned off while plannerd slows the car for the road limit: plannerd keeps the old profile, so does its file
  assert provide_inputs(nav, provided.saved_changed(ROAD_OFF)) == 2 and nav.road_limit is not None
  now = SEC
  for _ in range(30):
    now += STEP
    assert profile_switches({ROAD_LIMIT_KIND: 0}, {ROAD_LIMIT_KIND: 16.7}) == {}
    assert provided.poll(now) is None
    assert _road(_step(nav, now)), now
  # the point and the way back up are finished: plannerd takes 0 and writes it; navcamd stops at its next step
  assert profile_switches({ROAD_LIMIT_KIND: 0}, {ROAD_LIMIT_KIND: None}) == {ROAD_LIMIT_KIND: 0}
  publish_plannerd_profiles(ROAD_OFF, START, path)
  now += STEP
  running = provided.poll(now)
  assert running == ROAD_OFF
  assert provide_inputs(nav, running) == 0
  assert nav.road_limit is None and not nav.vehicle_cameras
  assert _step(nav, now + STEP) == [] and _step(nav, now + 2 * STEP) == []
  # plannerd's file was read when the setting changed and when the file changed, not every step
  assert provided.reads == 2


def test_turned_off_without_a_point_stops_at_the_next_step(tmp_path):
  from openpilot.kovapilot.bridges.camera_runtime import ProvidedProfiles, publish_plannerd_profiles
  from openpilot.kovapilot.navigation.navcamd import provide_inputs

  path = tmp_path / "plannerd.json"
  profiles = {CAMERA_KIND: 1, BUMP_KIND: 1, ROAD_LIMIT_KIND: 2}
  publish_plannerd_profiles(profiles, START, path)
  provided = ProvidedProfiles(profiles, START, path=path)
  nav = _nav(profiles)
  assert _step(nav, SEC, camera=True)
  turned_off = {CAMERA_KIND: 0, BUMP_KIND: 1, ROAD_LIMIT_KIND: 0}
  assert provide_inputs(nav, provided.saved_changed(turned_off)) == 2
  assert provided.poll(SEC + STEP) is None  # plannerd has not taken it yet
  publish_plannerd_profiles(turned_off, START, path)  # no cap: plannerd takes it at its next model frame
  running = provided.poll(SEC + 2 * STEP)
  assert running == turned_off
  # the bump profile stays on: kovaCameraEvents is still sent, without the stock warnings and the road limit
  assert provide_inputs(nav, running) == 1
  assert nav.road_limit is None and not nav.vehicle_cameras
  assert [event for event in _step(nav, SEC + 3 * STEP, camera=True) if event["state"] == "present"] == []
  assert _step(nav, SEC + 4 * STEP, camera=True) == []
  assert provided.waiting() == [] and provided.poll(SEC + 10 * STEP) is None


def test_turned_on_again_gets_its_inputs_at_once(tmp_path):
  from openpilot.kovapilot.bridges.camera_runtime import ProvidedProfiles, publish_plannerd_profiles
  from openpilot.kovapilot.navigation.navcamd import provide_inputs

  path = tmp_path / "plannerd.json"
  publish_plannerd_profiles(ROAD_OFF, START, path)
  provided = ProvidedProfiles(ROAD_ON, START, path=path)
  nav = _nav(ROAD_ON)
  provide_inputs(nav, provided.saved_changed(ROAD_OFF))
  provide_inputs(nav, provided.poll(SEC))
  assert nav.road_limit is None
  # on again: the inputs at once, a road limit with a text session of its own that a kovaCameraEvents message takes
  assert provide_inputs(nav, provided.saved_changed(ROAD_ON)) == 2
  assert isinstance(nav.road_limit.session, str) and nav.road_limit.session and nav.road_limit.session != "s1"
  events = _road(_step(nav, 2 * SEC))
  assert [event["state"] for event in events] == ["present"]
  runtime = CameraRuntime(2, kind=ROAD_LIMIT_KIND)
  runtime.update(camera_message(events).as_reader())
  assert runtime.policy.inputs.events and not runtime.saturated
  assert provided.waiting() == []


def test_the_file_of_another_start_is_not_followed(tmp_path):
  from openpilot.kovapilot.bridges.camera_runtime import ProvidedProfiles, publish_plannerd_profiles, read_plannerd_profiles

  path = tmp_path / "plannerd.json"
  publish_plannerd_profiles(ROAD_OFF, (11, 22, 34), path)  # the last start's plannerd
  assert read_plannerd_profiles(START, path) is None and read_plannerd_profiles(None, path) is None
  assert read_plannerd_profiles((11, 22, 34), path) == ROAD_OFF
  provided = ProvidedProfiles(ROAD_ON, START, path=path)
  provided.saved_changed(ROAD_OFF)
  assert provided.poll(SEC) is None and provided.provided == ROAD_ON
  # no CarParams stamp (no Params path): never stopped, as before
  unknown = ProvidedProfiles(ROAD_ON, None, path=path)
  unknown.saved_changed(ROAD_OFF)
  publish_plannerd_profiles(ROAD_OFF, START, path)
  assert unknown.poll(SEC) is None and unknown.provided == ROAD_ON
  # nothing waits: not even a stat
  idle = ProvidedProfiles(ROAD_ON, START, path=tmp_path / "missing.json")
  assert idle.poll(SEC) is None and idle.stamp is None and idle.reads == 0


def test_plannerd_file_goes_when_it_cannot_be_written(tmp_path, monkeypatch):
  from openpilot.kovapilot.bridges.camera_runtime import publish_plannerd_profiles, read_plannerd_profiles

  path = tmp_path / "plannerd.json"
  publish_plannerd_profiles(ROAD_ON, START, path)
  assert read_plannerd_profiles(START, path) == ROAD_ON

  def full(*args, **kwargs):
    raise OSError(28, "No space left on device")

  monkeypatch.setattr(camera_runtime, "NamedTemporaryFile", full)
  with pytest.raises(OSError):
    publish_plannerd_profiles(ROAD_OFF, START, path)
  # not the old one as the new state: navcamd keeps its inputs
  assert not path.exists() and read_plannerd_profiles(START, path) is None


# ---- navcamd main: the same, through its loop (nothing new imported)
class _Stop(Exception):
  pass


class _Sm(dict):
  def __init__(self, clock):
    super().__init__(carState=SimpleNamespace(vEgo=20.0, vEgoCluster=20.0, vCruiseCluster=80.0,
                                              cruiseState=SimpleNamespace(speed=22.2)),
                     selfdriveState=SimpleNamespace(active=True))
    self.clock = clock
    self.updated = {"carState": True, "selfdriveState": True}
    self.logMonoTime = {"carState": 0, "selfdriveState": 0}

  def update(self, timeout=0):
    self.logMonoTime["carState"] = self.clock["now"]


class _Pm:
  def __init__(self, clock):
    self.clock = clock
    self.sent = []

  def send(self, service, message):
    if service == CAMERA_EVENT_SERVICE:
      events = [(str(e.source), str(e.session), str(e.state)) for e in message.kovaCameraEvents.events]
      self.sent.append((self.clock["now"], service, events))
    elif service == NAVIGATION_SERVICE:
      self.sent.append((self.clock["now"], service, message.kovaNavigation.to_dict()))


def run_navcamd(monkeypatch, folder, *, start_profiles, changes, plannerd_writes, longitudinal=True, end_s=5.0):
  """navcamd.main for end_s seconds of a scripted clock: the stock navigation reports a road limit of 60 all along,
  changes = {time s: saved profiles}, plannerd_writes = {time s: profiles plannerd runs} (and its start file)."""
  folder.mkdir(exist_ok=True)
  car_params_path = folder / "CarParams"
  start = _car_params(car_params_path, brand="hyundai", openpilotLongitudinalControl=longitudinal)
  plannerd_path = folder / "plannerd.json"
  _write_plannerd(plannerd_path, start_profiles, start)
  monkeypatch.setattr(camera_runtime, "plannerd_profiles_path", lambda: plannerd_path, raising=False)

  clock = {"now": 0}
  pm = _Pm(clock)
  pending_changes = sorted(changes.items())
  pending_writes = sorted(plannerd_writes.items())

  class Params:
    def get(self, key, block=False):
      return {"CarParams": car_params_path.read_bytes(), "Version": b"test"}.get(key)

    def get_bool(self, key):
      return key == "IsMetric"

    def get_param_path(self, key=""):
      return str(folder / key)

  class LiveProfiles:
    def __init__(self, params, profiles):
      self.profiles = dict(profiles)

    def poll(self, now_ns):
      if pending_changes and now_ns >= pending_changes[0][0] * SEC:
        return dict(pending_changes.pop(0)[1])
      return None

  def sleep(seconds):
    clock["now"] += int(seconds * SEC)
    while pending_writes and clock["now"] >= pending_writes[0][0] * SEC:
      _write_plannerd(plannerd_path, pending_writes.pop(0)[1], start)
    if clock["now"] > end_s * SEC:
      raise _Stop

  network = SimpleNamespace(interface=None, refresh=lambda now: None, receive=list, advertise=lambda *args: None)
  monkeypatch.setattr(navcamd, "set_core_affinity", lambda cores: None)
  monkeypatch.setattr(navcamd, "Params", Params)
  monkeypatch.setattr(navcamd, "read_profiles", lambda params: dict(start_profiles))
  monkeypatch.setattr(navcamd, "LiveProfiles", LiveProfiles)
  monkeypatch.setattr(navcamd, "vehicle_navi_signal", lambda CP: (BUS, HDA_INFO_4A3_ADDR))
  monkeypatch.setattr(navcamd, "V2Server", lambda *args, **kwargs: SimpleNamespace(start=lambda: None))
  monkeypatch.setattr(navcamd, "Network", lambda: network)
  monkeypatch.setattr(navcamd.messaging, "SubMaster", lambda services: _Sm(clock))
  monkeypatch.setattr(navcamd.messaging, "PubMaster", lambda services: pm)
  monkeypatch.setattr(navcamd.messaging, "sub_sock", lambda *args, **kwargs: object())
  monkeypatch.setattr(navcamd.messaging, "drain_sock",
                      lambda sock: [can_event(HDA_INFO_4A3_ADDR, hda_info(60, 1), BUS, clock["now"])])
  monkeypatch.setattr(navcamd.time, "monotonic_ns", lambda: clock["now"])
  monkeypatch.setattr(navcamd.time, "sleep", sleep)
  with pytest.raises(_Stop):
    navcamd.main()
  return pm.sent


def _road_times(sent):
  return [(now, session) for now, service, events in sent if service == CAMERA_EVENT_SERVICE
          for source, session, _ in events if source == camera_runtime.ROAD_LIMIT_SOURCE]


def _navigation(sent):
  return [(now, state) for now, service, state in sent if service == NAVIGATION_SERVICE]


def test_navcamd_main_stops_a_turned_off_road_limit_after_plannerd(monkeypatch, tmp_path):
  sent = run_navcamd(monkeypatch, tmp_path / "run", start_profiles=ROAD_ON, changes={1.0: ROAD_OFF, 4.0: ROAD_ON},
                     plannerd_writes={3.0: ROAD_OFF})
  road = _road_times(sent)
  # while plannerd still runs it (until 3.0 s): the road limit as before
  assert any(1.0 * SEC < now < 3.0 * SEC for now, _ in road)
  assert max(now for now, _ in road if now < 4.0 * SEC) < 3.0 * SEC + 2 * STEP
  # nothing from the step after plannerd's file until the setting is turned on again
  assert not [now for now, _ in road if 3.0 * SEC + 2 * STEP <= now < 4.0 * SEC]
  # on again at 4.0 s: at once, with a session of its own
  again = [(now, session) for now, session in road if now >= 4.0 * SEC]
  assert again and again[0][0] < 4.0 * SEC + 2 * STEP
  assert again[0][1] and again[0][1] != road[0][1]


def test_navcamd_main_kova_navigation_is_the_same(monkeypatch, tmp_path):
  changed = run_navcamd(monkeypatch, tmp_path / "changed", start_profiles=ROAD_ON, changes={1.0: ROAD_OFF, 4.0: ROAD_ON},
                        plannerd_writes={3.0: ROAD_OFF})
  kept = run_navcamd(monkeypatch, tmp_path / "kept", start_profiles=ROAD_ON, changes={}, plannerd_writes={})
  assert _navigation(changed) == _navigation(kept)
  assert len(_navigation(kept)) >= 20 and all(state.get("vehicleNaviValid") for _, state in _navigation(kept))


def test_navcamd_main_turning_the_road_limit_on_while_driving_sends_its_events(monkeypatch, tmp_path):
  # off at the start, on at 1.0 s: the road limit events go out at once (1c757c5cd made the tracker with session None,
  # which no kovaCameraEvents message takes: navcamd stopped with a capnp error at the first one)
  sent = run_navcamd(monkeypatch, tmp_path / "run", start_profiles=ROAD_OFF, changes={1.0: ROAD_ON},
                     plannerd_writes={1.5: ROAD_ON}, end_s=2.0)
  road = _road_times(sent)
  assert road and road[0][0] < 1.0 * SEC + 2 * STEP and all(session for _, session in road)


def test_navcamd_main_without_openpilot_longitudinal_follows_no_profile(monkeypatch, tmp_path):
  sent = run_navcamd(monkeypatch, tmp_path / "run", start_profiles={}, changes={1.0: ROAD_ON}, plannerd_writes={},
                     longitudinal=False, end_s=2.0)
  assert _road_times(sent) == [] and len(_navigation(sent)) >= 8


# ---- plannerd main: the profiles it runs, at its start and after each switch (nothing new imported)
def run_plannerd(monkeypatch, folder, *, changes, frames=6, with_path=True):
  from openpilot.selfdrive.controls import plannerd

  folder.mkdir(exist_ok=True)
  car_params_path = folder / "CarParams"
  start = _car_params(car_params_path, openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.5, radarUnavailable=True,
                      pcmCruise=True)
  plannerd_path = folder / "plannerd.json"
  monkeypatch.setattr(camera_runtime, "plannerd_profiles_path", lambda: plannerd_path, raising=False)

  class Params:
    def get(self, key, block=False):
      return car_params_path.read_bytes() if key == "CarParams" else None

    def get_bool(self, key):
      return False

  if with_path:
    Params.get_param_path = lambda self, key="": str(folder / key)

  class LiveProfiles:
    def __init__(self, params, profiles):
      pass

    def poll(self, now_ns):
      return dict(changes.pop(inputs.frame)) if inputs.frame in changes else None

  class Done(Exception):
    pass

  inputs = planner_inputs()
  # kova_paramstree_1208: the road limit profile follows the driving personality - the profile 2 of ROAD_ON is the level 2 (standard)
  inputs["selfdriveState"].personality = "standard"
  inputs.frame = 0
  inputs.updated = {"modelV2": True}
  inputs.logMonoTime = {"modelV2": 0}
  seen = []

  def update():
    seen.append(json.loads(plannerd_path.read_text()) if plannerd_path.exists() else None)
    inputs.frame += 1
    if inputs.frame > frames:
      raise Done
    inputs.logMonoTime["modelV2"] = inputs.frame * 50_000_000

  inputs.update = update
  monkeypatch.setattr(plannerd, "Params", Params)
  monkeypatch.setattr(plannerd, "config_realtime_process", Mock())
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda params: dict(ROAD_ON))
  monkeypatch.setattr(kova_plannerd, "LiveProfiles", LiveProfiles)
  monkeypatch.setattr(plannerd, "LaneDepartureWarning", lambda: SimpleNamespace(update=Mock(), left=False, right=False))
  monkeypatch.setattr(plannerd, "LongitudinalPlanner", lambda CP: SimpleNamespace(update=Mock(), publish=Mock()))
  monkeypatch.setattr(kova_plannerd, "CurveSlowdownPreference", lambda *args: SimpleNamespace(poll=lambda *a, **k: None))
  monkeypatch.setattr(kova_plannerd, "publish_applied_curve_slowdown", Mock())
  monkeypatch.setattr(plannerd.messaging, "SubMaster", lambda *args, **kwargs: inputs)
  monkeypatch.setattr(plannerd.messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(send=Mock()))
  monkeypatch.setattr(plannerd.messaging, "sub_sock", lambda *args, **kwargs: object())
  monkeypatch.setattr(plannerd.messaging, "recv_one_or_none", lambda sock: None)
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: inputs.frame * 50_000_000)
  with pytest.raises(Done):
    plannerd.main()
  return seen, list(start)


def test_plannerd_writes_the_profiles_it_runs(monkeypatch, tmp_path):
  seen, start = run_plannerd(monkeypatch, tmp_path / "run", changes={3: ROAD_OFF})
  # at its start (before the first model frame), then after the switch in frame 3 (no road limit point: at once)
  assert seen[:3] == [{"start": start, "profiles": ROAD_ON}] * 3
  assert seen[3:] == [{"start": start, "profiles": ROAD_OFF}] * (len(seen) - 3)


def test_plannerd_without_the_car_params_stamp_writes_nothing(monkeypatch, tmp_path):
  seen, _ = run_plannerd(monkeypatch, tmp_path / "run", changes={3: ROAD_OFF}, with_path=False)
  assert seen == [None] * len(seen)
