"""kova_cpu50impl_1202: UI 20 frames onroad at nice 19, radar decoding in radartracksd, core placement (janpoo 12/02 21:50)."""
import os
from pathlib import Path
from types import SimpleNamespace

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.car import radartracksd
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.system.manager.process_config import managed_processes, only_onroad

OP = Path(__file__).resolve().parents[2]


# ***** core placement (배치 Y, then 배치 C kova_cpufix_1203) *****

def _src(rel: str) -> str:
  return (OP / rel).read_text()


def test_core_placement():
  assert "config_realtime_process(4, Priority.CTRL_HIGH)" in _src("selfdrive/car/card.py")
  assert "config_realtime_process(5, Priority.CTRL_HIGH)" in _src("selfdrive/selfdrived/selfdrived.py")
  assert "config_realtime_process(5, Priority.CTRL_HIGH)" in _src("selfdrive/controls/controlsd.py")
  assert "config_realtime_process(6, Priority.CTRL_LOW)" in _src("selfdrive/controls/radard.py")
  assert "config_realtime_process(6, Priority.CTRL_LOW)" in _src("selfdrive/controls/plannerd.py")
  assert radartracksd.RADAR_CORE == 4
  assert "config_realtime_process(RADAR_CORE, Priority.CTRL_LOW)" in _src("selfdrive/car/radartracksd.py")
  # modeld keeps core 7 (with the driver monitoring model); navcamd and the gateway go there at normal priority (배치 C)
  assert "config_realtime_process(7," in _src("selfdrive/modeld/modeld.py")


def test_radartracksd_process():
  p = managed_processes["radartracksd"]
  assert p.module == "openpilot.selfdrive.car.radartracksd"
  assert p.should_run is only_onroad


# ***** radartracksd *****

class FakePM:
  def __init__(self):
    self.sent = []

  def send(self, s, msg):
    self.sent.append((s, msg))


class FakeRI:
  def __init__(self, results):
    self.results = list(results)
    self.calls = []

  def update(self, can_list):
    self.calls.append(can_list)
    return self.results.pop(0)


def test_radar_in_card_only_passive():
  CP = car.CarParams.new_message()
  assert not radartracksd.radar_in_card(CP)
  CP.passive = True
  assert radartracksd.radar_in_card(CP)


def test_radar_tracks_step_like_card(monkeypatch):
  frames = [(0x500, b"\x01" * 8, 1), (0x51f, b"\x02" * 8, 1)]
  raw = [can_list_to_can_capnp(frames), can_list_to_can_capnp(frames[:1])]
  waits = []

  def drain(sock, wait_for_one=False):
    waits.append(wait_for_one)
    return raw
  monkeypatch.setattr(messaging, "drain_sock_raw", drain)

  ok = car.RadarData.new_message()
  pts = ok.init('points', 1)
  pts[0].trackId = 3
  pts[0].dRel = 12.5
  bad = car.RadarData.new_message()
  bad.errors.canError = True
  RI = FakeRI([None, ok, bad])
  pm = FakePM()
  r = radartracksd.RadarTracks(car.CarParams.new_message(), RI=RI, can_sock=object(), pm=pm)

  assert r.step() is None and pm.sent == []
  assert r.step() is ok
  assert r.step() is bad
  # the whole drained list, as card gave it (list of (nanos, frames))
  assert RI.calls[0] == can_capnp_to_list(raw)
  assert waits == [True, True, True]
  assert [s for s, _ in pm.sent] == ["radarTracks", "radarTracks"]
  assert pm.sent[0][1].valid and not pm.sent[1][1].valid
  assert pm.sent[0][1].radarTracks.points[0].dRel == 12.5


def test_radar_observer_failure_leaves_the_existing_publisher_running(monkeypatch):
  raw = [can_list_to_can_capnp([(0x3A5, bytes(24), 1)])]
  monkeypatch.setattr(messaging, "drain_sock_raw", lambda *args, **kwargs: raw)
  monkeypatch.setattr(radartracksd.cloudlog, "exception", lambda _: None)
  pm = FakePM()
  results = [car.RadarData.new_message(), car.RadarData.new_message()]
  radar = radartracksd.RadarTracks(car.CarParams.new_message(), RI=FakeRI(results), can_sock=object(), pm=pm)

  def fail(packets):
    assert packets == radar.RI.calls[0]
    assert len(pm.sent) == 1
    raise RuntimeError("diagnostic failure")

  radar.observer = SimpleNamespace(step=fail)
  assert radar.step() is results[0]
  assert radar.observer is None
  assert radar.step() is results[1]
  assert [service for service, _ in pm.sent] == ["radarTracks", "radarTracks"]


def test_card_decodes_radar_only_when_told():
  src = _src("selfdrive/car/card.py") + _src("kovapilot/addon/card.py")  # kova_up10_1215 3부: card + its addon
  assert "self.RI.update(can_list) if self.decode_radar else None" in src
  assert "self.decode_radar = radar_in_card(self.CP) if decode_radar is None else decode_radar" in src
  assert "'radarTracks'" not in src.split("self.pm = messaging.PubMaster(")[1].split(")")[0]


# ***** UI *****

def test_ui_20fps_everywhere(monkeypatch):
  os.environ.setdefault("RAYLIB_BACKEND", "headless")
  from openpilot.system.ui.lib import application as app_mod
  if "FPS" not in os.environ:
    assert app_mod._DEFAULT_FPS == 20
  src = _src("system/ui/lib/application.py")
  # the four's own 60 Hz refresh only drives the rate at 60 or more; 20 uses raylib's timer
  assert "vblank_control = HARDWARE.get_device_type() == 'mici' and fps >= 60" in src
  assert "rl.set_target_fps(0 if OFFSCREEN or vblank_control else fps)" in src


def test_ui_offscreen_off_device(monkeypatch):
  os.environ.setdefault("RAYLIB_BACKEND", "headless")
  from openpilot.selfdrive.ui import ui as ui_mod
  called = []
  monkeypatch.setattr(ui_mod.os, "sched_setscheduler", lambda *a: called.append(a))
  s = ui_mod.OnroadScheduling(realtime=False)
  s.update(True, 0.0)
  s.update(False, 1.0)
  assert called == []
  assert ui_mod.ONROAD_NICE == 19


def test_ui_onroad_priority(monkeypatch):
  os.environ.setdefault("RAYLIB_BACKEND", "headless")
  from openpilot.selfdrive.ui import ui as ui_mod
  sched, nice = [], {}
  monkeypatch.setattr(ui_mod.os, "sched_setscheduler", lambda pid, pol, prm: sched.append((pid, pol, prm.sched_priority)))
  monkeypatch.setattr(ui_mod, "thread_ids", lambda: [11, 12])
  monkeypatch.setattr(ui_mod.os, "getpriority", lambda which, tid: nice.get(tid, 0))

  def setp(which, tid, n):
    if n < nice.get(tid, 0):
      raise PermissionError
    nice[tid] = n
  monkeypatch.setattr(ui_mod.os, "setpriority", setp)

  s = ui_mod.OnroadScheduling(realtime=True)
  s.update(True, 0.0)
  assert sched[-1] == (0, os.SCHED_OTHER | os.SCHED_RESET_ON_FORK, 0)
  assert nice == {11: 19, 12: 19}
  nice[13] = 0
  monkeypatch.setattr(ui_mod, "thread_ids", lambda: [11, 12, 13])
  s.update(True, 1.0)  # before the next sweep
  assert nice[13] == 0
  s.update(True, 2.5)
  assert nice[13] == 19
  s.update(False, 3.0)  # offroad: the renderer FIFO 53 again, nice may stay lower
  assert sched[-1] == (0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, 53)
