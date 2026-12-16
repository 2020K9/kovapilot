"""kova_dmfix_1208 (janpoo 12/08 17:08 'A'): the real dmonitoringd, run as a process on msgq.
While monitoring is on it publishes once per driver monitoring model result, like stock (a 20 Hz clock lost one result
whenever a result and the clock tick lined up - the Sorento's nine TAKE CONTROL on 12/08). While monitoring is off it
publishes at 20 Hz with no model. The settings are read about every 2 s by the clock, with or without model results.
KOVA: 진짜 dmonitoringd 를 msgq 로 돌림 — 감시 켬 = 모델 결과 하나마다 한 번(순정처럼, 20 Hz 시계는 결과와 박자가 겹칠 때
하나를 흘렸음 — 쏘렌토 12/08 TAKE CONTROL 9번), 꺼짐 = 모델 없이 1초 20번, 설정은 결과가 없어도 시각으로 약 2초마다 읽음."""
import os
import subprocess
import sys
import time

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.kovapilot.config.driver_monitoring import SESSION_DISABLED_PARAM

NONE = custom.KovaDriverMonitoring.DisableReason.none
SESSION = custom.KovaDriverMonitoring.DisableReason.session
INPUTS = ['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2']
START_TIMEOUT_S = 30.  # a cold process start under a loaded test run


class Rig:
  """Publishes dmonitoringd's inputs on a time table and collects every driverMonitoringState it publishes."""

  def __init__(self):
    self.pm = messaging.PubMaster(INPUTS)
    self.sock = messaging.sub_sock('driverMonitoringState', conflate=False)
    self.kova_sock = messaging.sub_sock('kovaDriverMonitoring', conflate=False)  # kova_up10_1215 5부 B: the reason, just before each
    self.out: list[tuple[float, int]] = []  # (logMonoTime s, disableReason)
    self.frame = 0
    self.next_slow = 0.
    self.proc = subprocess.Popen([sys.executable, '-m', 'openpilot.selfdrive.monitoring.dmonitoringd'], env=dict(os.environ))

  def stop(self):
    self.proc.terminate()
    try:
      self.proc.wait(10)
    except subprocess.TimeoutExpired:
      self.proc.kill()
      self.proc.wait(10)

  def drain(self):
    messaging.drain_sock(self.sock)
    for m in messaging.drain_sock(self.kova_sock):
      self.out.append((m.logMonoTime / 1e9, m.kovaDriverMonitoring.disableReason))

  def model(self):
    msg = messaging.new_message('driverStateV2', valid=True)
    msg.driverStateV2.frameId = self.frame
    self.frame += 1
    self.pm.send('driverStateV2', msg)
    return time.monotonic()

  def others(self, now):
    # the other inputs, alive and valid (20 Hz is enough for dmonitoringd's conflated reads)
    if now < self.next_slow:
      return
    self.next_slow = now + 0.05
    cs = messaging.new_message('carState', valid=True)
    cs.carState.vEgo = 20.
    cs.carState.canValid = True
    cs.carState.gearShifter = 'drive'
    self.pm.send('carState', cs)
    self.pm.send('selfdriveState', messaging.new_message('selfdriveState', valid=True))
    self.pm.send('modelV2', messaging.new_message('modelV2', valid=True))
    self.pm.send('extrinsicsCalibration', messaging.new_message('extrinsicsCalibration', valid=True))

  def play(self, duration, model_times=()):
    """Runs for duration seconds; a model result at each time in model_times (s from now). Returns the send times."""
    t0 = time.monotonic()
    todo = sorted(model_times)
    sent = []
    while True:
      now = time.monotonic()
      if now - t0 >= duration:
        break
      while todo and now - t0 >= todo[0]:
        todo.pop(0)
        sent.append(self.model())
      self.others(now)
      self.drain()
      wait = min([t0 + duration] + ([t0 + todo[0]] if todo else []) + [self.next_slow]) - time.monotonic()
      if wait > 0:
        time.sleep(min(wait, 0.005))
    self.drain()
    return sent

  def wait_first(self, reason, model=True):
    """Starts dmonitoringd up: inputs (and model results at 20 Hz) until it publishes with this reason."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < START_TIMEOUT_S:
      self.play(0.05, [0.] if model else ())
      if any(r == reason for _, r in self.out):
        self.play(0.3)
        self.out.clear()
        return
    raise AssertionError(f"dmonitoringd published nothing with {reason} in {START_TIMEOUT_S} s")

  def window(self, t_from, t_to, reason=None):
    return [t for t, r in self.out if t_from <= t <= t_to and (reason is None or r == reason)]


@pytest.fixture
def rig_of():
  rigs = []
  with OpenpilotPrefix():
    params = Params()

    def make(disabled=False):
      params.put_bool(SESSION_DISABLED_PARAM, disabled, block=True)
      rigs.append(Rig())
      return params, rigs[-1]
    yield make
    for r in rigs:
      r.stop()


def jittered(n):
  # 50 ms +- 20 ms, with results 10 ms apart now and then (the cases a 20 Hz clock merged into one)
  steps = [0.050, 0.030, 0.070, 0.045, 0.055, 0.010, 0.060, 0.035, 0.065, 0.050, 0.040, 0.010, 0.070, 0.030, 0.050, 0.055]
  times, t = [], 0.1
  for i in range(n):
    times.append(t)
    t += steps[i % len(steps)]
  return times


def test_one_publish_per_model_result_with_jitter(rig_of):
  _, rig = rig_of(disabled=False)
  rig.wait_first(NONE)
  times = jittered(80)
  sent = rig.play(times[-1] + 0.5, times)
  assert len(sent) == 80
  got = rig.window(sent[0] - 0.001, sent[-1] + 0.3)
  assert len(got) == len(sent), (len(got), len(sent))  # none lost, none extra
  assert all(r == NONE for t, r in rig.out if t >= sent[0] - 0.001)


def test_off_publishes_20hz_with_no_model(rig_of):
  _, rig = rig_of(disabled=True)
  rig.wait_first(SESSION, model=False)
  t0 = time.monotonic()
  rig.play(2.0)
  got = rig.window(t0, t0 + 2.0)
  assert 32 <= len(got) <= 48, len(got)  # 20 Hz for 2 s = 40
  assert all(r == SESSION for _, r in rig.out)


def test_model_stall_then_off_starts_20hz_within_2s(rig_of):
  params, rig = rig_of(disabled=False)
  rig.wait_first(NONE)
  sent = rig.play(1.0, [0.05 * i for i in range(20)])
  assert len(rig.window(sent[0] - 0.001, sent[-1] + 0.3, NONE)) == len(sent)
  # the model stalls: nothing published (as stock - the stall must show as missing results)
  t_stall = time.monotonic()
  rig.play(1.5)
  assert rig.window(t_stall + 0.2, time.monotonic()) == []
  # monitoring turned off with no model result: the clock read sees it within about 2 s, then 20 Hz
  params.put_bool(SESSION_DISABLED_PARAM, True, block=True)
  t_set = time.monotonic()
  rig.play(5.0)
  off = rig.window(t_set, time.monotonic(), SESSION)
  assert off and off[0] - t_set <= 3.0, off[:1]
  burst = [sum(1 for t in off if s <= t < s + 1.0) for s in [off[0] + 0.1 * k for k in range(11)] if s + 1.0 <= off[-1]]
  assert burst and max(burst) <= 25 and min(burst) >= 15, burst  # no catch-up burst, no stall
  assert max(b - a for a, b in zip(off, off[1:], strict=False)) < 0.2


def test_off_to_on_publishes_per_result_and_no_off_packets(rig_of):
  params, rig = rig_of(disabled=True)
  rig.wait_first(SESSION, model=False)
  params.put_bool(SESSION_DISABLED_PARAM, False, block=True)
  t_set = time.monotonic()
  rig.play(4.0, [0.05 * i for i in range(80)])
  on = rig.window(t_set, time.monotonic(), NONE)
  assert on and on[0] - t_set <= 3.0, on[:1]
  rig.play(0.3)
  t_on = time.monotonic()
  rig.out.clear()
  sent = rig.play(2.5, [0.05 * i for i in range(40)])
  assert len(rig.window(sent[0] - 0.001, sent[-1] + 0.3, NONE)) == len(sent) == 40
  assert rig.window(t_on, time.monotonic(), SESSION) == []


def test_settings_read_every_2s_without_results(rig_of):
  params, rig = rig_of(disabled=False)
  rig.wait_first(NONE)
  rig.play(0.5)
  rig.out.clear()
  t0 = time.monotonic()
  rig.play(1.0)
  assert rig.window(t0, time.monotonic()) == []  # on, no model: nothing
  params.put_bool(SESSION_DISABLED_PARAM, True, block=True)
  t_set = time.monotonic()
  rig.play(3.5)
  off = rig.window(t_set, time.monotonic(), SESSION)
  assert off and off[0] - t_set <= 3.0, off[:1]
  params.put_bool(SESSION_DISABLED_PARAM, False, block=True)
  t_back = time.monotonic()
  rig.play(4.0)
  after = rig.window(t_back, time.monotonic(), SESSION)
  assert after and after[-1] - t_back <= 3.0, after[-1:]  # seen within about 2 s with no model result either
  assert rig.window(t_back + 3.1, time.monotonic()) == []  # on again, no model: nothing
