"""kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): our fields of selfdriveState, modelV2.meta, longitudinalPlan and
driverMonitoringState are in our own messages, each sent just before its comma message, and every process that reads one with its
comma message reads ours after it (kovapilot/addon/submaster.py) - so the one it holds is of the same frame or newer, never older
(NOTE 12/16 13:15 ③ '같은 주기': controlsd steers, lights the turn signal and brakes for a standing lead from these fields).
KOVA: 우리 메시지는 짝 순정 메시지 바로 앞에 보내고, 읽는 쪽은 순정 다음에 읽음 — 같은 장이거나 더 새것, 더 옛것 0."""
import inspect
from pathlib import Path
from unittest.mock import MagicMock

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.kovapilot.addon import submaster as kova_msgs
from openpilot.kovapilot.addon.controlsd import KOVA_SERVICES as CONTROLSD_KOVA
from openpilot.kovapilot.addon.modeld import KOVA_SERVICES as MODELD_KOVA
from openpilot.kovapilot.addon.selfdrived import KOVA_CHECKED_WITH as SELFDRIVED_KOVA

OP = Path(__file__).resolve().parents[2]

# the comma SubMaster.update of openpilot 1.0 (5df3948e3); ours is it with one more loop - when this changes, follow it there
COMMA_UPDATE = """  def update(self, timeout: int = 100) -> None:
    msgs = []
    for sock in self.poller.poll(timeout):
      msgs.append(recv_one_or_none(sock))

    # non-blocking receive for non-polled sockets
    for s in self.non_polled_services:
      msgs.append(recv_one_or_none(self.sock[s]))
    self.update_msgs(time.monotonic(), msgs)
"""
OUR_LOOP = """    # KOVA: ours after every comma message (one the poll marked is read twice: a newer one, if any, wins in update_msgs)
    for s in self.kova_last:
      msgs.append(recv_one_or_none(self.sock[s]))
"""

# the readers as they subscribe (their comma services, ours from their addon): (services, poll)
READERS = {
  "controlsd": (['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState', 'extrinsicsCalibration',
                 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput', 'driverMonitoringState',
                 'onroadEvents', 'driverAssistance'] + CONTROLSD_KOVA, 'selfdriveState'),
  "selfdrived": (['deviceState', 'pandaStates', 'modelV2', 'carOutput', 'driverMonitoringState', 'longitudinalPlan', 'controlsState',
                  'carControl'] + SELFDRIVED_KOVA, None),
  "modeld": (["deviceState", "carState", "narrowRoadCameraState", "extrinsicsCalibration", "driverMonitoringState", "carControl",
              "controlsState", "lateralDelay"] + MODELD_KOVA, None),
  "dmonitoringd": (['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2', 'kovaSelfdriveState'],
                   'driverStateV2'),
}


def _reader(name):
  services, poll = READERS[name]
  pairs = {s: c for s, c in kova_msgs.KOVA_PAIRED.items() if s in services and c in services}
  assert pairs, name
  return services, poll, pairs


class Pairs:
  """Sends each pair as its sender does (ours, then its comma message) and tells which pair a reader holds (by logMonoTime)."""

  def __init__(self, pairs):
    self.pairs = pairs
    self.pm = messaging.PubMaster(sorted({s for pair in pairs.items() for s in pair}))
    self.sent = {s: [] for pair in pairs.items() for s in pair}

  def send(self, ours):
    for s in (ours, self.pairs[ours]):
      msg = messaging.new_message(s)
      self.sent[s].append(msg.logMonoTime)
      self.pm.send(s, msg)

  def send_all(self):
    for ours in self.pairs:
      self.send(ours)

  def held(self, sm, ours):
    """(the number of the pair ours is from, of the pair its comma message is from) in the SubMaster."""
    comma = self.pairs[ours]
    return self.sent[ours].index(sm.logMonoTime[ours]), self.sent[comma].index(sm.logMonoTime[comma])


def test_ours_is_the_comma_update_and_one_loop():
  assert inspect.getsource(messaging.SubMaster.update) == COMMA_UPDATE
  ours = inspect.getsource(kova_msgs.SubMaster.update)
  assert ours.count(OUR_LOOP) == 1 and ours.replace(OUR_LOOP, "") == COMMA_UPDATE
  assert ours.index(OUR_LOOP) > ours.index("for s in self.non_polled_services:")


@pytest.mark.parametrize("name", READERS)
def test_every_frame_the_same_pair(name):
  services, poll, pairs = _reader(name)
  with OpenpilotPrefix():
    p = Pairs(pairs)
    sm = kova_msgs.SubMaster(services, poll=poll)
    for _ in range(20):
      p.send_all()
      sm.update(0)
      for ours in pairs:
        assert p.held(sm, ours) == (len(p.sent[ours]) - 1,) * 2, (name, ours)


@pytest.mark.parametrize("name", READERS)
def test_the_next_pair_sent_between_two_reads_gives_ours_newer_never_older(name):
  # the worst moment: the sender sends its next pair while the reader is between two reads. Ours read last, the reader holds the
  # comma message of a frame and ours of that frame or a later one (the comma SubMaster could keep ours of the frame before).
  services, poll, pairs = _reader(name)
  real = kova_msgs.recv_one_or_none
  for ours, comma in pairs.items():
    for trigger in (comma, ours):
      with OpenpilotPrefix(), pytest.MonkeyPatch.context() as mp:
        p = Pairs(pairs)
        sm = kova_msgs.SubMaster(services, poll=poll)
        p.send_all()
        sm.update(0)
        p.send_all()  # pair 1 waits
        fired = []

        def recv(sock, ours=ours, trigger=trigger, fired=fired, p=p):
          msg = real(sock)
          if msg is not None and msg.which() == trigger and not fired:
            fired.append(trigger)
            p.send(ours)  # pair 2, between this read and the next ones
          return msg

        mp.setattr(kova_msgs, "recv_one_or_none", recv)
        sm.update(0)
        n_ours, n_comma = p.held(sm, ours)
        assert fired and n_comma >= 1 and n_ours >= n_comma, (name, ours, trigger, n_ours, n_comma)


def test_the_senders_send_ours_just_before():
  selfdrived = (OP / "selfdrive/selfdrived/selfdrived.py").read_text()
  publish = selfdrived[selfdrived.index("  def publish_selfdriveState(self, CS):"):]
  assert publish.index("    self._kova_selfdrive_state()") < publish.index("    self.pm.send('selfdriveState', ss_msg)")
  assert "    self.pm.send('kovaSelfdriveState', msg)\n" in (OP / "kovapilot/addon/selfdrived.py").read_text()
  modeld = (OP / "selfdrive/modeld/modeld.py").read_text()
  assert "      pm.send('kovaModelMeta', kova_meta_send)  # KOVA\n      pm.send('modelV2', modelv2_send)\n" in modeld
  dmonitoringd = (OP / "selfdrive/monitoring/dmonitoringd.py").read_text()
  assert dmonitoringd.count("pm.send('driverMonitoringState', dat)") == 2
  assert dmonitoringd.count("pm.send('kovaDriverMonitoring', kova_dat)  # KOVA\n      pm.send('driverMonitoringState', dat)") == 1
  assert dmonitoringd.count("pm.send('kovaDriverMonitoring', kova_dat)  # KOVA\n    pm.send('driverMonitoringState', dat)") == 1


def test_plannerd_sends_its_plan_just_after_ours():
  from openpilot.kovapilot.tests import test_e1_release_1206 as e1
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.5)
  planner = LongitudinalPlanner(cp, init_v=20.)
  sm = e1.Inputs(e1.planner_sm(log.RadarState.LeadData.new_message(), 20.))
  sm.logMonoTime = dict.fromkeys(sm, 0)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  planner.update(sm)
  pm = MagicMock()
  planner.publish(sm, pm)
  sent = pm.send.call_args_list
  assert [c.args[0] for c in sent] == ["kovaLongitudinalPlan", "longitudinalPlan"]
  assert sent[0].args[1].valid == sent[1].args[1].valid


def test_the_readers_read_ours_last():
  assert "    self.sm = kova_msgs.SubMaster(['lateralDelay'," in (OP / "selfdrive/controls/controlsd.py").read_text()
  assert "    self.sm = kova_msgs.SubMaster(['deviceState'," in (OP / "selfdrive/selfdrived/selfdrived.py").read_text()
  assert "from openpilot.kovapilot.addon.submaster import SubMaster  # KOVA" in (OP / "selfdrive/modeld/modeld.py").read_text()
  assert "  sm = kova_msgs.SubMaster(['driverStateV2'," in (OP / "selfdrive/monitoring/dmonitoringd.py").read_text()
