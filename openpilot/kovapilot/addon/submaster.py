"""KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): our fields of four comma messages are in our own messages
(kovaSelfdriveState, kovaModelMeta, kovaLongitudinalPlan, kovaDriverMonitoring), each made and sent just before its comma message
(selfdrived, modeld, plannerd, dmonitoringd). This SubMaster reads those after every comma message, on every update, whether its
poll marked them or not: the one a process holds is then of the same frame as its comma message or newer, never older. (The comma
SubMaster reads its non-polled sockets in set order, and a socket its poll did not mark is not read again - so with it ours could be
the frame before, for one update, when the next pair is sent between the two reads.)
KOVA: 우리 메시지 넷은 짝 순정 메시지 바로 앞에 보냄 — 읽는 쪽은 늘 순정 다음에 다시 읽어 같은 장이거나 더 새것(더 옛것 0).
The comma SubMaster.update with one more loop (test_kova_pairs_1216 pins the comma one: follow it when it changes)."""
import time

from openpilot.cereal import messaging
from openpilot.cereal.messaging import recv_one_or_none

# our message -> its comma message, sent just after ours
KOVA_PAIRED = {
  "kovaSelfdriveState": "selfdriveState",
  "kovaModelMeta": "modelV2",
  "kovaLongitudinalPlan": "longitudinalPlan",
  "kovaDriverMonitoring": "driverMonitoringState",
}


class SubMaster(messaging.SubMaster):
  """messaging.SubMaster with our paired messages read last on every update."""

  def __init__(self, services: list[str], *args, **kwargs):
    super().__init__(services, *args, **kwargs)
    self.kova_last = [s for s in services if s in KOVA_PAIRED]
    self.non_polled_services = self.non_polled_services - set(self.kova_last)

  def update(self, timeout: int = 100) -> None:
    msgs = []
    for sock in self.poller.poll(timeout):
      msgs.append(recv_one_or_none(sock))

    # non-blocking receive for non-polled sockets
    for s in self.non_polled_services:
      msgs.append(recv_one_or_none(self.sock[s]))
    # KOVA: ours after every comma message (one the poll marked is read twice: a newer one, if any, wins in update_msgs)
    for s in self.kova_last:
      msgs.append(recv_one_or_none(self.sock[s]))
    self.update_msgs(time.monotonic(), msgs)
