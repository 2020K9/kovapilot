from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CruiseAcceleratorSyncBridge
from openpilot.kovapilot.addon import card as kova_card  # kova_up10_1215 3부: card's KOVA part moved there
from openpilot.kovapilot.longitudinal.resume_set_speed import ResumeSetSpeed
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.cruise import VCruiseHelper

# KOVA kova_clusflash_1201: frames the car interface must send right behind a stock frame (Hyundai CAN-FD camera MDPS
# mirror, CarInterfaceBase.fast_sends) go out as soon as card receives the CAN packets, before carState and controls.
# IONIQ 9 drive 000007c4: sent at the end of the step, 14 % of the mirrors came two stock frames late and panda rejected
# them; the camera then showed its 'check driver assistance system' faults on the cluster.

MIRROR = (0xEA, b'\x00' * 24, 2)


def make_car(monkeypatch, *, passive=False, initialized_prev=True, control_alive=True):
  instance = object.__new__(card.Car)
  instance.CP = car.CarParams(openpilotLongitudinalControl=True, passive=passive)
  instance.v_cruise_helper = VCruiseHelper(instance.CP)
  instance.v_cruise_helper.initialize_v_cruise(car.CarState(), 80)
  instance.cruise_accelerator_sync = CruiseAcceleratorSyncBridge(instance.v_cruise_helper)
  instance.resume_set_speed = ResumeSetSpeed()
  instance.cruise_sync_settings = (False, False, False)
  instance.is_metric = True
  instance.can_rcv_cum_timeout_counter = 0
  instance.initialized_prev = initialized_prev
  instance.can_sock = None
  instance.CC_prev = car.CarControl(enabled=False)
  instance.CS_prev = car.CarState(canValid=True)

  class SubMaster(dict):
    def update(self, timeout):
      events.append('sm.update')

    def all_checks(self, services):
      return True

    def all_alive(self, services):
      return control_alive

  events = []
  instance.sm = SubMaster(carControl=instance.CC_prev, onroadEvents=[])
  instance.RI = SimpleNamespace(update=lambda _: events.append('RI.update'))

  def update(can_list):
    events.append('CI.update')
    return car.CarState(canValid=True)

  def fast_sends(can_list):
    events.append(('fast_sends', can_list))
    return [MIRROR]

  instance.CI = SimpleNamespace(update=update, fast_sends=fast_sends)
  instance.pm = SimpleNamespace(send=lambda name, msg: events.append(('send', name, msg)))
  can_list = [(1, [(0xEA, b'\x01' * 24, 0)])]
  monkeypatch.setattr(card, 'can_capnp_to_list', lambda _: can_list)
  monkeypatch.setattr(kova_card, 'can_list_to_can_capnp', lambda msgs, msgtype, valid: (msgtype, tuple(msgs), valid))
  monkeypatch.setattr(kova_card, 'REPLAY', False)
  monkeypatch.setattr(card.messaging, 'drain_sock_raw', lambda *args, **kwargs: [b'CAN'])
  return instance, events, can_list


def test_fast_sends_go_out_before_the_rest_of_the_step(monkeypatch):
  instance, events, can_list = make_car(monkeypatch)
  instance.state_update()
  assert events[0] == ('fast_sends', can_list)
  assert events[1] == ('send', 'sendcan', ('sendcan', (MIRROR,), True))
  assert events.index('CI.update') > 1


@pytest.mark.parametrize('kwargs', [{'passive': True}, {'initialized_prev': False}, {'control_alive': False}])
def test_no_fast_sends_while_controls_would_not_send(monkeypatch, kwargs):
  # the same conditions as controls_update: no CAN frames from a passive car, before controls are ready or without carControl
  instance, events, _ = make_car(monkeypatch, **kwargs)
  instance.state_update()
  assert not any(isinstance(e, tuple) and e[0] in ('fast_sends', 'send') for e in events)
  assert 'CI.update' in events


def test_car_interface_without_fast_sends(monkeypatch):
  instance, events, _ = make_car(monkeypatch)
  instance.CI = SimpleNamespace(update=lambda _: car.CarState(canValid=True))
  instance.state_update()
  assert not any(isinstance(e, tuple) and e[0] == 'send' for e in events)
