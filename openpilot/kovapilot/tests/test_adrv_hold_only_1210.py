"""KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11 '1EA가 없다면 운전자가 켠 방향지시등 유지는 하지 않고, 네비, 램프 방향지시등만 spas로
켜는거지 만약 spas도 없다면 둘다 안하는거야.', 10:17 '가로 진행해'): kovapilot side of '가'.

  1·2 the car that takes the driver's turn signal hold (adrvBlinkerHold): CAN FD angle steering, camera SCC, the SPAS turn signal and
      the start fingerprint's camera 0x1EA (CarParams.kovaFlags CANFD_ADRV_HOLD_FP): there the one-touch hold, ① and the automatic
      turn signal 2 are offered; elsewhere the one-touch hold and ① are 'unsupported' with the reason, the turn signal 2 is hidden
      and runs 1 (a saved 2 and one-touch hold 1 do not run 'lane' / 'hold'); without SPAS neither
  3   such a car holds always by 0x1EA: card sets the panda flag with the turn signal running 2, the session lights 'hold' / 'lane' as
      leftHold / rightHold, 'turn' as before, the driver's same stalk during the lane change keeps it; the labs switch is retired (a
      saved value is dropped, nothing reads it)
KOVA kova_adrvonly2_1210: '가' kovapilot 새 시험(옛 시험 손 0)."""
from types import SimpleNamespace

from opendbc.car.hyundai.values import HyundaiFlags, HyundaiKovaFlags
from opendbc.car.structs import car
from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import RETIRED_KEYS, KovaParamsStore, load_bundled_catalog
from openpilot.kovapilot.gateway.apply_states import SESSION_KEYS, _session_flags
from openpilot.kovapilot.lateral.auto_lane_change import AutoLaneChange
from openpilot.kovapilot.navigation.nav_blinker import (AUTO_BLINKER_KEY, MODE_LANE, MODE_TURN, NavBlinker, nav_blinker_adrv_hold_session,
                                                        read_auto_blinker_running)
from openpilot.kovapilot.tests.test_blinker_tap_cancel_1209 import TapCar
from openpilot.kovapilot.tests.test_settings_structure import FakeParams
from openpilot.kovapilot.vehicle.auto_blinker import (ADRV_HOLD_FLAG, FLAG, adrv_blinker_hold_supported, apply_adrv_blinker_hold,
                                                      apply_auto_blinker, read_adrv_blinker_hold)

TS = custom.KovaTurnSignal
CATALOG = load_bundled_catalog()
RETIRED = "steering.driver_blinker_adrv_hold"
HOLD_KEY, TAP_KEY = "steering.lane_change_one_touch_hold", "steering.lane_change_one_touch_tap_off"
SAVED = {"labs.enabled": 1, "steering.lane_change_mode": 2, AUTO_BLINKER_KEY: 2, HOLD_KEY: 1, TAP_KEY: 1}
FLAGS = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.HAS_BSM)


def kova(angle=True, spas=True, fp=True):
  return ((int(HyundaiKovaFlags.CANFD_ANGLE_STEERING) if angle else 0) | (int(HyundaiKovaFlags.SPAS_BLINKER) if spas else 0) |
          (int(HyundaiKovaFlags.CANFD_ADRV_HOLD_FP) if fp else 0))


def capnp_cp(param=FLAG, **kw):
  cp = car.CarParams.new_message(brand="hyundai", flags=FLAGS, radarUnavailable=False)
  cp.kovaFlags = kova(**kw)
  configs = cp.init("safetyConfigs", 1)
  configs[0].safetyModel = "hyundaiCanfd"
  configs[0].safetyParam = param
  return cp


def ns_cp(param=FLAG | ADRV_HOLD_FLAG, **kw):
  return SimpleNamespace(brand="hyundai", passive=False, dashcamOnly=False, notCar=False, flags=FLAGS, kovaFlags=kova(**kw),
                         radarUnavailable=False, minSteerSpeed=0.0,
                         safetyConfigs=[SimpleNamespace(safetyModel="hyundaiCanfd", safetyParam=param)])


def judged(cp, values=SAVED):
  return sc.evaluate(CATALOG["settings"], values, sc.facts(cp, None), CATALOG["conditions"])


def test_condition_needs_the_start_fingerprint():
  assert adrv_blinker_hold_supported(capnp_cp())
  for kw in ({"fp": False}, {"angle": False}, {"spas": False}):
    assert not adrv_blinker_hold_supported(capnp_cp(**kw)), kw
  assert sc.facts(capnp_cp(), None)["adrvBlinkerHold"] == sc.MET
  assert sc.facts(capnp_cp(fp=False), None)["adrvBlinkerHold"] == sc.UNSUPPORTED


def test_settings_on_a_0x1ea_car():
  j = judged(capnp_cp())
  assert j[HOLD_KEY]["visibility"] == sc.SHOWN and j[HOLD_KEY]["effective"] == 1
  assert j[TAP_KEY]["visibility"] == sc.SHOWN and j[TAP_KEY]["effective"] == 1
  assert j[AUTO_BLINKER_KEY]["hiddenOptions"] == [] and j[AUTO_BLINKER_KEY]["effective"] == 2
  assert RETIRED not in j


def test_settings_without_0x1ea():
  j = judged(capnp_cp(fp=False))
  for key in (HOLD_KEY, TAP_KEY):
    assert j[key]["visibility"] == sc.UNSUPPORTED and j[key]["effective"] == 0, key
    assert "0x1EA" in j[key]["guide"]["ko"] and "0x1EA" in j[key]["guide"]["en"], j[key]["guide"]
  blinker = j[AUTO_BLINKER_KEY]
  assert blinker["visibility"] == sc.SHOWN and [o["value"] for o in blinker["hiddenOptions"]] == [2]
  assert blinker["effective"] == MODE_TURN  # a saved 2 runs as 1
  assert judged(capnp_cp(fp=False), {**SAVED, AUTO_BLINKER_KEY: 1})[AUTO_BLINKER_KEY]["effective"] == MODE_TURN
  # without the SPAS turn signal neither: the turn signal itself is unsupported
  j = judged(capnp_cp(spas=False, fp=False))
  assert j[AUTO_BLINKER_KEY]["visibility"] == sc.UNSUPPORTED and j[AUTO_BLINKER_KEY]["effective"] == 0
  assert j[HOLD_KEY]["visibility"] == sc.UNSUPPORTED


def test_readers_take_the_running_value():
  params = FakeParams(SAVED)
  assert read_auto_blinker_running(params, capnp_cp()) == MODE_LANE
  assert read_auto_blinker_running(params, capnp_cp(fp=False)) == MODE_TURN
  assert read_auto_blinker_running(FakeParams({**SAVED, "steering.lane_change_mode": 0}), capnp_cp()) == MODE_TURN
  assert read_auto_blinker_running(FakeParams(broken=True), capnp_cp()) == 0
  nb = NavBlinker(capnp_cp(fp=False), params=params)
  assert nb.mode == MODE_TURN and not nb.adrv_hold_on
  assert not AutoLaneChange(capnp_cp(fp=False), params=params).hold_on
  assert AutoLaneChange(capnp_cp(), params=params).hold_on
  assert NavBlinker(capnp_cp(param=FLAG | ADRV_HOLD_FLAG), params=params).mode == MODE_LANE


def test_card_sets_the_hold_flag_with_the_running_2_only():
  for fp, saved, expect in ((True, 2, True), (True, 1, False), (True, 0, False), (False, 2, False)):
    cp = capnp_cp(param=0, fp=fp)
    params = FakeParams({**SAVED, AUTO_BLINKER_KEY: saved})
    apply_auto_blinker(cp, saved)  # card: the turn signal flag from the saved value
    assert apply_adrv_blinker_hold(cp, read_adrv_blinker_hold(params, cp)) == expect, (fp, saved)
    assert bool(cp.safetyConfigs[-1].safetyParam & ADRV_HOLD_FLAG) == expect
    assert nav_blinker_adrv_hold_session(cp) == expect
    assert NavBlinker(cp, params=params).adrv_hold_on == expect


def test_the_labs_switch_is_retired():
  assert RETIRED in RETIRED_KEYS
  assert RETIRED not in {s["key"] for s in CATALOG["settings"]}
  assert RETIRED not in SESSION_KEYS
  for old in (0, 1):
    params = FakeParams({**SAVED, RETIRED: old})
    assert RETIRED not in KovaParamsStore(params).values()
    cp = capnp_cp(param=0)
    apply_auto_blinker(cp, 2)
    assert apply_adrv_blinker_hold(cp, read_adrv_blinker_hold(params, cp))  # the same with the old saved value 0 or 1
  flags = _session_flags(capnp_cp(param=FLAG | ADRV_HOLD_FLAG).as_reader())
  assert RETIRED not in flags.takes and RETIRED not in flags.flag


class HoldCar(TapCar):
  def __init__(self, **kw):
    super().__init__(**kw)
    self.raw = []
    real = self.nb.update

    def update(sm, now_ns, state, direction):
      value = real(sm, now_ns, state, direction)
      self.raw.append(SimpleNamespace(t=self.t, value=value, reason=self.nb.reason, overlay=self.nb.adrv_lane_side))
      return TS.left if value == TS.leftHold else TS.right if value == TS.rightHold else value
    self.nb.update = update


def hold_then_change(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.wait_side(None)
  c.seconds(8.0)


def test_session_lights_the_driver_turn_signal_as_hold_values():
  c = HoldCar(cp=ns_cp())
  assert c.nb.adrv_hold_on
  hold_then_change(c)
  kept = [r for r in c.raw if r.reason in ("hold", "lane")]
  assert kept and all(r.value == TS.leftHold for r in kept)
  assert {r.reason for r in kept} == {"hold", "lane"}
  assert all(r.value in (TS.left, TS.right, TS.none) for r in c.raw if r.reason == "turn")


def test_no_session_no_hold_values():
  c = HoldCar(cp=ns_cp(param=FLAG))
  assert not c.nb.adrv_hold_on
  hold_then_change(c)
  assert all(r.value not in (TS.leftHold, TS.rightHold) for r in c.raw)


def test_no_0x1ea_car_runs_neither_hold_nor_lane():
  # what the car runs there: the automatic turn signal 1 and the one-touch hold off (the one judgement above)
  c = HoldCar(cp=ns_cp(param=FLAG, fp=False), hold=0, blinker=MODE_TURN)
  hold_then_change(c)
  assert not [r for r in c.raw if r.reason in ("hold", "lane")]
  assert all(r.value == TS.none for r in c.raw if r.t > DT_MDL)
