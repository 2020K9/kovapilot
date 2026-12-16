"""KOVA kova_adrvhold2_1209 (janpoo 2026-12-09 23:24 ㉠A·㉡A·㉢A and '이외에는 너의 추천대로' = ①A): the labs switch
'운전자 깜빡이 유지를 0x1EA로' (steering.driver_blinker_adrv_hold, off by default) and the labs switch '원터치 다시 누르면 끄기'
(steering.lane_change_one_touch_tap_off, decision 1 of kova_blinkcancel_1209, off by default).

  a switch off: nav_blinker lights exactly as before (left / right), modeld as before
  b switch on: the driver's turn signal openpilot keeps (the one-touch hold 'hold' and its lane change 'lane') is leftHold /
    rightHold, the navigation turn signal ('turn') left / right as before; DesireHelper and AutoLaneChange the same in every
    frame (the car lamp answers the hold values as SPAS here: whether the car follows the ADRV_0x1ea bit is not confirmed)
  c  the stalk (janpoo 12/10 00:58): while the hold waits, either stalk ends it in the frame of the press (the same way with decision
    1 off: held anew after the release); during openpilot's lane change the other stalk ends it in that frame, the driver's same
    stalk (one-touch or held) keeps it to the end of that lane change (the block after it as kova_blinkcancel_1209)
  d controlsd: the hold values light that side (kovaLeft/RightTurnSignal) and set CarControl.kovaTurnSignalHold
  e card: the panda flag CANFD_ADRV_BLINK_HOLD only with the switch, the turn signal flag and a CAN FD angle steering camera
    SCC car, after the turn signal flag; the gateway session key
  f the two definitions, the condition adrvBlinkerHold and the one judgement (labs off = off on the car, the link row off at 0)
  g decision 1 follows its switch (read every second), the fixed value still wins
KOVA: 0x1EA 깜빡이 유지 시험 판·① 스위치 새 시험(옛 시험 손 0).
"""
import itertools
import textwrap
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.lateral.auto_lane_change import (MODE_AUTO, ONE_TOUCH_TAP_OFF_KEY, SETTING_POLL_FRAMES as ALC_POLL,
                                                          AutoLaneChange, read_one_touch_tap_off, running_one_touch_tap_off)
from openpilot.kovapilot.navigation.nav_blinker import SETTING_POLL_FRAMES, NavBlinker, nav_blinker_adrv_hold_session
from openpilot.kovapilot.vehicle.auto_blinker import read_adrv_blinker_hold  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가')
from opendbc.car.hyundai.values import HyundaiKovaFlags
from openpilot.kovapilot.tests.test_auto_blinker import navigation
from openpilot.kovapilot.tests.test_blinker_tap_cancel_1209 import TapCar
from openpilot.kovapilot.tests.test_one_touch_hold_1206 import capnp_cp, hold_cp
from openpilot.kovapilot.tests.test_settings_structure import REPO, FakeParams
from openpilot.kovapilot.vehicle.auto_blinker import (ADRV_HOLD_FLAG, FLAG, adrv_blinker_hold_supported, apply_adrv_blinker_hold)
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_flags_kw, kova_spas

LCS, LCD, TS = log.LaneChangeState, log.LaneChangeDirection, custom.KovaTurnSignal
ADRV_HOLD_KEY = "steering.driver_blinker_adrv_hold"  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): the retired labs switch
CATALOG = load_bundled_catalog()
ADRV_ON = {"labs.enabled": 1, "steering.lane_change_mode": 2, "steering.auto_blinker": 2, ADRV_HOLD_KEY: 1}
TAP_ON = {"labs.enabled": 1, "steering.lane_change_mode": 2, "steering.auto_blinker": 2,
          "steering.lane_change_one_touch_hold": 1, ONE_TOUCH_TAP_OFF_KEY: 1}
ANGLE = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING | HyundaiFlags.HAS_BSM)


def plain(value):
  return TS.left if value == TS.leftHold else TS.right if value == TS.rightHold else value


class AdrvCar(TapCar):
  """TapCar (kova_blinkcancel_1209) with the switch fixed (adrv 1 on, 0 off). The car lamp answers the hold values as SPAS (the
  harness lights the requested side), so everything else of modeld runs as with the switch off; in the frames the driver's same
  stalk keeps the lane change hold (janpoo 12/10 00:58) the harness lamp is the one of the switch off (the car's own flashes of that
  press; a lamp kept on longer would only make the block after it longer). raw keeps what nav_blinker lit."""

  def __init__(self, adrv=1, **kw):
    super().__init__(**kw)
    self.nb.adrv_fixed, self.nb.adrv_hold_on = adrv, adrv == 1
    self.raw = []
    real = self.nb.update

    def update(sm, now_ns, state, direction):
      value = real(sm, now_ns, state, direction)
      self.raw.append(SimpleNamespace(t=self.t, value=value, reason=self.nb.reason, overlay=self.nb.adrv_lane_side,
                                      st=state, dir=direction))
      return TS.none if self.nb.adrv_lane_side is not None else plain(value)
    self.nb.update = update

  def raw_since(self, t):
    return [r for r in self.raw if r.t >= t - DT_MDL / 2]


# the scenes: each runs on a fresh car
def hold_then_change(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)  # past the stock flashes: the one-touch hold waits for the rear cell
  c.wait_side(None)
  c.seconds(8.0)  # the lane change starts and ends


def hold_then_same_stalk(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.tap("left")
  c.seconds(3.0)


def hold_then_other_stalk(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.tap("right")
  c.seconds(3.0)


def change_then_other_stalk(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.wait_side(None)
  c.until_start()
  c.seconds(0.3)
  c.tap("right")  # before crossing: cancelled, back to the original lane (kova_blinkcancel_1209 2 A)
  c.seconds(4.0)


def change_then_same_stalk(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.wait_side(None)
  c.until_start()
  c.seconds(0.3)
  c.tap("left")  # the same way during the lane change: it goes on (janpoo 12/10 00:58: the hold too, to its end)
  c.seconds(8.0)


def change_then_held_same_stalk(c):
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.wait_side(None)
  c.until_start()
  c.seconds(0.3)
  c.hold_stalk("left", 1.5)  # held the same way
  c.seconds(8.0)


def navigation_turn(c):
  c.nav = navigation(13, 90.0)
  c.seconds(3.0)


def right_hold_then_change(c):
  c.wait_side("right")
  c.prob = 0.9
  c.tap("right")
  c.seconds(7.0)
  c.wait_side(None)
  c.seconds(8.0)


SCENES = [hold_then_change, hold_then_same_stalk, hold_then_other_stalk, change_then_other_stalk, change_then_same_stalk,
          change_then_held_same_stalk, navigation_turn, right_hold_then_change]


def _row(r):
  return (round(r.t, 3), r.st, r.dir, r.signal, r.hold, r.lamp, r.driver, r.block, r.tap, r.tap_now, r.ret)


# ---- a, b

@pytest.mark.parametrize("scene", SCENES, ids=lambda s: s.__name__)
@pytest.mark.parametrize("tap_off", [None, 1])
def test_the_switch_changes_only_the_value_of_the_driver_turn_signal(scene, tap_off):
  kw = {"rear": None, "kph": 60.0} if scene is navigation_turn else {}
  off, on = AdrvCar(adrv=0, tap_off=tap_off, **kw), AdrvCar(adrv=1, tap_off=tap_off, **kw)
  scene(off)
  scene(on)
  assert [_row(r) for r in off.log] == [_row(r) for r in on.log]  # modeld the same in every frame
  assert len(off.raw) == len(on.raw)
  assert all(r.value in (TS.none, TS.left, TS.right) for r in off.raw)  # off: as before
  for a, b in zip(off.raw, on.raw, strict=True):
    assert b.reason == a.reason and b.st == a.st and b.dir == a.dir, b.t
    if b.overlay is not None:  # janpoo 12/10 00:58: the driver's same stalk in the lane change keeps the hold to its end
      assert a.value == TS.none and b.reason == "" and b.st == LCS.laneChangeStarting, b.t
      assert b.value == (TS.leftHold if b.overlay == "left" else TS.rightHold), b.t
      continue
    assert plain(b.value) == a.value, (b.t, a.value, b.value, b.reason)
    if b.reason in ("hold", "lane"):
      assert b.value in (TS.leftHold, TS.rightHold), (b.t, b.reason)
    else:
      assert b.value in (TS.none, TS.left, TS.right), (b.t, b.reason)
  assert any(r.overlay for r in on.raw) == (scene in (change_then_same_stalk, change_then_held_same_stalk)), scene.__name__


def test_the_hold_and_its_lane_change_are_held_the_navigation_turn_is_not():
  c = AdrvCar()
  hold_then_change(c)
  lit = [r for r in c.raw if r.value != TS.none]
  assert {r.reason for r in lit} == {"hold", "lane"}
  assert all(r.value == TS.leftHold for r in lit)
  assert any(r.st == LCS.laneChangeStarting for r in c.log)
  # the lane change ends: no more (the same frame as the SPAS 'lane' end, the end judgement is not changed)
  last = max(r.t for r in lit)
  assert all(r.st != LCS.laneChangeStarting for r in c.log if r.t > last + DT_MDL / 2)
  r = AdrvCar()
  right_hold_then_change(r)
  assert {x.value for x in r.raw if x.value != TS.none} == {TS.rightHold}
  n = AdrvCar(rear=None, kph=60.0)
  navigation_turn(n)
  assert any(x.value == TS.right and x.reason == "turn" for x in n.raw)
  assert not any(x.value in (TS.leftHold, TS.rightHold) for x in n.raw)


# ---- c (janpoo 12/10 00:58 '동작을 다시 정리하자')

@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("tap_off", [None, 1])
def test_the_stalk_while_waiting_ends_it_in_the_frame_of_the_press(side, tap_off):
  c = AdrvCar(tap_off=tap_off)
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  assert c.raw[-1].value == TS.leftHold and c.raw[-1].reason == "hold"
  c.tap(side)
  first = c.press
  c.seconds(3.0)
  after = c.raw_since(first)
  assert after[0].value == TS.none  # the frame of the press
  if side == "right" or tap_off == 1:
    assert all(r.value == TS.none for r in after)  # the cancel press: not again
  else:
    assert any(r.value == TS.leftHold for r in after[5:])  # decision 1 off, the same stalk: held anew, as before (old test g)


@pytest.mark.parametrize("press", ["tap", "held"])
def test_the_same_stalk_in_the_lane_change_keeps_the_hold_to_its_end(press):
  c = AdrvCar()
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.wait_side(None)
  start = c.until_start()
  c.seconds(0.3)
  if press == "tap":
    c.tap("left")
  else:
    c.hold_stalk("left", 1.5)
  first = c.press
  c.seconds(8.0)
  during = [r for r in c.raw_since(start) if r.st == LCS.laneChangeStarting]
  assert during and all(r.value == TS.leftHold for r in during)  # no gap: the press frame too
  assert any(r.overlay == "left" for r in c.raw_since(first))
  end = max(r.t for r in during)
  assert all(r.value == TS.none for r in c.raw if r.t > end + DT_MDL / 2)  # the end of that lane change ends it
  assert sum(1 for r in c.log if r.st == LCS.laneChangeStarting and r.t > end + DT_MDL / 2) == 0  # no second lane change


def test_the_other_stalk_in_the_lane_change_ends_it_in_the_frame_of_the_press():
  c = AdrvCar()
  change_then_other_stalk(c)
  after = c.raw_since(c.press)
  assert after[0].value == TS.none and all(r.value == TS.none for r in after)
  assert any(r.ret for r in c.log)  # cancelled before crossing: back to the original lane (kova_blinkcancel_1209 2 A)


def test_the_end_of_the_lane_change_ends_it():
  c = AdrvCar()
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.wait_side(None)
  start = c.until_start()
  c.seconds(8.0)
  lane = [r for r in c.raw_since(start) if r.reason == "lane"]
  assert lane and all(r.value == TS.leftHold for r in lane)
  end = max(r.t for r in lane)
  assert all(r.value == TS.none for r in c.raw if r.t > end + DT_MDL / 2)


# ---- d

def test_controlsd_lights_that_side_and_marks_the_hold():
  src = (REPO / "openpilot/kovapilot/addon/controlsd.py").read_text()
  start = src.index("      kova_turn_signal = kova_meta.kovaTurnSignal\n")  # kova_up10_1215 5부 B: kovaModelMeta
  end = src.index("\n", src.index("      CC.kovaTurnSignalHold = ", start)) + 1
  block = textwrap.dedent(src[start:end])
  for value, expected in (("none", (False, False, False)), ("left", (True, False, False)), ("right", (False, True, False)),
                          ("leftHold", (True, False, True)), ("rightHold", (False, True, True))):
    kova_meta = custom.KovaModelMeta.new_message()
    kova_meta.kovaTurnSignal = value
    CC = car.CarControl.new_message()
    exec(block, {"log": log, "custom": custom, "kova_meta": kova_meta.as_reader(), "CC": CC})  # kova_up10_1215 3부: custom.KovaTurnSignal
    assert (CC.kovaLeftTurnSignal, CC.kovaRightTurnSignal, CC.kovaTurnSignalHold) == expected, value


# ---- e

def angle_cp(spas=True, angle=True, camera=True, flag=True, model="hyundaiCanfd"):
  flags = ANGLE & ~(0 if angle else int(KOVA_OLD_CANFD_ANGLE_STEERING)) & ~(0 if camera else int(HyundaiFlags.CANFD_CAMERA_SCC))
  cp = car.CarParams.new_message(brand="hyundai", **kova_flags_kw(flags), radarUnavailable=False)
  cp.kovaFlags |= int(HyundaiKovaFlags.CANFD_ADRV_HOLD_FP)  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): the start fingerprint's camera 0x1EA
  cp.kovaFlags = (cp.kovaFlags & ~kova_spas(True)) | kova_spas(spas)
  configs = cp.init("safetyConfigs", 1)
  configs[0].safetyModel = model
  configs[0].safetyParam = FLAG if flag else 0
  return cp


def test_card_sets_the_panda_flag_only_with_the_switch_the_turn_signal_flag_and_the_car():
  for requested, spas, angle, camera, flag in itertools.product((False, True), repeat=5):
    cp = angle_cp(spas, angle, camera, flag)
    cp.safetyConfigs[0].safetyParam |= ADRV_HOLD_FLAG  # a stale bit is cleared when not taken
    expected = requested and spas and angle and camera and flag
    assert apply_adrv_blinker_hold(cp, requested) == expected
    assert bool(cp.safetyConfigs[0].safetyParam & ADRV_HOLD_FLAG) == expected
    assert bool(cp.safetyConfigs[0].safetyParam & FLAG) == flag  # the turn signal flag is not touched
    assert adrv_blinker_hold_supported(cp) == (spas and angle and camera)
  other = angle_cp(model="toyota")
  other.safetyConfigs[0].safetyParam = 0x7FFF
  assert not apply_adrv_blinker_hold(other, True) and other.safetyConfigs[0].safetyParam == 0x7FFF


def test_card_applies_it_once_after_the_turn_signal_flag():
  src = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  call = "apply_adrv_blinker_hold(self.CP, read_adrv_blinker_hold(self.params, self.CP))"  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가')
  assert src.count(call) == 1
  assert src.index("apply_auto_blinker(self.CP, read_auto_blinker_mode(self.params))") < src.index(call)


def test_the_session_key_and_the_car_fact():
  from openpilot.kovapilot.gateway import apply_states
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가') 3: the labs switch is retired - no session key; the hold is this session's panda flag
  assert ADRV_HOLD_KEY not in apply_states.SESSION_KEYS and not hasattr(apply_states, "ADRV_BLINKER_HOLD_KEY")
  for set_flag in (False, True):
    cp = angle_cp()
    apply_adrv_blinker_hold(cp, set_flag)
    session = apply_states._session_flags(cp)
    assert ADRV_HOLD_KEY not in session.takes and ADRV_HOLD_KEY not in session.flag
    assert nav_blinker_adrv_hold_session(cp) == set_flag
  assert sc.car_facts(angle_cp()).adrv_blinker_hold is True
  assert sc.car_facts(angle_cp(angle=False)).adrv_blinker_hold is False
  assert sc.car_facts(angle_cp(spas=False)).adrv_blinker_hold is False
  states = sc.condition_states(sc.car_facts(angle_cp(camera=False)), release_branch=False, longitudinal_saved=False,
                               disengage_on_accelerator=False)
  assert states["adrvBlinkerHold"] == sc.UNSUPPORTED


# ---- f

def _setting(key):
  return next(s for s in CATALOG["settings"] if s["key"] == key)


def test_the_two_definitions():
  from openpilot.kovapilot.gateway import runtime_states
  tap = _setting(ONE_TOUCH_TAP_OFF_KEY)
  assert ADRV_HOLD_KEY not in {s["key"] for s in CATALOG["settings"]}  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): retired
  for setting, order, readers, policy in ((tap, 102, ["openpilot.kovapilot.lateral.auto_lane_change"], "immediate"),):
    assert (setting["groupId"], setting["order"], setting["type"], setting["control"], setting["options"], setting["defaultValue"],
            setting["offValue"], setting["readers"], setting["applyPolicy"]) == ("labs", order, "enum", "switch", [0, 1], 0, 0,
                                                                                readers, policy)
    for field in ("statusTitle", "title", "description"):
      assert setting[field]["ko"] and setting[field]["en"], field
    assert sc.parent_of(setting) == "labs.enabled"
    row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
           "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
    assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
    assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
    rows = [{**row, "value": 0}]
    runtime_states.add_runtime_states(rows)
    assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]  # the link row is off at 0
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in tap["dependencies"]] == [
    ("labs.enabled", 1), ("steering.lane_change_one_touch_hold", 1), "blindSpotMonitor", "blinkerOutput", "adrvBlinkerHold"]  # KOVA kova_adrvonly2_1210 '가'
  condition = next(c for c in CATALOG["conditions"] if c["id"] == "adrvBlinkerHold")
  assert all(condition[f]["ko"] and condition[f]["en"] for f in ("title", "guide", "unsupportedReason"))
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): the condition text names the camera 0x1EA
  assert "0x1EA" in condition["unsupportedReason"]["ko"] and "0x1EA" in condition["unsupportedReason"]["en"]


def test_the_one_judgement_labs_off_is_off():
  met = dict.fromkeys((c["id"] for c in CATALOG["conditions"]), sc.MET)
  for labs, ab, hold, tap in itertools.product((0, 1), (0, 1, 2), (0, 1), (0, 1)):
    values = {"labs.enabled": labs, "steering.auto_blinker": ab, "steering.lane_change_mode": 2,
              "steering.lane_change_one_touch_hold": hold, ONE_TOUCH_TAP_OFF_KEY: tap}
    effective = sc.effective_values(CATALOG, values, met)
    assert ADRV_HOLD_KEY not in effective  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): retired
    assert effective[ONE_TOUCH_TAP_OFF_KEY] == (1 if (labs, hold, tap) == (1, 1, 1) else 0), values
  # a car without it: unsupported, off
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가') 2: the one-touch hold and ① are unsupported there
  judged = sc.evaluate(CATALOG["settings"], TAP_ON, {**met, "adrvBlinkerHold": sc.UNSUPPORTED}, CATALOG["conditions"])
  for key in ("steering.lane_change_one_touch_hold", ONE_TOUCH_TAP_OFF_KEY):
    assert judged[key]["visibility"] == sc.UNSUPPORTED and judged[key]["effective"] == 0, key


def test_the_car_takes_the_same_judgement():
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가') 3: no switch - card asks the hold with the automatic turn signal running 2 on the car
  assert read_adrv_blinker_hold(FakeParams(ADRV_ON), angle_cp())
  for change in ({"steering.auto_blinker": 1}, {"steering.lane_change_mode": 0}):
    assert not read_adrv_blinker_hold(FakeParams({**ADRV_ON, **change}), angle_cp()), change
  assert not read_adrv_blinker_hold(FakeParams(ADRV_ON), angle_cp(angle=False))
  assert running_one_touch_tap_off(FakeParams(TAP_ON), capnp_cp())
  for change in ({"labs.enabled": 0}, {"steering.lane_change_one_touch_hold": 0}, {ONE_TOUCH_TAP_OFF_KEY: 0}):
    assert not running_one_touch_tap_off(FakeParams({**TAP_ON, **change}), capnp_cp()), change
  assert not running_one_touch_tap_off(FakeParams(TAP_ON), capnp_cp(spas=False))
  assert read_one_touch_tap_off(FakeParams(TAP_ON)) == 1 and read_one_touch_tap_off(None) == 0


def test_nav_blinker_reads_the_switch_every_second():
  # KOVA kova_adrvonly2_1210 '가' 3: no switch to read - this session's panda flag (card at the start) decides
  cp = hold_cp()
  held = SimpleNamespace(**{**vars(cp), "safetyConfigs": [SimpleNamespace(safetyModel="hyundaiCanfd", safetyParam=FLAG | ADRV_HOLD_FLAG)]})
  nb = NavBlinker(held, params=FakeParams(ADRV_ON))
  assert nb.adrv_hold_on and not NavBlinker(cp, params=FakeParams(ADRV_ON)).adrv_hold_on
  nb.params = FakeParams({**ADRV_ON, "labs.enabled": 0})
  for _ in range(SETTING_POLL_FRAMES):
    nb.poll_setting()
  assert nb.adrv_hold_on
  assert not NavBlinker(hold_cp(), params=FakeParams(ADRV_ON), adrv_hold=0).adrv_hold_on  # the fixed value wins
  assert not NavBlinker(hold_cp()).adrv_hold_on  # no params: off


# ---- g

def test_decision_1_follows_its_switch():
  assert AutoLaneChange(capnp_cp(), params=FakeParams(TAP_ON)).tap_off_on
  assert not AutoLaneChange(capnp_cp(), params=FakeParams({**TAP_ON, ONE_TOUCH_TAP_OFF_KEY: 0})).tap_off_on
  assert not AutoLaneChange(capnp_cp(), params=FakeParams({**TAP_ON, "labs.enabled": 0})).tap_off_on
  assert not AutoLaneChange(capnp_cp(), params=FakeParams(TAP_ON), one_touch_tap_off=0).tap_off_on  # the fixed value wins
  assert AutoLaneChange(capnp_cp(), one_touch_tap_off=1).tap_off_on
  assert not AutoLaneChange(capnp_cp()).tap_off_on  # no params: off
  alc = AutoLaneChange(capnp_cp(), params=FakeParams(TAP_ON))
  alc.params = FakeParams({**TAP_ON, ONE_TOUCH_TAP_OFF_KEY: 0})
  for _ in range(ALC_POLL):
    alc.poll_setting(True)
  assert not alc.tap_off_on
  assert AutoLaneChange(capnp_cp(), params=FakeParams(TAP_ON), mode=MODE_AUTO).tap_off_on
