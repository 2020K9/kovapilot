"""KOVA kova_ldwvib_1209 (janpoo 12/09 07:29:28, 08:08:01 '1. A 2. 30kmh 부터 3. A 4. 수정하면 바로 적용하고 테스트'): the setting
engagement.lane_departure_haptic (lane departure wheel vibration, default off): the judgement (30 km/h, 5 s after a turn signal, no
lane change, openpilot not steering or the driver turning the wheel, 1 s on and 3 s rest per side), the controlsd block (flag off:
nothing), the definition, condition and off value row, and the panda flag from the next start. New tests only.
KOVA kova_ldwvib_1209: 차선 이탈 진동 새 시험(판단·controlsd 덩이·설정 정의·조건·끔 값 줄·다음 시동 비트). 옛 시험은 안 고침."""
import ast
from pathlib import Path
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai  # the module, not its classes (pytest would collect them here)
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.lateral import lane_departure_haptic as ldh
from openpilot.kovapilot.lateral.lane_departure_haptic import (LANE_DEPARTURE_HAPTIC_KEY, LaneDepartureHaptic, apply_lane_departure_haptic,
                                                               lane_departure_haptic_available, read_lane_departure_haptic)
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, KOVA_OLD_CANFD_SIDE_CELLS, kova_split

REPO = Path(__file__).parents[3]
FLAG = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
ANGLE = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING | HyundaiFlags.EV)
SIDE = int(KOVA_OLD_CANFD_SIDE_CELLS)
LCS = log.LaneChangeState
KPH = CV.KPH_TO_MS


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE | SIDE, "openpilotLongitudinalControl": False,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))


def _ioniq9_cp(side_cells=True):
  fingerprint = test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint()
  cam = CanBus(None, fingerprint).CAM
  if side_cells:
    fingerprint[cam][0x162] = 32  # the camera CCNC_0x162 with its CAN FD length (IONIQ 9 rlogs: 27,806 camera frames)
  else:
    fingerprint[cam].pop(0x162, None)
  return CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)


def _sorento_cp():
  from opendbc.car.hyundai.interface import CarInterface as CI
  return CI.get_params(CAR.KIA_SORENTO, gen_empty_fingerprint(), [], False, False, False)


def _model(left_y=-1.0, right_y=1.6, probs=(0.0, 0.9, 0.9, 0.0), left_desire=0.3, right_desire=0.0, lcs=LCS.off):
  desire = [0.0] * 32
  desire[log.Desire.laneChangeLeft] = left_desire
  desire[log.Desire.laneChangeRight] = right_desire
  lines = [SimpleNamespace(y=[y]) for y in (-5.0, left_y, right_y, 5.0)]
  return SimpleNamespace(meta=SimpleNamespace(desirePrediction=desire, laneChangeState=lcs), laneLineProbs=list(probs), laneLines=lines)


def _cs(v_kph=60.0, left=False, right=False, pressed=False):
  return SimpleNamespace(vEgo=v_kph * KPH, leftBlinker=left, rightBlinker=right, steeringPressed=pressed)


def _cc(lat=False, left=False, right=False):
  return SimpleNamespace(latActive=lat, leftBlinker=left, rightBlinker=right)


def _judge():
  j = LaneDepartureHaptic(_cp(alternativeExperience=FLAG))
  assert j.enabled
  return j


def _run(j, frames, cs=None, cc=None, model=None):
  cs, cc, model = cs or _cs(), cc or _cc(), model or _model()
  return [j.update(cs, cc, model) for _ in range(frames)]


def _warm(j):
  _run(j, 500, model=_model(left_desire=0.0))  # the first 5 s give nothing (like ldw.py), with no departure


# ---- judgement ----------------------------------------------------------------------------------------------------
def test_first_5_s_nothing_then_left_departure():
  j = _judge()
  out = _run(j, 499)
  assert not any(left or right for left, right in out)
  assert j.update(_cs(), _cc(), _model()) == (True, False)


def test_speed_29_no_31_yes_30_yes():
  for kph, expected in ((29.0, False), (29.9, False), (30.0, True), (31.0, True)):
    j = _judge()
    _warm(j)
    out = _run(j, 300, cs=_cs(kph))
    assert any(left for left, _ in out) == expected, kph


def test_blinker_off_4_9_s_nothing_5_1_s_vibrates():
  for wait_s, expected in ((4.9, False), (5.1, True)):
    j = _judge()
    _warm(j)
    _run(j, 10, cs=_cs(left=True), model=_model(left_desire=0.0))  # driver turn signal, then off
    out = _run(j, round(wait_s * 100))
    assert any(left for left, _ in out) == expected, wait_s
  # the openpilot turn signal (CarControl) counts too, either side
  j = _judge()
  _warm(j)
  _run(j, 10, cc=_cc(right=True), model=_model(left_desire=0.0))
  assert not any(left for left, _ in _run(j, 490))


def test_lane_change_in_progress_nothing():
  for state in (LCS.preLaneChange, LCS.laneChangeStarting, LCS.laneChangeFinishing):
    j = _judge()
    _warm(j)
    assert not any(left or right for left, right in _run(j, 600, model=_model(lcs=state))), state


def test_steering_hands_off_nothing_hands_on_vibrates_not_steering_vibrates():
  for cc, cs, expected in ((_cc(lat=True), _cs(pressed=False), False), (_cc(lat=True), _cs(pressed=True), True),
                           (_cc(lat=False), _cs(pressed=False), True), (_cc(lat=False), _cs(pressed=True), True)):
    j = _judge()
    _warm(j)
    assert any(left for left, _ in _run(j, 200, cs=cs, cc=cc)) == expected, (cc, cs)


def test_one_second_on_three_seconds_rest():
  j = _judge()
  _warm(j)
  out = [left for left, _ in _run(j, 1300)]
  assert out[:100] == [True] * 100
  assert out[100:400] == [False] * 300
  assert out[400:500] == [True] * 100
  assert out[500:800] == [False] * 300
  assert out[800:900] == [True] * 100
  assert sum(out) == 400  # 1 s every 4 s while the departure lasts


def test_whole_second_even_if_the_departure_ends():
  j = _judge()
  _warm(j)
  assert j.update(_cs(), _cc(), _model()) == (True, False)
  out = [left for left, _ in _run(j, 150, model=_model(left_desire=0.0))]
  assert out[:99] == [True] * 99 and not any(out[99:])
  # the openpilot steering hands-off after the start still fills the second (it only decides the start)
  j = _judge()
  _warm(j)
  j.update(_cs(), _cc(), _model())
  assert all(left for left, _ in _run(j, 99, cc=_cc(lat=True)))


def test_same_side_turn_signal_or_slow_ends_at_once():
  j = _judge()
  _warm(j)
  _run(j, 20)
  assert j.update(_cs(left=True), _cc(), _model()) == (False, False)
  j = _judge()
  _warm(j)
  _run(j, 20)
  assert j.update(_cs(), _cc(left=True), _model()) == (False, False)  # the openpilot turn signal on that side
  j = _judge()
  _warm(j)
  _run(j, 20)
  assert j.update(_cs(29.0), _cc(), _model()) == (False, False)
  # the other side's turn signal: the second goes on
  j = _judge()
  _warm(j)
  _run(j, 20)
  assert j.update(_cs(right=True), _cc(), _model()) == (True, False)


def test_sides_on_their_own():
  j = _judge()
  _warm(j)
  out = _run(j, 50, model=_model())  # left
  assert all(left and not right for left, right in out)
  both = _model(right_y=0.9, right_desire=0.3)
  out = _run(j, 100, model=both)
  assert all(right for _, right in out)
  assert [left for left, _ in out] == [True] * 50 + [False] * 50
  right_only = _model(left_desire=0.0, right_y=0.9, right_desire=0.3)
  assert j.update(_cs(), _cc(), right_only) == (False, False)  # the right second ended, both rest


def test_stock_geometry():
  for model, expected in ((_model(left_y=-1.11), True), (_model(left_y=-1.13), False),
                          (_model(probs=(0, 0.5, 0.9, 0)), False), (_model(left_desire=0.1), False),
                          (_model(left_desire=0.11), True)):
    j = _judge()
    _warm(j)
    assert any(left for left, _ in _run(j, 10, model=model)) == expected
  j = _judge()
  _warm(j)
  model = _model()
  model.meta.desirePrediction = []
  assert not any(left for left, _ in _run(j, 10, model=model))


def test_flag_off_or_unsupported_car_nothing():
  for cp in (_cp(), _cp(alternativeExperience=FLAG, flags=ANGLE), _cp(alternativeExperience=FLAG, brand="kia_xx"),
             _cp(alternativeExperience=FLAG, dashcamOnly=True)):
    j = LaneDepartureHaptic(cp)
    assert not j.enabled
    assert all(out == (False, False) for out in _run(j, 800))


def test_constants_from_ldw():
  from openpilot.selfdrive.controls.lib import ldw
  assert ldh.CAMERA_OFFSET is ldw.CAMERA_OFFSET and ldh.LANE_DEPARTURE_THRESHOLD is ldw.LANE_DEPARTURE_THRESHOLD
  text = (REPO / "openpilot/selfdrive/controls/lib/ldw.py").read_text()
  assert "1.08 + CAMERA_OFFSET" in text and "1.08 - CAMERA_OFFSET" in text and "> 0.5" in text and ldh.LANE_CLOSE_M == 1.08
  assert (ldh.VIBRATE_FRAMES, ldh.REST_FRAMES, ldh.BLINKER_COOLDOWN_FRAMES) == (100, 300, 500)
  assert abs(ldh.MIN_SPEED * 3.6 - 30.0) < 1e-9


# ---- controlsd ------------------------------------------------------------------------------------------------------
def test_controlsd_block_only_with_the_flag():
  text = (REPO / "openpilot/selfdrive/controls/controlsd.py").read_text() + (REPO / "openpilot/kovapilot/addon/controlsd.py").read_text()  # kova_up10_1215 3부
  tree = ast.parse(text)
  test = "lane_departure_haptic is not None and lane_departure_haptic.enabled"
  guarded = [node for node in ast.walk(tree) if isinstance(node, ast.If) and ast.unparse(node.test) == test]
  assert len(guarded) == 1 and len(guarded[0].body) == 1 and not guarded[0].orelse
  body = guarded[0].body[0]
  assert isinstance(body, ast.Assign) and len(body.targets) == 1 and isinstance(body.targets[0], ast.Tuple)
  assert [ast.unparse(t) for t in body.targets[0].elts] == ["hudControl.leftLaneDepart", "hudControl.rightLaneDepart"]
  assert ast.unparse(body.value) == "lane_departure_haptic.update(CS, CC, model)"
  assert text.count('lane_departure_haptic = getattr(self, "lane_departure_haptic", None)\n') == 1
  # right after the stock lines, which stay as they were
  stock = ("    if self.sm.valid['driverAssistance']:\n      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture\n" +
           "      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture\n")
  assert text.count(stock) == 1 and text.index(stock) < text.index("if lane_departure_haptic is not None")
  assert "from openpilot.kovapilot.lateral.lane_departure_haptic import LaneDepartureHaptic\n" in text
  assert text.count("self.lane_departure_haptic = LaneDepartureHaptic(self.CP)") == 1
  assert text.count("lane_departure_haptic.update(") == 1


# ---- the setting ----------------------------------------------------------------------------------------------------
def test_definition_and_condition():
  catalog = load_bundled_catalog()
  setting = {s["key"]: s for s in catalog["settings"]}[LANE_DEPARTURE_HAPTIC_KEY]
  assert (setting["groupId"], setting["order"], setting["options"], setting["defaultValue"], setting["offValue"]) == \
    ("engagement", 130, [0, 1], 0, 0)
  assert setting["statusTitle"]["ko"] == "차선 이탈 진동" and setting["title"]["ko"] == "차선 이탈 진동"
  assert setting["readers"] == ["openpilot.kovapilot.lateral.lane_departure_haptic"]
  assert (setting["applyPolicy"], setting["risk"]) == ("restart", "control")
  assert [d["condition"] for d in setting["dependencies"]] == ["laneDepartureHaptic"]
  assert "laneDepartureHaptic" in {c["id"] for c in catalog["conditions"]}
  ko = setting["description"]["ko"]
  for words in ("깜빡이 없이", "1초", "시속 30", "핸들을 돌릴 때", "5초", "차로 변경 중", "다음 시동부터", "CAN FD 각도 조향"):
    assert words in ko, words
  others = [s for s in catalog["settings"] if s["groupId"] == "engagement" and s["key"] != LANE_DEPARTURE_HAPTIC_KEY]
  assert all(s["order"] < 130 for s in others)


def test_off_value_row_is_off():
  from openpilot.kovapilot.gateway import runtime_states
  setting = {s["key"]: s for s in load_bundled_catalog()["settings"]}[LANE_DEPARTURE_HAPTIC_KEY]
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]


def test_condition_janpoo_car_yes_sorento_no():
  ioniq9 = _ioniq9_cp()
  assert ioniq9.kovaFlags & HyundaiKovaFlags.CANFD_SIDE_CELLS and ioniq9.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
  states = sc.condition_states(sc.car_facts(ioniq9), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert states["laneDepartureHaptic"] == sc.MET
  for cp in (_sorento_cp(), _ioniq9_cp(side_cells=False)):
    states = sc.condition_states(sc.car_facts(cp), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
    assert states["laneDepartureHaptic"] == sc.UNSUPPORTED, cp.carFingerprint
  assert sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                             disengage_on_accelerator=False)["laneDepartureHaptic"] == sc.UNKNOWN


def test_setting_to_flag_next_start():
  for cp, expected in ((_cp(), True), (_cp(openpilotLongitudinalControl=True), True), (_cp(flags=ANGLE), False),
                       (_cp(flags=int(HyundaiFlags.CANFD) | SIDE), False),
                       (_cp(brand="toyota"), False), (_cp(passive=True), False), (_ioniq9_cp(), True), (_sorento_cp(), False),
                       (_ioniq9_cp(side_cells=False), False)):
    assert lane_departure_haptic_available(cp) == expected
    assert apply_lane_departure_haptic(cp, True) == expected
    assert bool(cp.alternativeExperience & FLAG) == expected
    assert not apply_lane_departure_haptic(cp, False)
    assert not cp.alternativeExperience & FLAG
  others = (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN |
            ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)
  cp = _cp(alternativeExperience=others)
  assert apply_lane_departure_haptic(cp, True) and cp.alternativeExperience == others | FLAG
  assert not apply_lane_departure_haptic(cp, False) and cp.alternativeExperience == others


def test_flag_bit_is_free_and_fits_int16():
  used = [v for k, v in vars(ALTERNATIVE_EXPERIENCE).items() if k.isupper() and k not in ("LANE_DEPARTURE_HAPTIC", "DEFAULT")]
  assert FLAG == 128 and all(not (FLAG & v) for v in used)
  assert sum(used) + FLAG < 2 ** 15  # CarParams.alternativeExperience is Int16
  header = REPO / "opendbc_repo/opendbc/safety/declarations.h"
  if header.exists() and "ALT_EXP" in header.read_text():  # the submodule checkout (empty in some test copies)
    assert "#define ALT_EXP_LANE_DEPARTURE_HAPTIC 128U" in header.read_text()


def test_read_setting():
  class Store:
    def __init__(self, value):
      self.value = value

    def values(self):
      return {LANE_DEPARTURE_HAPTIC_KEY: self.value}

  assert read_lane_departure_haptic(Store(1)) and not read_lane_departure_haptic(Store(0))

  class Broken:
    def values(self):
      raise RuntimeError("no store")

  assert not read_lane_departure_haptic(Broken())


def test_card_applies_it_once_per_session():
  card = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  green = card.index("apply_stock_lfa_green(self.CP, True)")
  ldw = card.index("apply_lane_departure_haptic(self.CP, read_lane_departure_haptic(KovaParamsStore(ParamsKovaParamsBackend(self.params))))")
  assert green < ldw < card.index("apply_auto_blinker(self.CP")
  assert card.count("apply_lane_departure_haptic(") == 1


def test_gateway_session_key():
  from openpilot.kovapilot.gateway import apply_states
  assert LANE_DEPARTURE_HAPTIC_KEY in apply_states.SESSION_KEYS
  for alt, expected in ((FLAG, True), (0, False)):
    flags = apply_states._session_flags(_cp(alternativeExperience=alt))
    assert flags.takes[LANE_DEPARTURE_HAPTIC_KEY] and flags.flag[LANE_DEPARTURE_HAPTIC_KEY] == expected
  flags = apply_states._session_flags(_cp(flags=ANGLE))
  assert not flags.takes[LANE_DEPARTURE_HAPTIC_KEY]


def test_docs_have_the_setting():
  text = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8")
  assert "`engagement.lane_departure_haptic`" in text and "`laneDepartureHaptic`" in text
