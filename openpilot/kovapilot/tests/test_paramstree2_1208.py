"""kova_paramstree2_1208 (janpoo 2026-12-08 13:33:17 'the stock MAIN/LFA sync out of the user settings, always on in the code',
15:46:24 'finish the Kova Params tidy-up with the LFA work', 15:54 and 16:18:29 'B'): the stock MAIN/LFA sync, the stock HDA on
all roads and the stock LFA green while openpilot steers have no setting any more - card turns them on at every start where the
car takes them, as with them saved on before; their two car conditions are retired with them; the hands-off warning removal is
the last steering setting (140).
KOVA kova_paramstree2_1208: 맞추기·일반도로 HDA·콤마 조향 중 순정 LFA 켜기 설정 은퇴(지원 차 늘 켬)·차 조건 둘 은퇴·손 놓음 경고 끄기 140.
"""
from copy import deepcopy
import json
from pathlib import Path

import pytest

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, RETIRED_KEYS, STOCK_HDA_ROAD_RETIRED_KEY,
                                                   STOCK_HDA_SYNC_RETIRED_KEY, STOCK_LFA_GREEN_RETIRED_KEY, KovaParamsStore,
                                                   load_bundled_catalog)
from openpilot.kovapilot.gateway import apply_states
from openpilot.kovapilot.tests.test_paramstree_1208 import LFA_SHA256, _sha
from openpilot.kovapilot.vehicle.stock_hda_road import apply_stock_hda_road, keep_camera_hda_road
from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync
from openpilot.kovapilot.vehicle.stock_lfa_green import apply_stock_lfa_green
from tools.kovapilot import kova_params_import as imp
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE, kova_split

REPO = Path(__file__).parents[3]
CATALOG = load_bundled_catalog()
BY_KEY = {setting["key"]: setting for setting in CATALOG["settings"]}
RETIRED_NOW = (STOCK_HDA_SYNC_RETIRED_KEY, STOCK_HDA_ROAD_RETIRED_KEY, STOCK_LFA_GREEN_RETIRED_KEY)
RETIRED_CONDITIONS = ("stockHdaSyncCapable", "stockLfaGreenCapable")
ANGLE_LONG = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING |
                 KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE | HyundaiFlags.EV)
ALWAYS = AE.STOCK_HDA_SYNC | AE.STOCK_HDA_ROAD | AE.STOCK_LFA_GREEN
# (CarParams changes, the flags card sets now): the sync and the road class need openpilot longitudinal and camera SCC, the LFA green
# CAN FD angle steering without the LKA steering message (opendbc stock_hda_sync.py, hyundaicanfd.py stock_lfa_green_supported)
CARS = {
  "angle steering, openpilot longitudinal": ({}, ALWAYS),
  "angle steering, stock longitudinal": ({"openpilotLongitudinalControl": False}, AE.STOCK_LFA_GREEN),
  "no camera SCC": ({"flags": ANGLE_LONG & ~int(HyundaiFlags.CANFD_CAMERA_SCC)}, AE.STOCK_LFA_GREEN),
  "no angle steering": ({"flags": ANGLE_LONG & ~int(KOVA_OLD_CANFD_ANGLE_STEERING)}, 0),
  "LKA steering message": ({"flags": ANGLE_LONG | int(HyundaiFlags.CANFD_LKA_STEER_MSG)}, 0),
  "CAN FD only": ({"flags": int(HyundaiFlags.CANFD)}, 0),
  "toyota": ({"brand": "toyota"}, 0),
  "passive": ({"passive": True}, 0),
  "dashcam": ({"dashcamOnly": True}, 0),
  "no output": ({"safetyConfigs": [{"safetyModel": "noOutput"}]}, 0),
}


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE_LONG, "openpilotLongitudinalControl": True,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))


class Backend:
  def __init__(self, values):
    self.value = {"schemaVersion": 1, "revision": 5, "values": dict(values)}
    self.puts = 0

  def get(self, key):
    return deepcopy(self.value) if key == KOVA_PARAMS_KEY else None

  def put(self, key, value, block=False):
    self.value, self.puts = deepcopy(value), self.puts + 1


# ---- ① the three keys and the two conditions are retired: not read, dropped at the next write, skipped by the import ---------
def test_1_the_keys_and_their_conditions_are_retired():
  conditions = {condition["id"] for condition in CATALOG["conditions"]}
  for key in RETIRED_NOW:
    assert key not in BY_KEY and key in RETIRED_KEYS, key
  assert not set(RETIRED_CONDITIONS) & conditions
  for setting in CATALOG["settings"]:
    for dependency in setting.get("dependencies", ()):
      assert dependency.get("condition") not in RETIRED_CONDITIONS and dependency.get("setting") not in RETIRED_NOW, setting["key"]
  # the one judgement has no state and no car fact for them either
  states = sc.condition_states(None, release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert set(states) == conditions
  assert not {"stock_hda_sync", "stock_lfa_green"} & set(sc.CarFacts.__dataclass_fields__)
  assert not hasattr(sc, "stock_hda_sync_capable") and not hasattr(sc, "stock_lfa_green_capable")


@pytest.mark.parametrize("saved", [0, 1])
def test_1_a_saved_value_is_not_read_dropped_at_the_next_write_and_skipped_by_the_import(saved):
  backend = Backend({**dict.fromkeys(RETIRED_NOW, saved), "steering.always_on": 1})
  store = KovaParamsStore(backend)
  values = store.values()
  assert not set(RETIRED_NOW) & set(values) and values["steering.always_on"] == 1
  assert backend.puts == 0 and set(RETIRED_NOW) <= set(backend.value["values"])  # reading writes nothing
  store.update("steering.always_on", 0, 5, is_offroad=True)
  assert not set(RETIRED_NOW) & set(backend.value["values"]) and backend.value["values"]["steering.always_on"] == 0
  # a store that still has them (a comma that saved them) loses them in the one write of the start
  backend = Backend(dict.fromkeys(RETIRED_NOW, saved))
  KovaParamsStore(backend).initialize_storage()
  assert backend.puts == 1 and not set(RETIRED_NOW) & set(backend.value["values"])
  # the settings import skips them as retired, the rest as before
  data = {"format": "kova-settings", "formatVersion": 1, "schemaVersion": 1,
          "values": {**dict.fromkeys(RETIRED_NOW, saved), "steering.always_on": 1}}
  plan = imp.plan_import(KovaParamsStore(Backend({})), data)
  for key in RETIRED_NOW:
    assert (key, saved, "retired setting") in plan.skipped, key
  assert plan.changes == {"steering.always_on": 1}


# ---- ② card turns them on wherever the car takes them, the same as with them saved on before --------------------------
def _card_flags(cp):
  """card.py now: the three flags always asked for (the car and start decide)."""
  apply_stock_hda_sync(cp, True)
  apply_stock_hda_road(cp, True)
  apply_stock_lfa_green(cp, True)
  return int(cp.alternativeExperience) & ALWAYS


def _old_flags(cp, sync, road, green):
  """card.py of dc467b891 with these saved values: read_* of each, the road class also with the kept camera."""
  apply_stock_hda_sync(cp, bool(sync))
  apply_stock_hda_road(cp, bool(road) or keep_camera_hda_road(cp))
  apply_stock_lfa_green(cp, bool(green))
  return int(cp.alternativeExperience) & ALWAYS


def test_2_card_asks_for_them_without_reading_a_setting():
  card = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  calls = ("apply_stock_hda_sync(self.CP, True)", "apply_stock_hda_road(self.CP, True)", "apply_stock_hands_off_clear(self.CP",
           "apply_stock_lfa_green(self.CP, True)", "apply_auto_blinker(self.CP")
  assert all(card.count(call) == 1 for call in calls)
  assert [card.index(call) for call in calls] == sorted(card.index(call) for call in calls)  # card's order, once per session
  for name in ("read_stock_hda_sync", "read_stock_hda_road", "read_stock_lfa_green", "keep_camera_hda_road"):
    assert name not in card, name


@pytest.mark.parametrize("name", list(CARS))
def test_2_on_where_the_car_takes_them_off_elsewhere_as_saved_on_before(name):
  changes, expected = CARS[name]
  assert _card_flags(_cp(**changes)) == expected
  # the same judgement as the saved (1, 0, 1) and (1, 1, 1) of before: the kept camera turned the road class on with the sync
  assert _old_flags(_cp(**changes), 1, 0, 1) == _old_flags(_cp(**changes), 1, 1, 1) == expected
  # other flags stay as they were
  others = AE.ALWAYS_ON_LATERAL | AE.PEDAL_RESUME | AE.STOCK_HANDS_OFF_CLEAR
  cp = _cp(alternativeExperience=others, **changes)
  _card_flags(cp)
  assert int(cp.alternativeExperience) & ~ALWAYS == others


def test_2_what_changes_on_a_car_that_had_the_sync_or_the_lfa_green_off():
  cp = _cp()  # a supported car with openpilot longitudinal
  assert _card_flags(_cp()) == ALWAYS
  assert _old_flags(cp, 0, 0, 0) == 0  # the sync and the LFA green saved off: now both on, and the road class with the sync
  assert _old_flags(_cp(), 0, 1, 0) == AE.STOCK_HDA_ROAD
  assert _old_flags(_cp(), 1, 0, 0) == AE.STOCK_HDA_SYNC | AE.STOCK_HDA_ROAD  # the LFA green saved off (its default of dc467b891)


# ---- ③ the hands-off warning removal last in the steering group (140), otherwise as before -----------------------------
def test_3_the_hands_off_warning_removal_is_last_at_140():
  hands = BY_KEY["steering.stock_hands_off_clear"]
  assert hands["groupId"] == "steering" and hands["order"] == 140
  assert hands["order"] == max(s["order"] for s in CATALOG["settings"] if s["groupId"] == "steering")
  assert _sha({**hands, "order": 107}) == LFA_SHA256["steering.stock_hands_off_clear"]  # key, values, texts, condition as f562984aa
  assert [d["condition"] for d in hands["dependencies"]] == ["handsOffClearCapable"] and hands["defaultValue"] == 1


# ---- ④ (B) the stock LFA green: no switch, on where the car takes it; nothing of it left in the gateway ---------------------
def test_4_no_session_key_document_row_or_vehicle_feature_for_them():
  # kova_ldwvib_1209: + engagement.lane_departure_haptic (the lane departure vibration flag, chosen once per start)
  # kova_adrvhold2_1209: + steering.driver_blinker_adrv_hold (the 0x1EA turn signal hold flag, chosen once per start)
  assert apply_states.SESSION_KEYS == ("steering.always_on", "steering.stock_hands_off_clear", "steering.auto_blinker",
                                      "engagement.lane_departure_haptic")  # KOVA kova_adrvonly2_1210 '가': - the retired 0x1EA switch
  flags = apply_states._session_flags(_cp(alternativeExperience=ALWAYS))
  assert set(flags.takes) == set(flags.flag) == set(apply_states.SESSION_KEYS)
  assert not hasattr(flags, "keep_camera_hda_road")
  document = KovaParamsStore(Backend({})).document()
  assert not set(RETIRED_NOW) & {setting["key"] for setting in document["settings"]}
  assert not set(RETIRED_CONDITIONS) & {condition["id"] for condition in document["conditions"]}
  for name in ("vehicle_info_offroad.json", "vehicle_info_big_running.json", "vehicle_info_big_failed_local_running.json"):
    body = json.loads((REPO / "openpilot/kovapilot/tests/fixtures" / name).read_text(encoding="utf-8"))
    assert not set(RETIRED_NOW) & {feature["id"] for feature in body["supportedFeatures"]}, name


# ---- ⑤ the steering tree: unique places, the parents ---------------------------------------------------------------
def test_5_the_steering_tree():
  rows = sorted((s for s in CATALOG["settings"] if s["groupId"] == "steering"), key=lambda s: s["order"])
  assert [(s["key"], s["order"], sc.parent_of(s)) for s in rows] == [
    ("steering.lane_centering", 100, None), ("steering.lane_centering_low", 101, None),
    ("steering.lane_change_mode", 110, None),  # kova_frontcell_1209: - steering.lane_camera_nav_edge 111 (retired)
    ("cruise.lane_change_speed", 112, "steering.lane_change_mode"),
    ("steering.lane_change_one_touch_hold", 113, "steering.lane_change_mode"),  # KOVA kova_lcsub_1210: under the lane change 2
    ("steering.auto_blinker", 120, None), ("steering.stock_hands_off_clear", 140, None)]
  for group in {s["groupId"] for s in CATALOG["settings"]}:
    orders = [s["order"] for s in CATALOG["settings"] if s["groupId"] == group]
    assert len(orders) == len(set(orders)), group
