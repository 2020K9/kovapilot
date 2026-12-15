"""Settings export and import scripts (kova_settingsfix_1204, janpoo 2026-12-04 14:14 "내보내는 py 스크립트 하나와 가져오는 py
스크립트 하나만"): tools/kovapilot/kova_params_export.py and kova_params_import.py, on temporary stores only (never a comma)."""
import datetime
import json
from copy import deepcopy

from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, KovaParamsStore, ParamsKovaParamsBackend, kova_params_settings,
                                                   load_bundled_catalog)
from tools.kovapilot import kova_params_export as export
from tools.kovapilot import kova_params_import as imp

CATALOG = load_bundled_catalog()
STORED = [setting["key"] for setting in kova_params_settings(CATALOG)]


class Params:
  """The comma Params the scripts take: KovaParams, GitCommit and IsOffroad (puts counted)."""

  def __init__(self, values=None, *, revision=3, offroad=True, broken=False):
    self.state = {"schemaVersion": 1, "revision": revision, "values": dict(values or {})}
    self.offroad = offroad
    self.broken = broken
    self.puts = []

  def get(self, key, *args, **kwargs):
    if key == KOVA_PARAMS_KEY:
      return {"schemaVersion": 7} if self.broken else deepcopy(self.state)
    return "b3f459728aa7e964d2970c04dd92d1bef0eb9cf1" if key == "GitCommit" else None

  def get_bool(self, key, *args, **kwargs):
    return self.offroad if key == "IsOffroad" else False

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY and block
    self.puts.append(deepcopy(value))
    self.state = deepcopy(value)


def store(params):
  return KovaParamsStore(ParamsKovaParamsBackend(params))


A_VALUES = {"steering.always_on": 1, "steering.lane_change_mode": 2, "steering.lane_camera_nav_edge": 1,
            "navigation.road_speed_limit_sync": 2, "navigation.road_speed_limit_profile": 3, "display.onroad_brightness_fixed": 65,
            "power.auto_power_off_minutes": 90, "cruise.lane_change_speed": 0, "steering.stock_hda_sync": 0}


def share_file(tmp_path, values, **extra):
  path = tmp_path / "share.json"
  path.write_text(json.dumps({"format": "kova-settings", "formatVersion": 1, "schemaVersion": 1, "values": values, **extra}))
  return path


def test_export_then_import_gives_the_same_values(tmp_path):
  a = Params(A_VALUES)
  path = tmp_path / "a.json"
  assert export.main([str(path)], params=a) == 0
  assert a.puts == []  # read only
  data = json.loads(path.read_text())
  assert (data["format"], data["formatVersion"], data["schemaVersion"]) == ("kova-settings", 1, 1)
  assert data["gitCommit"].startswith("b3f459728") and datetime.datetime.fromisoformat(data["exportedAt"])
  assert set(data["values"]) == set(STORED)  # every KovaParams setting, nothing else
  assert "revision" not in data and "cruise.openpilot_longitudinal" not in data["values"] and "software.auto_update" not in data["values"]
  b = Params({"display.onroad_brightness_fixed": 80}, revision=9)
  assert imp.main([str(path), "--apply"], params=b) == 0
  assert len(b.puts) == 1 and b.state["revision"] == 10  # one save, one revision
  assert store(b).values() == store(a).values()


def test_preview_writes_nothing(tmp_path, capsys):
  b = Params(revision=4)
  path = share_file(tmp_path, {"steering.always_on": 1, "display.onroad_brightness_fixed": 70})
  assert imp.main([str(path)], params=b) == 0
  assert b.puts == [] and b.state["revision"] == 4
  out = capsys.readouterr().out
  assert "would change 2" in out and "항시 조향" in out and "preview only" in out


def test_old_retired_unknown_and_out_of_range_are_skipped_and_listed(tmp_path):
  b = Params()
  values = {"steering.auto_lane_change": 1, "cruise.lead_restart_response": 2, "steering.no_such_setting": 1,
            "display.onroad_brightness_fixed": 7, "steering.always_on": True, "steering.lane_centering": 1}
  plan = imp.plan_import(store(b), imp.read_share_file(share_file(tmp_path, values)))
  assert plan.changes == {"steering.lane_change_mode": 2, "steering.lane_centering": 1}  # the old name moved (1 -> 2)
  skipped = {key: why for key, _, why in plan.skipped}
  assert skipped["cruise.lead_restart_response"] == "retired setting"
  assert skipped["steering.no_such_setting"] == "unknown setting"
  assert "out of range" in skipped["display.onroad_brightness_fixed"]
  assert "expected enum" in skipped["steering.always_on"]  # JSON true is not the switch value 1
  assert any("renamed" in note for note in plan.notes)


def test_settings_kept_outside_kova_params_are_not_imported(tmp_path):
  b = Params()
  plan = imp.plan_import(store(b), imp.read_share_file(share_file(
    tmp_path, {"cruise.openpilot_longitudinal": 1, "software.auto_update": 0, "steering.always_on": 1})))
  assert plan.changes == {"steering.always_on": 1}
  assert {key for key, _, _ in plan.skipped} == {"cruise.openpilot_longitudinal", "software.auto_update"}


def test_onroad_import_is_refused_without_a_write(tmp_path, capsys):
  b = Params(offroad=False)
  assert imp.main([str(share_file(tmp_path, {"steering.always_on": 1})), "--apply"], params=b) == 3
  assert b.puts == [] and "turn the vehicle off" in capsys.readouterr().err


def test_a_setting_missing_from_the_file_keeps_its_value_and_same_values_count(tmp_path):
  b = Params({"display.onroad_brightness_fixed": 80, "steering.always_on": 1})
  plan = imp.plan_import(store(b), imp.read_share_file(share_file(tmp_path, {"steering.always_on": 1, "steering.lane_centering": 1})))
  assert plan.same == 1 and plan.changes == {"steering.lane_centering": 1}
  imp.apply_import(store(b), b, plan)
  assert store(b).values()["display.onroad_brightness_fixed"] == 80 and store(b).values()["steering.lane_centering"] == 1
  assert imp.apply_import(store(b), b, imp.ImportPlan(revision=b.state["revision"])) is None and len(b.puts) == 1


def test_a_value_whose_conditions_do_not_hold_is_saved_and_the_car_runs_it_off(tmp_path):
  b = Params({"steering.lane_change_mode": 1})
  path = share_file(tmp_path, {"steering.lane_change_one_touch_hold": 1})  # kova_frontcell_1209: was the lane camera (retired)
  assert imp.main([str(path), "--apply"], params=b) == 0
  values = store(b).values()
  assert values["steering.lane_change_one_touch_hold"] == 1  # saved as it is (A: hiding never changes a value)
  conditions = dict.fromkeys((c["id"] for c in CATALOG["conditions"]), sc.MET)
  judged = sc.evaluate(CATALOG["settings"], values, conditions, CATALOG["conditions"])["steering.lane_change_one_touch_hold"]
  assert judged["visibility"] == sc.CONDITION_HIDDEN and judged["effective"] == 0  # the lane change is not 'Automatic'


def test_broken_or_foreign_files_write_nothing(tmp_path, capsys):
  b = Params()
  for text in ("{not json", json.dumps([1, 2]), json.dumps({"schemaVersion": 1, "revision": 3, "values": {}}),
               json.dumps({"format": "kova-settings", "formatVersion": 2, "values": {}})):
    path = tmp_path / "bad.json"
    path.write_text(text)
    assert imp.main([str(path), "--apply"], params=b) == 2
  assert imp.main([str(tmp_path / "missing.json"), "--apply"], params=b) == 2
  assert b.puts == [] and "nothing written" in capsys.readouterr().err


def test_another_schema_version_is_reported_and_checked_key_by_key(tmp_path):
  b = Params()
  plan = imp.plan_import(store(b), imp.read_share_file(share_file(tmp_path, {"steering.always_on": 1}, schemaVersion=2)))
  assert plan.changes == {"steering.always_on": 1} and any("schemaVersion 2" in note for note in plan.notes)


def test_export_of_unreadable_settings_writes_no_file(tmp_path):
  broken = Params(broken=True)
  path = tmp_path / "out.json"
  assert export.main([str(path)], params=broken) == 1
  assert not path.exists() and broken.puts == []
  path.write_text("keep")
  assert export.main([str(path)], params=Params()) == 2 and path.read_text() == "keep"  # no silent replace


def test_update_many_checks_every_value_before_one_write():
  b = Params()
  s = store(b)
  try:
    s.update_many({"steering.always_on": 1, "display.onroad_brightness_fixed": 7}, 3, is_offroad=True)
  except Exception as error:
    assert "out of range" in str(error)
  assert b.puts == []
  document = s.update_many({"steering.always_on": 1, "steering.lane_centering": 1}, 3, is_offroad=True)
  assert document["revision"] == 4 and len(b.puts) == 1
