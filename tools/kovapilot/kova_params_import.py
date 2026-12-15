#!/usr/bin/env python3
"""Import a KOVA settings share file (kova_params_export.py) into this comma (kova_settingsfix_1204, janpoo 2026-12-04 14:14).

A preview by default, nothing written: the settings that would change (name: value now -> new value), the ones skipped and
why, and how many are the same already. --apply writes, only with the vehicle off (IsOffroad, the gateway's offroad
check), all changes at once (one save, revision + 1).
- every value takes the checks of a KovaLink save (KovaParamsStore.check_update: known setting, readWrite, the risks a
  KovaLink client may save, the value range, the save and apply policy)
- a renamed key (RENAMED_KEYS) goes to its new key with its new value; a retired key, an unknown key, a value out of range
  and the settings kept outside KovaParams (openpilot longitudinal control, automatic updates) are skipped and listed
- a setting missing from the file keeps this comma's value
- a setting whose conditions do not hold on this car is saved as well (KovaLink hides it and the car runs it off,
  kovapilot/config/setting_conditions.py)
- another schemaVersion is reported, and every key is checked against this comma's definition
- a broken file (not a share file) writes nothing

On the comma:
  cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/kovapilot/kova_params_import.py /data/kova_settings.json
  ... --apply   (vehicle off)
"""
import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

FORMAT = "kova-settings"
FORMAT_VERSION = 1


class ShareFileError(ValueError):
  pass


@dataclass
class ImportPlan:
  changes: dict[str, Any] = field(default_factory=dict)  # key -> new value
  skipped: list[tuple[str, Any, str]] = field(default_factory=list)  # (key in the file, value, why)
  same: int = 0
  revision: int = 0
  current: dict[str, Any] = field(default_factory=dict)
  notes: list[str] = field(default_factory=list)


def read_share_file(path: Path) -> dict[str, Any]:
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
  except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
    raise ShareFileError(f"cannot read {path}: {error}") from error
  if (not isinstance(data, dict) or data.get("format") != FORMAT or data.get("formatVersion") != FORMAT_VERSION or
      not isinstance(data.get("values"), dict) or any(not isinstance(key, str) for key in data["values"])):
    raise ShareFileError(f"{path} is not a {FORMAT} file of format version {FORMAT_VERSION}")
  return data


def plan_import(store, data: dict[str, Any]) -> ImportPlan:
  """What the file would change in this store (nothing is written)."""
  from openpilot.kovapilot.config.kova_params import (APP_WRITE_RISKS, RENAMED_KEYS, RETIRED_KEYS, KovaParamsError,
                                                     stored_in_kova_params)

  document = store.document()
  definition = {setting["key"]: setting for setting in store.catalog()["settings"]}
  plan = ImportPlan(revision=document["revision"], current={s["key"]: s["value"] for s in document["settings"]})
  if data.get("schemaVersion") != document["schemaVersion"]:
    plan.notes.append(f"schemaVersion {data.get('schemaVersion')!r} in the file, {document['schemaVersion']} here: " +
                      "every key is checked against this comma's definition")
  values = dict(data["values"])
  for old, (new, mapping) in RENAMED_KEYS.items():
    if old in values:
      value = values.pop(old)
      if new in values:
        plan.skipped.append((old, value, f"old name of {new}, which the file also has"))
      elif type(value) is int and value in mapping:
        values[new] = mapping[value]
        plan.notes.append(f"{old} = {value} -> {new} = {mapping[value]} (renamed)")
      else:
        plan.skipped.append((old, value, f"old name of {new} without a value that moves"))
  for key, value in values.items():
    setting = definition.get(key)
    if key in RETIRED_KEYS:
      plan.skipped.append((key, value, "retired setting"))
      continue
    if setting is None:
      plan.skipped.append((key, value, "unknown setting"))
      continue
    if not stored_in_kova_params(setting):
      plan.skipped.append((key, value, "kept outside KovaParams (set it on this comma)"))
      continue
    try:
      store.check_update(key, value, is_offroad=True, is_parked=False, allowed_risks=APP_WRITE_RISKS)
    except KovaParamsError as error:
      plan.skipped.append((key, value, str(error)))
      continue
    if type(plan.current.get(key)) is type(value) and plan.current.get(key) == value:
      plan.same += 1
    else:
      plan.changes[key] = value
  return plan


def _title(setting: dict[str, Any] | None, value: Any) -> str:
  if setting is not None:
    option = (setting.get("optionTitles") or {}).get(str(value))
    if option:
      return f"{option.get('ko', value)} ({value})"
  return repr(value)


def describe(store, plan: ImportPlan) -> str:
  definition = {setting["key"]: setting for setting in store.catalog()["settings"]}
  lines = [f"would change {len(plan.changes)}, same {plan.same}, skipped {len(plan.skipped)} (revision {plan.revision})"]
  for key, value in plan.changes.items():
    setting = definition[key]
    lines.append(f"  change {setting['title']['ko']} ({key}): {_title(setting, plan.current.get(key))} -> {_title(setting, value)}")
  for key, value, why in plan.skipped:
    lines.append(f"  skip {key} = {value!r}: {why}")
  lines += [f"  note {note}" for note in plan.notes]
  return "\n".join(lines)


def apply_import(store, params: Any, plan: ImportPlan) -> dict[str, Any] | None:
  """Write the changes at once, only with the vehicle off (raises KovaParamsApplyPolicyError when onroad)."""
  from openpilot.kovapilot.config.kova_params import APP_WRITE_RISKS, KovaParamsApplyPolicyError

  # the gateway's offroad check (gateway/__main__.py is_offroad: Params IsOffroad)
  if not params.get_bool("IsOffroad"):
    raise KovaParamsApplyPolicyError("turn the vehicle off to import settings")
  if not plan.changes:
    return None
  return store.update_many(plan.changes, plan.revision, is_offroad=True, is_parked=False, allowed_risks=APP_WRITE_RISKS)


def main(argv: list[str] | None = None, params: Any = None) -> int:
  parser = argparse.ArgumentParser(description="Import a KOVA settings share file (a preview unless --apply)")
  parser.add_argument("input", type=Path, help="the share file (kova_params_export.py)")
  parser.add_argument("--apply", action="store_true", help="write the changes (vehicle off)")
  args = parser.parse_args(argv)
  from openpilot.kovapilot.config.kova_params import KovaParamsError, KovaParamsStore, ParamsKovaParamsBackend

  if params is None:
    from openpilot.common.params import Params
    params = Params()
  try:
    data = read_share_file(args.input)
  except ShareFileError as error:
    print(f"{error}; nothing written", file=sys.stderr)
    return 2
  try:
    store = KovaParamsStore(ParamsKovaParamsBackend(params))
    plan = plan_import(store, data)
  except KovaParamsError as error:
    print(f"the saved settings of this comma cannot be read, nothing written: {error}", file=sys.stderr)
    return 1
  print(describe(store, plan))
  if not args.apply:
    print("preview only: nothing written (--apply writes, vehicle off)")
    return 0
  try:
    document = apply_import(store, params, plan)
  except KovaParamsError as error:
    print(f"not written: {error}", file=sys.stderr)
    return 3
  if document is None:
    print("nothing to change: nothing written")
  else:
    print(f"written: {len(plan.changes)} settings, revision {document['revision']}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
