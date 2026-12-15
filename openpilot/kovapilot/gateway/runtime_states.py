"""One runtimeStates row for each KovaParams setting, for KovaLink (kova_settingsapply_1203 D, janpoo 2026-12-03 22:11 and
22:27: "the text is to tell supported from unsupported on this car; when supported, showing whether it is on and the
chosen value is enough; do not spend CPU reading states every time"; 22:36 the automatic cruise the same way).

KovaLink (kovalink 76aa132 feature_activity.dart) shows '선택값: <saved value> · <text>'. The text is '작동 중' only when every
row is 'active', the setting's availability is available, its applyState is none or applied, all its dependencies are
met and it is on (settingIsRunning); with no row, or rows of different states, '작동 확인 안 됨'; otherwise the one state:
off 꺼짐, waiting 대기, unsupported 미지원 (and paused, preparing, awaitingAuthority, manualRequired, not sent here).
'active' has no text of its own there, so it is sent exactly when settingIsRunning holds.

The row uses only what the document already has (saved value, appliedValue, applyState, dependencies, availability;
the session CarParams went into applyState in apply_states.py): nothing is read for it.
- unsupported: not available on this car (availability or the gateway's applyStatus), or a dependency unsupported
- off: the saved value turns it off (a change for the next start keeps its '다음 시동부터' badge)
- waiting: for the next start (pendingRestart), awaitingStart, pendingParked, applying, awaitingLongitudinal, or a
  dependency neither met nor unsupported
- active: otherwise (supported, on, applied, every dependency met)

kova_settingsfix_1204 (janpoo 12/04 11:15): the row title and the off value are the definition's (kova_params.json
statusTitle and offValue; 'none' = never off), so a new setting needs no list here (the TITLES and OFF_VALUES tables are
gone; kovapilot/tests/test_settings_structure.py checks every setting).
"""
from __future__ import annotations

from typing import Any

from openpilot.kovapilot.config.kova_params import OFF_NONE

WAITING_APPLY_STATES = ("pendingRestart", "awaitingStart", "pendingParked", "applying", "awaitingLongitudinal")


def _numeric_switch(setting: dict[str, Any]) -> bool:
  # kova_params_document.dart numericSwitch
  options = setting.get("options") or []
  return setting.get("type") == "enum" and setting.get("control") == "switch" and len(options) == 2 and 0 in options and 1 in options


def is_on(setting: dict[str, Any], value: Any) -> bool:
  if "offValue" in setting:
    return setting["offValue"] == OFF_NONE or value != setting["offValue"]
  # a definition without the field (a test catalog): a boolean or a switch is off at false / 0, anything else always on
  if setting.get("type") == "boolean":
    return value is True
  if _numeric_switch(setting):
    return value == 1
  return True


def row_state(setting: dict[str, Any]) -> str:
  dependencies = [d for d in setting.get("dependencies", ()) if isinstance(d, dict) and d.get("title")]
  if (setting.get("availability") != "available" or setting.get("applyStatus") == "unsupported" or
      any(d.get("state") == "unsupported" for d in dependencies)):
    return "unsupported"
  if not is_on(setting, setting.get("value")):
    return "off"  # the chosen value (a change for the next start keeps its badge)
  if setting.get("applyState") in WAITING_APPLY_STATES or any(d.get("state") != "met" for d in dependencies):
    return "waiting"
  applied = setting["appliedValue"] if setting.get("appliedValue") is not None else setting.get("value")
  if not is_on(setting, applied):
    return "waiting"  # KovaLink settingIsRunning looks at appliedValue ?? value
  return "active"


def add_runtime_states(settings: list[dict[str, Any]]) -> None:
  """After the dependency states are in (evaluate_dependencies): one titled row for every setting."""
  for setting in settings:
    if setting.get("applyStatus") == "available" and setting.get("availability") == "pendingConsumer":
      # the planner confirmed it uses the setting (app.py curve slowdown): the catalog's 'not on the car yet' is past
      setting["availability"] = "available"
    ko, en = (setting.get("statusTitle") or {}).get("ko"), (setting.get("statusTitle") or {}).get("en")
    title = {"ko": ko, "en": en} if ko else dict(setting.get("title") or {"ko": setting["key"], "en": setting["key"]})
    setting["runtimeStates"] = [{"title": title, "state": row_state(setting)}]
