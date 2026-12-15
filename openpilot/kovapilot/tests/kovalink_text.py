"""KovaLink's texts for a KovaParams setting, ported from kovalink origin/master 76aa132 (1.0.35) to check what the gateway
document shows there (kova_settingsapply_1203). Read only: the app is not changed from here.

- link_badge: lib/src/features/settings/kova_params_panel.dart _badges (the one badge under a setting)
- link_activity: lib/src/features/road_view/feature_activity.dart settingIsRunning and the label after '선택값: … · '
"""

ACTIVITY_LABELS = {
  "off": "꺼짐", "waiting": "대기", "paused": "일시중지", "preparing": "준비 중",
  "awaitingAuthority": "제어 권한 대기", "manualRequired": "수동 재개 필요", "unsupported": "미지원",
}
NOT_CONFIRMED = "작동 확인 안 됨"
RUNNING = "작동 중"
AVAILABILITY = ("available", "pendingConsumer", "unsupported")


def _titled(rows) -> list[dict]:
  # kova_params_document.dart KovaParamDependency.tryParse: a row without a title is dropped
  return [row for row in rows or () if isinstance(row, dict) and isinstance(row.get("title"), dict) and row["title"]]


def _numeric_switch(s) -> bool:
  options = s.get("options") or []
  return s.get("type") == "enum" and s.get("control") == "switch" and len(options) == 2 and 0 in options and 1 in options


def _toggle_on(s, value) -> bool:
  return value == 1 if _numeric_switch(s) else value is True


def setting_is_running(s, fresh: bool = True) -> bool:
  rows = _titled(s.get("runtimeStates"))
  if (not fresh or not rows or s.get("availability") != "available" or s.get("applyState") not in (None, "applied") or
      any(d.get("state") != "met" for d in _titled(s.get("dependencies")))):
    return False
  shown = s["appliedValue"] if s.get("appliedValue") is not None else s.get("value")  # appliedValue ?? value
  if (s.get("type") == "boolean" or _numeric_switch(s)) and not _toggle_on(s, shown):
    return False
  return all(row.get("state") == "active" for row in rows)


def link_activity(s, fresh: bool = True) -> str:
  """The text after '선택값: <value> · '."""
  if setting_is_running(s, fresh):
    return RUNNING
  if not fresh:
    return "현재 상태 확인 불가"
  states = {row.get("state") for row in _titled(s.get("runtimeStates"))}
  if len(states) != 1:
    return NOT_CONFIRMED
  return ACTIVITY_LABELS.get(next(iter(states)), NOT_CONFIRMED)


def link_badge(s, connected: bool = True) -> str | None:
  apply_status = s.get("applyStatus")
  status = apply_status if apply_status in AVAILABILITY else s.get("availability")
  if status == "unsupported":
    return None
  if status == "pendingConsumer":
    return "아직 차에서 동작 안 함"
  state = s.get("applyState") if connected else None
  needs_condition = (connected and s.get("value") != s.get("defaultValue") and
                     any(d.get("state") != "met" for d in _titled(s.get("dependencies"))))
  applied = s.get("appliedValue")
  changed = applied is not None and s.get("value") != applied
  restart_pending = connected and state in ("pendingRestart", "awaitingStart") and (
    changed or (state == "pendingRestart" and applied is None))
  policy = s.get("applyPolicy")
  if needs_condition:
    return "저장됨 · 아래 조건이 맞아야 동작"
  if policy == "immediate" and state == "applied":
    return "바로 적용됨"
  if state == "applied":
    return "적용됨"
  if state == "applying":
    return "저장됨 · 적용 중"
  if state == "pendingRestart":
    return "저장됨 · 다음 시동부터 적용" if restart_pending else None
  if state == "pendingParked":
    return "저장됨 · P 정차 시 적용"
  if state == "awaitingLongitudinal":
    return "종방향 제어 적용 대기"
  if state == "awaitingStart":
    return "저장됨 · 다음 시동부터 적용" if restart_pending else None
  if policy == "immediate" and connected:
    return "저장값 · 적용 상태 확인 안 됨"
  if policy == "offroad" and s.get("savePolicy") != "anytime":
    return "P 정차 중 변경"
  if policy == "parked":
    return "P 정차 시 적용" if s.get("savePolicy") == "anytime" else "P 정차 중 변경"
  return None
