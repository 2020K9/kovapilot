"""kovaweb device settings (kova_kovaweb_1216, janpoo 12/16 09:06 '모든 변경은 주행중에도 가능하되, 설정의 특정에 따라 재부팅 후 적용
즉시적용만 구분하면되' · 09:16 plan 4).

Every setting can be saved at any vehicle state (no Park or offroad check here) and saving never restarts or reboots anything.
kova_params.json says when it takes effect (applyTiming): immediate = saved as the value, its readers take it while running;
reboot = saved as the reserved value (KovaParams "pending": the same file and revision) and put in place once, all together, at
the next boot (KovaParamsStore.initialize_storage). What could not be saved while driving before (openpilot longitudinal, saved
only in Park) is reserved only - never applied at once. A reboot setting's immediateValues (its off value where the readers stop
at once: automatic cruise, automatic turn signal) are saved as the value. Every answer has the current value (in effect), the
reserved value (or null) and the revision; a save or cancel with an older revision is refused (409).
KOVA: 즉시/재부팅 후 · 지금값·예약값·취소·revision · 주행 중 저장 됨 · 저장이 재시작을 안 부름.
"""
from __future__ import annotations

import asyncio

from aiohttp import web

from openpilot.kovapilot.config.kova_params import (KovaParamsApplyPolicyError, KovaParamsReadOnlyError, KovaParamsRevisionConflict,
                                                   KovaParamsValidationError, KovaParamsWriteFailed, stored_in_kova_params)
from openpilot.kovapilot.gateway.auto_update import KEY as AUTO_UPDATE_KEY
from openpilot.kovapilot.gateway.kovaweb.app import answer, error, read_json
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, PARAM as NATIVE_PARAM

FIELDS = ("key", "groupId", "bundleId", "order", "type", "control", "title", "description", "options", "optionTitles", "minimum",
          "maximum", "step", "unit", "access", "risk", "availability", "applyPolicy", "dependencies")


class WebSettings:
  def __init__(self, store, *, native=None, auto_update=None):
    self.store = store
    self.native = native
    self.auto_update = auto_update

  def document(self) -> dict:
    catalog = self.store.catalog()
    state = self.store.web_state()
    items = []
    for setting in catalog["settings"]:
      key = setting["key"]
      item = {field: setting[field] for field in FIELDS if field in setting}
      item["applyTiming"] = setting.get("applyTiming", "reboot")
      item["immediateValues"] = list(setting.get("immediateValues", ()))
      if key == NATIVE_KEY:
        if self.native is None:
          continue
        supported, applied = self.native.capability()
        item["current"] = int(self.native.params.get_bool(NATIVE_PARAM))
        item["access"] = "readWrite" if supported else "readOnly"
        item["availability"] = "unsupported" if supported is False else "available"
        if supported:
          item["appliedValue"] = int(applied)  # what card runs this start (the saved value applies at the next boot)
      elif key == AUTO_UPDATE_KEY:
        if self.auto_update is None:
          continue
        item["current"] = int(self.auto_update.enabled())
      elif stored_in_kova_params(setting):
        item["current"] = state["values"][key]
      else:
        continue
      item["reserved"] = state["pending"].get(key)
      items.append(item)
    # KOVA kova_kovaweb_1216_fix1 (고침 4): a boot apply of reserved values that did not finish (None: none; 'mixed': a stock key
    # holds its new value beside the old KovaParams until the next boot)
    return {"revision": state["revision"], "groups": catalog["groups"], "settings": items,
            "reservedApply": self.store.apply_problem()}

  def _setting(self, key):
    for setting in self.store.catalog()["settings"]:
      if setting["key"] == key:
        return setting
    raise KovaParamsValidationError(f"unknown setting: {key}")

  def save(self, key, value, expected_revision) -> str:
    """'immediate' or 'reboot': how the value was saved."""
    setting = self._setting(key)
    if key == NATIVE_KEY:
      if self.native is None or not self.native.capability()[0]:
        raise KovaParamsReadOnlyError("openpilot longitudinal control is unsupported here")
      self.store.reserve(key, value, expected_revision, current=int(self.native.params.get_bool(NATIVE_PARAM)))
      return "reboot"
    if key == AUTO_UPDATE_KEY:
      if self.auto_update is None:
        raise KovaParamsReadOnlyError("automatic updates are unavailable here")
      if type(value) is not int or value not in (0, 1):
        raise KovaParamsValidationError("expected integer values 0 or 1")
      # KOVA kova_kovaweb_1216_fix1 (고침 3): the revision check, DisableUpdates and the next revision as one step under the
      # store lock (a request with an older revision changes nothing); the downloaded update is dropped only after the revision
      # is written (when it fails, DisableUpdates goes back and nothing is dropped)
      auto_update, before = self.auto_update, []

      def apply():
        before.append(int(auto_update.enabled()))
        auto_update.save(value, None, authorized=True, drop_staged=False)

      def undo():
        if before and int(auto_update.enabled()) != before[0]:
          auto_update.save(before[0], None, authorized=True, drop_staged=False)

      def after():
        # KOVA kova_kovaweb_1216_fix3 ([검토 고침 S4]): what cannot be put back goes only once both read back again - updates off
        # (DisableUpdates) and the next revision
        if not auto_update.enabled() and self.store.web_state()["revision"] == expected_revision + 1:
          auto_update.drop_staged()
      self.store.save_elsewhere(expected_revision, apply, undo, after if value == 0 else None)
      return "immediate"
    if setting.get("applyTiming", "reboot") == "immediate" or value in setting.get("immediateValues", ()):
      self.store.save_now(key, value, expected_revision)
      return "immediate"
    self.store.reserve(key, value, expected_revision)
    return "reboot"

  def cancel(self, key, expected_revision) -> None:
    self.store.cancel_reserved(key, expected_revision)


def _request(body, *fields):
  if set(body) != set(fields) or not isinstance(body.get("key"), str) or type(body.get("expectedRevision")) is not int:
    raise KovaParamsValidationError("expected " + ", ".join(fields))
  return body


def settings_part(store, *, native=None, auto_update=None):
  settings = WebSettings(store, native=native, auto_update=auto_update)

  async def run(call):
    try:
      return await asyncio.to_thread(call)
    except KovaParamsRevisionConflict as exc:
      return error(409, "revision_conflict", str(exc))
    except (KovaParamsReadOnlyError, KovaParamsApplyPolicyError) as exc:
      return error(403, "update_forbidden", str(exc))
    except KovaParamsValidationError as exc:
      return error(400, "invalid_value", str(exc))
    except KovaParamsWriteFailed as exc:
      # KOVA kova_kovaweb_1216_fix3 ([검토 고침 S4]): a save that does not read back - not saved (the page reads again)
      return error(503, "save_failed", str(exc), reason=exc.reason)
    except OSError as exc:
      # KOVA kova_kovaweb_1216_fix3: the comma storage raised (a write that did not land reads back as before)
      return error(503, "storage_failed", str(exc))

  async def get_settings(request: web.Request) -> web.Response:
    result = await run(settings.document)
    return result if isinstance(result, web.Response) else answer(result)

  async def save(request: web.Request) -> web.Response:
    body = await read_json(request)

    def call():
      _request(body, "key", "value", "expectedRevision")
      applied = settings.save(body["key"], body["value"], body["expectedRevision"])
      return {"applied": applied, "document": settings.document()}
    result = await run(call)
    return result if isinstance(result, web.Response) else answer(result)

  async def cancel(request: web.Request) -> web.Response:
    body = await read_json(request)

    def call():
      _request(body, "key", "expectedRevision")
      settings.cancel(body["key"], body["expectedRevision"])
      return {"document": settings.document()}
    result = await run(call)
    return result if isinstance(result, web.Response) else answer(result)

  def attach(app: web.Application):
    app.router.add_get("/api/settings", get_settings)
    app.router.add_post("/api/settings/save", save)
    app.router.add_post("/api/settings/cancel", cancel)
    return "settings", None
  return attach
