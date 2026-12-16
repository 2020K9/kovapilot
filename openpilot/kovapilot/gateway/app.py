"""KovaLink Gateway application for native loopback and local Wi-Fi."""

from __future__ import annotations

import asyncio
import re
from collections.abc import Callable
from contextlib import suppress
from subprocess import SubprocessError
from typing import Any, Protocol

from aiohttp import ClientError, web

from openpilot.kovapilot.config import setting_conditions
from openpilot.kovapilot.config.kova_params import (
  APP_WRITE_RISKS,
  AUTO_CRUISE_KEY,
  CRUISE_SYNC_KEY,
  CURVE_SLOWDOWN_KEY,
  NAV_TURN_SLOWDOWN_KEY,
  KovaParamsApplyPolicyError,
  KovaParamsReadOnlyError,
  KovaParamsRevisionConflict,
  KovaParamsStore,
  KovaParamsValidationError,
)
from openpilot.kovapilot.gateway import apply_states
from openpilot.kovapilot.gateway.app_link import AppLink, AppLinkCodeInvalid, AppLinkExpired, AppLinkUnavailable
from openpilot.kovapilot.gateway.auto_update import KEY as AUTO_UPDATE_SETTING_KEY, AutoUpdate
from openpilot.kovapilot.gateway.camera import camera_offer
from openpilot.kovapilot.gateway.device_restart import DeviceRestart, RestartBlocked
from openpilot.kovapilot.gateway.git_maintenance import GitApplyBlocked, GitFetchError, GitMutationDisabled, GitPlanChanged, GitRepository
from openpilot.kovapilot.gateway.lab_access import LabAccess, LabAccessBlocked, LabAccessUnavailable
from openpilot.kovapilot.gateway.lan import LAN_ACCESS_KEY, LAN_SOCKETS_KEY, LOOPBACK_GUARD_KEY, TAILNET_KEY, VIA_TAILNET
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_LONGITUDINAL_KEY, NativeLongitudinal
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing, PairingBlocked, PairingBusy, PairingCodeInvalid, PairingExpired
from openpilot.kovapilot.gateway.pairing_stop import PairingStop
from openpilot.kovapilot.gateway.runtime_states import add_runtime_states
from openpilot.kovapilot.gateway.setting_dependencies import add_judgement, evaluate_dependencies
from openpilot.kovapilot.gateway.tailscale import TAILSCALE_KEY


API_SCHEMA_VERSION = 1
MAX_REQUEST_BYTES = 64 * 1024
# KOVA kova_kovaweb_1216 [전달 ②] (janpoo 12/16 09:01 '링크의 설정은 앱자체의 로드뷰나 기타 설정만 담당하고, 읽기용 데이터만 전달받으며'):
# every route of this API is a read or a write in one table. A write is refused for every client - KovaLink of any version, over
# Wi-Fi, the VPN or loopback, with or without the owner token: device changes moved to kovaweb (gateway/kovaweb/). Reads stay
# as they were; the camera offer (POST /v1/stream) is a read negotiation that changes nothing on the device. GET /v1/git/branches
# reads the origin branches as last fetched (no fetch into the running checkout any more). An unknown method or route that is
# not GET is refused too.
# KOVA: 링크 API 쓰기 전부 거절(앱 판·토큰·Wi-Fi/VPN/루프백 상관없음), 읽기는 그대로.
LINK_READS = frozenset({
  ("GET", "/v1/health"), ("GET", "/v1/kova-params"), ("GET", "/v1/vehicle-info"), ("GET", "/v1/telemetry"),
  ("POST", "/v1/stream"), ("GET", "/v1/git/status"), ("GET", "/v1/git/log"), ("GET", "/v1/git/branches"), ("GET", "/v1/lab-access"),
  ("GET", "/v1/vpn"), ("GET", "/v1/models"), ("GET", "/v1/models/jobs/{job_id}"),
  # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1] (D10 A): KovaLink trades a code made on kovaweb for its read-only token
  # (gateway/app_link.py) - it changes nothing of the device; the token it gives reads only (LanAccess.can_read). Wi-Fi only.
  ("POST", "/v1/app-link/confirm"),
})
LINK_WRITES = frozenset({
  ("POST", "/v1/kova-params/update"), ("POST", "/v1/git/plan"), ("POST", "/v1/git/switch"),
  ("POST", "/v1/git/reset"), ("POST", "/v1/git/apply"), ("POST", "/v1/device/restart"), ("POST", "/v1/owner/pair"),
  ("POST", "/v1/owner/confirm"), ("POST", "/v1/lab-access/install"), ("POST", "/v1/lab-access/keys"),
  ("POST", "/v1/lab-access/keys/remove"), ("POST", "/v1/vpn/connect"), ("POST", "/v1/vpn/stop"), ("POST", "/v1/vpn/disconnect"),
  ("POST", "/v1/models/request"), ("POST", "/v1/models/cancel"), ("POST", "/v1/models/retry"), ("POST", "/v1/models/unschedule"),
})
LINK_READ_ONLY_MESSAGE = "KovaLink reads only; change the device on kovaweb, the comma settings web page"
LOCAL_NETWORK_WRITE_RISKS = APP_WRITE_RISKS  # one definition (kova_params.py), the settings import takes the same
KOVA_PARAMS_STORE_KEY = web.AppKey("kova_params_store", KovaParamsStore)
OFFROAD_PROVIDER_KEY = web.AppKey("offroad_provider", Callable[[], bool])
PARKED_PROVIDER_KEY = web.AppKey("parked_provider", Callable[[], bool])
APPLIED_CRUISE_PROVIDER_KEY = web.AppKey("applied_cruise_provider", Callable[[], int | None])
APPLIED_CURVE_PROVIDER_KEY = web.AppKey("applied_curve_provider", Callable[[], int | str | None])
APPLIED_NAV_TURN_PROVIDER_KEY = web.AppKey("applied_nav_turn_provider", Callable[[], int | str | None])
# The two switches of the curve slowdown item, applied the same way by plannerd.
CURVE_PROVIDER_KEYS = {CURVE_SLOWDOWN_KEY: APPLIED_CURVE_PROVIDER_KEY, NAV_TURN_SLOWDOWN_KEY: APPLIED_NAV_TURN_PROVIDER_KEY}
DEPENDENCY_CONDITIONS_KEY = web.AppKey("dependency_conditions", Callable[[], dict[str, str]])
# when a saved value takes effect (apply_states.py, kova_settingsapply_1203): this session's CarParams, read once per start
SESSION_CAR_PARAMS_KEY = web.AppKey("session_car_params", apply_states.SessionCarParams)
TELEMETRY_KEY = web.AppKey("telemetry", Callable)
SOCKETS_KEY = web.AppKey("telemetry_sockets", set)
CAMERA_KEY = web.AppKey("camera", Callable)
GIT_KEY = web.AppKey("git", GitRepository)
GIT_LOCK_KEY = web.AppKey("git_lock", asyncio.Lock)
NATIVE_LONGITUDINAL = web.AppKey("native_longitudinal", NativeLongitudinal)
RESTART_KEY = web.AppKey("restart", DeviceRestart)
PAIR_STATE_KEY = web.AppKey("pair_state", PairingStop)
OWNER_PAIRING_KEY = web.AppKey("owner_pairing", OwnerPairing)
VEHICLE_INFO_KEY = web.AppKey("vehicle_info", Callable[[], dict])
AUTO_UPDATE_KEY = web.AppKey("auto_update", AutoUpdate)
# KovaLink's lab access key (gateway/lab_access.py, kova_labkey_1204)
LAB_ACCESS_KEY = web.AppKey("lab_access", LabAccess)
# KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: the read-only token of a KovaLink (gateway/app_link.py)
APP_LINK_KEY = web.AppKey("app_link", AppLink)


class OffroadProvider(Protocol):
  def __call__(self) -> bool: ...


def _error(status: int, code: str, message: str) -> web.Response:
  return web.json_response({"error": {"code": code, "message": message}}, status=status)


def _is_owner(request: web.Request) -> bool:
  access = request.app.get(LAN_ACCESS_KEY)
  return bool(request.secure and access is not None and access.is_owner(request.headers.getall("Authorization", [])))


def _allowed_write_risks(request: web.Request) -> frozenset[str] | None:
  access = request.app.get(LAN_ACCESS_KEY)
  if request.secure and access is not None and access.token_digest is None and not _is_owner(request):
    return LOCAL_NETWORK_WRITE_RISKS
  return None


def _device_state(request: web.Request) -> dict[str, bool]:
  parked = request.app.get(PARKED_PROVIDER_KEY)
  return {"offroad": bool(request.app[OFFROAD_PROVIDER_KEY]()), "parked": bool(parked and parked())}


def _dependency_conditions(request: web.Request) -> dict[str, str]:
  provider = request.app.get(DEPENDENCY_CONDITIONS_KEY)
  return provider() if provider is not None else {}


def _session(request: web.Request, offroad: bool) -> apply_states.SessionFlags | None:
  # this start's CarParams (read once per start); read first, the dependency conditions take them from there too
  # (apply_states.SessionParams, kova_settingsapply2_1203 (바))
  session_cache = request.app.get(SESSION_CAR_PARAMS_KEY)
  return session_cache.get(offroad) if session_cache is not None else None


def _curve_application(request: web.Request, conditions: dict[str, str],
                       provider_key=APPLIED_CURVE_PROVIDER_KEY) -> int | str | None:
  longitudinal = conditions.get("openpilotLongitudinalApplied")
  if longitudinal == "unsupported":
    return "unsupported"
  if longitudinal in ("unmet", "pendingRestart"):
    return "awaitingLongitudinal"
  provider = request.app.get(provider_key)
  applied = provider() if provider is not None else None
  # Without vehicle capability data, the planner cannot distinguish a disabled
  # longitudinal preference from an unsupported vehicle or planner.
  return None if longitudinal == "unknown" and applied == "unsupported" else applied


def _with_device_state(request: web.Request, document: dict[str, Any], device_state: dict[str, bool] | None = None) -> dict[str, Any]:
  document["device"] = _device_state(request) if device_state is None else device_state
  allowed = _allowed_write_risks(request)
  applied_cruise = request.app.get(APPLIED_CRUISE_PROVIDER_KEY)
  offroad = bool(document["device"]["offroad"])
  session_cache = request.app.get(SESSION_CAR_PARAMS_KEY)
  session = _session(request, offroad)
  conditions = _dependency_conditions(request)
  # kova_settingsfix_1204: the one judgement of every setting (config/setting_conditions.py) also says which settings this
  # car cannot take (apply_states below), the same answer as the settings' visibility and /v1/vehicle-info
  judged = setting_conditions.evaluate(document["settings"], {s["key"]: s["value"] for s in document["settings"]},
                                       conditions, document.get("conditions"))
  # without a condition source (a test app) the CarParams flags decide alone, as before
  judging = request.app.get(DEPENDENCY_CONDITIONS_KEY) is not None
  for setting in document["settings"]:
    if allowed is not None and setting.get("risk") not in allowed:
      setting["access"] = "readOnly"
    provider = None
    if setting["key"] == CRUISE_SYNC_KEY and setting.get("savePolicy") == "anytime":
      provider = applied_cruise
      if provider is None:
        setting["applyState"] = "awaitingStart"
    elif setting["key"] in CURVE_PROVIDER_KEYS:
      provider_key = CURVE_PROVIDER_KEYS[setting["key"]]
      applied = _curve_application(request, conditions, provider_key)
      if applied == "unsupported":
        setting["applyStatus"] = "unsupported"
        setting["access"] = "readOnly"
      elif applied == "awaitingLongitudinal":
        setting["applyStatus"] = "available"
        setting["applyState"] = applied
      elif provider_key in request.app:
        setting["applyStatus"] = "available"
        if applied is None:
          setting["applyState"] = "awaitingStart"
        else:
          setting["appliedValue"] = applied
          setting["applyState"] = ("applied" if applied == setting["value"] else
                                   "applying" if setting["applyPolicy"] == "immediate" else "pendingParked")
    elif setting["key"] == AUTO_CRUISE_KEY:
      # one row like every setting (janpoo 12/03 22:36): this start's CarParams decide it, no automatic cruise status read;
      # on applies from the next start where the car takes a panda flag, off at once (apply_states.apply_auto_cruise)
      apply_states.apply_auto_cruise(setting, session, offroad, judged[setting["key"]]["visibility"] if judging else None)
    elif setting["key"] in apply_states.SESSION_KEYS and session_cache is not None:
      apply_states.apply_session_setting(setting, session, offroad, conditions,
                                         judged[setting["key"]]["visibility"] if judging else None)
    if provider is not None:
      applied = provider()
      if applied is None:
        setting["applyState"] = "awaitingStart"
      else:
        setting["appliedValue"] = applied
        if applied == setting["value"]:
          setting["applyState"] = "applied"
        elif setting["applyPolicy"] == "immediate":
          # card takes it within 0.1 s, after an accelerator press it may follow (kova_settingsapply_1203 B)
          setting["applyState"] = "applying"
        else:
          setting["applyState"] = "pendingParked" if setting["applyPolicy"] == "parked" else "pendingRestart"
    if "applyState" not in setting and setting["applyPolicy"] == "immediate" and setting.get("applyStatus", "available") == "available":
      # read again while running: the saved value is the applied one (no reads for the display, janpoo 2026-12-03 22:27)
      apply_states.apply_immediate_setting(setting)
  native = request.app.get(NATIVE_LONGITUDINAL)
  if native is not None:
    document["settings"].append(native.setting())
  auto_update = request.app.get(AUTO_UPDATE_KEY)
  if auto_update is not None:
    # Automatic updates (stock DisableUpdates, janpoo6427 2026-12-01): changed
    # by the same clients as a branch or commit. KOVA kova_kovaweb_1216: on kovaweb.
    document["settings"].append(auto_update.setting(False))
  evaluate_dependencies(document["settings"], conditions)
  # kova_settingsfix_1204: shown, hidden with a guide, or not supported on this car - judged here, KovaLink only draws it
  # (new fields only: every field above stays as it was for KovaLink 1.0.37)
  add_judgement(document["settings"], conditions, document.get("conditions"))
  # one row a setting for KovaLink's '작동 중 · 꺼짐 · 대기 · 미지원' from what is above (runtime_states.py, nothing read for it)
  add_runtime_states(document["settings"])
  # KOVA kova_kovaweb_1216 [전달 ②]: KovaLink reads only - every setting is read-only here (an older app draws no editor)
  for setting in document["settings"]:
    setting["access"] = "readOnly"
  return document


async def health(request: web.Request) -> web.Response:
  tailnet = request.get(VIA_TAILNET, False)
  body = {
    "status": "ok",
    "schemaVersion": API_SCHEMA_VERSION,
    "bindScope": "tailnet" if tailnet else "wifi" if request.secure else "loopback",
    "authentication": ("bearer" if tailnet else request.app[LAN_ACCESS_KEY].authentication) if request.secure
                      else "localProcessOnly",
  }
  if request.secure:
    access = request.app[LAN_ACCESS_KEY]
    body.update(owner=_is_owner(request), ownerRegistered=access.owner_secret is not None,
                # KOVA kova_kovaweb_1216: owner registration moved to kovaweb - KovaLink is never offered a code here
                ownerPairing=False)
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: this request carried a read-only token (never an owner) / the comma gives one
    # for a kovaweb code on its Wi-Fi
    reader = getattr(access, "is_reader", None)
    body["reader"] = bool(reader is not None and reader(request.headers.getall("Authorization", [])))
    app_link = request.app.get(APP_LINK_KEY)
    body["appLink"] = bool(app_link is not None and app_link.available and not tailnet)
    if body["ownerPairing"] and PAIR_STATE_KEY in request.app:
      body["ownerPairingAllowed"] = request.app[PAIR_STATE_KEY]()
  return web.json_response(body, headers={"Cache-Control": "no-store"})


async def get_kova_params(request: web.Request) -> web.Response:
  store = request.app[KOVA_PARAMS_STORE_KEY]
  try:
    document = await asyncio.to_thread(store.document)
  except KovaParamsValidationError:
    return _error(503, "kova_params_unavailable", "stored settings failed validation")
  return web.json_response(_with_device_state(request, document))


async def get_vehicle_info(request: web.Request) -> web.Response:
  # read only: recognized vehicle, supported features, running model (vehicle_info.py)
  provider = request.app.get(VEHICLE_INFO_KEY)
  if provider is None:
    return _error(503, "vehicle_info_unavailable", "vehicle info source is unavailable")
  try:
    body = provider()
  except Exception:
    return _error(503, "vehicle_info_unavailable", "vehicle info could not be read")
  return web.json_response(body, headers={"Cache-Control": "no-store"})


def _parse_update_payload(payload: Any) -> tuple[str, Any, int]:
  if not isinstance(payload, dict):
    raise KovaParamsValidationError("request body must be a JSON object")
  expected_fields = {"key", "value", "expectedRevision"}
  if payload.get("key") == NATIVE_LONGITUDINAL_KEY:
    expected_fields.add("expectedValue")
  # The automatic update switch takes expectedValue too, and is also written without it.
  optional_fields = {"expectedValue"} if payload.get("key") == AUTO_UPDATE_SETTING_KEY else set()
  if not expected_fields <= set(payload) <= expected_fields | optional_fields:
    raise KovaParamsValidationError("request fields must be key, value, and expectedRevision")
  key = payload["key"]
  if not isinstance(key, str) or not key:
    raise KovaParamsValidationError("key must be a non-empty string")
  revision = payload["expectedRevision"]
  if type(revision) is not int or revision < 0:
    raise KovaParamsValidationError("expectedRevision must be a non-negative integer")
  return key, payload["value"], revision


async def update_kova_params(request: web.Request) -> web.Response:
  try:
    payload = await request.json()
    key, value, expected_revision = _parse_update_payload(payload)
  except KovaParamsValidationError as exc:
    return _error(400, "invalid_request", str(exc))
  except (ValueError, TypeError):
    return _error(400, "invalid_json", "request body must be valid JSON")

  store = request.app[KOVA_PARAMS_STORE_KEY]
  device_state = _device_state(request)
  _session(request, device_state["offroad"])  # for the conditions and the openpilot longitudinal capability below
  if key in CURVE_PROVIDER_KEYS and _curve_application(request, _dependency_conditions(request),
                                                       CURVE_PROVIDER_KEYS[key]) == "unsupported":
    return _error(403, "update_forbidden", "curve slowdown is unsupported by the vehicle or planner")
  try:
    if key == NATIVE_LONGITUDINAL_KEY and (native := request.app.get(NATIVE_LONGITUDINAL)) is not None:
      expected_value = payload["expectedValue"]
      if any(type(v) is not int or v not in (0, 1) for v in (value, expected_value)):
        raise KovaParamsValidationError("expected integer values 0 or 1")
      document = await asyncio.to_thread(store.document)
      if document["revision"] != expected_revision:
        raise KovaParamsRevisionConflict("settings changed")
      native.save(value, expected_value)
    elif key == AUTO_UPDATE_SETTING_KEY and (auto_update := request.app.get(AUTO_UPDATE_KEY)) is not None:
      document = await asyncio.to_thread(store.document)
      if document["revision"] != expected_revision:
        raise KovaParamsRevisionConflict("settings changed")
      await asyncio.to_thread(auto_update.save, value, payload.get("expectedValue"), authorized=_git_authorized(request))
    else:
      document = await asyncio.to_thread(
        store.update,
        key,
        value,
        expected_revision,
        is_offroad=device_state["offroad"],
        is_parked=device_state["parked"],
        allowed_risks=_allowed_write_risks(request),
      )
  except KovaParamsRevisionConflict as exc:
    return _error(409, "revision_conflict", str(exc))
  except (KovaParamsApplyPolicyError, KovaParamsReadOnlyError) as exc:
    return _error(403, "update_forbidden", str(exc))
  except KovaParamsValidationError as exc:
    return _error(400, "invalid_value", str(exc))
  return web.json_response(_with_device_state(request, document, device_state))


def _tailnet_listener(request, local) -> bool:
  port = request.app.get(TAILNET_KEY)
  return port is not None and bool(local) and local[0] == "127.0.0.1" and local[1] == port


@web.middleware
async def link_read_only(request, handler):
  """KOVA kova_kovaweb_1216 [전달 ②]: LINK_WRITES (and any unknown change) are refused before anything else runs."""
  method = "GET" if request.method == "HEAD" else request.method
  key = (method, request.path)
  if key not in LINK_READS and key not in LINK_WRITES:
    resource = request.match_info.route.resource
    key = (method, resource.canonical if resource is not None else request.path)
  if key in LINK_WRITES or (key not in LINK_READS and method != "GET"):
    return _error(403, "link_read_only", LINK_READ_ONLY_MESSAGE)
  return await handler(request)


@web.middleware
async def local_client(request, handler):
  local = request.transport.get_extra_info("sockname") if request.transport else None
  if request.secure and _tailnet_listener(request, local):
    # The owner's phone over the VPN: every request needs the owner token.
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: or a KovaLink read-only token (can_read) - reads only: every write is refused
    # before this (link_read_only), and a route only an owner reads asks for the owner itself (_is_owner).
    access = request.app.get(LAN_ACCESS_KEY)
    if access is None or "Origin" in request.headers:
      return _error(403, "tailnet_client_required", "use the KovaLink app over the comma VPN")
    if not access.can_read(request.headers.getall("Authorization", [])):
      response = _error(401, "authentication_required", "the owner token is required over the VPN")
      response.headers["WWW-Authenticate"] = "Bearer"
      return response
    request[VIA_TAILNET] = True
    return await handler(request)
  if request.secure:
    access = request.app.get(LAN_ACCESS_KEY)
    if (access is None or not local or not access.accepts_peer(local[0], request.remote or "")
        or request.host not in (local[0], f"{local[0]}:{local[1]}") or "Origin" in request.headers):
      return _error(403, "wifi_client_required", "use the device Wi-Fi IPv4 address")
    auth = request.headers.getall("Authorization", [])
    if access.token_digest is not None and (len(auth) != 1 or not access.authenticates(auth[0])):
      response = _error(401, "authentication_required", "valid Gateway credentials are required")
      response.headers["WWW-Authenticate"] = "Bearer"
      return response
    if access.token_digest is None and auth and not access.can_read(auth):
      # A revoked or unknown owner credential must fail loudly (KOVA fix2 A1: a read token is a known credential too).
      response = _error(401, "authentication_required", "the owner token is not valid for this device")
      response.headers["WWW-Authenticate"] = "Bearer"
      return response
    return await handler(request)
  if request.remote not in ("127.0.0.1", "::1") or request.headers.get("Origin") is not None:
    return _error(403, "local_client_required", "only native loopback clients are supported")
  guard = request.app.get(LOOPBACK_GUARD_KEY)
  peer = request.transport.get_extra_info("peername") if request.transport else None
  if guard is not None and (not local or not peer or guard(local, peer)):
    # A tailnet peer reaches loopback ports through tailscaled.
    return _error(403, "local_client_required", "only native loopback clients are supported")
  host = request.host
  if host != "[::1]" and not host.startswith("[::1]:") and host.split(":", 1)[0].lower() not in ("localhost", "127.0.0.1"):
    return _error(403, "local_client_required", "only loopback host names are supported")
  return await handler(request)


async def telemetry_stream(request):
  source = request.app.get(TELEMETRY_KEY)
  if source is None:
    return _error(503, "telemetry_unavailable", "telemetry source is unavailable")
  sockets = request.app[SOCKETS_KEY]
  if len(sockets) >= 4:
    return _error(503, "telemetry_busy", "too many telemetry clients")
  ws = web.WebSocketResponse(heartbeat=15, max_msg_size=1024, compress=False)
  sockets.add(ws)
  lan_sockets = request.app[LAN_SOCKETS_KEY]
  if request.secure and not request.get(VIA_TAILNET, False):
    lan_sockets.add(ws)

  owner_auth = request.headers.getall("Authorization", []) if request.secure else []

  async def publish():
    try:
      while not ws.closed:
        if owner_auth and not request.app[LAN_ACCESS_KEY].can_read(owner_auth):
          break  # Do not deliver more telemetry to a revoked owner session (KOVA fix2 A1: or a revoked read token).
        frame = source()
        if frame is not None:
          await asyncio.wait_for(ws.send_json(frame), 2)
        await asyncio.sleep(0.05)
    except (TimeoutError, ConnectionError):
      pass
    finally:
      await ws.close()

  try:
    await ws.prepare(request)
    publisher = asyncio.create_task(publish())
    try:
      async for _ in ws:
        await ws.close(code=1008, message=b"read only")
    finally:
      publisher.cancel()
      with suppress(asyncio.CancelledError):
        await publisher
  finally:
    sockets.discard(ws)
    lan_sockets.discard(ws)
  return ws


async def close_sockets(app):
  await asyncio.gather(*(ws.close(code=1001) for ws in tuple(app[SOCKETS_KEY]) if ws.prepared), return_exceptions=True)


async def stream_offer(request):
  signal = request.app.get(CAMERA_KEY)
  if signal is None:
    return _error(503, "camera_unavailable", "camera source is unavailable")
  if request.content_type != "application/json":
    return _error(415, "invalid_content_type", "expected application/json")
  try:
    offer = camera_offer(await request.json())
  except (ValueError, TypeError):
    return _error(400, "invalid_offer", "expected SDP and one supported road camera")
  try:
    return web.json_response(await signal(offer))
  except (ClientError, TimeoutError, ValueError, asyncio.IncompleteReadError):
    return _error(503, "camera_unavailable", "camera signaling did not complete")


def _git_authorized(request):
  return not request.secure or _is_owner(request)


def _pairing(request) -> OwnerPairing | None:
  pairing = request.app.get(OWNER_PAIRING_KEY)
  if request.get(VIA_TAILNET, False):
    return None
  return pairing if request.secure and pairing is not None and pairing.available else None


def _observe_pairing(request, pairing):
  state = request.app.get(PAIR_STATE_KEY)
  if state is not None:
    try:
      state.refresh()
    except Exception:
      state.until = -1
      pairing.cancel()
    pairing.expire()


async def watch_pairing(app, *, pairing, state):
  async def monitor():
    previous = None
    while True:
      now = asyncio.get_running_loop().time()
      try:
        # A missed observation window cannot establish continuous standstill.
        if previous is not None and now - previous > 0.5:
          pairing.cancel()
        previous = now
        state.refresh()
        pairing.expire()
      except Exception:
        state.until = -1
        pairing.cancel()
      await asyncio.sleep(0.1)
  task = asyncio.create_task(monitor())
  try:
    yield
  finally:
    task.cancel()
    with suppress(asyncio.CancelledError):
      await task
    pairing.cancel()


async def owner_pair(request):
  pairing = _pairing(request)
  if pairing is None:
    return _error(404, "owner_pairing_unavailable", "owner pairing needs automatic Wi-Fi access")
  _observe_pairing(request, pairing)
  try:
    seconds = await asyncio.to_thread(pairing.start)
  except PairingBlocked:
    return _error(409, "owner_pairing_not_stopped", "stop in Park or Drive with the brake held and disengage assistance")
  except PairingBusy:
    return _error(429, "owner_pairing_busy", "a pairing code was just requested")
  except OSError:
    return _error(503, "owner_pairing_unavailable", "the device could not show a pairing code")
  asyncio.get_running_loop().call_later(seconds, pairing.expire)
  return web.json_response({"expiresIn": seconds}, headers={"Cache-Control": "no-store"})


async def owner_confirm(request):
  pairing = _pairing(request)
  if pairing is None:
    return _error(404, "owner_pairing_unavailable", "owner pairing needs automatic Wi-Fi access")
  try:
    body = await request.json()
  except (ValueError, TypeError):
    body = None
  if not isinstance(body, dict) or set(body) != {"code"} or not isinstance(body["code"], str) or \
     re.fullmatch(r"[0-9]{6}", body["code"]) is None:
    return _error(400, "invalid_request", "expected a six digit code")
  _observe_pairing(request, pairing)
  try:
    auth = request.headers.getall("Authorization", [])
    previous = pairing.access.match_owner(auth) if auth else None
    if auth and previous is None:
      return _error(401, "authentication_required", "the owner token is not valid for this device")
    token = await asyncio.to_thread(pairing.confirm, body["code"], previous)
  except PairingBlocked:
    return _error(409, "owner_pairing_not_stopped", "stop in Park or Drive with the brake held and disengage assistance")
  except PairingExpired:
    return _error(410, "owner_pairing_expired", "request a new code on the device")
  except PairingCodeInvalid as exc:
    response = _error(403, "owner_pairing_code_invalid", "the code does not match")
    body = {"error": {"code": "owner_pairing_code_invalid", "message": "the code does not match",
                      "remainingAttempts": exc.remaining}}
    return web.json_response(body, status=response.status)
  except (OSError, ValueError):
    return _error(503, "owner_pairing_unavailable", "the device could not save the owner")
  return web.json_response({"token": token}, headers={"Cache-Control": "no-store"})


async def app_link_confirm(request):
  """KOVA kova_kovaweb_1216_fix2 [인증 고침 A1] (D10 A): KovaLink sends the code shown on kovaweb, on the comma's Wi-Fi (not the VPN,
  not loopback), and gets its read-only token in this answer - the only place it ever goes. KOVA: 앱 코드 → 읽기 토큰(같은 Wi-Fi)."""
  link = request.app.get(APP_LINK_KEY)
  if link is None or not link.available or not request.secure or request.get(VIA_TAILNET, False):
    return _error(404, "app_link_unavailable", "connect on the comma's Wi-Fi with a code from kovaweb")
  try:
    body = await request.json()
  except (ValueError, TypeError):
    body = None
  if not isinstance(body, dict) or set(body) != {"code"} or not isinstance(body["code"], str) or \
     re.fullmatch(r"[0-9]{6}", body["code"]) is None:
    return _error(400, "invalid_request", "expected a six digit code")
  label = "".join(ch for ch in (request.headers.get("User-Agent") or "") if ch.isprintable())[:60]
  try:
    token = await asyncio.to_thread(link.confirm, body["code"], label)
  except AppLinkUnavailable:
    return _error(404, "app_link_unavailable", "connect on the comma's Wi-Fi with a code from kovaweb")
  except AppLinkExpired:
    return _error(410, "app_link_expired", "make a new code on kovaweb")
  except AppLinkCodeInvalid as exc:
    return web.json_response({"error": {"code": "app_link_code_invalid", "message": "the code does not match",
                                        "remainingAttempts": exc.remaining}}, status=403)
  except (OSError, ValueError):
    return _error(503, "app_link_unavailable", "the comma could not save the app connection")
  return web.json_response({"token": token, "access": "read"}, headers={"Cache-Control": "no-store"})


async def git_api(request):
  repo = request.app.get(GIT_KEY)
  if repo is None:
    return _error(503, "git_unavailable", "device repository is unavailable")
  action = request.match_info["action"]
  try:
    if action == "log":
      limit, cursor = int(request.query.get("limit", 20)), int(request.query.get("cursor", 0))
      if not 1 <= limit <= 100 or not 0 <= cursor <= 10_000:
        raise ValueError
      # ?branch=<origin branch>: that branch's history, to pick an older
      # commit of another branch in one change (janpoo6427 2026-11-30).
      callback, args = repo.log, (limit, cursor, request.query.get("branch"))
    elif action == "status":
      # KOVA kova_kovaweb_1216: KovaLink is never authorized for a change (mutationEnabled false, mutationBlock authorization)
      callback, args = repo.status, (False,)
    elif action == "branches":
      # KOVA kova_kovaweb_1216: read only - nothing is fetched into the running checkout
      callback, args = repo.branches, (False,)
    else:
      body = await request.json()
      if not isinstance(body, dict) or set(body) - {"operation", "branch", "commit"}:
        raise ValueError
      callback, args = repo.plan, (body.get("operation", action), body.get("branch"), body.get("commit"), _git_authorized(request))
      if action in ("switch", "reset") and args[0] != action:
        raise ValueError
    lock = request.app[GIT_LOCK_KEY]
    if lock.locked():
      return _error(503, "git_busy", "repository inspection is in progress")
    async with lock:
      result = await asyncio.to_thread(callback, *args)
    if action == "status":
      # KOVA kova_kovaweb_1216: restart moved to kovaweb
      result = {**result, "restartEnabled": False}
    return web.json_response({"branches": result} if action == "branches" else result)
  except (ValueError, TypeError):
    return _error(400, "invalid_git_request", "invalid Git parameters or target")
  except GitFetchError:
    return _error(503, "git_unavailable", "device could not fetch the latest origin branches")
  except (OSError, SubprocessError):
    return _error(503, "git_unavailable", "device repository could not be inspected")


async def git_apply(request):
  repo = request.app.get(GIT_KEY)
  # Any vehicle state (janpoo6427 2026-11-30): registered phone, updates on,
  # updater idle, no other change running.
  if repo is None or not repo.can_apply(_git_authorized(request)):
    return _error(403, "git_mutation_disabled", "maintenance requires authorized access and an idle updater")
  lock = request.app[GIT_LOCK_KEY]
  if lock.locked():
    return _error(503, "git_busy", "repository inspection is in progress")
  try:
    async with lock:
      body = await request.json()
      if (not isinstance(body, dict) or set(body) - {"operation", "branch", "commit", "planDigest"} or
          not isinstance(body.get("planDigest"), str) or not re.fullmatch(r"[0-9a-f]{64}", body["planDigest"])):
        raise ValueError
      result = await asyncio.to_thread(repo.apply, body.get("operation"), body.get("branch"), body.get("commit"), body["planDigest"])
  except GitPlanChanged:
    return _error(409, "git_plan_changed", "refresh the preview before applying")
  except GitMutationDisabled:
    return _error(403, "git_mutation_disabled", "maintenance requires authorized access and an idle updater")
  except GitApplyBlocked:
    return _error(403, "git_apply_blocked", "the updater is busy or another change is running")
  except (ValueError, TypeError):
    return _error(400, "invalid_git_request", "invalid Git parameters or target")
  except (OSError, SubprocessError):
    return _error(503, "git_unavailable", "device repository could not be inspected")
  return web.json_response(result, status=202)


async def device_restart(request):
  restart = request.app.get(RESTART_KEY)
  if restart is None:
    return _error(503, "restart_unavailable", "device restart is unavailable")
  try:
    await asyncio.to_thread(restart.restart, _git_authorized(request))
  except RestartBlocked:
    return _error(403, "restart_blocked", "restart requires authorized access")
  except OSError:
    return _error(503, "restart_unavailable", "device restart could not be requested")
  return web.json_response({"restarting": True}, status=202)


def _lab_access(request) -> LabAccess | web.Response:
  # kova_labkey_1204: the owner token on every request, over Wi-Fi and the VPN alike. Unlike Git and restart
  # (_git_authorized), no request gets through without it, the plain loopback API included.
  if not _is_owner(request):
    response = _error(401, "authentication_required", "the owner token is required")
    response.headers["WWW-Authenticate"] = "Bearer"
    return response
  lab = request.app.get(LAB_ACCESS_KEY)
  return lab if lab is not None else _error(503, "lab_access_unavailable", "lab access is unavailable")


async def lab_access_status(request):
  lab = _lab_access(request)
  if isinstance(lab, web.Response):
    return lab
  try:
    body = await lab.status(request.app.get(TAILSCALE_KEY))
  except LabAccessUnavailable as exc:
    return _error(503, "lab_access_unavailable", str(exc))
  # KOVA kova_kovaweb_1216: the key is added on kovaweb
  return web.json_response({**body, "canChange": False}, headers={"Cache-Control": "no-store"})


async def lab_access_install(request):
  # no request body is read
  lab = _lab_access(request)
  if isinstance(lab, web.Response):
    return lab
  try:
    body = await lab.install(request.app.get(TAILSCALE_KEY))
  except LabAccessBlocked:
    return _error(409, "lab_access_offroad", "turn the vehicle off or stop in Park with openpilot disengaged")
  except LabAccessUnavailable as exc:
    return _error(503, "lab_access_unavailable", str(exc))
  return web.json_response(body, headers={"Cache-Control": "no-store"})


def create_app(store: KovaParamsStore, offroad_provider: OffroadProvider, *, parked_provider: Callable[[], bool] | None = None,
               applied_cruise_provider: Callable[[], int | None] | None = None,
               applied_curve_provider: Callable[[], int | str | None] | None = None,
               applied_nav_turn_provider: Callable[[], int | str | None] | None = None,
               dependency_conditions: Callable[[], dict[str, str]] | None = None,
               telemetry=None, camera=None, git=None, lan_access=None, native_longitudinal=None,
               restart=None, owner_pairing=None, vehicle_info=None, auto_update=None, models=None,
               car_params: Callable[[], bytes | None] | None = None,
               session_car_params: apply_states.SessionCarParams | None = None,
               lab_access: LabAccess | None = None, app_link: AppLink | None = None) -> web.Application:
  app = web.Application(client_max_size=MAX_REQUEST_BYTES, middlewares=[link_read_only, local_client])
  app[KOVA_PARAMS_STORE_KEY] = store
  app[OFFROAD_PROVIDER_KEY] = offroad_provider
  if parked_provider is not None:
    app[PARKED_PROVIDER_KEY] = parked_provider
  if applied_cruise_provider is not None:
    app[APPLIED_CRUISE_PROVIDER_KEY] = applied_cruise_provider
  if applied_curve_provider is not None:
    app[APPLIED_CURVE_PROVIDER_KEY] = applied_curve_provider
  if applied_nav_turn_provider is not None:
    app[APPLIED_NAV_TURN_PROVIDER_KEY] = applied_nav_turn_provider
  if dependency_conditions is not None:
    app[DEPENDENCY_CONDITIONS_KEY] = dependency_conditions
  if session_car_params is not None:
    # the gateway's own, shared with the dependency conditions (apply_states.SessionParams, kova_settingsapply2_1203 (바))
    app[SESSION_CAR_PARAMS_KEY] = session_car_params
  elif car_params is not None:
    app[SESSION_CAR_PARAMS_KEY] = apply_states.SessionCarParams(car_params)
  app[SOCKETS_KEY] = set()
  app[LAN_SOCKETS_KEY] = set()
  if lan_access is not None:
    app[LAN_ACCESS_KEY] = lan_access
  app[GIT_LOCK_KEY] = asyncio.Lock()
  if telemetry is not None:
    app[TELEMETRY_KEY] = telemetry
  if camera is not None:
    app[CAMERA_KEY] = camera
  if git is not None:
    app[GIT_KEY] = git
  if native_longitudinal is not None:
    app[NATIVE_LONGITUDINAL] = native_longitudinal
  if restart is not None:
    app[RESTART_KEY] = restart
  if owner_pairing is not None:
    app[OWNER_PAIRING_KEY] = owner_pairing
  if vehicle_info is not None:
    app[VEHICLE_INFO_KEY] = vehicle_info
  if auto_update is not None:
    app[AUTO_UPDATE_KEY] = auto_update
  if lab_access is not None:
    app[LAB_ACCESS_KEY] = lab_access
  if app_link is not None:
    app[APP_LINK_KEY] = app_link
  app.on_shutdown.append(close_sockets)
  app.router.add_get("/v1/health", health)
  app.router.add_get("/v1/kova-params", get_kova_params)
  app.router.add_get("/v1/vehicle-info", get_vehicle_info)
  app.router.add_post("/v1/kova-params/update", update_kova_params)
  app.router.add_get("/v1/telemetry", telemetry_stream)
  app.router.add_post("/v1/stream", stream_offer)
  app.router.add_get("/v1/git/{action:status|branches|log}", git_api)
  app.router.add_post("/v1/git/{action:plan|switch|reset}", git_api)
  app.router.add_post("/v1/git/apply", git_apply)
  app.router.add_post("/v1/device/restart", device_restart)
  app.router.add_post("/v1/owner/pair", owner_pair)
  app.router.add_post("/v1/owner/confirm", owner_confirm)
  # KovaLink's lab access key (kova_labkey_1204): read, and add on the owner's request only
  app.router.add_get("/v1/lab-access", lab_access_status, allow_head=False)
  app.router.add_post("/v1/lab-access/install", lab_access_install)
  # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: a kovaweb code -> KovaLink's read-only token (404 without one)
  app.router.add_post("/v1/app-link/confirm", app_link_confirm)
  if models is not None:
    # eGPU model choice for the next ignition (kova_modelsel_impl_1202, gateway/models_api.py)
    from openpilot.kovapilot.gateway.models_api import attach as attach_models
    attach_models(app, models)
  return app
