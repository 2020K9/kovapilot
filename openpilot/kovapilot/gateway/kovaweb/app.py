"""kovaweb server (kova_kovaweb_1216): its own TLS listener on the comma's Wi-Fi IPv4 (WEB_PORT), apart from the KovaLink API.

The KovaLink API (gateway/app.py local_client) refuses any request with an Origin header, so a browser cannot use it; this
app is for the browser and has its own rules (web_guard):
- TLS on the comma's private Wi-Fi address only, a peer of the same private network (lan.LanAccess.accepts_peer), the Host
  header that address (no other name: DNS rebinding);
- a request that carries an Authorization header (a KovaLink bearer token, valid or not) is refused: the KovaLink owner token
  never changes anything here;
- every change (any method but GET/HEAD) needs Origin = this page's own origin (and Sec-Fetch-Site same-origin when sent) and
  a JSON body; after login also the session cookie (HttpOnly, SameSite=Strict, Secure, expiring) and the CSRF header
  X-Kovaweb-Csrf (derived from the cookie, read by the page through GET /api/session).
The parts (owner registration, settings, Git, network, restart) add their routes with attach(); none of them asks for a
vehicle state (janpoo 12/16 09:06 '모든 변경은 주행중에도 가능') except the code on the comma screen (D1).
KOVA kova_kovaweb_1216_webfix W1·W2 (janpoo 12/17 01:01·01:03·01:05): the same port takes plain http with one fixed redirect
(kovaweb/listener.py - it never reaches this app), and with the VPN on the page is also at <tailnet IPv4>:WEB_PORT - the
connections tailscaled hands to 127.0.0.1 (kovaweb/vpn.py): web_guard takes them only while the VPN is connected and from
tailscaled, with Host and Origin the tailnet IPv4; request[VIA_VPN] tells the parts (no VPN change over the VPN).
KOVA: 웹 = 따로 듣는 곳·세션·같은 출처·CSRF, 링크 토큰은 웹에서 안 통함 · VPN 주소로도(tailscaled 가 넘긴 연결만).
"""
from __future__ import annotations

import asyncio
import json
from collections.abc import Callable
from pathlib import Path

from aiohttp import web

from openpilot.kovapilot.gateway.kovaweb import STATIC_DIR
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, SESSION_SECONDS, WebSessions, csrf_token
from openpilot.kovapilot.gateway.kovaweb.vpn import LISTEN_HOST as VPN_LISTEN_HOST

WEB_PORT = 8085
MAX_REQUEST_BYTES = 64 * 1024
CSRF_HEADER = "X-Kovaweb-Csrf"
STATIC_FILES = {"kovaweb.css": "text/css", "kovaweb.js": "text/javascript", "kova_design_tokens.json": "application/json"}
SECURITY_HEADERS = {
  "Content-Security-Policy": "; ".join(("default-src 'none'", "script-src 'self'", "style-src 'self'", "img-src 'self' data:",
                                       "connect-src 'self'", "base-uri 'none'", "form-action 'none'", "frame-ancestors 'none'")),
  "X-Frame-Options": "DENY",
  "X-Content-Type-Options": "nosniff",
  "Referrer-Policy": "no-referrer",
  "Cross-Origin-Opener-Policy": "same-origin",
  "Cross-Origin-Resource-Policy": "same-origin",
}

ACCESS_KEY = web.AppKey("kovaweb_access", object)
SESSIONS_KEY = web.AppKey("kovaweb_sessions", WebSessions)
PARTS_KEY = web.AppKey("kovaweb_parts", list)
DEVICE_KEY = web.AppKey("kovaweb_device", Callable)
# KOVA kova_kovaweb_1216_webfix W2: the VPN path (kovaweb/vpn.py VpnPath) and, per request, whether it came that way
VPN_KEY = web.AppKey("kovaweb_vpn", object)
VIA_VPN = web.RequestKey("kovaweb_via_vpn", bool)
SESSION = web.RequestKey("kovaweb_session", object)
PUBLIC = "kovaweb_public"


def public(handler):
  """A route that works before login (the page, the session state and the comma-screen code)."""
  setattr(handler, PUBLIC, True)
  return handler


def error(status: int, code: str, message: str, **extra) -> web.Response:
  return web.json_response({"error": {"code": code, "message": message, **extra}}, status=status,
                           headers={"Cache-Control": "no-store"})


def answer(body, status: int = 200) -> web.Response:
  return web.json_response(body, status=status, headers={"Cache-Control": "no-store"})


async def read_json(request: web.Request) -> dict:
  try:
    body = await request.json()
  except (ValueError, TypeError) as exc:
    raise web.HTTPBadRequest(text=json.dumps({"error": {"code": "invalid_json", "message": "send a JSON object"}}),
                             content_type="application/json") from exc
  if not isinstance(body, dict):
    raise web.HTTPBadRequest(text=json.dumps({"error": {"code": "invalid_json", "message": "send a JSON object"}}),
                             content_type="application/json")
  return body


def session_secret(request: web.Request) -> str | None:
  return request.get(SESSION)


def _secure_headers(response: web.StreamResponse) -> None:
  for key, value in SECURITY_HEADERS.items():
    response.headers.setdefault(key, value)


@web.middleware
async def web_guard(request: web.Request, handler):
  access = request.app[ACCESS_KEY]
  local = request.transport.get_extra_info("sockname") if request.transport else None
  if not request.secure:
    return error(403, "tls_required", "open kovaweb with https")
  vpn = request.app.get(VPN_KEY)
  via_vpn = False
  if access is not None and local and access.accepts_peer(local[0], request.remote or ""):
    host = local[0]
  elif vpn is not None and local and local[0] == VPN_LISTEN_HOST:
    # KOVA kova_kovaweb_1216_webfix W2: a connection tailscaled handed over from <tailnet IPv4>:WEB_PORT - asked again here
    # (the listener asked at the accept): the VPN connected with a known address, the other end held by tailscaled.
    peer = request.transport.get_extra_info("peername") if request.transport else None
    host = vpn.address()
    if host is None or not peer or not await asyncio.to_thread(vpn.from_daemon, local, peer):
      return error(403, "vpn_required", "open kovaweb at the comma's VPN address while the VPN is on")
    via_vpn = True
  else:
    return error(403, "same_wifi_required", "open kovaweb from a phone on the comma's Wi-Fi")
  if request.host not in (host, f"{host}:{local[1]}"):
    return error(403, "host_mismatch", "use the comma's VPN IPv4 address" if via_vpn else "use the comma's Wi-Fi IPv4 address")
  request[VIA_VPN] = via_vpn
  if "Authorization" in request.headers:
    return error(403, "link_token_not_accepted", "kovaweb does not take KovaLink tokens; register this browser with the code on the comma")
  change = request.method not in ("GET", "HEAD")
  if change:
    if request.headers.get("Origin") != f"https://{request.host}":
      return error(403, "same_origin_required", "changes come from this page only")
    if request.headers.get("Sec-Fetch-Site", "same-origin") != "same-origin":
      return error(403, "same_origin_required", "changes come from this page only")
    if request.content_type != "application/json":
      return error(415, "json_required", "send a JSON object")
  sessions = request.app[SESSIONS_KEY]
  secret = request.cookies.get(COOKIE)
  ident = await asyncio.to_thread(sessions.lookup, secret) if secret else None
  request[SESSION] = secret if ident is not None else None
  route_handler = getattr(request.match_info, "handler", None)
  if not getattr(route_handler, PUBLIC, False):
    if ident is None:
      return error(401, "login_required", "register this browser with the code shown on the comma")
    if change and not sessions.check_csrf(secret, request.headers.get(CSRF_HEADER)):
      return error(403, "csrf_required", "reload the page")
  try:
    response = await handler(request)
  except web.HTTPException as exc:
    _secure_headers(exc)
    raise
  # KOVA kova_kovaweb_1216_webfix W3 (janpoo 12/17 01:03 '소유자 등록만 하면 바로 쓸수 있게'): a registered browser that is used keeps its
  # registration - the end moves to 30 days after this use (written at most once a day, sessions.use) and the cookie gets its
  # Max-Age again then; not when the answer itself set or removed the cookie (a registration, unregistering this browser).
  # KOVA: 쓸 때마다 끝을 늘림(하루 한 번 쓰기) + 그때 쿠키 max_age 다시.
  if ident is not None and COOKIE not in response.cookies and not response.prepared:
    if await asyncio.to_thread(sessions.use, secret):
      login(response, secret)
  _secure_headers(response)
  return response


@public
async def index(request: web.Request) -> web.StreamResponse:
  body = await asyncio.to_thread((STATIC_DIR / "index.html").read_bytes)
  return web.Response(body=body, content_type="text/html", charset="utf-8", headers={"Cache-Control": "no-store"})


@public
async def static_file(request: web.Request) -> web.StreamResponse:
  name = request.match_info["name"]
  if name not in STATIC_FILES:
    raise web.HTTPNotFound()
  body = await asyncio.to_thread((STATIC_DIR / name).read_bytes)
  return web.Response(body=body, content_type=STATIC_FILES[name], charset="utf-8", headers={"Cache-Control": "no-store"})


@public
async def session_state(request: web.Request) -> web.Response:
  secret = session_secret(request)
  device = request.app.get(DEVICE_KEY)
  body = {
    "loggedIn": secret is not None,
    "parts": [name for name, _ in request.app[PARTS_KEY]],
    "device": device() if device is not None else None,
    # KOVA webfix W2: the page opened at the VPN address (the VPN buttons are not offered there)
    "viaVpn": request.get(VIA_VPN, False),
  }
  if secret is not None:
    body["csrf"] = csrf_token(secret)
  for _, describe in request.app[PARTS_KEY]:
    if describe is not None:
      body.update(describe(request))
  return answer(body)


async def logout(request: web.Request) -> web.Response:
  secret = session_secret(request)
  await asyncio.to_thread(request.app[SESSIONS_KEY].revoke, secret)
  response = answer({"loggedIn": False})
  response.del_cookie(COOKIE, path="/")
  return response


def login(response: web.Response, secret: str) -> web.Response:
  response.set_cookie(COOKIE, secret, max_age=SESSION_SECONDS, path="/", secure=True, httponly=True, samesite="Strict")
  return response


def create_web_app(access, sessions: WebSessions, *, device: Callable[[], dict] | None = None,
                   parts: list[Callable[[web.Application], tuple[str, Callable | None]]] = (), vpn=None) -> web.Application:
  """access: the gateway's LanAccess (its Wi-Fi address and the same-network rule); parts: attach(app) -> (name, describe);
  vpn: the VPN path (kovaweb/vpn.py VpnPath) when the comma has Tailscale, else None (Wi-Fi only)."""
  app = web.Application(client_max_size=MAX_REQUEST_BYTES, middlewares=[web_guard])
  app[ACCESS_KEY] = access
  app[SESSIONS_KEY] = sessions
  if device is not None:
    app[DEVICE_KEY] = device
  if vpn is not None:
    app[VPN_KEY] = vpn
  app.router.add_get("/", index)
  app.router.add_get("/static/{name}", static_file)
  app.router.add_get("/api/session", session_state)
  app.router.add_post("/api/logout", logout)
  app[PARTS_KEY] = [attach(app) for attach in parts]
  return app


def session_file(identity: Path | None) -> Path | None:
  from openpilot.kovapilot.gateway.kovaweb.sessions import SESSIONS_FILE
  return identity / SESSIONS_FILE if identity is not None else None
