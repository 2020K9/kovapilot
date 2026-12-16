"""kovaweb network: Wi-Fi (read), VPN (Tailscale) and the lab access key (kova_kovaweb_1216, janpoo 12/16 09:06 '모든 변경은
주행중에도 가능 … 소유자 등록과 vpn의 경우는 필요한 경우 다시 등록하게 되어도 괜찮아').

The page is on the comma's Wi-Fi (kovaweb listens there only), so a VPN turned off, logged out or broken is turned on or
registered again from the same page (no VPN needed for that). VPN and key changes are network changes and apply at once, at
any vehicle state (D4 in RESULT: the KovaLink path asked Park or offroad). Wi-Fi is changed on the comma screen (no write here).
KOVA: VPN·연구실 키 = 주행 중에도 바로(네트워크), 끊겨도 같은 Wi-Fi 에서 다시 켜기·다시 등록, Wi-Fi 는 읽기만.
KOVA kova_kovaweb_1216_webfix W2 (janpoo 12/17 01:03 'vpn 연결상태에서는 vpn ip로도 접속'): the page can also be open at the comma's VPN
address (kovaweb/vpn.py). There the VPN is not changed (connect/stop/disconnect 403 vpn_change_needs_wifi - turning it off or
logging it out from a page that runs over it cuts that page; it is changed from the comma's Wi-Fi); everything else follows the
Wi-Fi rules. KOVA: VPN 길에서 VPN 바꾸기 403(그 화면이 끊김) · 그 밖은 Wi-Fi 와 같음.
"""
from __future__ import annotations

from aiohttp import web

from openpilot.kovapilot.gateway.kovaweb.app import ACCESS_KEY, VIA_VPN, answer, error, read_json
from openpilot.kovapilot.gateway.lab_access import LabAccessUnavailable

VPN_ACTIONS = ("connect", "stop", "disconnect")


def network_part(*, tailscale=None, lab=None):

  async def document(request: web.Request) -> dict:
    access = request.app[ACCESS_KEY]
    address = getattr(access, "address", None)
    body = {"wifi": {"address": str(address.ip) if address is not None else None},
            "vpn": dict(tailscale.current) if tailscale is not None else None, "lab": None,
            "viaVpn": request.get(VIA_VPN, False)}
    if lab is not None:
      try:
        body["lab"] = await lab.status(tailscale)
      except LabAccessUnavailable as exc:
        body["lab"] = {"error": str(exc)}
    return body

  async def get_network(request: web.Request) -> web.Response:
    return answer(await document(request))

  async def vpn(request: web.Request) -> web.Response:
    await read_json(request)
    action = request.match_info["action"]
    if request.get(VIA_VPN, False):
      return error(403, "vpn_change_needs_wifi", "this page runs over the VPN: change the VPN from the comma's Wi-Fi")
    if tailscale is None:
      return error(503, "vpn_unavailable", "the comma has no VPN here")
    try:
      await tailscale.change(action)
    except web.HTTPException as exc:
      return error(503, "vpn_unavailable", exc.text or "the VPN could not change")
    return answer(await document(request))

  async def lab_install(request: web.Request) -> web.Response:
    await read_json(request)
    if lab is None:
      return error(503, "lab_access_unavailable", "lab access is unavailable")
    try:
      await lab.install(tailscale, any_state=True)
    except LabAccessUnavailable as exc:
      return error(503, "lab_access_unavailable", str(exc))
    return answer(await document(request))

  def attach(app: web.Application):
    app.router.add_get("/api/network", get_network)
    app.router.add_post(r"/api/vpn/{action:connect|stop|disconnect}", vpn)
    app.router.add_post("/api/lab/install", lab_install)
    return "network", None
  return attach
