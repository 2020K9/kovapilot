"""kovaweb network and restart (kova_kovaweb_1216): VPN and the lab key at any vehicle state, recovery over the same Wi-Fi,
registering the VPN again, Wi-Fi read only; restart only with the page's confirmation, once.

KOVA: VPN·연구실 키 주행 중 바로 · VPN 끊겨도 같은 Wi-Fi 웹에서 다시 켬·다시 등록 · 재시작은 확인 뒤 한 번만.
"""
import asyncio
import ipaddress
from types import SimpleNamespace as NS

import pytest
from aiohttp import ClientSession, ContentTypeError, TCPConnector, web

from openpilot.kovapilot.gateway import lan
from openpilot.kovapilot.gateway.device_restart import DeviceRestart
from openpilot.kovapilot.gateway.kovaweb.app import CSRF_HEADER, create_web_app
from openpilot.kovapilot.gateway.kovaweb.device import device_part
from openpilot.kovapilot.gateway.kovaweb.network import network_part
from openpilot.kovapilot.gateway.kovaweb.sessions import COOKIE, WebSessions, csrf_token
from openpilot.kovapilot.gateway.lab_access import LabAccessBlocked
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.gateway.tailscale import Tailscale
from openpilot.kovapilot.tests.test_gateway_lab_access import make_lab
from openpilot.kovapilot.vpn_switch import VPN_OFF


def _vpn(tmp_path, access):
  service = Tailscale(tmp_path / "ts", access, lambda: False, dict, dict, runtime_dir=tmp_path)  # driving: offroad False
  service.daemon = NS(returncode=None)
  service.installed = lambda: True
  service.commands = []

  async def command(*args, deadline=5):
    service.commands.append(args[0])
    return ""
  service._command = command
  service.current = {"state": "connected", "host": "100.64.0.9", "port": lan.TAILNET_PORT}
  return service


def _run(tmp_path, monkeypatch, scenario, *, parts):
  access, context = lan.load_lan_config(prepare_tls_identity(tmp_path / "identity"), require_token=False)
  access.address = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (access.address.network,))
  sessions = WebSessions(None)
  secret = sessions.create("phone")
  built = parts(access)
  app = create_web_app(access, sessions, parts=built)

  async def go():
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
    origin = f"https://127.0.0.1:{runner.addresses[0][1]}"
    headers = {"Origin": origin, "Cookie": f"{COOKIE}={secret}", CSRF_HEADER: csrf_token(secret)}
    try:
      async with ClientSession(origin, connector=TCPConnector(ssl=False)) as client:
        async def post(path, body=None):
          async with client.post(path, json={} if body is None else body, headers=headers) as r:
            try:
              return r.status, await r.json()
            except (ContentTypeError, ValueError):
              return r.status, None

        async def get(path):
          async with client.get(path, headers=headers) as r:
            return r.status, await r.json()
        await scenario(post, get)
    finally:
      await runner.cleanup()
  asyncio.run(go())


def test_vpn_while_driving_off_again_and_registered_again_over_the_wifi(tmp_path, monkeypatch):
  holder = {}

  def parts(access):
    holder["vpn"] = _vpn(tmp_path, access)
    return [network_part(tailscale=holder["vpn"])]

  async def scenario(post, get):
    vpn = holder["vpn"]
    status, body = await get("/api/network")
    assert status == 200 and body["wifi"]["address"] == "127.0.0.1" and body["vpn"]["state"] == "connected"
    status, body = await post("/api/vpn/stop")
    assert status == 200 and body["vpn"]["state"] == "stopped" and (tmp_path / VPN_OFF).exists()
    # the VPN is off: the page still answers on the Wi-Fi and turns it on again
    status, body = await post("/api/vpn/connect")
    assert status == 200 and body["vpn"]["state"] == "authorizing" and not (tmp_path / VPN_OFF).exists()
    status, body = await post("/api/vpn/disconnect")
    assert status == 200 and body["vpn"]["state"] == "needsLogin"
    # registered again (a new login)
    status, body = await post("/api/vpn/connect")
    assert status == 200 and body["vpn"]["state"] == "authorizing"
    assert vpn.commands[:1] == ["down"] and "logout" in vpn.commands
    status, body = await post("/api/vpn/reboot")
    assert status == 404
  _run(tmp_path, monkeypatch, scenario, parts=parts)


def test_change_has_no_vehicle_condition_but_the_old_link_path_kept_its_own(tmp_path):
  access = lan.LanAccess(None, owner_file=tmp_path / "owner.sha256")
  vpn = _vpn(tmp_path, access)

  async def check():
    assert (await vpn.change("stop"))["state"] == "stopped"
    with pytest.raises(ValueError):
      await vpn.change("reboot")
  asyncio.run(check())


def test_lab_key_while_driving_from_the_page(tmp_path, monkeypatch):
  lab, _ = make_lab(tmp_path, can_change=lambda: False)  # driving: neither offroad nor parked

  async def direct():
    with pytest.raises(LabAccessBlocked):
      await lab.install()  # the old KovaLink condition stays where it was asked
  asyncio.run(direct())

  async def scenario(post, get):
    status, body = await get("/api/network")
    assert status == 200 and body["lab"]["key"]["state"] in ("missing", "outdated")
    status, body = await post("/api/lab/install")
    assert status == 200 and body["lab"]["key"]["state"] == "installed"
  _run(tmp_path, monkeypatch, scenario, parts=lambda access: [network_part(lab=lab)])


def test_restart_only_after_the_confirmation_and_once(tmp_path, monkeypatch):
  reboots = []
  restart = DeviceRestart(lambda: True, lambda: reboots.append(True))

  async def scenario(post, get):
    for body in ({}, {"confirm": False}, {"confirm": "yes"}, {"confirm": True, "x": 1}):
      status, answer = await post("/api/device/restart", body)
      assert status == 400 and answer["error"]["code"] == "confirm_required"
    assert reboots == []
    status, answer = await post("/api/device/restart", {"confirm": True})
    assert (status, answer) == (202, {"restarting": True})
    assert reboots == [True]
  _run(tmp_path, monkeypatch, scenario, parts=lambda access: [device_part(restart)])
