"""Exercise the unchanged phone protocol against fresh HTTPS Gateway instances."""
import asyncio
import hashlib
import hmac
import ipaddress
import secrets
from concurrent.futures import ThreadPoolExecutor
from contextlib import asynccontextmanager
from unittest.mock import patch

import pytest
from aiohttp import ClientSession, TCPConnector, web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lan, owner_registry
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.device_restart import DeviceRestart
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing, PairingExpired
from openpilot.kovapilot.gateway.runtime import prepare_tls_identity
from openpilot.kovapilot.gateway.tailscale import READ_TOKEN_CONTEXT, Tailscale
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend


def test_upgrade_pair_restart_revoke(tmp_path, monkeypatch, capsys):
  identity = prepare_tls_identity(tmp_path / "identity")
  record = identity / lan.OWNER_FILE
  monkeypatch.setattr(owner_registry, "DEVICE_PACKAGES", tmp_path / "python")
  a = secrets.token_hex(32)
  record.write_text(hashlib.sha256(a.encode()).hexdigest() + "\n")
  record.chmod(0o600)
  original = record.read_bytes()
  shown, reboots = [], []
  network = ipaddress.IPv4Interface("127.0.0.1/32")
  monkeypatch.setattr(lan, "PRIVATE_NETWORKS", (network.network,))

  def headers(t):
    return {"Authorization": "Bearer " + t}

  def listed():
    owner_registry.main(["list"])
    return {row.split("\t")[0] for row in capsys.readouterr().out.splitlines()}

  @asynccontextmanager
  async def gateway():
    access, context = lan.load_lan_config(identity, require_token=False)
    access.address = network
    pairing = OwnerPairing(access, lambda: True, shown.append)
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access, owner_pairing=pairing,
                     restart=DeviceRestart(lambda: True, lambda: reboots.append(True)), telemetry=lambda: {"ok": True})
    runner = web.AppRunner(app)
    await runner.setup()
    try:
      await web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context).start()
      async with ClientSession(f"https://127.0.0.1:{runner.addresses[0][1]}", connector=TCPConnector(ssl=False)) as client:
        yield client, access
    finally:
      await runner.cleanup()

  async def check():
    nonlocal a
    async with gateway() as (client, _):
      assert listed() == {"legacy"}
      assert (await client.post("/v1/device/restart", headers=headers(a))).status == 202
      assert (await client.post("/v1/owner/pair")).status == 200
      wrong = f"{(int(shown[-1]) + 1) % 1000000:06d}"
      assert (await client.post("/v1/owner/confirm", json={"code": wrong})).status == 403
      assert record.read_bytes() == original
      pin = shown[-1]
      response = await client.post("/v1/owner/confirm", json={"code": pin})
      assert response.status == 200
      b = (await response.json())["token"]
      assert a != b
      assert (await client.post("/v1/owner/confirm", json={"code": pin})).status == 410
      bid, = listed() - {"legacy"}
      owner_registry.main(["label", bid, "B phone"])
      assert (a not in record.read_text()) and (b not in record.read_text())
      assert record.stat().st_mode & 0o777 == 0o600
    async with gateway() as (client, access):
      for t in (a, b):
        assert (await client.post("/v1/device/restart", headers=headers(t))).status == 202
      assert (await client.post("/v1/device/restart")).status == 403
      service = Tailscale(tmp_path / "vpn", access, lambda: True, dict, dict)
      service.current = {"state": "connected"}
      vpn_app = web.Application()
      vpn_app.router.add_get("/snapshot", service._snapshot)
      ro = [headers(hmac.digest(hashlib.sha256(t.encode()).digest(), READ_TOKEN_CONTEXT, "sha256").hex()) for t in (a, b)]
      async with TestClient(TestServer(vpn_app)) as vpn, client.ws_connect("/v1/telemetry", headers=headers(b)) as ws:
        for auth in ro:
          assert (await vpn.get("/snapshot", headers=auth)).status == 200
        assert await ws.receive_json() == {"ok": True}
        owner_registry.main(["revoke", bid])
        assert (await client.post("/v1/device/restart", headers=headers(b))).status == 401
        assert (await client.post("/v1/device/restart", headers=headers(a))).status == 202
        assert (await vpn.get("/snapshot", headers=ro[0])).status == 200
        assert (await vpn.get("/snapshot", headers=ro[1])).status == 403
        assert (await asyncio.wait_for(ws.receive(), 2)).type == web.WSMsgType.CLOSE
    async with gateway() as (client, _):
      assert listed() == {"legacy"}
      assert (await client.post("/v1/owner/pair", headers=headers(a))).status == 200
      rotated = await client.post("/v1/owner/confirm", headers=headers(a), json={"code": shown[-1]})
      assert rotated.status == 200
      assert (await client.post("/v1/device/restart", headers=headers(a))).status == 401
      a = (await rotated.json())["token"]
      assert listed() == {"legacy"}
      assert (await client.post("/v1/device/restart", headers=headers(b))).status == 401
      assert (await client.post("/v1/device/restart", headers=headers(a))).status == 202
      owner_registry.main(["clear", "--all"])
      assert (await client.post("/v1/device/restart", headers=headers(a))).status == 401
      assert listed() == set()
    assert len(reboots) == 5

  asyncio.run(check())


def test_concurrent_confirm_and_atomic_failure(tmp_path):
  path = tmp_path / lan.OWNER_FILE
  access = lan.LanAccess(None, owner_file=path)
  pairing = OwnerPairing(access, lambda: True, lambda _: None)
  pairing.start()
  pin = pairing.code

  def confirm(_):
    try:
      return pairing.confirm(pin)
    except PairingExpired:
      return None

  with ThreadPoolExecutor(2) as pool:
    token, = filter(None, pool.map(confirm, range(2)))
  registry = owner_registry.OwnerRegistry(path)
  before = path.read_bytes()
  with patch.object(owner_registry.os, "replace", side_effect=OSError), pytest.raises(OSError):
    registry.manage("clear")
  assert path.read_bytes() == before
  assert access.is_owner(["Bearer " + token])
  newer = secrets.token_hex(32)
  access.set_owner(newer)
  assert not access.is_owner(["Bearer " + token])
  assert access.is_owner(["Bearer " + newer])


def test_live_permissions_and_explicit_recovery(tmp_path):
  path = tmp_path / lan.OWNER_FILE
  access = lan.LanAccess(None, owner_file=path)
  token = secrets.token_hex(32)
  auth = ["Bearer " + token]
  access.set_owner(token)
  assert access.is_owner(auth)
  path.chmod(0o644)
  assert not access.is_owner(auth)
  path.chmod(0o600)
  assert access.is_owner(auth)
  path.write_text("damaged")
  assert not access.is_owner(auth)
  with pytest.raises(ValueError):
    access.set_owner(token, replace=False)
  owner_registry.OwnerRegistry(path).manage("clear")
  assert not access.is_owner(auth)
  access.set_owner(token, replace=False)
  assert access.is_owner(auth)
