"""Manage an opt-in, userspace Tailscale node and its read-only Gateway."""

from __future__ import annotations

import asyncio
import hmac
import ipaddress
import json
import os
import re
import stat
from collections.abc import Callable
from contextlib import suppress
from pathlib import Path

from aiohttp import web

from openpilot.kovapilot.gateway.lan import LAN_ACCESS_KEY, TAILNET_PORT, LanAccess, connection_from_process, connection_owner
from openpilot.kovapilot.vpn_switch import NETWORK_CUT, RUNTIME_DIR, VPN_OFF


PORT = 8084
# A failed automatic install is retried after this, doubling up to the cap.
INSTALL_RETRY = 30.0
INSTALL_RETRY_MAX = 900.0
READ_TOKEN_CONTEXT = b"kovalink-tailscale-read-v1"
SERVE_TARGET = f"http://127.0.0.1:{PORT}"
LOGIN_URL = re.compile(r"https://login\.tailscale\.com/a/[A-Za-z0-9_-]{1,128}")
TAILNET_IPS = ipaddress.IPv4Network("100.64.0.0/10")
TAILNET_HOST = re.compile(r"[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?\.[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?\.ts\.net")


class Tailscale:
  # [offroad] says when connecting and disconnecting are allowed: the
  # Gateway passes "offroad, or in Park and disengaged".
  def __init__(self, directory: Path, access: LanAccess, offroad: Callable[[], bool], telemetry: Callable,
               device_info: Callable[[], dict], installer: Callable[[], None] | None = None,
               runtime_dir: Path = RUNTIME_DIR):
    self.directory = directory
    # Boot connects by itself; a VPN turned off by the owner or by the user
    # cutting the comma's network stays off until KovaLink turns it on.
    self.network_cut = runtime_dir / NETWORK_CUT
    self.vpn_off = runtime_dir / VPN_OFF
    self.auto_up = False
    # Installs the binaries into [directory] when they are missing (blocking;
    # runs in a thread). None keeps the manual installation only.
    self.installer = installer
    self.install_retry = INSTALL_RETRY
    self.next_install = 0.0
    self.access = access
    self.offroad = offroad
    self.telemetry = telemetry
    self.device_info = device_info
    self.socket = directory / "tailscaled.sock"
    self.daemon: asyncio.subprocess.Process | None = None
    self.login: asyncio.Task | None = None
    self.lock = asyncio.Lock()
    self.current: dict = {"state": "notInstalled"}
    # Self.DNSName (without its final dot) and the VPN IPv4 of the last `tailscale status --json`, for KovaLink's lab
    # access (kova_labkey_1204, lab_view); None when that status had none
    self.dns_name: str | None = None
    self.ipv4: str | None = None

  def installed(self) -> bool:
    try:
      root = self.directory.lstat()
      if not stat.S_ISDIR(root.st_mode) or root.st_uid != os.geteuid() or root.st_mode & 0o077:
        return False
      for name in ("tailscaled", "tailscale"):
        binary = (self.directory / name).lstat()
        if not stat.S_ISREG(binary.st_mode) or binary.st_uid != root.st_uid or binary.st_mode & 0o022 or not binary.st_mode & 0o100:
          return False
    except OSError:
      return False
    return True

  async def _command(self, *args: str, deadline: float = 5) -> str | None:
    try:
      proc = await asyncio.create_subprocess_exec(
        str(self.directory / "tailscale"), f"--socket={self.socket}", *args,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL,
      )
    except OSError:
      return None
    try:
      async with asyncio.timeout(deadline):
        stdout, _ = await proc.communicate()
      return stdout.decode("utf-8", errors="replace") if proc.returncode == 0 else None
    except TimeoutError:
      return None
    finally:
      if proc.returncode is None:
        with suppress(ProcessLookupError):
          proc.kill()
        await proc.wait()

  @staticmethod
  def _tailnet_ip(status: dict) -> str | None:
    for value in (status.get("Self") or {}).get("TailscaleIPs") or []:
      try:
        address = ipaddress.ip_address(value)
      except (TypeError, ValueError):
        continue
      if address.version == 4 and address in TAILNET_IPS:
        return str(address)
    return None

  async def _refresh(self) -> None:
    raw = await self._command("status", "--json")
    try:
      status = json.loads(raw) if raw is not None else {}
    except ValueError:
      status = {}
    self._keep_address(status)
    state = status.get("BackendState")
    if state == "Running":
      # The phone connects to the comma's VPN IP; no MagicDNS or HTTPS.
      host = self._tailnet_ip(status)
      self.current = {"state": "connected", "host": host, "port": TAILNET_PORT} if host else {"state": "starting"}
    elif state == "NeedsMachineAuth":
      self.current = {"state": "approvalRequired"}
    elif state in ("NeedsLogin", "Stopped"):
      url = status.get("AuthURL") or ""
      if self.login is not None and not self.login.done():
        self.current = {"state": "starting" if self.auto_up and not LOGIN_URL.fullmatch(url) else "authorizing"}
        if LOGIN_URL.fullmatch(url):
          self.current["loginUrl"] = url
      elif state == "Stopped" and not self.vpn_off.exists():
        # Logged in and off, not on purpose (boot): connect by itself.
        self.auto_up = True
        self.login = asyncio.create_task(self._authorize())
        self.current = {"state": "starting"}
      else:
        # Stopped: logged in, VPN off on purpose (`tailscale down`).
        self.current = {"state": "stopped" if state == "Stopped" else "needsLogin"}
    else:
      self.current = {"state": "starting" if self.login is None or self.login.done() else "authorizing"}

  def _keep_address(self, status) -> None:
    me = status.get("Self") if isinstance(status, dict) else None
    if not isinstance(me, dict):
      self.dns_name = self.ipv4 = None
      return
    name = me.get("DNSName")
    self.dns_name = ((name[:-1] if name.endswith(".") else name) or None) if isinstance(name, str) else None
    # the address _tailnet_ip picks (connected: the same as GET /v1/vpn host)
    self.ipv4 = self._tailnet_ip(status) if isinstance(me.get("TailscaleIPs"), list) else None

  def lab_view(self) -> dict:
    """Read only, for GET /v1/lab-access (kova_labkey_1204): the state of GET /v1/vpn, and the DNS name and VPN IPv4
    that _refresh kept from its last status (no command of its own)."""
    return {"state": self.current["state"], "dnsName": self.dns_name, "ipv4": self.ipv4}

  async def _install(self) -> None:
    """One automatic install attempt when it is due. The lock is not held:
    the download can take a while and status requests must still answer."""
    loop = asyncio.get_running_loop()
    if self.installer is None or loop.time() < self.next_install:
      return
    self.current = {"state": "installing"}
    try:
      await asyncio.to_thread(self.installer)
    except Exception:
      self.current = {"state": "installFailed"}
      self.next_install = loop.time() + self.install_retry
      self.install_retry = min(self.install_retry * 2, INSTALL_RETRY_MAX)
    else:
      self.install_retry = INSTALL_RETRY
      self.next_install = 0.0

  async def _run(self) -> None:
    while True:
      if not self.installed():
        await self._install()
      async with self.lock:
        if not self.installed():
          if self.installer is None or self.current["state"] not in ("installing", "installFailed"):
            self.current = {"state": "notInstalled"}
        else:
          try:
            if self.daemon is None or self.daemon.returncode is not None:
              self.current = {"state": "starting"}
              self.daemon = await asyncio.create_subprocess_exec(
                str(self.directory / "tailscaled"), "--tun=userspace-networking",
                f"--state={self.directory / 'tailscaled.state'}", f"--socket={self.socket}",
                stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL,
                env={**os.environ, "TS_NO_LOGS_NO_SUPPORT": "true"},
              )
            await self._network_cut_by_user()
            await self._refresh()
          except OSError:
            self.current = {"state": "daemonUnavailable"}
      await asyncio.sleep(3)

  async def _authorize(self) -> None:
    await self._command("up", "--accept-dns=false", "--accept-routes=false", "--timeout=180s", deadline=185)

  def _set_off(self, off: bool) -> None:
    with suppress(OSError):
      if off:
        self.vpn_off.write_text("1\n", encoding="ascii")
      else:
        self.vpn_off.unlink(missing_ok=True)

  async def _stop(self) -> None:
    """VPN off on purpose; stays off until KovaLink connects again."""
    await self._cancel_login()
    self._set_off(True)
    if await self._command("down") is None:
      raise web.HTTPServiceUnavailable(text="Could not turn the VPN off.")
    self.current = {"state": "stopped"}

  async def _network_cut_by_user(self) -> None:
    """The comma screen reported that the user cut the network."""
    if not self.network_cut.exists():
      return
    with suppress(OSError):
      self.network_cut.unlink()
    if self.current["state"] in ("connected", "starting", "authorizing", "approvalRequired"):
      with suppress(web.HTTPServiceUnavailable):
        await self._stop()

  def _has_owner_token(self, request: web.Request) -> bool:
    return self.access.is_owner(request.headers.getall("Authorization", []))

  def _can_read(self, request: web.Request) -> bool:
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: the VPN state (GET) reads with a KovaLink read-only token too; a change (POST)
    # stays the owner's (and is refused before this anyway: gateway/app.py LINK_WRITES)
    return self.access.can_read(request.headers.getall("Authorization", []))

  async def manage(self, request: web.Request) -> web.Response:
    allowed = self._has_owner_token(request) if request.method == "POST" else self._can_read(request)
    if not request.secure or request.app.get(LAN_ACCESS_KEY) is not self.access or not allowed:
      raise web.HTTPForbidden()
    if request.method == "POST":
      async with self.lock:
        if not self.offroad():
          raise web.HTTPConflict(text="VPN registration requires Park or offroad mode.")
        await self._apply(request.match_info["action"])
    return web.json_response(self.current, headers={"Cache-Control": "no-store"})

  async def _apply(self, action: str) -> None:
    """connect, stop or disconnect (self.lock held)."""
    if self.daemon is None or self.daemon.returncode is not None or not self.installed():
      raise web.HTTPServiceUnavailable(text="Tailscale is unavailable.")
    if action == "connect":
      self._set_off(False)
      if self.current["state"] in ("needsLogin", "starting", "stopped") and (self.login is None or self.login.done()):
        self.auto_up = False
        self.login = asyncio.create_task(self._authorize())
        self.current = {"state": "authorizing"}
    elif action == "stop":
      await self._stop()
    else:
      self._set_off(False)
      await self._cancel_login()
      if await self._command("logout") is None:
        raise web.HTTPServiceUnavailable(text="Could not disconnect Tailscale.")
      self.current = {"state": "needsLogin"}

  async def change(self, action: str) -> dict:
    """KOVA kova_kovaweb_1216: kovaweb's VPN change after its login - at any vehicle state (janpoo 12/16 09:06 '모든 변경은
    주행중에도 가능'), applied at once (a network change); the page stays on the Wi-Fi, so a VPN turned off or logged out is
    turned on or registered again from there. KOVA: 웹에서는 차 상태 상관없이 바로."""
    if action not in ("connect", "stop", "disconnect"):
      raise ValueError("unknown VPN action")
    async with self.lock:
      await self._apply(action)
    return dict(self.current)

  async def _snapshot(self, request: web.Request) -> web.Response:
    auth = request.headers.getall("Authorization", [])
    if (request.remote != "127.0.0.1" or self.current["state"] != "connected" or "Origin" in request.headers
        or len(auth) != 1):
      raise web.HTTPForbidden()
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: the device snapshot is a VPN read - a read-only token's derived token passes too
    secrets = (*self.access.owner_secrets, *getattr(self.access, "reader_secrets", ()))
    if not auth[0].isascii() or not any(hmac.compare_digest(auth[0], "Bearer " + hmac.digest(secret, READ_TOKEN_CONTEXT, "sha256").hex())
                                        for secret in secrets):
      raise web.HTTPForbidden()
    info = await asyncio.to_thread(self.device_info)
    return web.json_response({**info, "telemetry": self.telemetry()}, headers={"Cache-Control": "no-store"})

  async def _cancel_login(self) -> None:
    if self.login is not None:
      self.login.cancel()
      await asyncio.gather(self.login, return_exceptions=True)
      self.login = None

  async def lifecycle(self, app: web.Application):
    read_only = web.Application()
    read_only.router.add_get("/v1/vpn/device", self._snapshot, allow_head=False)
    runner = web.AppRunner(read_only, access_log=None, shutdown_timeout=2)
    await runner.setup()
    try:
      await web.TCPSite(runner, "127.0.0.1", PORT).start()
    except OSError:
      self.current = {"state": "gatewayUnavailable"}
      await runner.cleanup()
      yield
      return
    task = asyncio.create_task(self._run())
    try:
      yield
    finally:
      task.cancel()
      await asyncio.gather(task, return_exceptions=True)
      await self._cancel_login()
      if self.daemon is not None and self.daemon.returncode is None:
        with suppress(ProcessLookupError):
          self.daemon.terminate()
        try:
          await asyncio.wait_for(self.daemon.wait(), 3)
        except TimeoutError:
          with suppress(ProcessLookupError):
            self.daemon.kill()
          await self.daemon.wait()
      await runner.cleanup()

  def from_daemon(self, local: tuple, peer: tuple) -> bool:
    """True when the running tailscaled made this loopback connection (a
    tailnet peer forwarded to 127.0.0.1)."""
    daemon = self.daemon
    if daemon is None or daemon.returncode is not None:
      return False
    return connection_from_process(daemon.pid, local, peer)

  # KOVA kova_kovaweb_1216_webfix W2 (janpoo 12/17 01:03 'vpn 연결상태에서는 vpn ip로도 접속 되야해'): what kovaweb's VPN listener asks.
  # from_daemon above stays as it was (the plain loopback API refuses when it cannot tell); these two say yes only when sure.
  def tailscaled_only(self, local: tuple, peer: tuple) -> bool:
    """True only when the running tailscaled holds the other end of this loopback connection; no daemon, an exited one or
    an unknown answer (connection_owner None) is False."""
    daemon = self.daemon
    if daemon is None or daemon.returncode is not None:
      return False
    return connection_owner(daemon.pid, local, peer) is True

  def tailnet_address(self) -> str | None:
    """The comma's tailnet IPv4 while the VPN is connected - the host of the last `tailscale status --json` (_refresh, every
    3 s in _run, the one GET /v1/vpn shows) - else None (off, starting, logged out, no daemon)."""
    current = self.current
    if current.get("state") != "connected":
      return None
    try:
      address = ipaddress.IPv4Address(current.get("host"))
    except (TypeError, ValueError):
      return None
    return str(address) if address in TAILNET_IPS else None

  def attach(self, app: web.Application) -> None:
    app[TAILSCALE_KEY] = self
    app.cleanup_ctx.append(self.lifecycle)
    app.router.add_get("/v1/vpn", self.manage, allow_head=False)
    app.router.add_post(r"/v1/vpn/{action:connect|stop|disconnect}", self.manage)


# The VPN of this Gateway (set by attach): GET /v1/lab-access reads its lab_view; a Gateway without one shows null.
TAILSCALE_KEY = web.AppKey("tailscale", Tailscale)
