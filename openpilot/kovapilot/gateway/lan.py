"""Opt-in TLS listener on the device's private Wi-Fi IPv4 address."""

import asyncio
import hashlib
import hmac
import ipaddress
import os
import re
import signal
import socket
import ssl
from contextlib import suppress
import stat
from collections.abc import Callable
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

from aiohttp import web


from openpilot.kovapilot.gateway import wifi
from openpilot.kovapilot.gateway.auth_generation import GENERATION_FILE, AuthGeneration
from openpilot.kovapilot.gateway.kovaweb.listener import SplitSite
from openpilot.kovapilot.gateway.owner_registry import OWNER_FILE, READER_FILE, OwnerRegistry
from openpilot.kovapilot.gateway.wifi import PRIVATE_NETWORKS, WIFI_INTERFACE

TOKEN_PATTERN = re.compile(r"[0-9a-f]{64}")


@dataclass
class LanAccess:
  token_digest: bytes | None
  address: ipaddress.IPv4Interface | None = None
  # Automatic Wi-Fi only: the phone registered with a code shown on the comma.
  owner_digest: bytes | None = None
  owner_file: Path | None = None
  # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: KovaLink read-only tokens (kovaweb '앱 연결', gateway/app_link.py) - automatic
  # Wi-Fi only; apart from the owners, so is_owner keeps its meaning and a read token passes only the read checks (can_read)
  reader_file: Path | None = None

  @property
  def authentication(self) -> str:
    return "localNetwork" if self.token_digest is None else "bearer"

  @property
  def owner_secret(self) -> bytes | None:
    """Digest of the owner's bearer token: the provisioned one, else the paired phone's."""
    return next(iter(self.owner_secrets), None)

  @cached_property
  def generation(self) -> AuthGeneration:
    """KOVA kova_kovaweb_1216_fix2 [인증 고침 A3]: the security generation of the owners, the read tokens and kovaweb's sessions
    (one file next to the owner registry; in memory without one)."""
    return AuthGeneration(self.owner_file.parent / GENERATION_FILE if self.owner_file is not None else None)

  @cached_property
  def registry(self) -> OwnerRegistry | None:
    return OwnerRegistry(self.owner_file, self.generation) if self.owner_file is not None else None

  @cached_property
  def readers(self) -> OwnerRegistry | None:
    if self.token_digest is not None or self.reader_file is None:
      return None
    return OwnerRegistry(self.reader_file, self.generation)

  @property
  def owner_secrets(self) -> tuple[bytes, ...]:
    if self.token_digest is not None:
      return (self.token_digest,)
    if self.registry is not None:
      return self.registry.digests()
    return (self.owner_digest,) if self.owner_digest is not None else ()

  def is_owner(self, authorization: list[str]) -> bool:
    return self.match_owner(authorization) is not None

  def match_owner(self, authorization: list[str]) -> bytes | None:
    if len(authorization) != 1:
      return None
    scheme, _, token = authorization[0].partition(" ")
    if scheme.lower() != "bearer" or TOKEN_PATTERN.fullmatch(token) is None:
      return None
    digest = hashlib.sha256(token.encode("ascii")).digest()
    return next((secret for secret in self.owner_secrets if hmac.compare_digest(digest, secret)), None)

  def set_owner(self, token: str, *, replace: bool = True, previous: bytes | None = None) -> None:
    """The explicit single-owner operation replaces all; PIN enrollment appends instead."""
    if self.token_digest is not None or self.owner_file is None or TOKEN_PATTERN.fullmatch(token) is None:
      raise ValueError("owner pairing needs automatic Wi-Fi access and a 64 hex token")
    OwnerRegistry(self.owner_file).register(hashlib.sha256(token.encode("ascii")).digest(), replace, previous)

  # KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: read tokens. A read token is never an owner (is_owner, match_owner and every
  # owner check stay as they were); the reads of the VPN and the revocation checks of a reading connection take can_read.
  # KOVA: 읽기 토큰은 주인이 아님 — 읽기 검사(can_read)만 받음.
  @property
  def reader_secrets(self) -> tuple[bytes, ...]:
    return self.readers.digests() if self.readers is not None else ()

  def is_reader(self, headers: list[str]) -> bool:
    digest = _bearer_digest(headers)
    return digest is not None and any(hmac.compare_digest(digest, secret) for secret in self.reader_secrets)

  def can_read(self, headers: list[str]) -> bool:
    """An owner token or a read token of this generation."""
    return self.is_owner(headers) or self.is_reader(headers)

  def add_reader(self, token: str, label: str = "", expected_generation: int | None = None) -> None:
    """KOVA kova_kovaweb_1216_fix3 [인증 고침 A6]: expected_generation - the app code's generation, compared and written in the
    registry's folder lock (GenerationChanged: a recovery came in between, nothing written)."""
    if self.readers is None or TOKEN_PATTERN.fullmatch(token) is None:
      raise ValueError("a read token needs automatic Wi-Fi access and a 64 hex token")
    self.readers.register(hashlib.sha256(token.encode("ascii")).digest(), label=label, expected_generation=expected_generation)

  def accepts_peer(self, local: str, remote: str) -> bool:
    if self.address is None or local != str(self.address.ip):
      return False
    try:
      peer = ipaddress.IPv4Address(remote)
    except ValueError:
      return False
    return peer in self.address.network and any(peer in network for network in PRIVATE_NETWORKS)

  def authenticates(self, authorization: str) -> bool:
    if self.token_digest is None:
      return False
    scheme, _, token = authorization.partition(" ")
    if scheme.lower() != "bearer" or re.fullmatch(r"[0-9a-f]{64}", token) is None:
      return False
    return hmac.compare_digest(hashlib.sha256(token.encode("ascii")).digest(), self.token_digest)


LAN_ACCESS_KEY = web.AppKey("lan_access", LanAccess)


def _bearer_digest(headers: list[str]) -> bytes | None:
  """SHA-256 of the one bearer token of these Authorization headers (the form match_owner takes), else None."""
  if len(headers) != 1:
    return None
  scheme, _, token = headers[0].partition(" ")
  if scheme.lower() != "bearer" or TOKEN_PATTERN.fullmatch(token) is None:
    return None
  return hashlib.sha256(token.encode("ascii")).digest()
LAN_SOCKETS_KEY = web.AppKey("lan_sockets", set)

# The comma's Tailscale runs in userspace: tailscaled hands a tailnet
# connection to 100.x:<port> to 127.0.0.1:<port> on the comma. The Gateway
# listens with its Wi-Fi certificate on this loopback port for the owner's
# phone over the VPN.
TAILNET_PORT = 8083
TAILNET_KEY = web.AppKey("tailnet_port", int)
LOOPBACK = "127.0.0.1"
# KOVA kova_kovaweb_1216_fix2 [인증 고침 A4]: serve_lan looks at the Wi-Fi address (and binds what is missing) every this many seconds
WATCH_SECONDS = 2
# (local, peer) of a plain loopback connection -> True when tailscaled made
# it (a tailnet peer), which the loopback API must not trust.
LOOPBACK_GUARD_KEY = web.AppKey("loopback_guard", Callable)
VIA_TAILNET = web.RequestKey("kova_via_tailnet", bool)


def _proc_address(ip: str, port: int) -> tuple[str, str]:
  """(IPv4 table, IPv6 table) spelling of ip:port in /proc/net/tcp*."""
  v4 = socket.inet_aton(ip)
  v6 = ipaddress.IPv6Address("::ffff:" + ip).packed
  six = "".join(v6[i:i + 4][::-1].hex() for i in range(0, 16, 4))
  return f"{v4[::-1].hex()}:{port:04x}".upper(), f"{six}:{port:04x}".upper()


def peer_socket_inode(local: tuple, peer: tuple) -> str | None:
  """Inode of the client end of our accepted loopback connection."""
  try:
    ours_v4, ours_v6 = _proc_address(local[0], local[1])
    theirs_v4, theirs_v6 = _proc_address(peer[0], peer[1])
  except (OSError, ValueError, IndexError, TypeError):
    return None
  for table, theirs, ours in (("/proc/net/tcp", theirs_v4, ours_v4), ("/proc/net/tcp6", theirs_v6, ours_v6)):
    try:
      lines = Path(table).read_text(encoding="ascii").splitlines()[1:]
    except OSError:
      continue
    for line in lines:
      fields = line.split()
      if len(fields) > 9 and fields[1] == theirs and fields[2] == ours and fields[9] != "0":
        return fields[9]
  return None


def connection_from_process(pid: int, local: tuple, peer: tuple) -> bool:
  """True when process [pid] holds the other end of a loopback connection.
  Unknown (the socket is not found or the process cannot be read) counts as
  True: the caller refuses the connection."""
  return connection_owner(pid, local, peer) is not False


def connection_owner(pid: int, local: tuple, peer: tuple) -> bool | None:
  """True: process [pid] holds the other end of our accepted loopback connection; False: it does not; None: unknown (the
  socket is not found or the process cannot be read). KOVA kova_kovaweb_1216_webfix W2: connection_from_process refuses on
  None, the kovaweb VPN listener takes only True (tailscaled_only)."""
  inode = peer_socket_inode(local, peer)
  if inode is None:
    return None
  target = f"socket:[{inode}]"
  fds = Path(f"/proc/{pid}/fd")
  try:
    names = os.listdir(fds)
  except OSError:
    return None
  for name in names:
    with suppress(OSError):
      if os.readlink(fds / name) == target:
        return True
  return False


def load_lan_config(directory: Path, *, require_token: bool = True) -> tuple[LanAccess, ssl.SSLContext] | None:
  if not directory.exists():
    return None
  private_files = ["server.key", "token.sha256"] if require_token else ["server.key"]
  for filename in private_files:
    private = directory / filename
    metadata = private.lstat()
    if not stat.S_ISREG(metadata.st_mode) or metadata.st_uid != os.geteuid() or metadata.st_mode & 0o077:
      raise ValueError("LAN credentials must be private files owned by the Gateway user")
  token_digest = None
  if require_token:
    digest = (directory / "token.sha256").read_text(encoding="ascii").strip()
    if re.fullmatch(r"[0-9a-f]{64}", digest) is None:
      raise ValueError("invalid LAN token digest")
    token_digest = bytes.fromhex(digest)
  context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  context.minimum_version = ssl.TLSVersion.TLSv1_2
  context.load_cert_chain(directory / "server.pem", directory / "server.key", password="")
  if require_token:
    return LanAccess(token_digest), context
  owner_file = directory / OWNER_FILE
  return LanAccess(None, owner_file=owner_file, reader_file=directory / READER_FILE), context


def wifi_address() -> ipaddress.IPv4Interface | None:
  # module globals are read at call time so tests can patch lan.WIFI_INTERFACE / lan.PRIVATE_NETWORKS
  return wifi.wifi_address(WIFI_INTERFACE, PRIVATE_NETWORKS)


def wifi_socket(address: ipaddress.IPv4Interface, port: int) -> socket.socket:
  sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, WIFI_INTERFACE.encode() + b"\0")
    except PermissionError:
      # Some AGNOS kernels reserve this option for privileged processes.
      # The listener still binds only the discovered interface address.
      pass
    sock.bind((str(address.ip), port))
    return sock
  except (OSError, AttributeError):
    sock.close()
    raise


def loopback_socket(port: int) -> socket.socket:
  """KOVA kova_kovaweb_1216_webfix W2: kovaweb's VPN listener, 127.0.0.1:<port> - where the comma's userspace tailscaled hands a
  tailnet connection to <tailnet IP>:<port>."""
  sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((LOOPBACK, port))
    return sock
  except OSError:
    sock.close()
    raise


async def stop_advertisement(task):
  if task is not None:
    task.cancel()
    await asyncio.gather(task, return_exceptions=True)


async def _start_sock_site(runner, address, port, context):
  sock = wifi_socket(address, port)
  if isinstance(runner, KovawebRunner):
    # KOVA kova_kovaweb_1216_webfix W1 (janpoo 12/17 01:05 '포트 넣어'): kovaweb on the Wi-Fi address takes TLS as before and plain
    # http on the same port with one 308 to https://<that address>:<port>/ (kovaweb/listener.py)
    access = runner.access
    candidate = SplitSite(runner, sock, context, target=lambda conn: wifi_redirect_target(access, conn))
  else:
    candidate = web.SockSite(runner, sock, ssl_context=context)
  try:
    await candidate.start()
  except BaseException:
    await candidate.stop()
    sock.close()
    raise
  return candidate


class KovawebRunner(web.AppRunner):
  """KOVA kova_kovaweb_1216_webfix W1: kovaweb's runner - a site of it on the Wi-Fi address is the one-port listener."""

  def __init__(self, app, access: LanAccess, **kwargs):
    super().__init__(app, **kwargs)
    self.access = access


def wifi_redirect_target(access: LanAccess, conn: socket.socket) -> str | None:
  """KOVA kova_kovaweb_1216_webfix W1: where plain http on kovaweb's Wi-Fi port goes - https at the address this socket is
  bound to and its port (never the request's Host, path or query), for a peer kovaweb's guard takes (the same private Wi-Fi
  network); else None (closed without an answer). KOVA: 평문 목적지 = 실제로 묶인 주소:포트 고정, 같은 Wi-Fi 상대만."""
  try:
    local, peer = conn.getsockname(), conn.getpeername()
  except OSError:
    return None
  if not access.accepts_peer(local[0], peer[0]):
    return None
  return f"https://{local[0]}:{local[1]}/"


async def _start_vpn_web_site(runner, port, context, vpn):
  """KOVA kova_kovaweb_1216_webfix W2 (janpoo 12/17 01:03 'vpn 연결상태에서는 vpn ip로도 접속 되야해'): kovaweb on 127.0.0.1:<port>
  for the connections tailscaled hands over from <tailnet IP>:<port> - vpn.admit closes every other loopback connection (TLS or
  plain) and every one while the VPN is off or its address unknown; plain http gets one 308 to https://<tailnet IP>:<port>/."""
  sock = loopback_socket(port)
  candidate = SplitSite(runner, sock, context, target=vpn.target, admit=vpn.admit)
  try:
    await candidate.start()
  except BaseException:
    await candidate.stop()
    sock.close()
    raise
  return candidate


async def serve_lan(app, port, context, on_bind_error, *, advertise=None, web_app=None, web_port=None, web_vpn=None):
  # KOVA kova_kovaweb_1216 (janpoo 12/16 09:01): web_app = kovaweb, the comma settings web page, on its own TLS port of the same
  # Wi-Fi address; it follows the address like the KovaLink listener. KOVA: kovaweb 은 같은 Wi-Fi 주소의 따로 된 포트.
  # KOVA kova_kovaweb_1216_webfix W2 (janpoo 12/17 01:03): with web_vpn (kovaweb/vpn.py) also on 127.0.0.1:<web_port> for the
  # tailnet connections tailscaled hands over - tailscaled's own connections only, nothing while the VPN is off. Without
  # web_vpn (a PC, a gateway without Tailscale) kovaweb is never on loopback. KOVA: VPN 켜졌을 때 VPN 주소:8085 로도.
  access = app[LAN_ACCESS_KEY]
  sockets = app[LAN_SOCKETS_KEY]
  runner = web.AppRunner(app, access_log=None, shutdown_timeout=3)
  web_runner = KovawebRunner(web_app, access, access_log=None, shutdown_timeout=3) if web_app is not None and web_port else None
  stop = asyncio.Event()
  loop = asyncio.get_running_loop()
  for sig in (signal.SIGINT, signal.SIGTERM):
    loop.add_signal_handler(sig, stop.set)

  site = None
  web_site = None
  vpn_site = None
  vpn_bind_failed = False
  advertisement = None
  last_error_address = None
  last_web_error_address = None
  try:
    await runner.setup()
    if web_runner is not None:
      await web_runner.setup()
    await web.TCPSite(runner, "127.0.0.1", port).start()
    if (tailnet := app.get(TAILNET_KEY)) is not None:
      try:
        await web.TCPSite(runner, "127.0.0.1", tailnet, ssl_context=context).start()
      except OSError:
        on_bind_error()
    while not stop.is_set():
      address = wifi_address()
      if address != access.address:
        access.address = None
        await stop_advertisement(advertisement)
        advertisement = None
        if site is not None:
          await site.stop()
          site = None
        if web_site is not None:
          await web_site.stop()
          web_site = None
        await asyncio.gather(*(ws.close(code=1001) for ws in tuple(sockets) if ws.prepared), return_exceptions=True)
        if address is not None:
          try:
            site = await _start_sock_site(runner, address, port, context)
            access.address = address
            last_error_address = None
            if advertise is not None:
              advertisement = asyncio.create_task(advertise())
          except (OSError, AttributeError):
            if address != last_error_address:
              on_bind_error()
              last_error_address = address
      # KOVA kova_kovaweb_1216_fix2 [인증 고침 A4] (비서실장님 코드 검토): kovaweb is bound at the KovaLink listener's address (its
      # guard needs access.address) and, when that bind failed, tried again every round at the same address - not only when the
      # address changes; its own failure is told once per address, apart from the KovaLink listener's.
      # KOVA: 웹 bind 실패면 주소가 그대로여도 다음 고리에 다시, 같은 주소 오류는 한 번만 알림.
      if web_runner is not None and site is not None and web_site is None and access.address is not None:
        try:
          web_site = await _start_sock_site(web_runner, access.address, web_port, context)
          last_web_error_address = None
        except (OSError, AttributeError):
          if access.address != last_web_error_address:
            on_bind_error()
            last_web_error_address = access.address
      # KOVA kova_kovaweb_1216_webfix W2: the VPN listener does not follow the Wi-Fi (a comma on LTE has the VPN too); a failed
      # bind (something else on 127.0.0.1:<web_port>) is tried again every round and told once until it binds.
      if web_runner is not None and web_vpn is not None and vpn_site is None:
        try:
          vpn_site = await _start_vpn_web_site(web_runner, web_port, context, web_vpn)
          vpn_bind_failed = False
        except OSError:
          if not vpn_bind_failed:
            on_bind_error()
            vpn_bind_failed = True
      try:
        await asyncio.wait_for(stop.wait(), timeout=WATCH_SECONDS)
      except TimeoutError:
        pass
  finally:
    access.address = None
    await stop_advertisement(advertisement)
    if web_runner is not None:
      await web_runner.cleanup()
    await runner.cleanup()
    for sig in (signal.SIGINT, signal.SIGTERM):
      loop.remove_signal_handler(sig)
