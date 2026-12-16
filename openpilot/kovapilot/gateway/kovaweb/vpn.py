"""kovaweb over the comma VPN (kova_kovaweb_1216_webfix W2 — janpoo 12/17 01:03 글 1582790285287620894 'vpn 연결상태에서는 vpn
ip로도 접속 되야해').

The comma's Tailscale runs in userspace (gateway/tailscale.py, --tun=userspace-networking): it has no interface address, and a
tailnet connection to <tailnet IP>:8085 is handed by tailscaled to 127.0.0.1:8085 on the comma (as the KovaLink VPN port 8083,
gateway/lan.py). So kovaweb listens there too, with the same one-port sorting (kovaweb/listener.py) and the same certificate, and
takes only what tailscaled made:
- admit: a connection whose other end is not held by the running tailscaled (another process on the comma), or any connection
  while the VPN is not connected or its tailnet IPv4 is unknown, is closed at once - TLS or plain, before a byte is read;
- target: plain http gets one 308 to https://<the comma's tailnet IPv4 now>:<port>/;
- kovaweb/app.py web_guard asks again on every request (address() and from_daemon) and takes Host and Origin only as that
  tailnet IPv4 (with or without :<port>), never a DNS name.
The VPN is not an owner credential: the browser needs its own kovaweb session like on the Wi-Fi (a browser keeps the Wi-Fi
address and the VPN address apart, so the first visit at the VPN address registers with the comma-screen code once more).
KOVA: VPN 길 = tailscaled 가 넘긴 연결만 · VPN 꺼짐/IP 모름 = 모두 닫음 · Host·Origin = 지금 tailnet IPv4 만 · VPN 은 소유자 자격 아님.
"""
from __future__ import annotations

import asyncio
import socket

LISTEN_HOST = "127.0.0.1"


class VpnPath:
  """tailscale: the gateway's Tailscale (tailnet_address() and tailscaled_only(local, peer))."""

  def __init__(self, tailscale):
    self.tailscale = tailscale

  def address(self) -> str | None:
    """The comma's tailnet IPv4 while the VPN is connected, else None."""
    return self.tailscale.tailnet_address()

  def from_daemon(self, local: tuple, peer: tuple) -> bool:
    """True only when the running tailscaled holds the other end of this loopback connection."""
    return self.tailscale.tailscaled_only(tuple(local[:2]), tuple(peer[:2]))

  async def admit(self, conn: socket.socket) -> bool:
    if self.address() is None:
      return False
    try:
      local, peer = conn.getsockname(), conn.getpeername()
    except OSError:
      return False
    return await asyncio.to_thread(self.from_daemon, local, peer)

  def target(self, conn: socket.socket) -> str | None:
    address = self.address()
    if address is None:
      return None
    try:
      port = conn.getsockname()[1]
    except OSError:
      return None
    return f"https://{address}:{port}/"
