"""kovaweb's one port for https and plain http (kova_kovaweb_1216_webfix W1 — janpoo 12/17 01:01 글 1582789854620684330
'http로 접속하게 하거나 https 로 리다이렉트 해주면 안되?' · 01:04 '그냥 https 빼거나 http로 연결하면 리다이렉트하거나' · 01:05 글
1582790853389451576 '포트는 왜뺐어 포트 넣어').

kovaweb keeps its one TCP port (8085) and looks at the first byte of every accepted connection with MSG_PEEK (nothing is taken
from the stream):
- 0x16, a TLS handshake record: the connection goes to kovaweb's aiohttp server with TLS as a listener with ssl_context did
  (loop.connect_accepted_socket(runner.server, sock, ssl=context)) - the same app, guard and certificate, and the accepted socket
  itself, so the peer and the local address stay the real ones (web_guard's same-Wi-Fi, Host and Origin checks run as before);
- an upper-case letter, a plain HTTP request: its head (at most HEAD_BYTES, within HEAD_SECONDS of the accept) gets one answer -
  308 to target(sock), the address this socket is bound to (https://<IP>:<port>/; nothing of the request goes in: no Host, path
  or query), Cache-Control no-store, Connection close, no body - and the connection closes. No handler runs, no session is
  looked at, no cookie is set. target None (a peer or an address kovaweb would not take) closes it without an answer;
- anything else, nothing within FIRST_BYTE_SECONDS, a head too long or too slow: closed.
admit(sock) (optional, the VPN listener): False closes the connection at once, before a byte is read.
At most max_pending connections are being sorted at once; one more closes the one that has waited longest, so slow connections
never keep a TLS guest out (a browser sends its ClientHello at once and leaves the sorting in a moment).
KOVA: 같은 포트에서 첫 바이트로 가름 — TLS 면 지금 kovaweb 그대로, 평문이면 고정 목적지 308 하나만, 그 밖은 닫음.
"""
from __future__ import annotations

import asyncio
import re
import socket
from collections.abc import Awaitable, Callable
from contextlib import suppress

from aiohttp import web

TLS_HANDSHAKE = 0x16
FIRST_BYTE_SECONDS = 5.0
HEAD_SECONDS = 8.0
HEAD_BYTES = 8 * 1024
MAX_PENDING = 32
# after the answer: what the client still sends (a body) is read and dropped for a moment, so the close is not a reset that
# could cut the answer short
LINGER_SECONDS = 1.0
LINGER_BYTES = 64 * 1024
METHOD_LETTERS = frozenset(b"ABCDEFGHIJKLMNOPQRSTUVWXYZ")
REQUEST_LINE = re.compile(rb"[A-Z]{3,16} [\x21-\x7e]+ HTTP/1\.[01]")


def redirect_answer(target: str) -> bytes:
  """The whole answer to a plain HTTP request: 308 to the fixed https address, nothing else."""
  lines = ("HTTP/1.1 308 Permanent Redirect", f"Location: {target}", "Cache-Control: no-store", "Connection: close",
           "Content-Length: 0")
  return ("\r\n".join(lines) + "\r\n\r\n").encode("ascii")


def _head_end(head: bytes) -> int:
  """The length of the request head with its blank line, 0 while it has not ended."""
  ends = [at + len(mark) for mark in (b"\r\n\r\n", b"\n\n") if (at := head.find(mark)) >= 0]
  return min(ends) if ends else 0


def _ready(future: asyncio.Future) -> None:
  if not future.done():
    future.set_result(None)


async def _readable(conn: socket.socket) -> None:
  loop = asyncio.get_running_loop()
  fd = conn.fileno()
  ready = loop.create_future()
  loop.add_reader(fd, _ready, ready)
  try:
    await ready
  finally:
    loop.remove_reader(fd)


async def _first_byte(conn: socket.socket) -> int | None:
  """The first byte of the stream, left in it (MSG_PEEK); None when the peer closed."""
  while True:
    try:
      data = conn.recv(1, socket.MSG_PEEK)
    except (BlockingIOError, InterruptedError):
      await _readable(conn)
      continue
    return data[0] if data else None


class _Listening:
  """What aiohttp's runner and BaseSite.stop look at (asyncio.Server.sockets and close)."""

  def __init__(self, sock: socket.socket):
    self._sock = sock

  @property
  def sockets(self) -> list[socket.socket]:
    return [self._sock] if self._sock.fileno() >= 0 else []

  def close(self) -> None:
    self._sock.close()


class SplitSite(web.BaseSite):
  """An aiohttp site on a bound socket that takes TLS and plain HTTP on the same port (see the module text)."""

  def __init__(self, runner: web.BaseRunner, sock: socket.socket, ssl_context, *,
               target: Callable[[socket.socket], str | None], admit: Callable[[socket.socket], Awaitable[bool]] | None = None,
               first_byte_seconds: float = FIRST_BYTE_SECONDS, head_seconds: float = HEAD_SECONDS,
               max_pending: int = MAX_PENDING, backlog: int = 128):
    super().__init__(runner, ssl_context=ssl_context, backlog=backlog)
    self._sock = sock
    self._target = target
    self._admit = admit
    self._first_byte_seconds = first_byte_seconds
    self._head_seconds = head_seconds
    self._max_pending = max_pending
    self._accepting: asyncio.Task | None = None
    self._pending: dict[socket.socket, asyncio.Task] = {}
    self._handshakes: set[asyncio.Task] = set()
    self._stopped = False
    # what became of the accepted connections (tests and the record)
    self.counts = {"tls": 0, "redirected": 0, "refused": 0, "evicted": 0, "closed": 0}

  @property
  def name(self) -> str:
    host, port = self._sock.getsockname()[:2]
    return f"https+http://{host}:{port}"

  async def start(self) -> None:
    await super().start()
    self._sock.setblocking(False)
    self._sock.listen(self._backlog)
    self._server = _Listening(self._sock)
    self._accepting = asyncio.create_task(self._accept())

  async def stop(self) -> None:
    """Stop listening and close the connections still being sorted; a connection already on TLS goes on, as one of a closed
    listener with ssl_context did."""
    if self._stopped:
      return
    self._stopped = True
    accepting, self._accepting = self._accepting, None
    if accepting is not None:
      accepting.cancel()
      await asyncio.gather(accepting, return_exceptions=True)
    waiting = list(self._pending.values())
    for task in waiting:
      task.cancel()
    await asyncio.gather(*waiting, return_exceptions=True)
    if self._server is None:
      self._sock.close()
    await super().stop()

  async def _accept(self) -> None:
    loop = asyncio.get_running_loop()
    while True:
      try:
        conn, _ = await loop.sock_accept(self._sock)
      except OSError:
        # too many open files and the like: keep the port and try again in a moment
        await asyncio.sleep(0.1)
        continue
      self._take(conn)

  def _take(self, conn: socket.socket) -> None:
    while len(self._pending) >= self._max_pending:
      oldest = next(iter(self._pending))
      self._pending.pop(oldest).cancel()
      self.counts["evicted"] += 1
    task = asyncio.create_task(self._sort(conn))
    self._pending[conn] = task
    task.add_done_callback(lambda done, conn=conn: self._done(conn, done))

  def _done(self, conn: socket.socket, task: asyncio.Task) -> None:
    if self._pending.get(conn) is task:
      del self._pending[conn]
    if task.cancelled():
      conn.close()  # cancelled before it ran its own close (closing twice is nothing)

  async def _sort(self, conn: socket.socket) -> None:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + self._head_seconds
    handed = False
    try:
      if self._admit is not None and not await self._admit(conn):
        self.counts["refused"] += 1
        return
      async with asyncio.timeout(self._first_byte_seconds):
        first = await _first_byte(conn)
      if first == TLS_HANDSHAKE:
        self._pending.pop(conn, None)
        handed = True
        self._handshake(conn)
        return
      if first is not None and first in METHOD_LETTERS and await self._redirect(conn, deadline):
        self.counts["redirected"] += 1
        return
      self.counts["closed"] += 1
    except (OSError, TimeoutError):
      self.counts["closed"] += 1
    finally:
      if not handed:
        conn.close()

  def _handshake(self, conn: socket.socket) -> None:
    async def tls():
      loop = asyncio.get_running_loop()
      try:
        await loop.connect_accepted_socket(self._runner.server, conn, ssl=self._ssl_context)
      except Exception:
        conn.close()  # a failed handshake (the transport closed it already)
        return
      self.counts["tls"] += 1
    task = asyncio.create_task(tls())
    self._handshakes.add(task)
    task.add_done_callback(self._handshakes.discard)

  async def _redirect(self, conn: socket.socket, deadline: float) -> bool:
    """Read the head of a plain request and answer it with the fixed 308 (True), or give up without a byte (False)."""
    loop = asyncio.get_running_loop()
    head = b""
    async with asyncio.timeout_at(deadline):
      while not (end := _head_end(head)):
        if len(head) >= HEAD_BYTES:
          return False
        chunk = await loop.sock_recv(conn, HEAD_BYTES - len(head))
        if not chunk:
          return False
        head += chunk
    line = head[:end].split(b"\n", 1)[0].rstrip(b"\r")
    if REQUEST_LINE.fullmatch(line) is None:
      return False
    target = self._target(conn)
    if target is None:
      return False
    async with asyncio.timeout(LINGER_SECONDS):
      await loop.sock_sendall(conn, redirect_answer(target))
    with suppress(OSError):
      conn.shutdown(socket.SHUT_WR)
    with suppress(OSError, TimeoutError):
      async with asyncio.timeout(LINGER_SECONDS):
        dropped = 0
        while dropped < LINGER_BYTES and (chunk := await loop.sock_recv(conn, 4096)):
          dropped += len(chunk)
    return True
