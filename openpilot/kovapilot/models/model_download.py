"""Download one eGPU driving model: resume a .part file, check size and sha256, at low priority (PLAN 6장 3).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41, 정할 것 5A): the service downloads only offroad and stops
(keeps the .part) as soon as should_stop() names a reason; the next run resumes with a Range request. A size or
sha256 mismatch removes what was received (not retryable: a new request starts again). Only https, only the host of
the list (redirects to https are followed). The address is never put in a state, a log line or an answer.
KOVA: 모델 받기. .part 이어 받기, 크기·sha256 검사, 낮은 우선순위. 크기·sha256 틀리면 지움(새 요청으로만 다시).
"""
from __future__ import annotations

import ctypes
import errno
import hashlib
import http.client
import os
import platform
import re
import socket
import ssl
import threading
import urllib.error
import urllib.request
from collections.abc import Callable
from pathlib import Path

from openpilot.kovapilot.models import model_library as library

RETRYABLE = {"network": True, "dns": True, "server": True, "clock": True, "certificate": False, "http_status": False,
             "size_mismatch": False, "sha256_mismatch": False, "insufficient_space": False, "storage_io": False,
             "interrupted": True}
MESSAGES = {"network": "망 연결이 끊겼습니다", "dns": "주소를 찾지 못했습니다", "server": "내려받는 곳이 응답하지 않습니다",
            "clock": "기기 시각이 맞지 않아 인증서를 확인하지 못했습니다", "certificate": "인증서가 맞지 않습니다",
            "http_status": "내려받는 곳이 거절했습니다", "size_mismatch": "받은 크기가 목록과 다릅니다",
            "sha256_mismatch": "받은 파일 확인값이 목록과 다릅니다", "insufficient_space": "공간이 모자랍니다",
            "storage_io": "저장하지 못했습니다", "interrupted": "재시작으로 끊겼습니다"}
CHUNK = 1 << 20
SPACE_CHECK_BYTES = 64 << 20
TIMEOUT = 30
_CONTENT_RANGE = re.compile(r"bytes (\d+)-(\d+)/(\d+|\*)")
_SYS_IOPRIO_SET = {"x86_64": 251, "aarch64": 30}


class DownloadError(Exception):
  def __init__(self, code: str, detail: str = ""):
    super().__init__(f"{code}: {detail}" if detail else code)
    self.code = code
    self.retryable = RETRYABLE[code]
    self.message = MESSAGES[code]


class Stopped(Exception):
  def __init__(self, reason: str):
    super().__init__(reason)
    self.reason = reason


def lower_priority() -> None:
  """nice 19 and idle I/O for the calling thread (best effort)."""
  try:
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)
  except (OSError, AttributeError):
    pass
  number = _SYS_IOPRIO_SET.get(platform.machine())
  if number is None:
    return
  try:
    libc = ctypes.CDLL(None, use_errno=True)
    libc.syscall(number, 1, threading.get_native_id(), 3 << 13)  # IOPRIO_WHO_PROCESS, IOPRIO_CLASS_IDLE
  except (OSError, AttributeError):
    pass


class _HttpsOnlyRedirect(urllib.request.HTTPRedirectHandler):
  def redirect_request(self, req, fp, code, msg, headers, newurl):
    if not newurl.lower().startswith("https://"):
      raise DownloadError("http_status", "redirect to a non-https address")
    return super().redirect_request(req, fp, code, msg, headers, newurl)


def default_opener():
  return urllib.request.build_opener(_HttpsOnlyRedirect(), urllib.request.HTTPSHandler(context=ssl.create_default_context()))


def classify(exc: BaseException, date_valid: Callable[[], bool]) -> DownloadError:
  if isinstance(exc, DownloadError):
    return exc
  if isinstance(exc, urllib.error.HTTPError):
    if exc.code >= 500 or exc.code in (408, 429):
      return DownloadError("server", f"HTTP {exc.code}")
    return DownloadError("http_status", f"HTTP {exc.code}")
  reason = exc.reason if isinstance(exc, urllib.error.URLError) else exc
  if isinstance(reason, ssl.SSLCertVerificationError):
    return DownloadError("certificate" if date_valid() else "clock", "certificate")
  if isinstance(reason, socket.gaierror):
    return DownloadError("dns", "name lookup")
  if isinstance(reason, ssl.SSLError):
    return DownloadError("network", "tls")
  if isinstance(reason, (TimeoutError, ConnectionError, http.client.HTTPException, socket.timeout)):
    return DownloadError("network", type(reason).__name__)
  if isinstance(reason, OSError) and reason.errno == errno.ENOSPC:
    return DownloadError("insufficient_space", "disk full")
  if isinstance(reason, OSError) and isinstance(exc, urllib.error.URLError):
    return DownloadError("network", type(reason).__name__)
  if isinstance(reason, OSError):
    return DownloadError("storage_io", type(reason).__name__)
  return DownloadError("network", type(exc).__name__)


def _check_space(root: Path, remaining: int, free: Callable[[Path], int], reserve: int) -> None:
  if free(root) - remaining < reserve:
    raise DownloadError("insufficient_space")


def download(root: Path, sha256: str, size: int, url: str, *, should_stop: Callable[[], str | None],
             progress: Callable[[int, int | None], None], opener=None, free: Callable[[Path], int] = library.free_bytes,
             reserve: int = library.RESERVE_BYTES, date_valid: Callable[[], bool] = lambda: True, timeout: float = TIMEOUT) -> None:
  """Fill <root>/partial/<sha256>.part up to size bytes. Raises Stopped (the .part stays) or DownloadError."""
  part = library.partial_path(root, sha256)
  part.parent.mkdir(parents=True, exist_ok=True)
  opener = default_opener() if opener is None else opener
  restarted = False
  while True:
    have = part.stat().st_size if part.exists() else 0
    if have > size:
      library.remove_partial(root, sha256)
      raise DownloadError("size_mismatch", "partial file bigger than the list size")
    progress(have, size)
    if have == size:
      return
    _check_space(root, size - have, free, reserve)
    if (reason := should_stop()) is not None:
      raise Stopped(reason)
    request = urllib.request.Request(url, headers={"User-Agent": "kovapilot-models/1", "Accept-Encoding": "identity",
                                                   **({"Range": f"bytes={have}-"} if have else {})})
    try:
      response = opener.open(request, timeout=timeout)
    except urllib.error.HTTPError as exc:
      if exc.code == 416 and not restarted:
        # the server does not accept where we are: start again from the beginning once
        library.remove_partial(root, sha256)
        restarted = True
        continue
      raise classify(exc, date_valid) from exc
    except Exception as exc:
      raise classify(exc, date_valid) from exc
    with response:
      status = getattr(response, "status", 200)
      mode = "ab"
      if status == 206:
        match = _CONTENT_RANGE.fullmatch(response.headers.get("Content-Range", "").strip())
        if match is None or int(match[1]) != have or (match[3] != "*" and int(match[3]) != size):
          if match is not None and match[3] != "*" and int(match[3]) != size:
            library.remove_partial(root, sha256)
            raise DownloadError("size_mismatch", "server size differs from the list")
          if restarted:
            raise DownloadError("http_status", "bad Content-Range")
          library.remove_partial(root, sha256)
          restarted = True
          continue
      elif status == 200:
        length = response.headers.get("Content-Length")
        if length is not None and length.isdigit() and int(length) != size:
          library.remove_partial(root, sha256)
          raise DownloadError("size_mismatch", "server size differs from the list")
        mode, have = "wb", 0
      else:
        raise DownloadError("http_status", f"HTTP {status}")
      received = have
      since_space_check = 0
      try:
        with open(part, mode) as stream:
          while True:
            if (reason := should_stop()) is not None:
              stream.flush()
              os.fsync(stream.fileno())
              raise Stopped(reason)
            try:
              data = response.read(CHUNK)
            except Exception as exc:
              stream.flush()
              os.fsync(stream.fileno())
              raise classify(exc, date_valid) from exc
            if not data:
              break
            received += len(data)
            if received > size:
              stream.close()
              library.remove_partial(root, sha256)
              raise DownloadError("size_mismatch", "server sent more than the list size")
            stream.write(data)
            since_space_check += len(data)
            if since_space_check >= SPACE_CHECK_BYTES:
              since_space_check = 0
              stream.flush()
              _check_space(root, size - received, free, reserve)
            progress(received, size)
          stream.flush()
          os.fsync(stream.fileno())
      except (Stopped, DownloadError):
        raise
      except OSError as exc:
        raise classify(exc, date_valid) from exc
    if received < size:
      raise DownloadError("network", "connection closed early")


def verify(root: Path, sha256: str, size: int, *, should_stop: Callable[[], str | None]) -> None:
  """Check the whole .part, then move it into the store and mark it verified. A mismatch removes it."""
  part = library.partial_path(root, sha256)
  digest = hashlib.sha256()
  count = 0
  try:
    with open(part, "rb") as stream:
      while data := stream.read(CHUNK):
        if (reason := should_stop()) is not None:
          raise Stopped(reason)
        digest.update(data)
        count += len(data)
  except OSError as exc:
    raise DownloadError("storage_io", type(exc).__name__) from exc
  if count != size:
    library.remove_partial(root, sha256)
    raise DownloadError("size_mismatch", "file size differs from the list")
  if digest.hexdigest() != sha256:
    library.remove_partial(root, sha256)
    raise DownloadError("sha256_mismatch")
  try:
    directory = library.model_dir(root, sha256)
    directory.mkdir(parents=True, exist_ok=True)
    os.replace(part, library.model_path(root, sha256))
    library.mark_verified(root, sha256)
    library.remove_partial(root, sha256)
  except OSError as exc:
    raise classify(exc, lambda: True) from exc
