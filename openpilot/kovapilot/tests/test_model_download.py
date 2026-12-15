"""KOVA kova_modelsel_impl_1202: model download (kovapilot/models/model_download.py) against a fake server only.

janpoo6427 2026-12-02 18:41: resume a .part with Range, check size and sha256; a size or sha256 mismatch removes what
was received. No real model is downloaded here.
KOVA: 가짜 서버로만 받기 시험(이어 받기·끊김·416·크기 틀림·sha 틀림·공간 부족)."""
import hashlib
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from openpilot.kovapilot.models import model_download, model_library as library
from openpilot.kovapilot.models.model_download import DownloadError, Stopped

BLOB = bytes(range(256)) * 4096 + b"tail"        # about 1 MiB
SHA = hashlib.sha256(BLOB).hexdigest()
SIZE = len(BLOB)
BIG_FREE = 10 ** 15


class FakeServer:
  """Serves BLOB at /model. mode: ok, cut (closes after `cut` bytes), always416, wrong_length, wrong_body, no_range,
  error500, error404."""

  def __init__(self):
    self.mode = "ok"
    self.cut = 300_000
    self.ranges = []
    self.requests = 0
    server = self

    class Handler(BaseHTTPRequestHandler):
      protocol_version = "HTTP/1.1"

      def log_message(self, *args):
        pass

      def do_GET(self):
        server.requests += 1
        header = self.headers.get("Range")
        server.ranges.append(header)
        body = BLOB if server.mode != "wrong_body" else BLOB[:-1] + b"X"
        if server.mode == "error500":
          return self._send(500, b"no")
        if server.mode == "error404":
          return self._send(404, b"no")
        if server.mode == "always416" or (header and int(header[6:-1]) >= len(body) and server.mode != "no_range"):
          self.send_response(416)
          self.send_header("Content-Range", f"bytes */{len(body)}")
          self.send_header("Content-Length", "0")
          self.end_headers()
          if server.mode == "always416":
            server.mode = "ok"  # once
          return
        start = int(header[6:-1]) if header and server.mode != "no_range" else 0
        part = body[start:]
        if server.mode == "wrong_length":
          self.send_response(200)
          self.send_header("Content-Length", str(len(body) + 10))
          self.end_headers()
          return
        self.send_response(206 if start else 200)
        if start:
          self.send_header("Content-Range", f"bytes {start}-{len(body) - 1}/{len(body)}")
        self.send_header("Content-Length", str(len(part)))
        self.end_headers()
        if server.mode == "cut":
          self.wfile.write(part[:server.cut])
          self.wfile.flush()
          self.close_connection = True
          server.mode = "ok"
          return
        self.wfile.write(part)

      def _send(self, code, data):
        self.send_response(code)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    self.url = f"http://127.0.0.1:{self.httpd.server_address[1]}/model"
    threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

  def close(self):
    self.httpd.shutdown()
    self.httpd.server_close()


@pytest.fixture
def server():
  s = FakeServer()
  yield s
  s.close()


def _run(root, url, *, stop=lambda: None, free=lambda root: BIG_FREE, size=SIZE, seen=None):
  seen = [] if seen is None else seen
  model_download.download(root, SHA, size, url, should_stop=stop, progress=lambda r, t: seen.append((r, t)), free=free,
                          timeout=5)
  return seen


def test_whole_download_is_verified_and_stored(tmp_path, server):
  seen = _run(tmp_path, server.url)
  assert seen[-1] == (len(BLOB), len(BLOB))
  model_download.verify(tmp_path, SHA, len(BLOB), should_stop=lambda: None)
  assert library.model_path(tmp_path, SHA).read_bytes() == BLOB
  assert library.is_verified(tmp_path, SHA, len(BLOB))
  assert not library.partial_path(tmp_path, SHA).exists()
  assert server.ranges == [None]


def test_cut_connection_keeps_the_part_and_resumes_with_range(tmp_path, server):
  server.mode = "cut"
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, server.url)
  assert error.value.code == "network" and error.value.retryable
  have = library.partial_bytes(tmp_path, SHA)
  assert have == server.cut
  _run(tmp_path, server.url)
  assert server.ranges[-1] == f"bytes={have}-"
  model_download.verify(tmp_path, SHA, len(BLOB), should_stop=lambda: None)
  assert library.model_path(tmp_path, SHA).read_bytes() == BLOB


def test_416_starts_again_once(tmp_path, server):
  library.partial_path(tmp_path, SHA).parent.mkdir(parents=True)
  library.partial_path(tmp_path, SHA).write_bytes(BLOB[:1000])
  server.mode = "always416"
  _run(tmp_path, server.url)
  assert server.ranges == ["bytes=1000-", None]
  model_download.verify(tmp_path, SHA, len(BLOB), should_stop=lambda: None)


def test_server_ignoring_range_restarts_from_zero(tmp_path, server):
  library.partial_path(tmp_path, SHA).parent.mkdir(parents=True)
  library.partial_path(tmp_path, SHA).write_bytes(b"garbage")
  server.mode = "no_range"
  _run(tmp_path, server.url)
  model_download.verify(tmp_path, SHA, len(BLOB), should_stop=lambda: None)
  assert library.model_path(tmp_path, SHA).read_bytes() == BLOB


def test_wrong_size_removes_the_part_and_is_not_retryable(tmp_path, server):
  server.mode = "wrong_length"
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, server.url)
  assert error.value.code == "size_mismatch" and not error.value.retryable
  assert not library.partial_path(tmp_path, SHA).exists()
  # a part bigger than the list size is not kept either
  library.partial_path(tmp_path, SHA).write_bytes(BLOB + b"more")
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, server.url)
  assert error.value.code == "size_mismatch" and not library.partial_path(tmp_path, SHA).exists()


def test_wrong_sha256_removes_everything(tmp_path, server):
  server.mode = "wrong_body"
  _run(tmp_path, server.url)
  with pytest.raises(DownloadError) as error:
    model_download.verify(tmp_path, SHA, len(BLOB), should_stop=lambda: None)
  assert error.value.code == "sha256_mismatch" and not error.value.retryable
  assert not library.partial_path(tmp_path, SHA).exists() and not library.model_path(tmp_path, SHA).exists()
  assert library.stored_models(tmp_path) == []


def test_stop_keeps_the_part(tmp_path, server, monkeypatch):
  monkeypatch.setattr(model_download, "CHUNK", 64 * 1024)
  calls = []

  def stop():
    calls.append(1)
    return "onroad" if len(calls) > 3 else None
  with pytest.raises(Stopped) as stopped:
    _run(tmp_path, server.url, stop=stop)
  assert stopped.value.reason == "onroad"
  assert 0 < library.partial_bytes(tmp_path, SHA) < len(BLOB)


def test_not_enough_space_does_not_start(tmp_path, server):
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, server.url, free=lambda root: library.RESERVE_BYTES + len(BLOB) - 1)
  assert error.value.code == "insufficient_space" and not error.value.retryable
  assert server.requests == 0


@pytest.mark.parametrize("mode,code,retryable", [("error500", "server", True), ("error404", "http_status", False)])
def test_http_errors_are_classified(tmp_path, server, mode, code, retryable):
  server.mode = mode
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, server.url)
  assert (error.value.code, error.value.retryable) == (code, retryable)


def test_unreachable_and_unknown_host_are_retryable(tmp_path):
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, "http://127.0.0.1:9/model")
  assert error.value.code == "network" and error.value.retryable
  with pytest.raises(DownloadError) as error:
    _run(tmp_path, "https://kova-model-test.invalid/model")
  assert error.value.code in ("dns", "network") and error.value.retryable


def test_redirect_to_http_is_refused():
  handler = model_download._HttpsOnlyRedirect()
  with pytest.raises(DownloadError):
    handler.redirect_request(None, None, 302, "", {}, "http://example.invalid/x")
