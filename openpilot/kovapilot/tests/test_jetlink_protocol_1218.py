"""KOVA kova_jetlink_1218: JetLink protocol v2 compatibility with the Jetson carrot-jetlink stack.

The pinned protocol header (third_party/jetlink/protocol.py, same bytes as 2020K9/carrotpilot rust),
the four model specs, the stateful/navigation packed forms (raw and carrot_nav_u8_v1 compact map),
engine provision (ready / need_upload) and inference/error paths against a fake Jetson that speaks
the same wire.
KOVA: 젯슨 carrot-jetlink 프로토콜 2 호환 시험.(가짜 젯슨 + 실제 프로토콜 값)"""
import hashlib
import json
import struct
import time
import uuid
from pathlib import Path

import numpy as np
import pytest

from openpilot.kovapilot.models.jetlink_client import (
  NAV_U8_FLAG, EngineMissing, JetLinkClient, JetLinkSpec, SocketTransport, encode_packed, load_spec_file,
)
from openpilot.kovapilot.tests.jetlink_fake import FakeJetson
from third_party.jetlink import protocol as P

SPECS_DIR = Path(__file__).resolve().parents[1] / "models" / "jetlink_specs"
SPEC_FILES = ["n16_kr_v9.json", "ls2_nav_v2_a0.json", "springbok_onnx_v1.json", "scarab_v1.json"]


def _socket_path() -> str:
  import tempfile
  return str(Path(tempfile.gettempdir()) / f"kova_jl_{uuid.uuid4().hex[:10]}.sock")


@pytest.fixture
def jetson(request, tmp_path):
  """Factory fixture: jetson(spec_file, **options) -> FakeJetson (stopped at teardown)."""
  servers = []

  def make(spec_file=SPECS_DIR / "scarab_v1.json", **options):
    spec = spec_file if isinstance(spec_file, dict) else json.loads(Path(spec_file).read_text())
    path = _socket_path()
    server = FakeJetson(spec, path, **options)
    servers.append(server)
    return server, path

  yield make
  for server in servers:
    server.stop()


def _client(path: str) -> JetLinkClient:
  client = JetLinkClient(SocketTransport.connect_unix(path), name="kova-test")
  client.hello()
  return client


# --- wire contract --------------------------------------------------------------------------------------------------
def test_wire_header_and_message_ids_match_carrot_protocol_v2():
  assert P.MAGIC == 0x4B4E4C4A and P.VERSION == 2 and P.HEADER_SIZE == 32
  assert P.HEADER_FMT == "<IHHIIIQ4x" and struct.calcsize(P.HEADER_FMT) == 32
  assert (P.Msg.HELLO_REQ, P.Msg.HELLO_RESP, P.Msg.ENGINE_REQ, P.Msg.ENGINE_RESP, P.Msg.UPLOAD_CHUNK, P.Msg.UPLOAD_DONE,
          P.Msg.PROGRESS, P.Msg.INFER_REQ, P.Msg.INFER_RESP, P.Msg.STATE_REQ, P.Msg.STATE_RESP, P.Msg.ERROR,
          P.Msg.PING, P.Msg.PONG, P.Msg.SHUTDOWN_REQ, P.Msg.SHUTDOWN_RESP) == (1, 2, 3, 4, 5, 6, 7, 8, 9, 12, 13, 14, 15, 16, 17, 18)
  assert (int(P.Flag.RESET_QUEUES), int(P.Flag.WANT_STATE), int(P.Flag.PADDED)) == (1, 2, 128)
  header = P.pack_header(P.Msg.HELLO_REQ, 7, 123, flags=0, reserved=0)
  assert len(header) == 32
  assert P.unpack_header(header) == (P.MAGIC, 2, 1, 7, 0, 123, 0)
  assert P.INFER_REQ_SIZE == 8 and P.INFER_RESP_SIZE == 20
  assert P.pack_infer_req(42, 3) == struct.pack("<II", 42, 3)
  assert P.pack_infer_resp(42, 0, 1, 2, 3) == struct.pack("<IIIII", 42, 0, 1, 2, 3)


def test_four_model_specs_match_carrot_and_their_packed_forms():
  expected = {
    "n16_kr_v9.json": ("2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a", 817151022, True, 18597),
    "ls2_nav_v2_a0.json": ("27760d1f4b506c4003d8e9a3b802b5c7eb755762c723b09056dbf0f9ad4cc9f7", 793583033, True, 18469),
    "springbok_onnx_v1.json": ("833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432", 766137036, False, 18452),
    "scarab_v1.json": ("962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548", 69699272, False, 2580),
  }
  for name in SPEC_FILES:
    spec = load_spec_file(SPECS_DIR / name)
    sha, nbytes, nav, out_n = expected[name]
    assert (spec.sha256, spec.nbytes, spec.navigation, spec.output_nelem) == (sha, nbytes, nav, out_n)
    assert spec.stateful and spec.warped_shape == (2, 6, 128, 256) and spec.warped_nbytes == 393216
    assert spec.packed_nelem == (12 + 65536 + 47 if nav else 12)
    assert spec.output_nbytes == out_n * 4
    assert spec.state_pairs and all(k.startswith("state_") and v == "next_" + k for k, v in spec.state_pairs.items())
    # zeros: compact map form (flag 8) for navigation models, plain 12 floats otherwise
    packed = np.zeros(spec.packed_nelem, np.float32)
    flags, parts, sent = encode_packed(spec, packed, True)
    if nav:
      assert flags == NAV_U8_FLAG and sent == 65772 and [len(p) for p in parts] == [48, 65536, 188]
      # fractional map pixels cannot be represented exactly: falls back to raw float32
      packed[12] = 0.5
      flags, parts, sent = encode_packed(spec, packed, True)
      assert flags == 0 and sent == spec.packed_nbytes == 262380
      # without the negotiated capability it stays raw
      assert encode_packed(spec, np.zeros(spec.packed_nelem, np.float32), False)[0] == 0
    else:
      assert flags == 0 and sent == 48 and parts == [b"\0" * 48]
    # a corrupt spec is refused
    bad = json.loads((SPECS_DIR / name).read_text())
    bad["sha256"] = "not-a-sha"
    with pytest.raises(ValueError):
      JetLinkSpec.from_dict(bad)


def test_hello_protocol_and_capability_checks(jetson):
  _, path = jetson(SPECS_DIR / "scarab_v1.json")
  client = _client(path)
  assert client.hello_info["protocol"] == 2 and client.hello_info["stateful_v2"] is True
  assert client.hello_info["carrot_nav_u8_v1"] is True
  client.close()

  _, path = jetson(SPECS_DIR / "scarab_v1.json", hello_extra={"protocol": 3})
  with pytest.raises(Exception, match="protocol 3"):
    JetLinkClient(SocketTransport.connect_unix(path)).hello()

  _, path = jetson(SPECS_DIR / "scarab_v1.json", hello_extra={"stateful_v2": False})
  client = _client(path)
  with pytest.raises(Exception, match="stateful_v2"):
    client.check_host_capability(load_spec_file(SPECS_DIR / "scarab_v1.json"))
  client.close()

  _, path = jetson(SPECS_DIR / "n16_kr_v9.json", hello_extra={"carrot_nav_u8_v1": False})
  client = _client(path)
  with pytest.raises(Exception, match="carrot_nav_u8_v1"):
    client.check_host_capability(load_spec_file(SPECS_DIR / "n16_kr_v9.json"))
  client.close()


def test_ensure_engine_ready(jetson):
  server, path = jetson(SPECS_DIR / "scarab_v1.json")
  client = _client(path)
  spec = load_spec_file(SPECS_DIR / "scarab_v1.json")
  got = client.ensure_engine(spec.sha256, spec.nbytes, frame_skip=4, build_timeout=5)
  assert got.to_dict() == spec.to_dict()
  assert server.engine_requests == [{"sha256": spec.sha256, "nbytes": spec.nbytes, "frame_skip": 4}]
  assert server.uploads == []
  client.close()


def test_ensure_engine_uploads_the_onnx_when_the_jetson_cache_lacks_it(jetson, tmp_path):
  data = b"onnx-test-bytes" * 100
  sha = hashlib.sha256(data).hexdigest()
  spec_dict = json.loads((SPECS_DIR / "scarab_v1.json").read_text())
  spec_dict.update(sha256=sha, nbytes=len(data))
  server, path = jetson(spec_dict, engine="need_upload")
  onnx = tmp_path / "big_driving_tinygrad.pkl"
  onnx.write_bytes(data)
  client = _client(path)
  got = client.ensure_engine(sha, len(data), onnx_path=onnx, build_timeout=5)
  assert got.sha256 == sha and got.nbytes == len(data)
  assert server.uploads == [data]
  assert len(server.engine_requests) == 1
  client.close()

  # no file to upload: EngineMissing (the Jetson cache has no engine)
  _, path = jetson(spec_dict, engine="need_upload")
  client = _client(path)
  with pytest.raises(EngineMissing):
    client.ensure_engine(sha, len(data), onnx_path=None, build_timeout=2)
  client.close()

  # build refused by the Jetson
  _, path = jetson(spec_dict, engine="failed")
  client = _client(path)
  with pytest.raises(Exception, match="build failed"):
    client.ensure_engine(sha, len(data), build_timeout=2)
  client.close()


def test_infer_nav_compact_map_raw_fallback_and_non_nav(jetson):
  server, path = jetson(SPECS_DIR / "n16_kr_v9.json")
  client = _client(path)
  spec = load_spec_file(SPECS_DIR / "n16_kr_v9.json")
  client.check_host_capability(spec)
  client.ensure_engine(spec.sha256, spec.nbytes, build_timeout=5)
  warped = np.arange(spec.warped_nbytes, dtype=np.uint8).reshape(spec.warped_shape) % 251
  packed = np.zeros(spec.packed_nelem, np.float32)
  packed[:12] = [0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0.3, 0.6]
  # nav map pixels are exact integers 0..255 -> compact u8 form
  packed[12:12 + 65536] = (np.arange(65536) % 256).astype(np.float32)
  packed[12 + 65536:] = np.arange(47, dtype=np.float32) * 0.25
  out = client.infer(warped, packed, frame_id=7, reset=True, deadline_ns=time.monotonic_ns() + 2_000_000_000)
  assert out.shape == (18597,) and np.isfinite(out).all()
  assert out[2062:2066].tolist() == [float(warped[0, 0, 0, 0]), float(warped[0, 0, 0, 1]),
                                      float(warped[1, 0, 0, 0]), float(warped[1, 0, 0, 1])]
  req = server.requests[-1]
  assert req["frame_id"] == 7 and req["flags"] == int(P.Flag.RESET_QUEUES) | NAV_U8_FLAG
  assert req["packed_len"] == 65772 and req["warped_len"] == spec.warped_nbytes
  assert np.array_equal(req["packed"], packed)  # the fake Jetson decoded the compact u8 map back exactly

  # fractional map pixels -> raw float32 packed context, no flag 8
  packed[12] = 0.5
  client.infer(warped, packed, frame_id=8, reset=False, deadline_ns=time.monotonic_ns() + 2_000_000_000)
  req = server.requests[-1]
  assert req["flags"] == 0 and req["packed_len"] == spec.packed_nbytes == 262380
  assert np.array_equal(req["packed"], packed)
  assert client.last_timings == (100, 50, 200)
  client.close()

  server, path = jetson(SPECS_DIR / "springbok_onnx_v1.json")
  client = _client(path)
  spec = load_spec_file(SPECS_DIR / "springbok_onnx_v1.json")
  client.ensure_engine(spec.sha256, spec.nbytes, build_timeout=5)
  warped = np.zeros(spec.warped_shape, np.uint8)
  packed = np.zeros(12, np.float32)
  out = client.infer(warped, packed, frame_id=1, reset=True, deadline_ns=time.monotonic_ns() + 2_000_000_000)
  assert out.shape == (18452,) and server.requests[-1]["packed_len"] == 48 and server.requests[-1]["flags"] == 1
  client.close()


def test_infer_failures_abandon_the_link_and_state_ping(jetson):
  for mode, match in (("nan", "non-finite"), ("status_not_ready", "status 1")):
    server, path = jetson(SPECS_DIR / "scarab_v1.json", status_mode=mode)
    client = _client(path)
    spec = load_spec_file(SPECS_DIR / "scarab_v1.json")
    client.ensure_engine(spec.sha256, spec.nbytes, build_timeout=5)
    warped = np.zeros(spec.warped_shape, np.uint8)
    with pytest.raises(Exception, match=match):
      client.infer(warped, np.zeros(12, np.float32), frame_id=0, deadline_ns=time.monotonic_ns() + 2_000_000_000)
    assert client.dead
    client.close()

  server, path = jetson(SPECS_DIR / "scarab_v1.json")
  client = _client(path)
  spec = load_spec_file(SPECS_DIR / "scarab_v1.json")
  client.ensure_engine(spec.sha256, spec.nbytes, build_timeout=5)
  client.infer(np.zeros(spec.warped_shape, np.uint8), np.zeros(12, np.float32), frame_id=0,
               deadline_ns=time.monotonic_ns() + 2_000_000_000)
  state = client.state()
  assert state["engine_state"] == "ready" and state["frames_served"] == 1
  assert client.ping() < 1.0
  # wrong packed size / nonfinite inputs are refused before the wire
  with pytest.raises(Exception, match="packed"):
    client.infer(np.zeros(spec.warped_shape, np.uint8), np.zeros(11, np.float32), frame_id=1,
                 deadline_ns=time.monotonic_ns() + 2_000_000_000)
  bad = np.zeros(12, np.float32)
  bad[0] = np.nan
  with pytest.raises(Exception, match="non-finite"):
    client.infer(np.zeros(spec.warped_shape, np.uint8), bad, frame_id=1, deadline_ns=time.monotonic_ns() + 2_000_000_000)
  client.close()
