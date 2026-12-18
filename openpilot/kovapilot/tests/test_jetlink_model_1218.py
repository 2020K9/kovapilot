"""KOVA kova_jetlink_1218: Jetson (JetLink) models in kovapilot's big-model path and /v1/models.

Covers JetLinkModelState (warp -> packed controls -> JetLink v2 client -> Parser), the stateful
navigation compact map path (zero inputs for kovapilot today), the big_model_worker --factory child
seam with a fake Jetson, modeld's ModelChoice picking the JetLink factory for a selected jetson
model, and the model service (/v1/models) listing, selecting, downloading and switching a jetson
entry while the existing eGPU rules stay untouched.
KOVA: 젯슨 모델을 기존 큰 모델 자리에 꽂는 길 시험.(가짜 젯슨 + 가짜 워프)"""
import copy
import json
import os
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.addon import modeld as kova_modeld
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.catalog import CATALOG_PATH, parse_catalog
from openpilot.kovapilot.models.jetlink_client import JetLinkSpec, load_spec_file
from openpilot.kovapilot.models.jetlink_model import SPECS_DIR, JetLinkModelState
from openpilot.kovapilot.models.output_hold import StateBackup
from openpilot.kovapilot.tests.jetlink_fake import FakeJetson
from openpilot.kovapilot.tests.test_model_service import Rig, _choose, _model
from openpilot.kovapilot.tests.test_model_download import BLOB, SHA, FakeServer

W, H = 1344, 760
FSZ = bmp.frame_size(W, H)
MODULE = "openpilot.kovapilot.models.jetlink_model:JetLinkModelState"
WARP = "openpilot.kovapilot.tests.jetlink_fake:make_fake_warp"


def _socket_path() -> str:
  import tempfile
  return str(Path(tempfile.gettempdir()) / f"kova_jl_{uuid.uuid4().hex[:10]}.sock")


def _spec(file_name: str) -> JetLinkSpec:
  return load_spec_file(SPECS_DIR / file_name)


def _entry_for(sha: str) -> dict:
  from openpilot.kovapilot.models.catalog import load_catalog
  return load_catalog().by_sha[sha]


def _jetson_env(tmp_path, monkeypatch, spec_name="scarab_v1.json", *, engine="ready", status_mode="ok"):
  spec = _spec(spec_name)
  entry = _entry_for(spec.sha256)
  root = tmp_path / "kova_models"
  library.write_active(root, spec.sha256, entry["modelId"])
  blob = library.model_path(root, spec.sha256)
  blob.parent.mkdir(parents=True, exist_ok=True)
  blob.write_bytes(b"onnx-placeholder")
  path = _socket_path()
  server = FakeJetson(json.loads((SPECS_DIR / spec_name).read_text()), path, engine=engine, status_mode=status_mode)
  monkeypatch.setenv("KOVA_MODELS_DIR", str(root))
  monkeypatch.setenv("KOVA_JETLINK_TRANSPORT", f"unix:{path}")
  monkeypatch.setenv("KOVA_JETLINK_WARP", WARP)
  return server, spec, root


def _frames(img_byte: int, big_byte: int):
  return {"img": SimpleNamespace(data=np.full(FSZ, img_byte, dtype=np.uint8)),
          "big_img": SimpleNamespace(data=np.full(FSZ, big_byte, dtype=np.uint8))}


def _inputs(desire_index: int | None = None, **extra):
  desire = np.zeros(8, dtype=np.float32)
  if desire_index is not None:
    desire[desire_index] = 1.0
  return {"desire_pulse": desire, "traffic_convention": np.array([1.0, 0.0], dtype=np.float32),
          "action_t": np.array([0.3, 0.6], dtype=np.float32), **extra}


def _tf():
  eye = np.eye(3, dtype=np.float32)
  return {"img": eye, "big_img": eye}


# --- JetLinkModelState directly ---------------------------------------------------------------------------------------
def test_jetson_model_state_warms_runs_parses_and_resets(tmp_path, monkeypatch):
  server, spec, _ = _jetson_env(tmp_path, monkeypatch)
  try:
    m = JetLinkModelState(W, H, True)
    assert m.chestnut and m.kova_backend == "jetlink" and m.kova_smu_supported is False
    assert m.vision_input_names == ("img", "big_img") and m.frame_copy_size == FSZ
    assert set(m.output_slices) == set(spec.output_slices) and m.output_slices["action"] == slice(2062, 2066)
    assert m.kova_remote_backup() is None

    m.warmup()
    assert m.warmups == 1 and m.reset_next is True
    assert len(server.requests) == 1 and server.requests[0]["flags"] & 1  # RESET_QUEUES
    assert server.requests[0]["frame_id"] == 0 and server.requests[0]["packed_controls"] == [0.0] * 12

    enq = []
    out = m.run(_frames(17, 23), _tf(), _inputs(desire_index=2), after_enqueue=lambda: enq.append(1))
    assert enq == [1]
    assert out["action"][0].tolist() == [17.0, 17.0, 23.0, 23.0]  # FakeJetson echoes the warped bytes
    for key in ("plan", "lead", "lane_lines", "lane_lines_prob", "desire_state", "lane_lines"):
      assert key in out and np.isfinite(out[key]).all()
    req = server.requests[1]
    assert req["frame_id"] == 1 and req["flags"] & 1  # first real frame after warmup resets the server state again
    assert req["packed_controls"][:12] == [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, pytest.approx(0.3, abs=1e-6), pytest.approx(0.6, abs=1e-6)]
    assert m.reset_next is False

    # the same desire on the next frame is not a new pulse; no reset
    out2 = m.run(_frames(31, 47), _tf(), _inputs(desire_index=2))
    assert out2["action"][0].tolist() == [31.0, 31.0, 47.0, 47.0] and enq == [1]
    req2 = server.requests[2]
    assert req2["frame_id"] == 2 and req2["flags"] == 0 and req2["packed_controls"][2] == 0.0
    m.close()
    assert m.client is None and m.transport is None
  finally:
    server.stop()


def test_navigation_model_zero_fills_then_takes_compact_nav_inputs(tmp_path, monkeypatch):
  server, spec, _ = _jetson_env(tmp_path, monkeypatch, "n16_kr_v9.json")
  try:
    m = JetLinkModelState(W, H, True)
    m.warmup()
    m.run(_frames(5, 6), _tf(), _inputs())
    req = server.requests[-1]
    assert req["flags"] & 8 and req["packed_len"] == 65772  # carrot_nav_u8_v1 compact map
    assert req["packed"][:12].tolist() == [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, pytest.approx(0.3, abs=1e-6), pytest.approx(0.6, abs=1e-6)]
    assert not np.any(req["packed"][12:])  # no navigation source in kovapilot yet: zero map and guidance

    nav_map = np.full((1, 1, 256, 256), 7, dtype=np.float32)
    nav_vec = (np.arange(47, dtype=np.float32) * 0.5)
    out = m.run(_frames(5, 6), _tf(), _inputs(nav_map=nav_map, navigation=nav_vec))
    assert out["action"].shape[1] == 4 and np.isfinite(out["action"]).all()
    req = server.requests[-1]
    assert req["flags"] & 8 and req["packed_len"] == 65772
    assert np.allclose(req["packed"][12:12 + 65536], 7.0)
    assert np.allclose(req["packed"][12 + 65536:], nav_vec)

    # fractional pixels cannot use the compact codec: raw float32 packed context
    nav_map[0, 0, 0, 0] = 0.5
    m.run(_frames(5, 6), _tf(), _inputs(nav_map=nav_map, navigation=nav_vec))
    req = server.requests[-1]
    assert req["flags"] == 0 and req["packed_len"] == 262380
    m.close()
  finally:
    server.stop()


def test_spec_mismatch_and_link_errors_are_refused(tmp_path, monkeypatch):
  # the Jetson answers ready with another model's spec than the selected catalog entry's pinned spec
  spec = _spec("n16_kr_v9.json")
  entry = _entry_for(spec.sha256)
  root = tmp_path / "kova_models2"
  library.write_active(root, spec.sha256, entry["modelId"])
  library.model_path(root, spec.sha256).parent.mkdir(parents=True, exist_ok=True)
  library.model_path(root, spec.sha256).write_bytes(b"x")
  path = _socket_path()
  server = FakeJetson(json.loads((SPECS_DIR / "scarab_v1.json").read_text()), path)
  monkeypatch.setenv("KOVA_MODELS_DIR", str(root))
  monkeypatch.setenv("KOVA_JETLINK_TRANSPORT", f"unix:{path}")
  monkeypatch.setenv("KOVA_JETLINK_WARP", WARP)
  try:
    with pytest.raises(Exception, match="answered for|differs"):
      JetLinkModelState(W, H, True)
  finally:
    server.stop()

  server, _, _ = _jetson_env(tmp_path / "nan", monkeypatch, status_mode="nan")
  try:
    m = JetLinkModelState(W, H, True)
    with pytest.raises(Exception, match="non-finite"):
      m.warmup()
    assert m.client is None
    with pytest.raises(RuntimeError, match="not usable"):
      m.run(_frames(1, 2), _tf(), _inputs())
  finally:
    server.stop()


# --- through the real big-model child process (big_model_worker --factory) -------------------------------------------
def test_big_model_child_runs_the_jetlink_factory(tmp_path, monkeypatch):
  server, spec, _ = _jetson_env(tmp_path, monkeypatch)
  pidfile = str(tmp_path / "child.json")
  monkeypatch.setattr(bmp, "PIDFILE", pidfile)
  lines = []
  monkeypatch.setattr(bmp, "_log", lambda phase, **f: lines.append((phase, f)))
  bp = bmp.BigProcess(MODULE, W, H, pidfile=pidfile, log=bmp._log)
  try:
    bp.start()
    proxy = bp.wait_loaded(30)
    assert proxy.kova_backend == "jetlink" and proxy.chestnut
    assert proxy.vision_input_names == ("img", "big_img")
    assert proxy.output_slices["action"] == slice(2062, 2066)
    assert StateBackup.build(proxy) is None  # no local memory copy: a NaN frame switches to the small model

    proxy.warmup()
    out = proxy.run(_frames(9, 10), _tf(), _inputs(desire_index=3))
    assert out["action"][0].tolist() == [9.0, 9.0, 10.0, 10.0]
    out2 = proxy.run(_frames(11, 12), _tf(), _inputs(desire_index=3))
    assert out2["action"][0].tolist() == [11.0, 11.0, 12.0, 12.0]
    flags = [r["flags"] for r in server.requests]
    assert len(flags) == 3 and flags[0] & 1 and flags[1] & 1 and flags[2] == 0
    bp.stop("test")
    assert bp.exited.wait(5)
    assert [p for p, _ in lines] == ["spawned", "loaded", "ended"]
  finally:
    if bp.proc is not None and bp.proc.poll() is None:
      bp.proc.kill()
    server.stop()


# --- modeld chooses the factory and flags the Jetson big model ---------------------------------------------------------
class _Params:
  def __init__(self):
    self.values = {}

  def get(self, key, *a, **k):
    return copy.deepcopy(self.values.get(key))

  def get_bool(self, key, *a, **k):
    return bool(self.values.get(key))

  def put(self, key, value, *a, **k):
    self.values[key] = copy.deepcopy(value)

  def put_bool(self, key, value, *a, **k):
    self.values[key] = bool(value)


def test_model_choice_picks_the_jetlink_factory_only_for_a_jetson_selection(tmp_path, monkeypatch):
  spec = _spec("scarab_v1.json")
  entry = _entry_for(spec.sha256)
  root = tmp_path / "jetson"
  library.write_active(root, spec.sha256, entry["modelId"])
  monkeypatch.setenv("KOVA_MODELS_DIR", str(root))
  params = _Params()
  choice = kova_modeld.ModelChoice(params, True, lambda: True)
  assert choice.jetson and choice.big_target == "jetson" and params.values["KovaJetlinkBig"] is True
  assert library.selected_target(root) == "jetson"
  assert library.selected_big_model(tmp_path / "bundled.pkl", root) == (library.model_path(root, spec.sha256), spec.sha256)
  assert choice.big_factory(object) is JetLinkModelState
  choice.wait_for_chestnut(lambda: (_ for _ in ()).throw(TimeoutError()))  # no chestnut wait for a Jetson model

  other = tmp_path / "egpu"
  monkeypatch.setenv("KOVA_MODELS_DIR", str(other))
  params2 = _Params()
  choice2 = kova_modeld.ModelChoice(params2, True, lambda: True)
  stock = object()
  assert not choice2.jetson and params2.values["KovaJetlinkBig"] is False
  assert choice2.big_factory(stock) is stock
  with pytest.raises(TimeoutError):
    choice2.wait_for_chestnut(lambda: (_ for _ in ()).throw(TimeoutError()))
  assert choice2.big_failure == "egpu_absent"


# --- /v1/models: list, select, download and switch a Jetson model ------------------------------------------------------
def test_models_service_lists_selects_and_switches_a_jetson_model(tmp_path):
  server = FakeServer()
  rig = Rig(tmp_path, server.url)
  doc = json.loads(CATALOG_PATH.read_text())
  builtin = copy.deepcopy(doc["models"][0])
  jetson = copy.deepcopy(doc["models"][3])
  jetson["modelId"] = f"jetson-test-{SHA[:8]}"
  jetson["displayName"] = "Jetson Test"
  jetson["version"] = "jetson test"
  jetson["sha256"] = SHA
  jetson["sizeBytes"] = len(BLOB)
  jetson["license"] = {"status": "unknown", "name": None}  # third-party model: still selectable on the Jetson target
  jetson["nav"] = True
  jetson["source"] = {"kind": "github-release", "host": "127.0.0.1", "url": "https://127.0.0.1/model"}
  catalog = parse_catalog({"version": 1, "catalogVersion": "test.jetson", "models": [builtin, jetson]})
  assert len(catalog.models) == 2
  catalog.by_id[jetson["modelId"]]["source"]["url"] = server.url
  rig.catalog = catalog
  svc = rig.service()
  try:
    doc0 = svc.document(True)
    m = _model(doc0, jetson["modelId"])
    assert m["target"] == "jetson" and m["unselectableReasons"] == [] and m["selectable"] is True
    assert m["request"] == {"allowed": True, "reason": None, "meteredConsentAllowed": False}
    status, body = _choose(svc, model_id=jetson["modelId"], sha=SHA, schedule=True)
    assert status == 202 and body["job"]["phase"] == "queued"
    svc.download_once()
    doc = svc.document(True)
    assert doc["job"]["phase"] == "pending_apply" and doc["next"]["modelId"] == jetson["modelId"]
    rig.park(svc, seconds=12)
    assert library.read_active(rig.root) == {"sha256": SHA, "modelId": jetson["modelId"]}
    rig.ignition(svc)  # modeld loads the selected sha (the Jetson ONNX) as the big model
    rig.drive(svc, 2)
    doc = svc.document(True)
    assert doc["current"]["modelId"] == jetson["modelId"] and doc["current"]["target"] == "jetson"
    assert doc["current"]["evidence"] == "verified" and doc["current"]["sha256"] == SHA
  finally:
    server.close()


def test_chestnut_compiled_accepts_a_downloaded_jetson_model_without_egpu_warp_files(tmp_path, monkeypatch):
  from openpilot.selfdrive.modeld import helpers
  spec = _spec("scarab_v1.json")
  entry = _entry_for(spec.sha256)
  root = tmp_path / "jetson_compiled"
  library.write_active(root, spec.sha256, entry["modelId"])
  blob = library.model_path(root, spec.sha256)
  blob.parent.mkdir(parents=True, exist_ok=True)
  blob.write_bytes(b"x" * 2048)
  monkeypatch.setenv("KOVA_MODELS_DIR", str(root))
  monkeypatch.setattr(helpers, "MODELS_DIR", tmp_path / "no_warps_here")
  assert helpers.modeld_pkl_path(True) == blob
  assert helpers.chestnut_compiled() is True  # no big_driving_warp_* files needed for the Jetson model

  monkeypatch.setenv("KOVA_MODELS_DIR", str(tmp_path / "no_selection"))
  assert library.selected_target() == "egpu"
  assert helpers.chestnut_compiled() is False  # the bundled eGPU model still needs its warp pickles


def test_selfdrived_and_hardwared_treat_a_jetson_big_model_as_present():
  repo = Path(__file__).resolve().parents[3]
  sd = (repo / "openpilot/selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  assert sd.count('self.kova_jetlink_big = self.params.get_bool("KovaJetlinkBig")') == 2  # __init__ and params_thread
  assert ('chestnut_present = self.sm[\'deviceState\'].chestnutPresent or getattr(self, "kova_jetlink_big", False)' in sd)
  hw = (repo / "openpilot/system/hardware/hardwared.py").read_text(encoding="utf-8")
  assert 'if params.get_bool("KovaJetlinkBig"):' in hw and "msg.deviceState.chestnutPresent = True" in hw
