"""KOVA kova_modelsel_impl_1202: modeld loads the eGPU model the driver chose (selfdrive/modeld/helpers.py,
model_library.active.json), refuses a file without the chosen sha256, and records which choice and why it failed.

janpoo6427 2026-12-02 18:41 (1A, 7A): the swap is a file modeld reads when it starts at the next ignition; the bundled
model stays the last fallback.
KOVA: modeld가 고른 모델 경로로 올리는지, 확인값 다르면 안 올리는지 시험."""
import hashlib

import pytest

from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.tests.test_vehicle_info import BIG_BYTES, BIG_FULL, _run_modeld
from openpilot.kovapilot.vehicle.model_provenance import PARAM
from openpilot.selfdrive.modeld import helpers


@pytest.fixture
def root(tmp_path, monkeypatch):
  path = tmp_path / "kova_models"
  monkeypatch.setenv("KOVA_MODELS_DIR", str(path))
  return path


def test_no_choice_is_the_bundled_file(root):
  assert helpers.modeld_pkl_path(True) == helpers.BUNDLED_BIG_PKL
  assert helpers.selected_big_sha() is None
  assert helpers.modeld_pkl_path(False) == helpers.MODELS_DIR / "driving_tinygrad.pkl"


def test_chosen_model_path_and_sha(root):
  sha = hashlib.sha256(b"chosen").hexdigest()
  library.write_active(root, sha, "chosen-model")
  assert helpers.modeld_pkl_path(True) == root / sha / "big_driving_tinygrad.pkl"
  assert helpers.selected_big_sha() == sha
  assert helpers.chestnut_compiled() is False  # the chosen file is missing: never another big model
  library.model_dir(root, sha).mkdir(parents=True)
  library.model_path(root, sha).write_bytes(b"x" * 4096)
  warps_there = all((helpers.MODELS_DIR / f"big_driving_warp_{s}_tinygrad.pkl").is_file() for s in ("1344x760", "1928x1208"))
  assert helpers.chestnut_compiled() is warps_there
  library.write_active(root, None, None)
  assert helpers.modeld_pkl_path(True) == helpers.BUNDLED_BIG_PKL


def test_broken_choice_falls_back_to_the_bundled_file(root):
  root.mkdir(parents=True)
  for text in ("{", '{"version": 1, "sha256": "nope"}', '{"version": 9, "sha256": "' + "a" * 64 + '"}', "x" * 70000):
    (root / "active.json").write_text(text)
    assert helpers.selected_big_model() == (helpers.BUNDLED_BIG_PKL, None)


def test_check_big_model_file(tmp_path):
  path = tmp_path / "big_driving_tinygrad.pkl"
  path.write_bytes(b"model bytes")
  helpers.check_big_model_file(path, None)
  helpers.check_big_model_file(path, hashlib.sha256(b"model bytes").hexdigest())
  with pytest.raises(helpers.BigModelMismatch):
    helpers.check_big_model_file(path, hashlib.sha256(b"other").hexdigest())


def test_modeld_loads_the_chosen_model_and_records_the_choice(monkeypatch, tmp_path, root):
  library.write_active(root, BIG_FULL, "test-big")
  params, _ = _run_modeld(monkeypatch, tmp_path, chestnut=True)
  record = params.values[PARAM]
  assert record["running"] == "big" and record["big"]["sha256Full"] == BIG_FULL
  assert record["big"]["selectedSha256"] == BIG_FULL and "failure" not in record["big"]


def test_modeld_refuses_a_file_without_the_chosen_sha256(monkeypatch, tmp_path, root):
  other = hashlib.sha256(b"another model").hexdigest()
  library.write_active(root, other, "other")
  params, _ = _run_modeld(monkeypatch, tmp_path, chestnut=True)
  record = params.values[PARAM]
  assert record["running"] == "local" and record["big"]["state"] == "failed"
  assert record["big"]["failure"] == "sha_mismatch" and record["big"]["selectedSha256"] == other
  assert params.values.get("ChestnutRetry") is True  # the existing single retry stays


def test_modeld_without_a_choice_records_like_before(monkeypatch, tmp_path, root):
  params, _ = _run_modeld(monkeypatch, tmp_path, chestnut=True, big_loads=False)
  big = params.values[PARAM]["big"]
  assert "selectedSha256" not in big and big["failure"] == "load_failed" and big["state"] == "failed"
  assert BIG_BYTES  # the bundled test file of the harness
