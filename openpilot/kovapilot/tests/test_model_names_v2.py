"""KOVA kova_modelsel_impl_1202: build record 2 (tinygrad commit, build time; record 1 still read) and names from the
model list (vehicle/model_names.py, PLAN 6장 7·9).
KOVA: 빌드 기록 판2와 목록으로 이름 찾기 시험."""
import hashlib
import json

from openpilot.kovapilot.vehicle import model_names
from openpilot.kovapilot.vehicle.model_names import EGPU_RELEASE, LOCAL_BUILD, build_record_path, lookup, read_build_record, read_build_source


def _files(tmp_path):
  onnx, pkl = tmp_path / "driving_supercombo.onnx", tmp_path / "driving_tinygrad.pkl"
  onnx.write_bytes(b"onnx")
  pkl.write_bytes(b"pkl")
  return onnx, pkl, hashlib.sha256(b"onnx").hexdigest(), hashlib.sha256(b"pkl").hexdigest()


def test_record_2_names_the_tool_and_time(tmp_path):
  onnx, pkl, onnx_sha, pkl_sha = _files(tmp_path)
  commit = "ec91b74b5b6b0fc924b72d3f27689679ca2438b9"
  assert model_names.main(["build-record", str(onnx), str(pkl), str(build_record_path(pkl)), "--tool-commit", commit]) == 0
  record = json.loads(build_record_path(pkl).read_text())
  assert record["version"] == 2 and record["tool"] == {"name": "tinygrad", "commit": commit}
  assert set(record["builtAt"]) == {"unixMs", "unixSynced", "monotonicMs", "bootId"} and record["builtAt"]["unixSynced"] is False
  assert read_build_source(pkl, pkl_sha) == onnx_sha
  assert read_build_record(pkl) == {"sourceSha256": onnx_sha, "outputSha256": pkl_sha, "tool": f"tinygrad@{commit}",
                                    "builtAt": record["builtAt"]}
  # an unknown commit is not written as one
  model_names.main(["build-record", str(onnx), str(pkl), str(build_record_path(pkl)), "--tool-commit", "unknown"])
  assert json.loads(build_record_path(pkl).read_text())["tool"]["commit"] is None


def test_record_1_is_still_read(tmp_path):
  onnx, pkl, onnx_sha, pkl_sha = _files(tmp_path)
  build_record_path(pkl).write_text(json.dumps({"version": 1, "source": {"file": onnx.name, "sha256": onnx_sha, "size": 4},
                                                "output": {"file": pkl.name, "sha256": pkl_sha, "size": 3}}))
  assert read_build_source(pkl, pkl_sha) == onnx_sha
  assert read_build_record(pkl) == {"sourceSha256": onnx_sha, "outputSha256": pkl_sha, "tool": None, "builtAt": None}
  build_record_path(pkl).write_text(json.dumps({"version": 3}))
  assert read_build_source(pkl, pkl_sha) is None and read_build_record(pkl) is None


def test_names_also_come_from_the_model_list():
  ls2 = "b4dead3ee091d66ab002a6b8e716c26f4f79e3c931e4be5f48e017ba92f6e960"
  entry = lookup(EGPU_RELEASE, ls2)
  assert entry["displayName"] == "Light speed 2" and entry["evidence"]["kind"] == "model-catalog"
  assert lookup(LOCAL_BUILD, ls2) is None
  assert lookup(EGPU_RELEASE, ls2, {}) is None  # an explicit table is used alone
  # kova_up10_1215 4부: the table's big model is comma 1.0's Springbock (was Fairy Tale e62c2ae9)
  spring = lookup(EGPU_RELEASE, "165e00a350b6361bf8fb06c296fb8e5f1f5b65464b48836bb88080f32d2b1ed0")
  assert spring["displayName"] == "Springbock Model" and spring["evidence"]["kind"] == "upstream-commit"  # table first
