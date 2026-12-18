"""Human readable driving model names, found only by the sha256 of the file modeld loaded (or built from).

KOVA kova_modelname_1202 (janpoo6427 2026-12-01 #kovapilot-core, 2026-12-02 09:38): the KovaLink app shows which driving
model runs by name. A name comes only from model_names.json, keyed by sha256, each entry with the evidence for it
(the upstream commit that put that exact file in, by its Git LFS oid). A file name, a setting or a path is never a name.
KOVA: 모델 이름은 sha256으로 이름표(model_names.json)에서만 찾음. 파일 이름·설정값으로 짐작하지 않음.

- big (eGPU) model: big_driving_tinygrad.pkl is the released file itself, looked up by its own sha256 (egpu-release).
- local model: driving_tinygrad.pkl is compiled on the device from driving_supercombo.onnx, so its sha256 differs per
  build. The build (selfdrive/modeld/SConscript) writes driving_tinygrad.pkl.kova_build.json with the sha256 of the
  onnx and of the pkl it made; the name is looked up by the onnx sha256 (local-build), and only when the pkl modeld
  loaded has the sha256 that record names.

Stdlib only: the build runs this file as a script (`python3 model_names.py build-record <onnx> <pkl> <out>`).

KOVA kova_modelsel_impl_1202: build record 2 adds the tool (tinygrad commit) and builtAt (time stamp), records 1 still
read. A sha256 missing from model_names.json is also named from the model list (kovapilot/models/models_catalog.json).
"""
from __future__ import annotations

import functools
import hashlib
import json
import os
import re
import sys
import tempfile
from pathlib import Path
from typing import Any

TABLE_PATH = Path(__file__).with_name("model_names.json")
TABLE_VERSION = 1
BUILD_RECORD_VERSION = 2
BUILD_RECORD_VERSIONS = (1, 2)
BUILD_RECORD_SUFFIX = ".kova_build.json"
LOCAL_BUILD, EGPU_RELEASE = "local-build", "egpu-release"
SOURCES = (LOCAL_BUILD, EGPU_RELEASE)
# the file each source kind names: the onnx a local pkl is built from, the released big pkl itself
SOURCE_FILES = {LOCAL_BUILD: "driving_supercombo.onnx", EGPU_RELEASE: "big_driving_tinygrad.pkl"}
_SHA256 = re.compile(r"[0-9a-f]{64}")
_HASH_CHUNK = 1 << 20
_MAX_RECORD_BYTES = 4096


def is_sha256(value) -> bool:
  return isinstance(value, str) and _SHA256.fullmatch(value) is not None


def file_sha256(path) -> tuple[str, int]:
  """(sha256 hex, size) of a whole file."""
  digest = hashlib.sha256()
  size = 0
  buffer = bytearray(_HASH_CHUNK)
  view = memoryview(buffer)
  with open(path, "rb") as stream:
    while count := stream.readinto(buffer):
      digest.update(view[:count])
      size += count
  return digest.hexdigest(), size


# --- build record (written by the build, read once by modeld after a load) --------------------------------------
def build_record_path(pkl_path) -> Path:
  pkl_path = Path(pkl_path)
  return pkl_path.with_name(pkl_path.name + BUILD_RECORD_SUFFIX)


def _build_time() -> dict:
  """Time stamp of the build (API_DRAFT 8장 나); never claimed synced."""
  import datetime
  import time
  now = time.time()  # noqa: TID251 (a wall clock time stamp, null when the date is not valid)
  valid = datetime.datetime(2025, 2, 21) < datetime.datetime.fromtimestamp(now) < datetime.datetime(2035, 1, 1)
  try:
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip() or "unknown"
  except OSError:
    boot_id = "unknown"
  return {"unixMs": int(now * 1000) if valid else None, "unixSynced": False,
          "monotonicMs": time.monotonic_ns() // 1_000_000, "bootId": boot_id}


def write_build_record(onnx_path, pkl_path, out_path=None, tool_commit: str | None = None) -> dict:
  """Hash the onnx and the pkl built from it and write the record next to the pkl (atomically)."""
  onnx_path, pkl_path = Path(onnx_path), Path(pkl_path)
  out_path = build_record_path(pkl_path) if out_path is None else Path(out_path)
  onnx_sha, onnx_size = file_sha256(onnx_path)
  pkl_sha, pkl_size = file_sha256(pkl_path)
  commit = tool_commit if isinstance(tool_commit, str) and re.fullmatch(r"[0-9a-f]{40}", tool_commit) else None
  record = {"version": BUILD_RECORD_VERSION,
            "source": {"file": onnx_path.name, "sha256": onnx_sha, "size": onnx_size},
            "output": {"file": pkl_path.name, "sha256": pkl_sha, "size": pkl_size},
            "tool": {"name": "tinygrad", "commit": commit}, "builtAt": _build_time()}
  fd, tmp = tempfile.mkstemp(prefix=out_path.name + ".", dir=out_path.parent)
  try:
    with os.fdopen(fd, "w") as stream:
      json.dump(record, stream, indent=2)
      stream.write("\n")
    os.replace(tmp, out_path)
  except BaseException:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise
  return record


def _read_record(pkl_path):
  path = build_record_path(pkl_path)
  try:
    with open(path, "rb") as stream:
      raw = stream.read(_MAX_RECORD_BYTES + 1)
    if len(raw) > _MAX_RECORD_BYTES:
      return None
    record = json.loads(raw)
  except (OSError, ValueError):
    return None
  if not isinstance(record, dict) or record.get("version") not in BUILD_RECORD_VERSIONS:
    return None
  return record


def read_build_record(pkl_path) -> dict | None:
  """{"sourceSha256", "outputSha256", "tool", "builtAt"} of the build record (API_DRAFT hashLink.buildRecord), or None.
  tool and builtAt are null in a record 1."""
  record = _read_record(pkl_path)
  if record is None:
    return None
  source, output = record.get("source"), record.get("output")
  if not isinstance(source, dict) or not isinstance(output, dict) or not is_sha256(source.get("sha256")) or not is_sha256(output.get("sha256")):
    return None
  tool = record.get("tool") if isinstance(record.get("tool"), dict) else None
  built = record.get("builtAt") if isinstance(record.get("builtAt"), dict) else None
  return {"sourceSha256": source["sha256"], "outputSha256": output["sha256"],
          "tool": None if tool is None else f"{tool.get('name')}@{tool.get('commit')}", "builtAt": built}


def read_build_source(pkl_path, pkl_sha256: str | None) -> str | None:
  """sha256 of the onnx the pkl with this sha256 was built from, or None (no record, broken, or another build)."""
  if not is_sha256(pkl_sha256):
    return None
  record = _read_record(pkl_path)
  if record is None:
    return None
  source, output = record.get("source"), record.get("output")
  if not isinstance(source, dict) or not isinstance(output, dict):
    return None
  if output.get("file") != Path(pkl_path).name or output.get("sha256") != pkl_sha256:
    return None
  if source.get("file") != SOURCE_FILES[LOCAL_BUILD] or not is_sha256(source.get("sha256")):
    return None
  return source["sha256"]


# --- name table -------------------------------------------------------------------------------------------------
def _valid_entry(entry) -> bool:
  if not isinstance(entry, dict):
    return False
  if not isinstance(entry.get("displayName"), str) or not entry["displayName"].strip():
    return False
  if entry.get("source") not in SOURCES or entry.get("file") != SOURCE_FILES[entry["source"]]:
    return False
  if not is_sha256(entry.get("sha256")) or type(entry.get("size")) is not int or entry["size"] <= 0:
    return False
  if entry.get("modelId") is not None and not isinstance(entry["modelId"], str):
    return False
  evidence = entry.get("evidence")
  return isinstance(evidence, dict) and all(isinstance(evidence.get(key), str) and evidence[key]
                                            for key in ("kind", "repository", "commit", "title", "url"))


def parse_table(document) -> dict[tuple[str, str], dict[str, Any]]:
  """{(source, sha256): entry}. A broken table names nothing; a broken or doubled entry is left out."""
  if not isinstance(document, dict) or document.get("version") != TABLE_VERSION or not isinstance(document.get("models"), list):
    return {}
  table: dict[tuple[str, str], dict[str, Any]] = {}
  doubled = set()
  for entry in document["models"]:
    if not _valid_entry(entry):
      continue
    key = (entry["source"], entry["sha256"])
    if key in table:
      doubled.add(key)
    table[key] = entry
  for key in doubled:
    del table[key]
  return table


@functools.cache
def load_table(path: Path = TABLE_PATH) -> dict[tuple[str, str], dict[str, Any]]:
  """Read once per process (the Gateway answers every request from this)."""
  try:
    return parse_table(json.loads(Path(path).read_text()))
  except (OSError, ValueError):
    return {}


def _catalog_entry(source: str, sha256: str) -> dict[str, Any] | None:
  """An eGPU model of the model list (PLAN 6장 9): named the same way, by its sha256 only."""
  if source != EGPU_RELEASE:
    return None
  try:
    from openpilot.kovapilot.models.catalog import load_catalog
    entry = load_catalog().by_sha.get(sha256)
  except Exception:
    return None
  if entry is None or entry["target"] not in ("egpu", "jetson"):  # KOVA kova_jetlink_1218: Jetson big models are named too
    return None
  evidence = entry.get("evidence") or {}
  return {"displayName": entry["displayName"], "modelId": entry.get("checkpoint"), "source": EGPU_RELEASE,
          "file": SOURCE_FILES[EGPU_RELEASE], "sha256": sha256, "size": entry.get("sizeBytes"),
          "evidence": {"kind": "model-catalog", "repository": str(evidence.get("repository", "")),
                       "commit": str(evidence.get("commit", "")), "title": str(evidence.get("title", "")),
                       "url": "kovapilot/models/models_catalog.json", "catalogModelId": entry["modelId"]}}


def lookup(source: str, sha256: str | None, table: dict | None = None) -> dict[str, Any] | None:
  if source not in SOURCES or not is_sha256(sha256):
    return None
  explicit = table is not None
  table = load_table() if table is None else table
  found = table.get((source, sha256))
  if found is None and not explicit:
    found = _catalog_entry(source, sha256)
  return found


def main(argv: list[str]) -> int:
  tool_commit = None
  if len(argv) == 6 and argv[0] == "build-record" and argv[4] == "--tool-commit":
    tool_commit, argv = argv[5], argv[:4]
  if len(argv) == 4 and argv[0] == "build-record":
    # never fails the build: without a record the local model just shows no name
    try:
      write_build_record(argv[1], argv[2], argv[3], tool_commit)
    except Exception as e:
      print(f"kova model build record not written: {e!r}", file=sys.stderr)
      try:
        os.unlink(argv[3])
      except OSError:
        pass
    return 0
  print("usage: model_names.py build-record <onnx> <pkl> <out>", file=sys.stderr)
  return 2


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
