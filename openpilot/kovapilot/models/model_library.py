"""Stored eGPU driving models and the selection modeld loads (PLAN 6장 2·5, 정할 것 6A).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41):
  <root>/<sha256>/big_driving_tinygrad.pkl   a downloaded model whose sha256 was checked (verified.json next to it)
  <root>/active.json                         the model modeld loads from its next start; absent = the bundled file
At most three models are kept (now, previous, next); the bundled model is never touched (the last fallback).
active.json is changed only offroad with modeld stopped (model_apply.py), so a running modeld never sees a change.
No third-party import: modeld (selfdrive/modeld/helpers.py) reads active.json at its start.
KOVA: 받은 모델 저장소와 modeld가 다음에 올릴 모델 가리킴(active.json). 3개만 보관, 판에 든 기본 모델은 안 건드림.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import tempfile
from pathlib import Path

MODEL_FILE = "big_driving_tinygrad.pkl"
VERIFIED_FILE = "verified.json"
ACTIVE_FILE = "active.json"
PARTIAL_DIR = "partial"
ACTIVE_VERSION = 1
MAX_STORED_MODELS = 3
# the loggerd deleter keeps 5 GiB free (system/loggerd/deleter.py); a model download leaves that plus 256 MiB
RESERVE_BYTES = 5 * 1024 ** 3 + 256 * 1024 ** 2
_SHA256 = re.compile(r"[0-9a-f]{64}")
_MAX_SMALL_FILE = 64 * 1024


def default_root() -> Path:
  override = os.environ.get("KOVA_MODELS_DIR")
  if override:
    return Path(override)
  try:
    from openpilot.common.hardware import PC
  except Exception:
    PC = not Path("/data").is_dir()
  if PC:
    from openpilot.common.hardware.hw import Paths
    return Path(Paths.comma_home()) / "kova_models"
  return Path("/data/kova_models")


def is_sha256(value) -> bool:
  return isinstance(value, str) and _SHA256.fullmatch(value) is not None


def atomic_write_json(path: Path, document) -> None:
  """Write the whole file or nothing (temp file, fsync, rename, fsync of the folder)."""
  path = Path(path)
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp = tempfile.mkstemp(prefix="." + path.name + ".", dir=path.parent)
  try:
    with os.fdopen(fd, "w") as stream:
      json.dump(document, stream, separators=(",", ":"), sort_keys=True)
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(tmp, path)
  except BaseException:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise
  try:
    dir_fd = os.open(path.parent, os.O_RDONLY)
    try:
      os.fsync(dir_fd)
    finally:
      os.close(dir_fd)
  except OSError:
    pass


def read_small_json(path: Path, limit: int = _MAX_SMALL_FILE):
  """The JSON in a small file, or None when it is missing, too big or broken."""
  try:
    with open(path, "rb") as stream:
      raw = stream.read(limit + 1)
  except OSError:
    return None
  if len(raw) > limit:
    return None
  try:
    return json.loads(raw)
  except ValueError:
    return None


# --- the selection modeld loads ------------------------------------------------------------------------------------
def read_active(root: Path | None = None) -> dict | None:
  """{"sha256", "modelId"} of the selected downloaded model, or None for the bundled model (also when broken)."""
  root = default_root() if root is None else Path(root)
  document = read_small_json(root / ACTIVE_FILE)
  if not isinstance(document, dict) or document.get("version") != ACTIVE_VERSION or not is_sha256(document.get("sha256")):
    return None
  model_id = document.get("modelId")
  return {"sha256": document["sha256"], "modelId": model_id if isinstance(model_id, str) else None}


def selected_big_model(bundled: Path, root: Path | None = None) -> tuple[Path, str | None]:
  """(file modeld loads as the big model, sha256 it must have or None for the bundled file). A missing selected
  file is still returned: modeld then reports it not built and runs the comma model (never another big model)."""
  try:
    active = read_active(root)
  except Exception:
    active = None
  if active is None:
    return Path(bundled), None
  # KOVA kova_up10_1215 4부 (janpoo 12/16 08:45:19 '모델도 새 모델을 썼으면해'): a stored model the shipped list marks runtime 'mismatch'
  # (built for another tinygrad: comma 1.0's tinygrad 9ae5c0bd cannot unpickle the ec91b74b models) is not loaded - the bundled model
  # (Springbock) runs, instead of a failed load, the onroad retry and the small model at every ignition.
  # KOVA: 다른 tinygrad 로 만든 저장 모델(목록 'mismatch')은 안 올리고 판에 든 큰 모델(Springbock)로.
  if runtime_mismatch(active["sha256"]):
    return Path(bundled), None
  root = default_root() if root is None else Path(root)
  return model_path(root, active["sha256"]), active["sha256"]


def selected_target(root: Path | None = None) -> str:
  """The target of the model active.json names ('egpu' for the bundled one or an unlisted file). Never raises."""
  try:
    active = read_active(root)
    if active is None:
      return "egpu"
    from openpilot.kovapilot.models.catalog import load_catalog
    entry = load_catalog().by_sha.get(active["sha256"])
    return entry["target"] if entry is not None else "egpu"
  except Exception:
    return "egpu"


def runtime_mismatch(sha256: str) -> bool:
  """The shipped model list (models_catalog.json) has this model for another tinygrad (runtime status 'mismatch'). Never raises."""
  try:
    from openpilot.kovapilot.models.catalog import load_catalog
    entry = next((m for m in load_catalog().models if m["sha256"] == sha256), None)
    return entry is not None and entry["runtime"]["status"] == "mismatch"
  except Exception:
    return False


def write_active(root: Path, sha256: str | None, model_id: str | None) -> None:
  """Point modeld at a stored model (or back at the bundled one with None). Offroad only (model_apply.py)."""
  root = Path(root)
  if sha256 is None:
    try:
      os.unlink(root / ACTIVE_FILE)
    except FileNotFoundError:
      pass
    return
  if not is_sha256(sha256):
    raise ValueError("sha256")
  atomic_write_json(root / ACTIVE_FILE, {"version": ACTIVE_VERSION, "sha256": sha256, "modelId": model_id})


# --- stored models ------------------------------------------------------------------------------------------------
def model_dir(root: Path, sha256: str) -> Path:
  if not is_sha256(sha256):
    raise ValueError("sha256")
  return Path(root) / sha256


def model_path(root: Path, sha256: str) -> Path:
  return model_dir(root, sha256) / MODEL_FILE


def partial_path(root: Path, sha256: str) -> Path:
  if not is_sha256(sha256):
    raise ValueError("sha256")
  return Path(root) / PARTIAL_DIR / f"{sha256}.part"


def _identity(path: Path) -> dict | None:
  try:
    st = os.stat(path)
  except OSError:
    return None
  return {"size": st.st_size, "mtimeNs": st.st_mtime_ns, "ino": st.st_ino}


def mark_verified(root: Path, sha256: str) -> None:
  identity = _identity(model_path(root, sha256))
  if identity is None:
    raise FileNotFoundError(model_path(root, sha256))
  atomic_write_json(model_dir(root, sha256) / VERIFIED_FILE, {"version": 1, "sha256": sha256, **identity})


def is_verified(root: Path, sha256: str, size: int | None = None) -> bool:
  """The stored file is the one whose sha256 was checked (same size, inode and mtime as then)."""
  try:
    marker = read_small_json(model_dir(root, sha256) / VERIFIED_FILE)
    identity = _identity(model_path(root, sha256))
  except ValueError:
    return False
  if not isinstance(marker, dict) or identity is None or marker.get("sha256") != sha256:
    return False
  if any(marker.get(k) != identity[k] for k in identity):
    return False
  return size is None or identity["size"] == size


def stored_models(root: Path) -> list[str]:
  try:
    return sorted(p.name for p in Path(root).iterdir() if p.is_dir() and not p.is_symlink() and is_sha256(p.name))
  except OSError:
    return []


def partial_bytes(root: Path, sha256: str) -> int:
  try:
    return os.stat(partial_path(root, sha256)).st_size
  except OSError:
    return 0


def models_bytes(root: Path) -> int:
  total = 0
  for sha in stored_models(root):
    try:
      total += os.stat(model_path(root, sha)).st_size
    except OSError:
      pass
  return total


def free_bytes(root: Path) -> int:
  root = Path(root)
  probe = root
  while not probe.exists() and probe != probe.parent:
    probe = probe.parent
  return shutil.disk_usage(probe).free


def remove_model(root: Path, sha256: str) -> None:
  directory = model_dir(root, sha256)
  if directory.is_symlink():
    directory.unlink()
  elif directory.is_dir():
    shutil.rmtree(directory)


def remove_partial(root: Path, sha256: str) -> None:
  for path in (partial_path(root, sha256), partial_path(root, sha256).with_suffix(".part.json")):
    try:
      os.unlink(path)
    except FileNotFoundError:
      pass


def cleanup(root: Path, protected: set[str], keep: int = MAX_STORED_MODELS) -> list[str]:
  """Remove stored models nobody needs (offroad only). protected: now, previous, next, the job and the trial.
  Returns the removed sha256."""
  removed = []
  for sha in stored_models(root):
    if sha in protected:
      continue
    remove_model(root, sha)
    removed.append(sha)
  left = stored_models(root)
  # never more than `keep`: protected ones are at most now, previous and next
  for sha in left[keep:]:
    if sha not in protected:
      remove_model(root, sha)
      removed.append(sha)
  try:
    for part in (Path(root) / PARTIAL_DIR).iterdir():
      name = part.name.split(".", 1)[0]
      if is_sha256(name) and name not in protected:
        part.unlink()
  except OSError:
    pass
  return removed
