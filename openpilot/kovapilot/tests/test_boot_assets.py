from pathlib import Path
import hashlib

import pytest

from tools import ensure_boot_assets as assets


@pytest.mark.parametrize("initial", ["pointer", "missing", "truncated", "same-size-corrupt", "valid"])
def test_boot_checks_and_repairs_tracked_models(tmp_path, monkeypatch, initial):
  name = sorted(assets.MODELS)[0]
  target = tmp_path / name
  target.parent.mkdir(parents=True)
  data = b"onnx fixture" * 200
  oid = hashlib.sha256(data).hexdigest()
  content = {
    "pointer": assets.lfs.pointer(oid, len(data)),
    "truncated": data[:-1],
    "same-size-corrupt": b"x" * len(data),
    "valid": data,
  }.get(initial)
  if content is not None:
    target.write_bytes(content)
  cache = tmp_path / "cache"
  cache.write_bytes(data)
  downloads = []

  def download(expected_oid, size, verify_cached):
    assert (expected_oid, size, verify_cached) == (oid, len(data), True)
    downloads.append(expected_oid)
    return cache

  monkeypatch.setattr(assets, "ROOT", tmp_path)
  monkeypatch.setattr(assets, "index_modes", lambda: {name: 0o644})
  monkeypatch.setattr(assets.lfs, "pointers_for_index", lambda: {(oid, len(data)): [name, "openpilot/selfdrive/modeld/models/big_model.pkl"]})
  monkeypatch.setattr(assets.lfs, "parallel", lambda func, args: [func(*arg) for arg in args])
  monkeypatch.setattr(assets.lfs, "download_one", download)
  monkeypatch.setattr(assets.lfs, "git", lambda *args, **kwargs: (
    assets.lfs.pointer(oid, len(data)) if args[0] == "show" else assets.lfs.FILTER_PROCESS.encode()))
  assets.ensure_boot_assets()
  assets.verify_model(target)
  assets.ensure_boot_assets()
  assert target.read_bytes() == data
  assert downloads == ([] if initial == "valid" else [oid])
  assert not (target.parent / "big_model.pkl").exists()


def test_failed_repair_preserves_existing_file(tmp_path, monkeypatch):
  monkeypatch.setattr(assets, "ROOT", tmp_path)
  updater = tmp_path / assets.UPDATER
  updater.parent.mkdir(parents=True)
  updater.write_bytes(b"original")
  cache = tmp_path / "untrusted"
  cache.write_bytes(b"bad replacement")
  monkeypatch.setattr(assets.lfs, "download_one", lambda *a, **kw: cache)
  with pytest.raises(RuntimeError, match="SHA-256"):
    assets.materialize("0" * 64, cache.stat().st_size, [(updater, 0o755)])
  assert updater.read_bytes() == b"original"


def test_boot_download_replaces_same_size_corrupt_cache(tmp_path, monkeypatch):
  data = b"valid cache payload"
  oid = hashlib.sha256(data).hexdigest()
  monkeypatch.setattr(assets.lfs, "STORE", tmp_path / "store")
  monkeypatch.setattr(assets.lfs, "GIT_DIR", tmp_path)
  obj = assets.lfs.object_path(oid)
  obj.parent.mkdir(parents=True)
  obj.write_bytes(b"X" * len(data))

  def download(expected_oid, size, path: Path):
    assert (expected_oid, size) == (oid, len(data))
    path.write_bytes(data)

  monkeypatch.setattr(assets.lfs, "download_http", download)
  assert assets.lfs.download_one(oid, len(data), verify_cached=True).read_bytes() == data
