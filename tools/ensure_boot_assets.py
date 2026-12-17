#!/usr/bin/env python3
"""Verify or restore the LFS files needed to build and boot on the device."""
import argparse
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import lfs

MODELS = frozenset(f"openpilot/selfdrive/modeld/models/{name}.onnx" for name in ("dmonitoring_model", "driving_supercombo"))
UPDATER = "openpilot/common/hardware/comma/updater"
ASSET_DIRS = ("openpilot/selfdrive/assets/", "openpilot/selfdrive/ui/")


def index_modes():
  modes = {}
  for entry in filter(None, lfs.git("ls-files", "--stage", "-z").split(b"\0")):
    metadata, path = entry.split(b"\t", 1)
    mode, _, stage = metadata.split()
    if stage == b"0":
      modes[os.fsdecode(path)] = int(mode, 8) & 0o777
  return modes


def verify(path, oid, size, mode):
  try:
    info = path.lstat()
  except FileNotFoundError:
    return False
  return (stat.S_ISREG(info.st_mode) and info.st_size == size
          and (not (mode & stat.S_IXUSR) or bool(info.st_mode & stat.S_IXUSR))
          and lfs.hash_file(path) == oid)


def materialize(oid, size, paths):
  try:
    source = lfs.download_one(oid, size, verify_cached=True)
    for path, mode in paths:
      path.parent.mkdir(parents=True, exist_ok=True)
      with tempfile.TemporaryDirectory(prefix=f".{path.name}-", dir=path.parent) as directory:
        temp = Path(directory) / "verified"
        shutil.copyfile(source, temp)
        temp.chmod(mode)
        if not verify(temp, oid, size, mode):
          raise RuntimeError("restored file failed size, SHA-256, or executable validation")
        temp.replace(path)
  except (OSError, RuntimeError) as error:
    names = ", ".join(str(path.relative_to(ROOT)) for path, _ in paths)
    raise RuntimeError(f"{names} ({size} bytes, SHA-256 {oid}): {error}") from error


def ensure_boot_assets():
  modes = index_modes()
  missing = {}
  for (oid, size), names in lfs.pointers_for_index().items():
    for name in names:
      if name not in MODELS and name != UPDATER and not name.startswith(ASSET_DIRS):
        continue
      relative = Path(name)
      if any((ROOT / part).is_symlink() for part in relative.parents):
        raise RuntimeError(f"{name}: symbolic link in asset directory")
      path = ROOT / relative
      if not verify(path, oid, size, modes[name]):
        missing.setdefault((oid, size), []).append((path, modes[name]))
  if missing:
    print(f"Restoring {sum(map(len, missing.values()))} boot assets...", flush=True)
    lfs.parallel(materialize, [(oid, size, paths) for (oid, size), paths in missing.items()])
    if lfs.git("config", "--get", "filter.lfs.process", check=False).strip() != lfs.FILTER_PROCESS.encode():
      lfs.install()


def verify_model(filename):
  path = Path(filename).absolute()
  name = path.relative_to(ROOT).as_posix()
  if name not in MODELS:
    raise RuntimeError(f"{name}: unknown build model")
  pointer = lfs.parse_pointer(lfs.git("show", f":{name}", check=False))
  if pointer is not None and not verify(path, *pointer, 0o644):
    oid, size = pointer
    raise RuntimeError(f"{name}: expected a verified ONNX ({size} bytes, SHA-256 {oid}). Run python3 tools/ensure_boot_assets.py")
  if not path.is_file() or path.stat().st_size <= 1024:
    raise RuntimeError(f"{name}: missing or incomplete ONNX")


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--verify-model", metavar="PATH")
  args = parser.parse_args()
  try:
    if lfs.ROOT != ROOT:
      raise RuntimeError("run from the checkout root")
    if args.verify_model:
      verify_model(args.verify_model)
    else:
      ensure_boot_assets()
  except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
    sys.exit(f"Boot asset verification failed: {error}")


if __name__ == "__main__":
  main()
