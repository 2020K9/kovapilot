"""Device-local management of PIN-paired KovaLink owners (no network API)."""

import argparse
import fcntl
import json
import os
import re
import secrets
import stat
import tempfile
from contextlib import suppress
from datetime import UTC, datetime
from pathlib import Path

from openpilot.kovapilot.gateway import DEVICE_PACKAGES
from openpilot.kovapilot.gateway.auth_generation import GENERATION_FILE, AuthGeneration, written_generation

OWNER_FILE = "owner.sha256"  # Keep the legacy path, including for an offline identity reset.
# KOVA kova_kovaweb_1216_fix2 [인증 고침 A1]: KovaLink read-only tokens (kovaweb '앱 연결') in the same form, next to the owners
READER_FILE = "kovalink_readers.json"
HEX = re.compile(r"[0-9a-f]{64}")


class OwnerRegistry:
  def __init__(self, path: Path, generation: AuthGeneration | None = None):
    self.path = path
    # KOVA kova_kovaweb_1216_fix2 [인증 고침 A3]: an entry counts in its own generation only (no field: 0, made before it
    # existed); the generation file is next to this one unless the gateway hands its own (gateway/auth_generation.py)
    self.generation = generation if generation is not None else AuthGeneration(path.parent / GENERATION_FILE)

  def _read(self):
    try:
      fd = os.open(self.path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
      return {}
    with os.fdopen(fd, encoding="ascii") as f:
      st = os.fstat(f.fileno())
      if not stat.S_ISREG(st.st_mode) or st.st_uid != os.geteuid() or st.st_mode & 0o077:
        raise ValueError("unsafe owner record")
      raw = f.read().strip()
    if HEX.fullmatch(raw):
      return {"legacy": {"digest": raw, "registered": "unknown", "label": ""}}
    doc = json.loads(raw)
    if not isinstance(doc, dict) or doc.get("version") != 1 or not isinstance(doc.get("owners"), dict):
      raise ValueError("invalid owner registry")
    owners = doc["owners"]
    for ident, entry in owners.items():
      if (not re.fullmatch(r"legacy|[0-9a-f]{16}", ident) or not isinstance(entry, dict)
          or not all(isinstance(entry.get(k), str) for k in ("digest", "registered", "label")) or not HEX.fullmatch(entry["digest"])
          or ("generation" in entry and (type(entry["generation"]) is not int or entry["generation"] < 0))):
        raise ValueError("invalid owner entry")
    return owners

  def digests(self):
    try:
      # KOVA kova_kovaweb_1216_fix2 [인증 고침 A3]: only the entries of the current generation (an unreadable generation: none)
      current = self.generation.current()
      return tuple(bytes.fromhex(entry["digest"]) for entry in self._read().values() if entry.get("generation", 0) == current)
    except (ValueError, OSError):
      return ()  # Unreadable credentials never authorize a request.

  def _update(self, change, *, clear=False):
    directory = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
      fcntl.flock(directory, fcntl.LOCK_EX)  # Stable inode across atomic renames; includes the local management process.
      owners = {} if clear else self._read()
      change(owners)
      fd, name = tempfile.mkstemp(dir=self.path.parent, prefix=".owner.")
      try:
        with os.fdopen(fd, "w", encoding="ascii") as f:
          json.dump({"version": 1, "owners": owners}, f)
          f.flush()
          os.fsync(f.fileno())
        os.replace(name, self.path)
        os.fsync(directory)
      finally:
        with suppress(FileNotFoundError):
          os.unlink(name)
    finally:
      os.close(directory)

  def register(self, digest, replace=False, previous=None, label="", expected_generation=None):
    """KOVA kova_kovaweb_1216_fix3 [인증 고침 A6]: expected_generation - the generation the credential was authorized in (an app
    code's): compared and written under this folder's lock (bump() takes the same), GenerationChanged when a recovery came in
    between - nothing written. None: the current generation (as before)."""
    def add(owners):
      generation = written_generation(self.generation, expected_generation)  # KOVA fix2 A3 · fix3 A6 (unreadable: nothing written)
      if any(e["digest"] == digest.hex() for e in owners.values()):
        raise ValueError("duplicate owner")
      if previous is not None:
        for entry in owners.values():
          if entry["digest"] == previous.hex():
            entry["digest"] = digest.hex()
            entry["generation"] = generation
            return  # Same authorized phone: rotate in place, retaining its ID and label.
        raise ValueError("previous owner no longer registered")
      ident = secrets.token_hex(8)
      if ident in owners:
        raise ValueError("duplicate identifier")
      if replace:
        owners.clear()
      owners[ident] = {"registered": datetime.now(UTC).isoformat(timespec="seconds"),
                       "label": "".join(ch for ch in label if ch.isprintable())[:60], "digest": digest.hex(), "generation": generation}
    self._update(add)

  def clear(self):
    """KOVA kova_kovaweb_1216 (D2): every owner goes, for the recovery registration of kovaweb after a correct comma-screen code
    only (nothing is cleared before that). KOVA: 분실 복구 재등록 때만 전부 지움."""
    self._update(lambda owners: owners.clear(), clear=True)

  def manage(self, action, ident=None, label=None):
    if action == "list":
      for key, entry in self._read().items():
        print(key, entry["registered"], json.dumps(entry["label"], ensure_ascii=False), sep="\t")
      return

    def change(owners):
      if action == "clear":
        owners.clear()
      elif ident not in owners:
        raise ValueError("unknown owner ID")
      elif action == "revoke":
        del owners[ident]
      elif action == "label" and label and len(label) <= 60 and label.isprintable():
        owners[ident]["label"] = label
      else:
        raise ValueError("invalid action or label")
    self._update(change, clear=action == "clear")


def main(argv=None):
  parser = argparse.ArgumentParser(description=__doc__)
  actions = parser.add_subparsers(dest="action", required=True)
  actions.add_parser("list")
  label = actions.add_parser("label")
  label.add_argument("id")
  label.add_argument("name")
  actions.add_parser("revoke").add_argument("id")
  actions.add_parser("clear").add_argument("--all", required=True, action="store_true")
  args = parser.parse_args(argv)
  try:
    OwnerRegistry(DEVICE_PACKAGES.parent / "identity" / OWNER_FILE).manage(args.action, getattr(args, "id", None), getattr(args, "name", None))
  except (OSError, ValueError):
    parser.exit(1, "Owner management failed. Check the record, ID, permissions and arguments.\n")


if __name__ == "__main__":
  main()
