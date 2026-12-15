#!/usr/bin/env python3
"""Export the KovaParams settings of this comma into a share file (kova_settingsfix_1204, janpoo 2026-12-04 14:14).

Reads only: nothing is written to Params. The share file holds the values only, never the KovaParams file itself:
  {"format": "kova-settings", "formatVersion": 1, "schemaVersion": <definition>, "exportedAt": <local time>,
   "gitCommit": <GitCommit when known>, "values": {<key>: <value>, ...}}
Every setting of the KovaParams store is in it; the revision and the settings kept elsewhere (openpilot longitudinal control,
automatic updates) are not. When the saved settings cannot be read nothing is written and it ends with an error.
Another comma takes the file with kova_params_import.py (a preview first).

On the comma (vehicle on or off, nothing changes):
  cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/kovapilot/kova_params_export.py /data/kova_settings.json
"""
import argparse
import datetime
import json
import os
import sys
import tempfile
from pathlib import Path
from typing import Any

FORMAT = "kova-settings"
FORMAT_VERSION = 1


def share_document(params: Any, *, now: datetime.datetime | None = None) -> dict[str, Any]:
  """The share file content from these Params (raises KovaParamsError when the saved settings cannot be read)."""
  from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend

  store = KovaParamsStore(ParamsKovaParamsBackend(params))
  values = store.values()  # the KovaParams values only: the settings kept in other Params are not in the store
  document: dict[str, Any] = {
    "format": FORMAT,
    "formatVersion": FORMAT_VERSION,
    "schemaVersion": store.document()["schemaVersion"],
    "exportedAt": (now or datetime.datetime.now().astimezone()).isoformat(timespec="seconds"),
  }
  try:
    commit = params.get("GitCommit")
  except Exception:
    commit = None
  if isinstance(commit, bytes):
    commit = commit.decode(errors="replace")
  if isinstance(commit, str) and commit:
    document["gitCommit"] = commit
  document["values"] = dict(sorted(values.items()))
  return document


def write_share_file(document: dict[str, Any], path: Path) -> None:
  """Whole or nothing: a temporary file next to it, then renamed."""
  path.parent.mkdir(parents=True, exist_ok=True)
  with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, prefix=f".{path.name}.", delete=False) as file:
    json.dump(document, file, ensure_ascii=False, indent=2)
    file.write("\n")
    temporary = Path(file.name)
  os.replace(temporary, path)


def main(argv: list[str] | None = None, params: Any = None) -> int:
  parser = argparse.ArgumentParser(description="Export the KOVA settings (KovaParams values) into a share file")
  parser.add_argument("output", type=Path, help="the share file to write (json)")
  parser.add_argument("--force", action="store_true", help="replace an existing file")
  args = parser.parse_args(argv)
  if args.output.exists() and not args.force:
    print(f"{args.output} already exists (--force replaces it)", file=sys.stderr)
    return 2
  from openpilot.kovapilot.config.kova_params import KovaParamsError

  if params is None:
    from openpilot.common.params import Params
    params = Params()
  try:
    document = share_document(params)
  except KovaParamsError as error:
    print(f"the saved settings cannot be read, nothing written: {error}", file=sys.stderr)
    return 1
  write_share_file(document, args.output)
  print(f"{len(document['values'])} settings written to {args.output} (schemaVersion {document['schemaVersion']})")
  return 0


if __name__ == "__main__":
  sys.exit(main())
