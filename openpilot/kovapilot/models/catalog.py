"""The eGPU driving model list (models_catalog.json, inside kovapilot; PLAN 6장 1, 정할 것 2A·4A·7A).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41). A broken list makes every model unselectable
(catalog_invalid); a broken entry is left out. Stdlib only.
KOVA: 모델 목록은 판 안 파일. 깨지면 모두 고를 수 없음(catalog_invalid), 깨진 항목은 뺌.
"""
from __future__ import annotations

import functools
import json
import re
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

CATALOG_PATH = Path(__file__).with_name("models_catalog.json")
CATALOG_VERSION = 1
TARGETS = ("egpu", "comma", "jetson")
SOURCE_KINDS = ("builtin", "comma-lfs", "github-release", "third-party")
LICENSE_STATES = ("known", "unknown")
RUNTIME_STATES = ("builtin", "same_tinygrad", "mismatch", "unverified", "jetlink")
WARP_STATES = ("same", "mismatch")
_SHA256 = re.compile(r"[0-9a-f]{64}")
_MODEL_ID = re.compile(r"[a-z0-9][a-z0-9-]{0,63}")


def is_sha256(value) -> bool:
  return isinstance(value, str) and _SHA256.fullmatch(value) is not None


class Catalog:
  def __init__(self, version: str | None, models: list[dict[str, Any]], valid: bool):
    self.version = version
    self.models = models
    self.valid = valid
    self.by_id = {m["modelId"]: m for m in models}
    self.by_sha = {m["sha256"]: m for m in models}

  @property
  def builtin(self) -> dict[str, Any] | None:
    return next((m for m in self.models if m["source"]["kind"] == "builtin"), None)


def _valid_entry(entry) -> bool:
  if not isinstance(entry, dict):
    return False
  if not isinstance(entry.get("modelId"), str) or _MODEL_ID.fullmatch(entry["modelId"]) is None:
    return False
  if not is_sha256(entry.get("sha256")) or not entry["modelId"].endswith("-" + entry["sha256"][:8]):
    return False
  for key in ("displayName", "version"):
    if not isinstance(entry.get(key), str) or not entry[key].strip():
      return False
  if entry.get("checkpoint") is not None and not isinstance(entry["checkpoint"], str):
    return False
  if entry.get("target") not in TARGETS:
    return False
  size = entry.get("sizeBytes")
  if size is not None and (type(size) is not int or size <= 0):
    return False
  source = entry.get("source")
  if not isinstance(source, dict) or source.get("kind") not in SOURCE_KINDS:
    return False
  host, url = source.get("host"), source.get("url")
  if host is not None and not isinstance(host, str):
    return False
  if url is not None:
    if not isinstance(url, str):
      return False
    parts = urlsplit(url)
    # only https, only the host the list names, no credentials in the address
    if parts.scheme != "https" or parts.hostname != host or parts.username or parts.password:
      return False
  if source["kind"] == "builtin" and (host is not None or url is not None):
    return False
  lic = entry.get("license")
  if not isinstance(lic, dict) or lic.get("status") not in LICENSE_STATES:
    return False
  if lic.get("name") is not None and not isinstance(lic["name"], str):
    return False
  if type(entry.get("nav")) is not bool or type(entry.get("retired")) is not bool:
    return False
  runtime = entry.get("runtime")
  if not isinstance(runtime, dict) or runtime.get("status") not in RUNTIME_STATES:
    return False
  if entry.get("warp") not in WARP_STATES:
    return False
  if "spec" in entry and (not isinstance(entry["spec"], str) or entry["spec"] != Path(entry["spec"]).name or not entry["spec"].endswith(".json")):
    return False
  if entry["target"] == "jetson" and not isinstance(entry.get("spec"), str):
    return False
  return True


def parse_catalog(document) -> Catalog:
  if (not isinstance(document, dict) or document.get("version") != CATALOG_VERSION or not isinstance(document.get("models"), list)
      or not isinstance(document.get("catalogVersion"), str)):
    return Catalog(None, [], False)
  models, seen_ids, seen_sha = [], set(), set()
  for entry in document["models"]:
    if not _valid_entry(entry) or entry["modelId"] in seen_ids or entry["sha256"] in seen_sha:
      continue
    seen_ids.add(entry["modelId"])
    seen_sha.add(entry["sha256"])
    models.append(entry)
  builtins = [m for m in models if m["source"]["kind"] == "builtin"]
  return Catalog(document["catalogVersion"], models, len(builtins) <= 1)


@functools.cache
def load_catalog(path: Path = CATALOG_PATH) -> Catalog:
  try:
    return parse_catalog(json.loads(Path(path).read_text()))
  except (OSError, ValueError):
    return Catalog(None, [], False)
