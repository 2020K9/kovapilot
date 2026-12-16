"""KOVA kova_modelsel_impl_1202: the eGPU model list (kovapilot/models/models_catalog.json, catalog.py).

janpoo6427 2026-12-02 18:41 (2A·4A·7A): comma official eGPU models only are selectable, N16 is listed but not, and the
list is a file inside kovapilot.
KOVA: 모델 목록 시험(공식 모델만 고를 수 있음, N16은 보이기만)."""
import copy
import json
from pathlib import Path

from openpilot.kovapilot.models.catalog import CATALOG_PATH, load_catalog, parse_catalog
from openpilot.kovapilot.vehicle.model_names import EGPU_RELEASE, TABLE_PATH

MODELS_DIR = Path(__file__).resolve().parents[2] / "selfdrive" / "modeld" / "models"


def test_bundled_catalog_is_valid_and_has_the_three_models():
  catalog = load_catalog()
  assert catalog.valid and catalog.version
  # kova_up10_1215 4부: the bundled model is comma 1.0's Springbock (was Fairy Tale, no longer bundled); Light speed 2 stays listed
  assert [m["modelId"] for m in catalog.models] == ["springbock-165e00a3", "light-speed-2-b4dead3e", "n16-nav-52205044"]
  assert catalog.builtin["modelId"] == "springbock-165e00a3"
  ls2 = catalog.by_id["light-speed-2-b4dead3e"]
  assert ls2["source"]["url"].startswith("https://huggingface.co/") and ls2["source"]["url"].endswith(ls2["sha256"])
  assert ls2["sizeBytes"] == 767228907
  n16 = catalog.by_id["n16-nav-52205044"]
  assert n16["nav"] and n16["license"]["status"] == "unknown" and n16["runtime"]["status"] == "unverified"
  assert all(m["target"] == "egpu" for m in catalog.models)  # 7A


def test_builtin_entry_is_the_bundled_big_model():
  catalog = load_catalog()
  names = json.loads(TABLE_PATH.read_text())["models"]
  fairy = next(m for m in names if m["source"] == EGPU_RELEASE)
  assert (catalog.builtin["sha256"], catalog.builtin["sizeBytes"]) == (fairy["sha256"], fairy["size"])
  bundled = MODELS_DIR / "big_driving_tinygrad.pkl"
  raw = bundled.read_bytes()[:200] if bundled.stat().st_size < 1024 else None
  if raw is not None:  # a Git LFS pointer in a dev checkout
    assert f"oid sha256:{catalog.builtin['sha256']}".encode() in raw
  else:
    assert bundled.stat().st_size == catalog.builtin["sizeBytes"]


def test_broken_entries_are_left_out_and_a_broken_list_names_nothing():
  document = json.loads(CATALOG_PATH.read_text())
  good = parse_catalog(document)
  assert len(good.models) == 3
  bad_cases = []
  for change in (lambda e: e.update(sha256="x"), lambda e: e.update(modelId="light-speed-2-00000000"),
                 lambda e: e["source"].update(url="http://huggingface.co/x"),
                 lambda e: e["source"].update(url="https://evil.example/x"),
                 lambda e: e["source"].update(url="https://user:pw@huggingface.co/x"),
                 lambda e: e.update(target="phone"), lambda e: e.update(sizeBytes=-1), lambda e: e.update(nav="no")):
    broken = copy.deepcopy(document)
    change(broken["models"][1])
    bad_cases.append([m["modelId"] for m in parse_catalog(broken).models])
  assert all(ids == ["springbock-165e00a3", "n16-nav-52205044"] for ids in bad_cases)  # kova_up10_1215 4부: was fairy-tale-e62c2ae9
  doubled = copy.deepcopy(document)
  doubled["models"].append(copy.deepcopy(doubled["models"][1]))
  assert len(parse_catalog(doubled).models) == 3
  for broken in ({}, {"version": 2, "models": []}, {"version": 1, "models": {}}, []):
    catalog = parse_catalog(broken)
    assert not catalog.valid and catalog.models == []
  assert not load_catalog(Path("/nonexistent/models_catalog.json")).valid
