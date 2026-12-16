"""KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '3.A'): plannerd grew about 1.2 MB a minute on the car (log 00000828 12/16, 66 -> 236
MB): every KovaParamsStore() read and checked the bundled catalog again, and the check's visit() closure is a cycle only the garbage
collector frees (off in openpilot's realtime processes). Now the checked catalog is kept per file stamp (path, inode, mtime_ns, size of
kova_params.json and its schema), the cycle is broken, and the saved values are read at every values() as before.
KOVA: 카탈로그 검사는 파일 도장이 바뀔 때만·visit 고리 끊음·설정 값은 매번 읽음 — gc 끈 채 늘어남 0, 도장 바뀌면 다시 검사, 값은 바로 반영."""
import gc
import json
import os
import shutil
import tracemalloc
from copy import deepcopy

import pytest

from openpilot.kovapilot.config import kova_params as kp
from openpilot.kovapilot.config.kova_params import (CURVE_SLOWDOWN_KEY, KOVA_PARAMS_KEY, KovaParamsStore, KovaParamsValidationError,
                                                    load_bundled_catalog, validate_catalog)


class MemoryBackend:
  def __init__(self, value=None):
    self.value = deepcopy(value)

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY
    self.value = deepcopy(value)


@pytest.fixture
def catalog_files(tmp_path, monkeypatch):
  """A copy of the bundled catalog and schema the module reads from; the checked catalog forgotten (restored after)."""
  catalog = tmp_path / "kova_params.json"
  schema = tmp_path / "kova_params.schema.json"
  shutil.copyfile(kp.CATALOG_PATH, catalog)
  shutil.copyfile(kp.SCHEMA_PATH, schema)
  monkeypatch.setattr(kp, "CATALOG_PATH", catalog)
  monkeypatch.setattr(kp, "SCHEMA_PATH", schema)
  monkeypatch.setattr(kp, "_checked_catalog", None)
  return catalog, schema


@pytest.fixture
def check_calls(monkeypatch):
  calls = []
  real = kp.validate_catalog

  def counted(catalog):
    calls.append(1)
    return real(catalog)

  monkeypatch.setattr(kp, "validate_catalog", counted)
  return calls


def _touch(path, step_ns=1_000_000):
  st = os.stat(path)
  os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + step_ns))


def _gc_off_growth(make, n):
  """Run make() n times with the garbage collector off as in plannerd: (bytes still traced after, cycles the collector finds)."""
  was = gc.isenabled()
  gc.collect()
  gc.disable()
  tracemalloc.start()
  try:
    make()  # the first one may keep the checked catalog
    base = tracemalloc.get_traced_memory()[0]
    for _ in range(n):
      make()
    grown = tracemalloc.get_traced_memory()[0] - base
    found = gc.collect()
  finally:
    tracemalloc.stop()
    if was:
      gc.enable()
  return grown, found


def test_stores_made_with_gc_off_leave_nothing_behind():
  grown, found = _gc_off_growth(lambda: KovaParamsStore(MemoryBackend()).values(), 300)
  assert found == 0
  assert grown < 100_000


def test_checking_a_given_catalog_with_gc_off_leaves_no_cycle():
  catalog = load_bundled_catalog()
  grown, found = _gc_off_growth(lambda: KovaParamsStore(MemoryBackend(), catalog).values(), 100)
  assert found == 0
  assert grown < 100_000
  grown, found = _gc_off_growth(lambda: validate_catalog(catalog), 100)
  assert found == 0


def test_the_catalog_is_checked_once_per_file_stamp(catalog_files, check_calls):
  for _ in range(5):
    KovaParamsStore(MemoryBackend()).values()
    load_bundled_catalog()
  assert len(check_calls) == 1


def test_a_new_stamp_of_the_catalog_or_the_schema_checks_again(catalog_files, check_calls):
  catalog, schema = catalog_files
  KovaParamsStore(MemoryBackend())
  _touch(catalog)
  KovaParamsStore(MemoryBackend())
  assert len(check_calls) == 2
  _touch(schema)
  KovaParamsStore(MemoryBackend())
  assert len(check_calls) == 3
  KovaParamsStore(MemoryBackend())
  assert len(check_calls) == 3


def test_an_invalid_catalog_raises_as_before_at_every_store(catalog_files, check_calls):
  catalog, _ = catalog_files
  good = catalog.read_text(encoding="utf-8")
  KovaParamsStore(MemoryBackend())
  data = json.loads(good)
  data["schemaVersion"] = 2
  catalog.write_text(json.dumps(data), encoding="utf-8")
  _touch(catalog)
  for _ in range(2):
    with pytest.raises(KovaParamsValidationError, match="schemaVersion"):
      KovaParamsStore(MemoryBackend())
  # a dependency loop (the visit() check) raises as before too
  data = json.loads(good)
  first, second = data["settings"][0]["key"], data["settings"][1]["key"]
  data["settings"][0]["dependencies"] = [{"setting": second, "equals": data["settings"][1]["defaultValue"], "title": {"ko": "고리", "en": "loop"}}]
  data["settings"][1]["dependencies"] = [{"setting": first, "equals": data["settings"][0]["defaultValue"], "title": {"ko": "고리", "en": "loop"}}]
  catalog.write_text(json.dumps(data), encoding="utf-8")
  _touch(catalog, 2_000_000)
  with pytest.raises(KovaParamsValidationError, match="loop"):
    KovaParamsStore(MemoryBackend())
  catalog.write_text(good, encoding="utf-8")
  _touch(catalog, 3_000_000)
  assert KovaParamsStore(MemoryBackend()).values()[CURVE_SLOWDOWN_KEY] in (0, 1)


def test_the_kept_catalog_is_a_copy():
  first = load_bundled_catalog()
  first["settings"].clear()
  assert load_bundled_catalog()["settings"]
  store = KovaParamsStore(MemoryBackend())
  store.catalog()["settings"].clear()
  assert KovaParamsStore(MemoryBackend()).catalog()["settings"]


def test_a_saved_value_applies_at_the_next_read():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  before = store.values()[CURVE_SLOWDOWN_KEY]
  after = 1 - before
  store.update(CURVE_SLOWDOWN_KEY, after, 0, is_offroad=True, is_parked=True)
  assert store.values()[CURVE_SLOWDOWN_KEY] == after
  assert KovaParamsStore(backend).values()[CURVE_SLOWDOWN_KEY] == after
  # written by another process: the next read of a new store and of the same store has it at once
  state = backend.get(KOVA_PARAMS_KEY)
  state["values"][CURVE_SLOWDOWN_KEY] = before
  state["revision"] += 1
  backend.value = state
  assert KovaParamsStore(backend).values()[CURVE_SLOWDOWN_KEY] == before
  assert store.values()[CURVE_SLOWDOWN_KEY] == before
