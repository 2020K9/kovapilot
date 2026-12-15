"""KOVA kova_cpu50_1202: CachedKovaValues and read_auto_cruise give what KovaParamsStore(...).values() gives, and decode the
saved settings again only when the saved bytes changed."""
import json

import pytest

from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise
from openpilot.kovapilot.config.kova_params import (AUTO_CRUISE_KEY, KOVA_PARAMS_KEY, KovaParamsStore, KovaParamsValidationError,
                                                     ParamsKovaParamsBackend)


class FileParams:
  """Like Params for the saved KovaParams: one file, written by rename, decoded on every get()."""

  def __init__(self, path):
    self.path = path
    self.gets = 0

  def get_param_path(self, key=""):
    return str(self.path if key == KOVA_PARAMS_KEY else self.path.parent / key)

  def get(self, key, block=False, return_default=False):
    if key != KOVA_PARAMS_KEY:
      return None
    self.gets += 1
    try:
      return json.loads(self.path.read_bytes())
    except FileNotFoundError:
      return None

  def put(self, key, value, block=False):
    temporary = self.path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value))
    temporary.replace(self.path)


def state(auto_cruise, revision=0, schema=1):
  return {"schemaVersion": schema, "revision": revision, "values": {AUTO_CRUISE_KEY: auto_cruise}}


def store_values(params):
  return KovaParamsStore(ParamsKovaParamsBackend(params)).values()


def test_same_values_after_every_write_of_the_same_size(tmp_path):
  params = FileParams(tmp_path / KOVA_PARAMS_KEY)
  cached = kova_params_cache.CachedKovaValues(params)
  for value in (0, 1, 0, 1, 1, 0):
    params.put(KOVA_PARAMS_KEY, state(value))  # same length every time, written within the same millisecond
    assert cached.values() == store_values(params)
    assert read_auto_cruise(params) is (value == 1)


def test_decodes_only_when_the_saved_bytes_change(tmp_path):
  params = FileParams(tmp_path / KOVA_PARAMS_KEY)
  params.put(KOVA_PARAMS_KEY, state(1))
  cached = kova_params_cache.CachedKovaValues(params)
  first = cached.values()
  gets = params.gets
  for _ in range(5):
    assert cached.values() == first
  assert params.gets == gets
  params.put(KOVA_PARAMS_KEY, state(0, revision=1))
  assert cached.values()[AUTO_CRUISE_KEY] == 0
  assert params.gets == gets + 1


def test_missing_file_gives_the_defaults(tmp_path):
  params = FileParams(tmp_path / KOVA_PARAMS_KEY)
  cached = kova_params_cache.CachedKovaValues(params)
  assert cached.values() == store_values(params)
  params.put(KOVA_PARAMS_KEY, state(0))
  assert cached.values() == store_values(params)


def test_params_without_a_path_are_decoded_every_call():
  saved = {"value": state(1)}
  params = type("Plain", (), {"get": lambda self, key, **kwargs: saved["value"] if key == KOVA_PARAMS_KEY else None})()
  cached = kova_params_cache.CachedKovaValues(params)
  assert cached.values()[AUTO_CRUISE_KEY] == 1
  saved["value"] = state(0)
  assert cached.values()[AUTO_CRUISE_KEY] == 0
  assert read_auto_cruise(params) is False


def test_catalog_change_makes_the_store_again(tmp_path, monkeypatch):
  params = FileParams(tmp_path / KOVA_PARAMS_KEY)
  made = []
  real = kova_params_cache.KovaParamsStore
  monkeypatch.setattr(kova_params_cache, "KovaParamsStore", lambda backend: made.append(1) or real(backend))
  stamp = [(1, 1, 1)]
  monkeypatch.setattr(kova_params_cache, "_catalog_stamp", lambda: stamp[0])
  cached = kova_params_cache.CachedKovaValues(params)
  cached.values()
  cached.values()
  assert len(made) == 1
  stamp[0] = (1, 2, 1)
  cached.values()
  assert len(made) == 2


def test_invalid_saved_settings_raise_like_the_store(tmp_path):
  params = FileParams(tmp_path / KOVA_PARAMS_KEY)
  params.put(KOVA_PARAMS_KEY, state(1, schema=2))
  cached = kova_params_cache.CachedKovaValues(params)
  with pytest.raises(KovaParamsValidationError):
    store_values(params)
  with pytest.raises(KovaParamsValidationError):
    cached.values()
  assert read_auto_cruise(params) is False
  params.put(KOVA_PARAMS_KEY, state(1))
  assert cached.values() == store_values(params)


def test_returned_values_are_a_copy(tmp_path):
  params = FileParams(tmp_path / KOVA_PARAMS_KEY)
  params.put(KOVA_PARAMS_KEY, state(1))
  cached = kova_params_cache.CachedKovaValues(params)
  cached.values()[AUTO_CRUISE_KEY] = 5
  assert cached.values()[AUTO_CRUISE_KEY] == 1
