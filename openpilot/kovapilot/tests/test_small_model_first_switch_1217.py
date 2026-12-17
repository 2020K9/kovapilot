"""kova_smallfirst_1217 (8): the small model first switch (labs.small_model_first) - off by default, under the labs switch, read
once by modeld and selfdrived, a KovaLink row 'off' at 0 (kova_params.json one definition, config/setting_conditions.py one judgement).
KOVA: 작은 모델 먼저 스위치 — 기본 끔·실험실 아래·시동 때 한 번 읽음·끔이면 링크 줄 꺼짐.
"""
from copy import deepcopy
from pathlib import Path

import pytest

from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, load_bundled_catalog
from openpilot.kovapilot.models import small_first as sf

OP = Path(__file__).resolve().parents[2]
KEY = sf.SMALL_MODEL_FIRST_KEY


class FakeParams:
  """Params with the saved KovaParams only (as test_settings_structure.FakeParams)."""

  def __init__(self, values=None, broken=False):
    self.value = None if values is None else {"schemaVersion": 1, "revision": 1, "values": dict(values)}
    self.broken = broken

  def get(self, key, *args, **kwargs):
    if key != KOVA_PARAMS_KEY:
      return None
    return {"schemaVersion": 999} if self.broken else deepcopy(self.value)

  def get_bool(self, key, *args, **kwargs):
    return False


@pytest.fixture(autouse=True)
def fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def test_the_definition():
  setting = next(s for s in load_bundled_catalog()["settings"] if s["key"] == KEY)
  assert setting["defaultValue"] == 0 and setting["offValue"] == 0 and setting["options"] == [0, 1] and setting["control"] == "switch"
  assert setting["groupId"] == "labs" and setting["order"] == 103
  assert [d["setting"] for d in setting["dependencies"]] == ["labs.enabled"] and setting["dependencies"][0]["equals"] == 1
  assert setting["readers"] == ["openpilot.kovapilot.models.small_first"]
  assert setting["applyPolicy"] == "restart" and setting["applyTiming"] == "reboot" and setting["risk"] == "control"
  assert setting["statusTitle"] == {"ko": "작은 모델 먼저", "en": "Small model first"}


@pytest.mark.parametrize("saved,raw,running", [
  ({}, 0, False),  # nothing saved: the default
  ({KEY: 1}, 1, False),  # saved on, the labs switch off: off on the car (the saved value stays)
  ({KEY: 1, "labs.enabled": 1}, 1, True),
  ({KEY: 0, "labs.enabled": 1}, 0, False),
  ({KEY: 7, "labs.enabled": 1}, 0, False),  # not a value of it
])
def test_read_and_running(saved, raw, running):
  assert sf.read_small_model_first(FakeParams(saved)) == raw
  kova_params_cache._shared = None
  assert sf.small_model_first_running(FakeParams(saved)) is running


def test_a_broken_store_is_off():
  assert sf.read_small_model_first(FakeParams(broken=True)) == 0
  assert sf.small_model_first_running(FakeParams(broken=True)) is False


def test_modeld_takes_it_only_with_an_egpu():
  on = FakeParams({KEY: 1, "labs.enabled": 1})
  assert sf.SmallFirst.from_params(on, True).enabled
  assert not sf.SmallFirst.from_params(on, False).enabled
  kova_params_cache._shared = None
  assert not sf.SmallFirst.from_params(FakeParams({KEY: 1}), True).enabled  # labs off
  assert not sf.SmallFirst.from_params(FakeParams({}), True).enabled  # default


def test_the_link_row_is_off_at_0():
  from openpilot.kovapilot.gateway import runtime_states
  setting = next(s for s in load_bundled_catalog()["settings"] if s["key"] == KEY)
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]


def test_read_once_at_the_start():
  modeld = (OP / "selfdrive/modeld/modeld.py").read_text(encoding="utf-8")
  main = modeld[modeld.index("def main(demo=False):"):]
  assert main.count("kova_small_first.SmallFirst.from_params(") == 1
  assert (main.index('  cloudlog.warning("loading model")') < main.index("SmallFirst.from_params(") <
          main.index("  if CHESTNUT:\n    big_model = None") < main.index("  config_realtime_process(7, 54)"))
  selfdrived = (OP / "kovapilot/addon/selfdrived.py").read_text(encoding="utf-8")
  init = selfdrived[selfdrived.index("  def _kova_init(self) -> None:"):selfdrived.index("  def _kova_small_first_loading(")]
  assert "self.small_first_on = small_model_first_running(self.params)" in init
  assert selfdrived.count("small_model_first_running(") == 1  # nowhere else (not in the 100 Hz step)
