"""KOVA kova_up10_1215 4부 (janpoo 12/16 08:45:19 '모델도 새 모델을 썼으면해. 작은 모델은 큰모델 즉, egpu가 되지 않을 때 쓰는걸로'):
comma openpilot 1.0's models as they are - Springbock (big, eGPU) and Scarab (small) - named in our tables, the bundled Springbock as the
list's builtin, models built for the old tinygrad (ec91b74b) not loaded, and the small model only when the big one cannot run (comma's
'force small model' stays off: answer 3).
KOVA: 1.0 모델 그대로(큰 Springbock·작은 Scarab) — 이름표·목록, 옛 tinygrad 모델은 안 올림, 작은 모델은 큰 모델이 안 될 때만.
"""
import json

from openpilot.kovapilot.config import upstream_v10
from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.catalog import load_catalog
from openpilot.kovapilot.vehicle import model_names
from openpilot.selfdrive.modeld import helpers

SPRINGBOCK = "165e00a350b6361bf8fb06c296fb8e5f1f5b65464b48836bb88080f32d2b1ed0"
SCARAB = "586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c"
LIGHT_SPEED_2 = "b4dead3ee091d66ab002a6b8e716c26f4f79e3c931e4be5f48e017ba92f6e960"
N16 = "52205044e136efb64a6a841c9b016cf35b1db81186dd0f941b62eee5ebdcde24"
TINYGRAD_10 = "9ae5c0bd3d41b172e156ad3298b7be17d9321afe"


def test_tables_name_the_two_comma_1_0_models():
  # measured 12/16 (p4/log/model_ids.txt, model_pkls.txt, out/onnx_meta_scarab.txt): the files' sha256 and size, the onnx
  # metadata_props and the pkl metadata model_checkpoint
  table = {e["file"]: e for e in json.loads(model_names.TABLE_PATH.read_text())["models"]}
  assert (table["driving_supercombo.onnx"]["displayName"], table["driving_supercombo.onnx"]["sha256"],
          table["driving_supercombo.onnx"]["size"]) == ("Scarab Model", SCARAB, 69699274)
  assert table["driving_supercombo.onnx"]["modelId"] == "22843c35-4236-4971-bc3b-934fb0cddfc2/40960/b387361f-2abe-4fd3-b341-2f920dcd4aea/1"
  assert (table["big_driving_tinygrad.pkl"]["displayName"], table["big_driving_tinygrad.pkl"]["sha256"],
          table["big_driving_tinygrad.pkl"]["size"]) == ("Springbock Model", SPRINGBOCK, 764648487)
  assert table["big_driving_tinygrad.pkl"]["modelId"] == \
    "f22e06e5-3b3f-48d2-a6b9-2f32dc20e707/56320/96459b27-133d-440c-9c50-3eb0f95bcb58/32768"
  assert table["big_driving_tinygrad.pkl"]["evidence"]["commit"].startswith("83fa09bf8")
  assert table["driving_supercombo.onnx"]["evidence"]["commit"].startswith("64dce15d2")


def test_catalog_builtin_is_springbock_on_the_1_0_tinygrad():
  catalog = load_catalog()
  builtin = catalog.builtin
  assert (builtin["modelId"], builtin["sha256"], builtin["sizeBytes"]) == ("springbock-165e00a3", SPRINGBOCK, 764648487)
  assert builtin["runtime"] == {"status": "builtin", "tinygrad": TINYGRAD_10}
  assert builtin["checkpoint"] == "f22e06e5-3b3f-48d2-a6b9-2f32dc20e707/56320/96459b27-133d-440c-9c50-3eb0f95bcb58/32768"
  assert catalog.by_id["light-speed-2-b4dead3e"]["runtime"]["status"] == "mismatch"  # built for tinygrad ec91b74b
  assert catalog.by_id["n16-nav-52205044"]["runtime"]["status"] == "unverified"


def _active(root, sha):
  library.write_active(root, sha, "x")
  return library.selected_big_model(root / "bundled.pkl", root)


def test_an_old_tinygrad_model_chosen_before_runs_the_bundled_model(tmp_path):
  # Light speed 2 (or any listed model marked 'mismatch') chosen in KovaLink before 1.0: modeld loads the bundled Springbock
  assert library.runtime_mismatch(LIGHT_SPEED_2)
  assert _active(tmp_path, LIGHT_SPEED_2) == (tmp_path / "bundled.pkl", None)
  # a model not marked so is loaded as before (with its sha256 checked): an unlisted one and N16 (unverified)
  other = "a" * 64
  assert _active(tmp_path, other) == (library.model_path(tmp_path, other), other)
  assert _active(tmp_path, N16) == (library.model_path(tmp_path, N16), N16)
  library.write_active(tmp_path, None, None)
  assert library.selected_big_model(tmp_path / "bundled.pkl", tmp_path) == (tmp_path / "bundled.pkl", None)


def test_a_broken_list_changes_nothing(monkeypatch):
  # the list unreadable or invalid: nothing is marked, the stored model loads as before (its sha256 still checked by modeld)
  from openpilot.kovapilot.models import catalog as catalog_module
  monkeypatch.setattr(catalog_module, "load_catalog", lambda: catalog_module.Catalog(None, [], False))
  assert not library.runtime_mismatch(LIGHT_SPEED_2)

  def broken():
    raise OSError("unreadable")
  monkeypatch.setattr(catalog_module, "load_catalog", broken)
  assert not library.runtime_mismatch(LIGHT_SPEED_2)


def test_small_model_only_when_the_big_one_cannot_run(tmp_path, monkeypatch):
  # answer 3: comma's 'force small model' off - the big model whenever its built files are there (modeld then waits for the
  # eGPU, retries once with an onroad cycle and only then runs the small model, comma 1.0 modeld main)
  assert upstream_v10.SMALL_MODEL_FORCED is False
  monkeypatch.setattr(helpers, "MODELS_DIR", tmp_path)
  monkeypatch.setattr(helpers, "selected_big_model", lambda: (tmp_path / "big_driving_tinygrad.pkl", None))
  assert not helpers.chestnut_compiled()
  (tmp_path / "big_driving_tinygrad.pkl").write_bytes(b"x" * 2048)
  assert not helpers.chestnut_compiled()  # the warps too
  for size in ("1344x760", "1928x1208"):
    (tmp_path / f"big_driving_warp_{size}_tinygrad.pkl").write_bytes(b"w")
  assert helpers.chestnut_compiled()
