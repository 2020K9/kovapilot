import hashlib
import sys
import time
from pathlib import Path

from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.usb import CHESTNUT_USB_PRODUCT, USB_DEVICES_PATH, is_chestnut_usb_id
from openpilot.kovapilot.config import upstream_v10  # KOVA kova_up10_1215: comma 1.0 behaviours we ask janpoo about

MODELS_DIR = Path(__file__).resolve().parent / 'models'


BUNDLED_BIG_PKL = MODELS_DIR / 'big_driving_tinygrad.pkl'


def modeld_pkl_path(chestnut: bool):
  if chestnut:
    # KOVA kova_modelsel_impl_1202: the eGPU model the driver chose (kovapilot/models/model_library.py active.json),
    # changed only offroad with modeld stopped; the bundled file when nothing was chosen
    return selected_big_model()[0]
  return MODELS_DIR / 'driving_tinygrad.pkl'


def selected_big_model() -> tuple[Path, str | None]:
  """(big model file, the sha256 it must have or None for the bundled file). Never raises."""
  try:
    from openpilot.kovapilot.models.model_library import selected_big_model as select
    return select(BUNDLED_BIG_PKL)
  except Exception:
    return BUNDLED_BIG_PKL, None


def selected_big_sha() -> str | None:
  return selected_big_model()[1]


class BigModelMismatch(Exception):
  pass


def check_big_model_file(path, sha256: str | None) -> None:
  """KOVA kova_modelsel_impl_1202: a chosen (downloaded) model is loaded only when the file has the chosen sha256
  (a mismatch fails the load: this ignition runs the comma model). The bundled file is not hashed here."""
  if sha256 is None:
    return
  digest = hashlib.sha256()
  with open(path, 'rb') as stream:
    while chunk := stream.read(1 << 20):
      digest.update(chunk)
  if digest.hexdigest() != sha256:
    raise BigModelMismatch(f"{Path(path).name} is not the chosen model")

def load_oob(path, chestnut=False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)

def chestnut_present() -> bool:
  for d in USB_DEVICES_PATH.glob("*"):
    try:
      usb_id = (int((d / "idVendor").read_text(), 16), int((d / "idProduct").read_text(), 16))
      product = (d / "product").read_text().strip()
      if is_chestnut_usb_id(*usb_id) and product == CHESTNUT_USB_PRODUCT:
        return True
    except Exception:
      pass
  return False

def wait_for_chestnut(timeout: float = 10.) -> None:
  # the cable is detected before chestnut enumerates
  st = time.monotonic()
  while not chestnut_present():
    if time.monotonic() - st > timeout:
      raise TimeoutError("chestnut did not enumerate")
    time.sleep(0.1)

def chestnut_compiled() -> bool:
  # KOVA kova_up10_1215 (asked 3): comma b4d203e31 'force small model' (return False) only with upstream_v10.SMALL_MODEL_FORCED on; off the
  # body before it (the big model when its files are there), as master-jh. KOVA: 끔이면 큰 모델 그대로.
  if upstream_v10.SMALL_MODEL_FORCED:
    return False
  path = modeld_pkl_path(chestnut=True)
  # the big model is only built for releases, in a dev checkout it's a git LFS pointer
  if not (path.is_file() and path.stat().st_size > 1024):
    return False
  # KOVA kova_jetlink_1218: a Jetson (JetLink) model runs on the Jetson with the local model's QCOM warp;
  # the eGPU big warp pickles are not needed for it.
  try:
    from openpilot.kovapilot.models.model_library import selected_target
    if selected_target() == "jetson":
      return True
  except Exception:
    pass
  return all((MODELS_DIR / f'big_driving_warp_{size}_tinygrad.pkl').is_file() for size in ('1344x760', '1928x1208'))
