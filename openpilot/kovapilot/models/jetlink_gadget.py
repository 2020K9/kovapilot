"""Set up the comma's USB gadget end of the JetLink link (carrot-jetlink compatible).

The Jetson runs the carrot-jetlink host service and looks for the comma gadget descriptors
(0x1209:0x0001, function ffs.carrot_jetlink, mount /dev/ffs-carrot-jetlink) that carrot also uses.
`setup_gadget.sh` is the same fixed-argument setup script (no caller arguments, passwordless sudo),
with one addition: a stale bind of our own carrot_jetlink gadget is unbound first, so a restarted
modeld can bring the link up again without a reboot.
KOVA: 콤마 쪽 USB 장치(젯슨이 보는 모양 그대로) 설정. sudo -n 으로 고정 스크립트만 실행.
"""
from __future__ import annotations

import subprocess
from pathlib import Path

SCRIPT = Path(__file__).with_name("jetlink_gadget.sh")
MOUNT = "/dev/ffs-carrot-jetlink"
GADGET = "/sys/kernel/config/usb_gadget/carrot_jetlink"


def setup(timeout: float = 20.0) -> None:
  try:
    result = subprocess.run(["sudo", "-n", "bash", str(SCRIPT)], capture_output=True, text=True, timeout=timeout)
  except (OSError, subprocess.SubprocessError) as e:
    raise RuntimeError(f"JetLink USB setup failed: {type(e).__name__}: {e}") from e
  if result.returncode != 0:
    detail = (result.stderr or result.stdout or "").strip().splitlines()
    raise RuntimeError(f"JetLink USB setup failed: {detail[-1] if detail else result.returncode}")
