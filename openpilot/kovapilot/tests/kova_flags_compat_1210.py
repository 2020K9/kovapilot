"""KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags.

The old tests keep the KOVA car flags in their old places of CarParams.flags (2 ** 28 .. 2 ** 31) in their flag numbers;
kova_flags_kw() / kova_split() move them to the new field when a test builds a CarParams (fields of new_message or a dict).
KOVA kova_adrvonly2_1210 (제안): 옛 시험의 표시 숫자(옛 자리)를 CarParams 를 만들 때 새 칸 kovaFlags 로 나눔.
"""
from opendbc.car.hyundai.values import HyundaiKovaFlags

KOVA_OLD_CANFD_ANGLE_STEERING = 1 << 28
KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE = 1 << 29
KOVA_OLD_CANFD_RADAR_GROUP3 = 1 << 30
KOVA_OLD_CANFD_SIDE_CELLS = 1 << 31
_OLD = {KOVA_OLD_CANFD_ANGLE_STEERING: int(HyundaiKovaFlags.CANFD_ANGLE_STEERING),
        KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE: int(HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE),
        KOVA_OLD_CANFD_RADAR_GROUP3: int(HyundaiKovaFlags.CANFD_RADAR_GROUP3),
        KOVA_OLD_CANFD_SIDE_CELLS: int(HyundaiKovaFlags.CANFD_SIDE_CELLS)}


def kova_split_int(flags):
  flags = int(flags)
  kova = 0
  for old, new in _OLD.items():
    if flags & old:
      kova |= new
      flags &= ~old
  return flags, kova


def kova_flags_kw(flags) -> dict:
  flags, kova = kova_split_int(flags)
  return {"flags": flags, "kovaFlags": kova}


def kova_split(values: dict) -> dict:
  out = dict(values)
  if "flags" in out:
    flags, kova = kova_split_int(out["flags"])
    out["flags"] = flags
    out["kovaFlags"] = int(out.get("kovaFlags", 0)) | kova
  return out


# KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): the car of the old tests that hold the driver's turn signal:
# angle steering and the start fingerprint's camera 0x1EA (janpoo's car)
KOVA_0X1EA_CAR = int(HyundaiKovaFlags.CANFD_ANGLE_STEERING | HyundaiKovaFlags.CANFD_ADRV_HOLD_FP)


def kova_spas(on) -> int:
  """The SPAS turn signal car mark in CarParams.kovaFlags (was CarParams.kovaSpasBlinker)."""
  return int(HyundaiKovaFlags.SPAS_BLINKER) if on else 0
