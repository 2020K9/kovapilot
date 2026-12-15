"""KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21, 13:33, 13:37, 14:27): the stock LFA green panda flag, chosen once per vehicle
session (card sets it in CarParams.alternativeExperience before pandad configures panda safety).
KOVA kova_paramstree2_1208 (janpoo 12/08 15:54, 16:18:29 'B'): always on where the car takes it, no user setting - the former
steering.stock_lfa_green (default off, decision 1 A) is retired; the car decides as it did with it saved on.
- ALT_EXP STOCK_LFA_GREEN on Hyundai/Kia CAN FD angle steering. The
  camera MDPS mirror keeps the stock fault and LKA torque fields (the carrot form), so the stock camera keeps its LFA on; every
  10 s for 0.4 s it sees the driver torque + 220 and a hands-on frame 0x2AF, so its hands-off warning does not come (also
  while openpilot rests). The cluster LFA icons are green only while openpilot steers (opendbc hyundaicanfd.py).
A car that does not take it: everything as before.
KOVA kova_lfagreen3_1208·kova_paramstree2_1208: 콤마 조향 중 순정 LFA 켜기 — 설정 없이 지원 차에서 시동마다 늘 켬.
"""
from opendbc.car.hyundai.hyundaicanfd import stock_lfa_green_supported
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.vehicle.stock_hda_road import _apply, _session_supported


def stock_lfa_green_available(CP) -> bool:
  """This car and start take the stock LFA green flag (apply_stock_lfa_green, card turns it on at every start)."""
  return _session_supported(CP) and stock_lfa_green_supported(CP)


def apply_stock_lfa_green(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  return _apply(CP, requested and stock_lfa_green_available(CP), ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)
