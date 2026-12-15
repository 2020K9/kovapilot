"""KOVA kova_stockinfo_1209 (janpoo 12/09 09:17:23 '콤마가 조향중일때는 항상 많은 정보를 최대한 받을 수 있어야해 … hda, lfa 가 켜져야
주변 물체정보가 나온다 … 차선 변경 준비도 가능하면 항상 켜서', 12:18:48 'A 로 하자', 13:29:27 '차로, 차선 정보를 받을 수 없다면 별도의 브랜치
작업이 필요 없고 master-jh에 작업해주고 … 2. 실험실로 안 만들고 바로 적용하자'): keep the stock camera info while openpilot steers,
always on for the supported cars - no setting and no switch (the labs setting of kova_labinfo_1209, senior/lab-stock-info, is not
taken over).

- Step 2: while openpilot steers, panda does not forward the car's own 0x4B9 (the navigation frame) to the stock camera: in the
  rlogs the camera HDA went off right after a car 0x4B9 (kova_lcaready_1209 106/106), and the stock camera gives its nearby cars,
  lane lines and lane information only with its HDA and LFA on. While openpilot does not steer it is forwarded as before (opendbc
  safety hyundai_canfd.h hyundai_canfd_fwd_hook, lateral_controls_allowed).
- Step 3: the camera cruise restart (opendbc car/hyundai/stock_hda_sync.py RESTART, carrot form): with openpilot steering and its
  cruise engaged, the camera cruise engaged in HDA and its lane change assist off (or asking for OK) for 3 s, one MAIN press
  towards the camera per off, restarts at least 30 s apart; the kept camera MAIN on press turns it on again.
- The panda flag ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO is set once per vehicle session (card, apply_steer_stock_info) on the cars
  whose panda forwards the car 0x4B9 to the camera with our 0x4B9 wake up and 0x4A3 copy (stock_hda_road_available: Hyundai/Kia
  CAN FD angle steering with openpilot longitudinal in this start), like the stock LFA green (vehicle/stock_lfa_green.py, always
  on), so it applies from the next start. Other cars: everything as before.
KOVA kova_stockinfo_1209: 조향 중 순정 정보 — 지원 차면 늘 켬(설정·끄는 스위치 없음, 다음 시동부터). 판다는 콤마 조향 중 차 0x4B9 를 카메라로
안 넘기고(2단계), 차 코드는 차로 변경 보조가 3초 꺼져 있으면 카메라 크루즈를 MAIN 으로 한 번 다시 켬(3단계, 꺼질 때마다 1번·30초). 지원 안
하는 차는 지금과 같음.
"""
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.vehicle.stock_hda_road import _apply, stock_hda_road_available

FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO


def steer_stock_info_available(CP) -> bool:
  """This car and start take the flag (card apply_steer_stock_info): the cars whose panda forwards the car 0x4B9 to the camera and
  sends our 0x4B9 wake up and 0x4A3 copy (vehicle/stock_hda_road.py, the stock HDA sync cars with openpilot longitudinal)."""
  return stock_hda_road_available(CP)


def apply_steer_stock_info(CP, requested: bool = True) -> bool:
  """Set or clear the flag on a CarParams builder (card: always requested, the car decides); returns whether it is set."""
  return _apply(CP, requested and steer_stock_info_available(CP), FLAG)


def steer_stock_info_enabled(CP) -> bool:
  """The flag in this start's CarParams on a car that takes it."""
  return bool(int(CP.alternativeExperience) & FLAG) and steer_stock_info_available(CP)
