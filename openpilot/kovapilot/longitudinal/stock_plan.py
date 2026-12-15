"""KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09): the one place that says a car's openpilot longitudinal runs
only the stock (commaai) planner and control - none of our longitudinal additions: the speed camera, speed bump and road limit
profiles (navcamd, plannerd), the camera, road limit and speed bump caps, the curve and navigation turn slowdown, the launch and lane
change speed (plannerd), and in longitudinal_planner the driving personality cruise limits and MPC weight, the speed caps, the
stopped lead brake (E1), the free road raise and the early approach. On the Tesla first stage the control is checked first
(janpoo 22:38:30 '일단 제어가 되는지 부터 확인한다음에 상세 기능을 연결하자'); the features are attached later. Other brands: as before.
KOVA kova_teslalongimpl_1210: 테슬라 콤마 종방향은 순정 계획기·제어만 — 우리 종방향 덧붙임(과속 카메라·방지턱·제한 속도·커브·회전 감속·
성향 가감속·E1·빈 길 가속·먼 앞차 일찍 줄임)은 아직 안 붙임(판단은 이 한 곳), 다른 브랜드 그대로.
KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '2.A'): the slowing down side runs on Tesla too (decel_targets below); the
acceleration side stays as above. KOVA: 감속 쪽은 테슬라도(decel_targets), 가속 쪽은 위 그대로."""


def stock_plan_only(CP) -> bool:
  """openpilot longitudinal on this car runs the stock planner and control only (Tesla, by the CarParams brand)."""
  return CP.brand == "tesla"


def longitudinal_addons(CP) -> bool:
  """our longitudinal additions run: openpilot longitudinal, not dashcam only, and not stock_plan_only."""
  return bool(CP.openpilotLongitudinalControl and not CP.dashcamOnly and not stock_plan_only(CP))


# KOVA kova_tesladecelimpl_1211 (janpoo 12/11 08:15:59 '5. 현대 기아에서 현재 적용되는 모든 감속 목표를 적용해 주세요', 08:28:36 '제어에
# 대한 연산은 같은 로직과 기준을 쓰고 차량으로 보내는 방식만 달리하면 ... 콤마를 사용하는 모든 차량이 동일하게', 09:13:08 '2.A' 감속 쪽만):
# KOVA: 감속 목표(과속 카메라·구간 단속·과속방지턱·커브·내비 회전)·감속 세기(성향 감속 한도·멈춘 앞차 E1·먼 앞차 일찍 줄임)는 콤마 종방향
# 차 전부(테슬라 포함) — 가속 쪽(MPC 무게·성향 가속 한도·빈 길 가속·출발·차로 변경 속도)은 longitudinal_addons 그대로.
def decel_targets(CP) -> bool:
  """our deceleration targets (the speed camera, section, speed bump, curve and navigation turn caps) and slowing down strengths
  (the driving personality slowing down limit, the stopped lead brake E1, the early approach) run: openpilot longitudinal and not
  dashcam only, on every car (Tesla too). On every car but Tesla this is longitudinal_addons."""
  return bool(CP.openpilotLongitudinalControl and not CP.dashcamOnly)


# KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36 '제어에 대한 연산은 같은 로직과 기준을 쓰고 차량으로 보내는 방식만
# 달리하면', 09:13:08 '1. B 2.A 3. A 4.응'): how the one road speed limit calculation (longitudinal/road_limit_sync.py
# RoadLimitTarget) reaches a car - the one place of that car split. KOVA: 도로 제한 한 계산이 차로 가는 길(차종 갈림 이 한 곳).
ROAD_LIMIT_NONE, ROAD_LIMIT_SET_SPEED, ROAD_LIMIT_TARGET = 0, 1, 2


def road_limit_path(CP) -> int:
  """SET_SPEED: KOVA owns the set speed (openpilot longitudinal without PCM cruise, not passive - the old
  road_limit_sync_supported): the set speed number is the target (Hyundai/Kia). TARGET: openpilot longitudinal with PCM cruise,
  not passive, on a stock_plan_only car (Tesla: the TACC number is the car's): only the planner's cruise speed and the comma
  screen get the target, the TACC number stays. NONE: no road speed limit sync on this car.
  KOVA: 숫자 길(현대·기아 콤마 종방향) / 목표만 길(테슬라 콤마 종방향, TACC 숫자 그대로) / 없음."""
  if not CP.openpilotLongitudinalControl or CP.passive:
    return ROAD_LIMIT_NONE
  if not CP.pcmCruise:
    return ROAD_LIMIT_SET_SPEED
  return ROAD_LIMIT_TARGET if stock_plan_only(CP) else ROAD_LIMIT_NONE


def road_limit_cap_allowed(CP) -> bool:
  """plannerd's road limit cap (from the first report, at up to 1.2 m/s^2): on no car (janpoo 12/11 08:28:36 '도로제한에서는
  3초 뒤 부드럽게나 1.2m/s 중 부드럽게 줄여지는 방안으로 모든 차량을 통일하자'). The road limit slows a car through its cruise
  target once the limit held 3 s, at the cruise limits of that car. KOVA: 도로 제한 상한은 모든 차 0(3초 뒤 크루즈로 천천히)."""
  return False
