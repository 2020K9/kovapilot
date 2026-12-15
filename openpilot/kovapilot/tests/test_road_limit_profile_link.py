"""KovaLink shows the road speed limit profile as working only with the road speed limit sync on 'Raise and lower'
(kova_speedfix_1204, janpoo 2026-12-04 09:04: the profile is the deceleration of the sync 2, it slows the car to no road limit
with the sync off or raise only). The catalog gives the profile a setting dependency (navigation.road_speed_limit_sync equals
2): the gateway marks it met or unmet (setting_dependencies.evaluate_dependencies), the runtimeStates row is then 'waiting'
(runtime_states.row_state) and KovaLink shows '<title> · 조건 필요' with '저장됨 · 아래 조건이 맞아야 동작', not '작동 중'.

KOVA: 도로 제한속도 프로필은 동기화 '올리고 내리기'에서만 작동 중으로 보이고, 끔·올리기만이면 조건이 필요하다고 보인다.

kova_paramstree_1208 (janpoo 2026-12-08 13:01:07, 13:33:17 3-2 A, 3-3 A): the profile setting is retired (the road limit of the
sync 2 follows the driving personality, kovapilot/tests/test_paramstree_1208.py); its two tests of the profile row and its
definition went with it, the sync row below stays.
KOVA: 프로필 설정이 은퇴해 프로필 줄·정의 시험 둘은 빠짐(동기화 줄 시험은 그대로).
"""
from openpilot.kovapilot.longitudinal.road_limit_sync import OFF, ON
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_gateway_runtime_states import document

PROFILE = "navigation.road_speed_limit_profile"
SYNC = "navigation.road_speed_limit_lower"  # KOVA kova_limitlower_1208: the new key (on = the old 2)


def test_the_sync_row_is_as_before():
  raw = car_params(long=True)
  rows = {sync: document(raw=raw, values={PROFILE: 2, SYNC: sync})[SYNC]["runtimeStates"] for sync in (OFF, ON)}
  assert rows[OFF][0]["state"] == "off" and rows[ON][0]["state"] in ("active", "waiting")
