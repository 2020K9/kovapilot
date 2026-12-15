"""Driving personality weights: features that follow LongitudinalPersonality (the comma Driving Personality, the
distance button levels 1-4: aggressive, standard, relaxed, moreRelaxed). Every table is keyed by personality and
standard is the behaviour before these weights existed. Safety conditions (the blind-spot clear time, the model
lane check, panda limits) do not follow the personality and are not here."""
from math import isfinite
from typing import NamedTuple

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.cereal import log
from openpilot.kovapilot.config.longitudinal_personality import DEFAULT_PERSONALITY, VALID_PERSONALITIES
from openpilot.kovapilot.longitudinal.launch_profile import LaunchReaction, TurnReaction

P = log.LongitudinalPersonality

# Automatic lane change (steering.lane_change_mode 2): seconds after the turn signal comes on before it may start.
LANE_CHANGE_START_DELAY_S = {
  P.aggressive: 0.7,
  P.standard: 1.0,
  P.relaxed: 1.3,
  P.moreRelaxed: 1.5,
}

# KOVA kova_paramstree_1208 (janpoo 2026-12-08 13:01:07 'the early / balanced / late profile of the road speed limit sync from the
# driving personality', 13:33:17 '3-2. A'): the profile the road limit runtime of the sync 2 (raise and lower) runs in plannerd
# (bridges/camera_runtime.py read_profiles, road_limit_switch), in place of the retired navigation.road_speed_limit_profile.
# The profile changes the speed back up after a limit rises or ends (navigation/camera_profile.py RECOVERY_ACCEL_MPS2: 3 0.8,
# 2 0.55, 1 0.35 m/s^2); slowing down to a lower limit starts at once at up to 1.2 m/s^2 on every level (navigation/road_limit.py,
# STOCK_NAVI_DECEL_MPS2). Unknown (no selfdriveState yet) is standard.
# KOVA: 동기화 2 의 도로 제한 프로필 = 주행 성향 칸 — 1칸 근접(3)·2칸 균형(2)·3·4칸 여유(1). 프로필은 제한이 오르거나 끝난 뒤 다시
# 빨라지는 가속(0.8·0.55·0.35 m/s²)만 바꾸고, 줄이기는 모든 칸이 받자마자 최대 1.2 m/s².
ROAD_LIMIT_PROFILE = {
  P.aggressive: 3,
  P.standard: 2,
  P.relaxed: 1,
  P.moreRelaxed: 1,
}

# Leaving a turn (openpilot longitudinal, janpoo 2026-11-30 1A, 2A, 3; kovapilot/longitudinal/launch_profile.py turn): the
# acceleration rise (m/s^3 or None) and the cap below 20 km/h (m/s^2, opened to ACCEL_MAX at 40 km/h) from a turn on until the
# state is done. Since kova_launchaccelpush_1205 (janpoo 2026-12-05 17:00 '2.B': the acceleration leaving a turn stays as it
# is, apart from the launch) it is its own table, the launch values of before kova_launchaccel_1205; LAUNCH_PROFILE below
# takes it as its `turn` part. While it lasts the planner cruise candidate also keeps the cruise limits of before
# (TURN_CRUISE_ACCEL_LIMITS) and the lead MPC its acceleration change weight of before (TURN_MPC_JERK_FACTOR, since
# kova_launchaccelpush2_1205, janpoo 2026-12-05 18:40 '2.B'), so leaving a turn is as before on every level, also behind a lead.
# KOVA: 회전에서 나올 때(회전 안·회전 뒤 풀릴 때까지)는 출발 표와 따로 지금 값 — 1칸 저크 없음·상한 2.0, 2칸 1.6·1.6, 3칸 1.0·1.2, 4칸 0.6·0.9.
# 그동안 크루즈 가속 상한(TURN_CRUISE_ACCEL_LIMITS)·앞차 따라가기 MPC 가속 변화 무게(TURN_MPC_JERK_FACTOR)도 지금 값.
TURN_PROFILE = {
  P.aggressive: TurnReaction(jerk=None, accel_cap=2.0),
  P.standard: TurnReaction(jerk=1.6, accel_cap=1.6),
  P.relaxed: TurnReaction(jerk=1.0, accel_cap=1.2),
  P.moreRelaxed: TurnReaction(jerk=0.6, accel_cap=0.9),
}

# Launch from a standstill (openpilot longitudinal, janpoo 2026-11-30 "1 departs at once, 4 slowly"), see
# kovapilot/longitudinal/launch_profile.py: (start hold after the planner wants to move, ns; hold after a stopped
# lead's confirmed departure, ns or None; acceleration until the car moves, m/s^2 or None; acceleration rise, m/s^3 or
# None; acceleration cap below 20 km/h, m/s^2, opened to ACCEL_MAX at 40 km/h; the rise and cap leaving a turn,
# TURN_PROFILE). It only lowers the planner target, so
# aggressive (no limits, cap ACCEL_MAX) departs exactly as before. The lead holds are those of the former lead restart
# response (relaxed 0.3 s, moreRelaxed 0.65 s; aggressive and standard none) until kova_launchaccel_1205 (janpoo 2026-12-05 13:26
# "1칸은 민첩하게 4칸은 느긋하지만 지금보다는 좀 더 빠르게", 16:14 "1. A 2. A", 17:00 "1.B 2.B 3.A"): standard rises at 2.0 m/s^3 to 1.8 m/s^2 (was
# 1.6, 1.6), relaxed holds 0.2 s / 0.2 s, creeps at 0.5 and rises at 1.3 to 1.4 (was 0.3 s / 0.3 s, 0.4, 1.0, 1.2), moreRelaxed
# holds 0.45 s / 0.5 s, creeps at 0.4 and rises at 0.8 to 1.1 (was 0.6 s / 0.65 s, 0.3, 0.6, 0.9); aggressive as it was.
# Since kova_relaunch_1207 (janpoo 2026-12-07 10:51:51 'depart as soon as the departure is detected, whatever the gap; the levels
# differ only in the acceleration', 11:16:10 '1. A 2. A') no level waits: no start hold, no hold on a stopped lead's departure (it
# never ended when the radar lost or replaced the leaving lead, logs 000007e6 / 000007e9 2026-12-07: only the driver started) and
# no creep cap, so every level keeps the planner's own 0.1 m/s^2 stop line as levels 1 and 2 did; the rise and the cap stay.
# Since kova_accelup_1207 (janpoo 2026-12-07 11:58:11 'raise the acceleration of every driving personality a little', answer
# 1 A) the caps of levels 2-4 are 2.0 / 1.6 / 1.3 m/s^2 (were 1.8 / 1.4 / 1.1); the rises stay (2.0 / 1.3 / 0.8 m/s^3).
# Leaving a turn keeps the values of before (TURN_PROFILE).
# Since kova_standrelease_1208 (janpoo 2026-12-08 10:43:14 decision 1 A 'standing, release the brakes only once the stop has been
# off for more than 0.5 s', 11:17:09 approved) every level, also following the lead off, lets the brakes go at a standstill only
# after the stop that comes in has stayed off for 0.5 s (stand_release_confirm_ns): the model's wish to go wavering about the
# 0.1 m/s^2 stop line (log 000007f0 2026-12-08 08:23:11 / 08:25:19, off 0.05-0.39 s) let them go and grip again; a launch now
# starts 0.5 s later and rises as before. The start hold, the lead hold and the creep cap stay as they are.
# Since janpoo 2026-12-08 12:43:25 ('1. A 2. C') level 1, which has no rise limit, after a held stop rises at level 2's pace
# (stand_release_jerk 2.0 m/s^3) until it has caught the planner up, then follows it as before (no rise limit, the cap 2.0); levels
# 2-4 keep their own rise (None). A launch without a held frame (rolling) is as before on every level.
# KOVA: 출발 표(정차에서 떠날 때만) — 12/07 kova_relaunch_1207 부터 1~4칸 모두 기다림 없이 바로 출발(대기 0·앞차 떠남 기다림 없음·굴러가기 전
# 문턱 없음, 멈춤 줄은 플래너 0.1 m/s²), 칸별 차이는 오름·상한만: 1칸 제한 없음·2.0, 2칸 저크 2.0·상한 2.0, 3칸 1.3·1.6, 4칸 0.8·1.3
# (상한은 12/07 kova_accelup_1207 에서 1.8·1.4·1.1 → 2.0·1.6·1.3).
# 회전에서 나올 때는 이 표가 아니라 TURN_PROFILE(지금 값)을 쓴다.
# KOVA kova_standrelease_1208 (janpoo 12/08 10:43:14 정할 것 1 A, 11:17:09 승인): 1~4칸 모두(앞차 따라 출발도) 서 있을 때 '서라'가
# 0.5초 넘게 이어서 꺼져야 브레이크를 놓음(stand_release_confirm_ns) — 오늘 08:23·08:25 처럼 모델 가속이 0.1 위아래를 오가
# 서라가 0.05~0.39초 꺼질 때 풀렸다 잡히던 것(울컥)을 막고, 출발은 0.5초 늦게 같은 오름·상한으로.
# KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 1 A·2 C): 1칸은 잡아 둔 뒤 놓을 때 2칸과 같은 빠르기(0.05초마다 0.1 m/s²)로
# 계획기 목표를 따라잡고, 따라잡은 뒤로는 지금 그대로(오름 제한 없음·상한 2.0). 2~4칸은 칸별 오름 그대로(stand_release_jerk None).
LAUNCH_PROFILE = {
  # KOVA kova_standrelease_1208 (12:43:25 2 C): stand_release_jerk 2.0 = level 2's rise. KOVA: 2칸과 같은 빠르기.
  P.aggressive: LaunchReaction(start_hold_ns=0, lead_hold_ns=None, creep_accel=None, jerk=None, accel_cap=2.0,
                               turn=TURN_PROFILE[P.aggressive], stand_release_confirm_ns=500_000_000, stand_release_jerk=2.0),
  P.standard: LaunchReaction(start_hold_ns=0, lead_hold_ns=None, creep_accel=None, jerk=2.0, accel_cap=2.0,
                             turn=TURN_PROFILE[P.standard], stand_release_confirm_ns=500_000_000, stand_release_jerk=None),
  P.relaxed: LaunchReaction(start_hold_ns=0, lead_hold_ns=None, creep_accel=None, jerk=1.3, accel_cap=1.6,
                            turn=TURN_PROFILE[P.relaxed], stand_release_confirm_ns=500_000_000, stand_release_jerk=None),
  P.moreRelaxed: LaunchReaction(start_hold_ns=0, lead_hold_ns=None, creep_accel=None, jerk=0.8, accel_cap=1.3,
                                turn=TURN_PROFILE[P.moreRelaxed], stand_release_confirm_ns=500_000_000, stand_release_jerk=None),
}


class CruiseAccelLimits(NamedTuple):
  a_min: float  # m/s^2, the strongest deceleration towards a lower set speed
  a_max_low: float  # m/s^2, the highest acceleration at or under CRUISE_ACCEL_MAX_BP[0]
  a_max_high: float  # m/s^2, the highest acceleration from CRUISE_ACCEL_MAX_BP[1] on (linear in between)


# Reaching the set speed (openpilot longitudinal; janpoo 2026-12-04 00:48 "설정 속도에 맞추기 위한 가속과 감속은 driving personality에
# 따라 변화되지? 아니라면 변화될 수 있게 해줘. 추천 가속도는 너가 정해", kova_personaccel_1204): the limits the planner cruise candidate
# towards carState.vCruise is clipped to (longitudinal_planner.get_cruise_accel a_min / a_max). Slowing down to a lower set speed
# (a cruise button, road limit sync 2, a downhill that runs over it) at most 0.8 / 0.5 / 0.4 / 0.3 m/s^2. Accelerating at most
# ACCEL_MAX on levels 1 and 2; levels 3 and 4 go on with their launch caps (1.6, 1.3 m/s^2) past 40 km/h, eased linearly to
# 1.1 / 0.9 m/s^2 by 80 km/h (raised with the launch caps by kova_launchaccel_1205, janpoo 2026-12-05 16:14 '2. A', from 1.2 to
# 0.8 and 0.9 to 0.6, and again by kova_accelup_1207, janpoo 2026-12-07 11:58:11 answer 1 A, from 1.4 to 0.9 and 1.1 to 0.7).
# Standard is A_CRUISE_MIN and ACCEL_MAX, exactly as before. The cruise candidate is in the planner
# minimum, so the acceleration cap also holds a lead followed by the MPC, the model and the lane change raise. The cruise jerk
# limits and response time, the speed caps (camera, road limit, bump, curve, navigation turn, lane change) and their
# deceleration, the free road raise, the launch profile and a forced deceleration (controlsState.forceDecel) do not follow it.
# KOVA: 설정 속도에 맞추는 크루즈 후보의 감속(1~4칸 0.8/0.5/0.4/0.3)과 가속 상한(1·2칸 2.0, 3칸 40 km/h까지 1.6 → 80 km/h부터 1.1,
# 4칸 1.3 → 0.9, 12/05·12/07 출발 상한과 같이 올림, 전 1.4 → 0.9·1.1 → 0.7)이 주행 성향을 따른다. 2칸은 지금과 같다.
# 회전 안·회전 뒤 풀릴 때까지는 아래 지금 값.
CRUISE_ACCEL_MAX_BP = (40.0 / 3.6, 80.0 / 3.6)  # m/s
CRUISE_ACCEL_LIMITS = {
  P.aggressive: CruiseAccelLimits(a_min=-0.8, a_max_low=ACCEL_MAX, a_max_high=ACCEL_MAX),
  P.standard: CruiseAccelLimits(a_min=-0.5, a_max_low=ACCEL_MAX, a_max_high=ACCEL_MAX),  # 지금과 같음 / as before (A_CRUISE_MIN, ACCEL_MAX)
  P.relaxed: CruiseAccelLimits(a_min=-0.4, a_max_low=1.6, a_max_high=1.1),
  P.moreRelaxed: CruiseAccelLimits(a_min=-0.3, a_max_low=1.3, a_max_high=0.9),
}

# The cruise limits in a turn and after it until the launch state is done (kova_launchaccelpush_1205, janpoo 2026-12-05 17:00
# '2.B', launch_profile.py after_turn, LaunchRuntime.leaving_turn_now in the planner): those of before kova_launchaccel_1205
# (levels 3 and 4 1.2 to 0.8 and 0.9 to 0.6 m/s^2), so the cruise cap leaving a turn stays as it was. Once done (40 km/h, nothing cut any
# more) the cruise candidate goes on with CRUISE_ACCEL_LIMITS, within the cruise jerk limits.
# KOVA: 회전 안·회전 뒤 풀릴 때까지 크루즈 가속 상한은 지금 값(3칸 1.2 → 0.8, 4칸 0.9 → 0.6), 풀리면 위 표를 크루즈 저크 한도 안에서 따라감.
TURN_CRUISE_ACCEL_LIMITS = {
  P.aggressive: CruiseAccelLimits(a_min=-0.8, a_max_low=ACCEL_MAX, a_max_high=ACCEL_MAX),
  P.standard: CruiseAccelLimits(a_min=-0.5, a_max_low=ACCEL_MAX, a_max_high=ACCEL_MAX),
  P.relaxed: CruiseAccelLimits(a_min=-0.4, a_max_low=1.2, a_max_high=0.8),
  P.moreRelaxed: CruiseAccelLimits(a_min=-0.3, a_max_low=0.9, a_max_high=0.6),
}

# The MPC acceleration change weight (kova_launchaccel_1205, janpoo 2026-12-05 16:14 "1. A 2. A"): the factor on the lead MPC
# costs of the change of acceleration and of jerk (long_mpc A_CHANGE_COST, J_EGO_COST), taken by the planner in place of
# long_mpc.get_jerk_factor (0.5 / 1.0 / 1.0 / 1.0; long_mpc.py itself is unchanged, it is in the acados build). A smaller
# factor lets the plan change its acceleration sooner behind a lead that moves off, speeds up or slows down. The following
# time (get_T_FOLLOW), the danger zone, the stop distance and the other MPC weights do not follow it. In a turn and after it
# until the launch state is done the planner takes TURN_MPC_JERK_FACTOR below instead.
# KOVA: MPC 가속 변화 무게 1~4칸 0.3 / 0.8 / 0.85 / 0.9(지금 0.5 / 1.0 / 1.0 / 1.0). 작을수록 앞차를 따라 가속·감속을 빨리 바꾼다.
# 회전 안·회전 뒤 풀릴 때까지는 아래 TURN_MPC_JERK_FACTOR(지금 값).
MPC_JERK_FACTOR = {
  P.aggressive: 0.3,
  P.standard: 0.8,
  P.relaxed: 0.85,
  P.moreRelaxed: 0.9,
}

# The MPC acceleration change weight in a turn and after it until the launch state is done (kova_launchaccelpush2_1205, janpoo
# 2026-12-05 18:40 '2.B': leaving a turn stays as it is on every level, also behind a lead): the long_mpc.get_jerk_factor
# values (0.5 / 1.0 / 1.0 / 1.0), taken by the planner while LaunchRuntime.leaving_turn_now (from the first frame of the turn),
# like TURN_CRUISE_ACCEL_LIMITS.
# Once the state is done (40 km/h, or a standstill) MPC_JERK_FACTOR above.
# KOVA: 회전 안·회전 뒤 풀릴 때까지 MPC 가속 변화 무게는 지금 값(1~4칸 0.5 / 1.0 / 1.0 / 1.0), 풀리면 위 표.
TURN_MPC_JERK_FACTOR = {
  P.aggressive: 0.5,
  P.standard: 1.0,
  P.relaxed: 1.0,
  P.moreRelaxed: 1.0,
}


def personality_key(personality) -> int:
  """The table key for a personality from a message (enum), an int or nothing; unknown means standard."""
  raw = getattr(personality, "raw", personality)
  return raw if type(raw) is int and raw in VALID_PERSONALITIES else DEFAULT_PERSONALITY


def personality_value(table: dict, personality):
  return table[personality_key(personality)]


def road_limit_profile(personality) -> int:
  """KOVA kova_paramstree_1208: the road limit profile of the sync 2 for this personality (ROAD_LIMIT_PROFILE; unknown: standard)."""
  return personality_value(ROAD_LIMIT_PROFILE, personality)


def received_personality(sm):
  """selfdriveState.personality once selfdrived has published it; None (standard) before that, while the message still holds
  its default 0 (which reads as aggressive), or without it. The same as auto_lane_change.current_personality."""
  seen = getattr(sm, "seen", None)
  try:
    if seen is not None and not seen["selfdriveState"]:
      return None
    return sm["selfdriveState"].personality
  except KeyError:
    return None


def _limits_at(limits: CruiseAccelLimits, v_ego: float) -> tuple[float, float]:
  a_max = limits.a_max_low
  low, high = CRUISE_ACCEL_MAX_BP
  if limits.a_max_high != limits.a_max_low and isfinite(v_ego) and v_ego > low:
    a_max = limits.a_max_high if v_ego >= high else \
            limits.a_max_low + (v_ego - low) / (high - low) * (limits.a_max_high - limits.a_max_low)
  return limits.a_min, a_max


def cruise_accel_limits(personality, v_ego: float) -> tuple[float, float]:
  """(a_min, a_max) of the planner cruise candidate towards the set speed for this personality (unknown or None: standard)
  at v_ego m/s: CRUISE_ACCEL_LIMITS, the acceleration cap linear between CRUISE_ACCEL_MAX_BP."""
  return _limits_at(personality_value(CRUISE_ACCEL_LIMITS, personality), v_ego)


def turn_cruise_accel_limits(personality, v_ego: float) -> tuple[float, float]:
  """The same in a turn and after it until the launch state is done: TURN_CRUISE_ACCEL_LIMITS (the values of before)."""
  return _limits_at(personality_value(TURN_CRUISE_ACCEL_LIMITS, personality), v_ego)


def mpc_jerk_factor(personality) -> float:
  """The lead MPC acceleration change factor (MPC_JERK_FACTOR) for this personality (unknown: standard)."""
  return personality_value(MPC_JERK_FACTOR, personality)


def turn_mpc_jerk_factor(personality) -> float:
  """The same in a turn and after it until the launch state is done: TURN_MPC_JERK_FACTOR (the values of before)."""
  return personality_value(TURN_MPC_JERK_FACTOR, personality)
