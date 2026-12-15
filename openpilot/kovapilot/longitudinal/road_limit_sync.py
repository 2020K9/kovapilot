"""Road speed limit sync (navigation.road_speed_limit_lower, kova_limitsync_1203). janpoo 12/03 20:18: "만약 현재 크루즈 설정
속도가 차량 네비든 외부 네비든 도로 제한 속도보다 낮으면 자동으로 도로 제한 속도까지 설정 속도를 맞춰주는 '도로 제한 속도
동기화' 사용자 설정"; 21:05 "3번으로 하자": 0 off, 1 raise only, 2 raise and lower.
KOVA kova_limitlower_1208 (janpoo 12/08 20:11:50 "제한속도를 올리는걸 빼야겠네 내리기만 하고 만약 운전자가 제한 속도이상으로 속도를
올리면 그냥 유지해주는걸로 / 사용자 설정을 변경해야겠어 끔과 켬만 둬야겠다", 20:16:59 "1. A 2. A"): now 0 off, 1 on = lower only,
under a new key (the old navigation.road_speed_limit_sync 2 moved to on, 1 and 0 to off: config/kova_params.py RENAMED_KEYS).

While openpilot drives the car with cruise engaged and the same road speed limit has lasted SYNC_HOLD_NS, a cruise set speed
over the limit is set to the limit number, so the cluster and the comma screen show that number. A set speed at or under the
limit is left alone: nothing raises it to a limit.

- The limit is the one the road speed limit profile follows, chosen by navcamd (navcamd.road_limit_choice: the v2 app while it
  reports, else the car navigation while no app is connected) and sent as kovaNavigation.selectedRoadLimitKph. The road limit
  cap slows the car only while the sync is on (the last point).
- The set speed compared and set is the one the driver sees and sets with the buttons (VCruiseHelper.v_cruise_kph, the
  cluster number), not carState.vCruise (that number x the wheel / cluster speed ratio, ea42ac17f: a cluster 84 is about 80.5
  there). Imperial cars: the limit in mph on the cruise button grid (IMPERIAL_INCREMENT), as the accelerator sync. Within
  V_CRUISE_MIN..V_CRUISE_MAX. sync_set_speed() is the one place that decides a change.
- Driving: engaged (the accelerator does not matter), valid inputs, not braking, stopped or faulted, and no cruise button
  pressed or held; the limit has to last SYNC_HOLD_NS while driving, so a short other value (a junction, rlog 7d1 19:52:05)
  and the first seconds after an engagement change nothing.
- No raise (kova_limitlower_1208): before, 1 and 2 raised a set speed under the limit, so a pedal resume at the current speed
  (12 under the limit 40, rlog 07f2 8 19:40:04, tmp/setspdup_1208) went to the limit 3 s later, again and again; the raise
  bound of kova_setspd120_1207 (RAISE_REACH_KPH, 60 km/h over the current cluster speed) went with the raise.
- A lost limit (0 or none) changes nothing, the set speed stays; the same value coming back is no change (the last valid
  value counts).
- The driver: a set speed changed while engaged by anything but the sync (the cruise buttons, or the accelerator with the
  cruise accelerator sync), also over the limit, is left alone while that limit lasts. A different valid limit held
  SYNC_HOLD_NS looks again. Engaging again (the brake or accelerator release resume, RES, SET, MAIN) keeps it
  (kova_limitlower_1208; before, a new engagement synced again). The set speed an engagement takes (the current speed on a
  pedal resume, resume_set_speed) is no change by the driver: it is set between a disengaged and an engaged step.
- The road speed limit profile (kova_speedfix_1204, janpoo 12/04 09:04 "도로 제한 속도 동기화 옵션을 켰을 때만 들어오는
  제한 속도에 맞춰 옵션의 기능을 반영"): its speed cap slows the car only while follows() holds, i.e. on while there is a
  limit and the driver did not change the set speed under it (a cap over the set speed is never taken up by the planner).
  Off never slows the car to a road limit, and once the driver changed the set speed under a limit nothing slows the car to
  it until a different limit held SYNC_HOLD_NS. card sends it as kovaRoadLimitSync for plannerd.

KOVA: 도로 제한 속도 동기화 — 켬이면 크루즈가 켜져 달리는 동안 설정 속도가 도로 제한보다 높고 같은 제한이 3초 이어지면 설정
속도를 제한 숫자로 내린다(올리지 않음, kova_limitlower_1208 janpoo 12/08 20:11·20:16). 제한이 끊기면 그대로, 운전자가 바꾸면
(제한보다 높게 올려도) 그 제한 동안 그대로 — 브레이크 뒤 다시 켜도(RES·SET·MAIN·페달 재개) 그대로, 다른 제한이 3초 이어지면
다시 봄. 도로 제한속도 프로필(상한)은 켬에서 그 제한을 따르는 동안만 줄인다(follows, kova_speedfix_1204).

KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:15:59 1B 3A 4B, 08:28:36 one calculation for every car, 08:39:52 Hyundai/Kia B
too, 09:13:08 '1. B 2.A 3. A 4.응'): RoadLimitTarget below is the one calculation of every car. RoadLimitSync still decides only a
lowering; a higher limit held 3 s brings the target back up to the driver's number (never over it); the car split (the set speed
number, or the comma target only) is stock_plan.road_limit_path. plannerd's road limit cap is on no car (stock_plan.road_limit_cap_allowed):
a car slows to the limit through its cruise target 3 s after the limit held.
KOVA: 모든 차 한 계산(RoadLimitTarget) — 더 높은 제한 3초면 운전자 숫자까지 다시(위로 0), 차마다 보내는 길만 다름, 상한 0.
"""
from dataclasses import dataclass
import math

from openpilot.common.constants import CV
from openpilot.kovapilot.navigation.kova_navi_udp import MAX_LIMIT_KPH, MIN_LIMIT_KPH
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_MAX, V_CRUISE_MIN

# KOVA kova_limitlower_1208 (janpoo 12/08 20:11, 20:16): off / on (lower only); the old 1 raise only and 2 raise and lower
# moved (config/kova_params.py RENAMED_KEYS). KOVA: 끔·켬(내리기만).
OFF, ON = 0, 1
SYNC_HOLD_NS = 3_000_000_000
SET_EPS_KPH = 0.05  # set speeds are on the 1 km/h (or IMPERIAL_INCREMENT) grid
# KOVA kova_teslanavlimitimpl_1211: back up (1B) only to a higher limit at most this over the current cluster speed - the reach
# of kova_setspd120_1207 (rlog 7d7 234.58-238.46: a short wrong 120 among 50s at 46 km/h changes nothing).
# KOVA: 다시 올림은 지금 속도 + 60 km/h 안의 제한만(잘못 읽은 짧은 높은 제한은 안 따름).
BACK_UP_REACH_KPH = 60.0


def limit_number(limit_kph: float | None, is_metric: bool) -> int | None:
  """The limit as the cluster shows it: km/h, or mph on an imperial car. None when unknown or out of range."""
  if limit_kph is None or not math.isfinite(limit_kph) or not MIN_LIMIT_KPH <= limit_kph <= MAX_LIMIT_KPH:
    return None
  return round(limit_kph) if is_metric else round(limit_kph * CV.KPH_TO_MPH)


def limit_set_kph(number: int, is_metric: bool) -> float:
  """The set speed that shows the limit number (VCruiseHelper keeps an imperial set speed on the IMPERIAL_INCREMENT grid)."""
  kph = float(number) if is_metric else round(number * IMPERIAL_INCREMENT, 1)
  return min(max(kph, float(V_CRUISE_MIN)), float(V_CRUISE_MAX))


def sync_set_speed(mode: int, set_kph: float, target_kph: float) -> float | None:
  """The one place that decides a change of the set speed: on, the limit set speed when the set speed is over it; else None.
  KOVA kova_limitlower_1208 (janpoo 12/08 20:11): never a raise (before: up to the limit, within RAISE_REACH_KPH of the
  current speed). KOVA: 켬에서 설정이 제한보다 높을 때만 제한으로 내림, 올림 없음."""
  if mode == ON and set_kph > target_kph + SET_EPS_KPH:
    return target_kph
  return None


@dataclass
class RoadLimitSync:
  limit: int | None = None  # the last valid limit number (a lost limit keeps it)
  limit_since_ns: int = 0  # since when that number lasts
  driving_since_ns: int | None = None
  declined: bool = False  # the driver changed the set speed under declined_limit
  declined_limit: int | None = None
  set_prev_kph: float | None = None  # the set speed after the last engaged step

  def update(self, *, now_ns: int, mode: int, limit_kph: float | None, is_metric: bool, engaged: bool, driving: bool,
             buttons: bool, set_kph: float) -> float | None:
    """One card step after the cruise buttons and the accelerator sync. Returns the set speed to use, or None.

    KOVA kova_limitlower_1208: no new_engagement (an engagement keeps the driver's choice) and no speed_kph (no raise bound)."""
    number = limit_number(limit_kph, is_metric)
    if number is not None and number != self.limit:
      self.limit, self.limit_since_ns = number, now_ns
    held = self.limit is not None and now_ns - self.limit_since_ns >= SYNC_HOLD_NS
    # KOVA kova_limitlower_1208 (janpoo 12/08 20:11 '운전자가 제한 속도이상으로 속도를 올리면 그냥 유지'): only a different limit
    # held SYNC_HOLD_NS ends the driver's choice, an engagement (brake or pedal resume, RES, SET, MAIN) does not.
    # KOVA: 운전자 바꿈은 다른 제한이 3초 이어질 때만 지움(다시 켜도 그대로).
    if self.declined and held and self.limit != self.declined_limit:
      self.declined = False
    if engaged and self.set_prev_kph is not None and abs(set_kph - self.set_prev_kph) > SET_EPS_KPH:
      self.declined, self.declined_limit = True, self.limit
    if not driving:
      self.driving_since_ns = None
    elif self.driving_since_ns is None:
      self.driving_since_ns = now_ns
    target = None
    if (mode == ON and driving and number is not None and held and not buttons and not self.declined
        and now_ns - max(self.limit_since_ns, self.driving_since_ns) >= SYNC_HOLD_NS):
      target = sync_set_speed(mode, set_kph, limit_set_kph(number, is_metric))
    self.set_prev_kph = (set_kph if target is None else target) if engaged else None
    return target

  def follows(self, mode: int) -> bool:
    """On and the last valid limit is followed: the cluster number is set to it once it has lasted SYNC_HOLD_NS while driving
    when over it (kova_speedfix_1204). False once the driver changed the set speed under that limit (until a different limit
    held SYNC_HOLD_NS; kova_limitlower_1208: an engagement keeps it), with no limit, and with OFF.
    KOVA: 켬·제한 있음·운전자 바꿈 아님일 때 참(plannerd 도로 제한 상한)."""
    return mode == ON and self.limit is not None and not (self.declined and self.limit == self.declined_limit)


def _following(sync: RoadLimitSync, *, now_ns: int, mode: int, number: int | None, driving: bool, buttons: bool) -> bool:
  """After sync.update() of this step: this step's limit number lasted SYNC_HOLD_NS while driving, no cruise button is pressed
  or held and the driver did not change the set speed under it - when RoadLimitSync lowers (kova_teslanavlimitimpl_1211)."""
  return bool(mode == ON and driving and number is not None and number == sync.limit and not buttons and not sync.declined and
              sync.driving_since_ns is not None and now_ns - max(sync.limit_since_ns, sync.driving_since_ns) >= SYNC_HOLD_NS)


@dataclass
class RoadLimitTarget:
  """KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36 '같은 로직과 기준 ... 차량으로 보내는 방식만 달리', 08:15:59, 08:39:52,
  09:13:08 '1. B'): the road speed limit target of every car, next to RoadLimitSync (the lowering, as before). The target is the
  lower of the driver's number D and the held limit; a higher limit held 3 s brings it back up to D, never over it; a lost limit
  and engaging again keep it; a change by the driver leaves it alone while that limit lasts; a limit more than
  BACK_UP_REACH_KPH over the current speed brings nothing back up. Two ways to the car
  (stock_plan.road_limit_path):
  - set_speed(): the set speed number is the target (Hyundai/Kia openpilot longitudinal). D is remembered: a number the sync
    wrote is not the driver's; the buttons, the accelerator sync and an engagement at another number set D, an engagement
    back at the number the sync wrote (RES) keeps it.
  - target(): the car keeps the set speed number (Tesla TACC), D is that number every step and the target is the comma target
    under it. The driver's wheel moves the target as much as the TACC number moved (TACC 100, limit 80: - once 79, + once 81)
    and leaves it alone while that limit lasts; never over the TACC number.
  KOVA: 모든 차 한 계산 — 목표 = 낮은 쪽(운전자 숫자, 잡힌 제한), 더 높은 제한 3초면 운전자 숫자까지(위로 0), 끊김·다시 켬 유지,
  운전자가 바꾸면 그 제한 동안 풂. 현대·기아 = 설정 숫자가 목표 / 테슬라 = TACC 숫자 그대로, 콤마 목표만(휠은 누른 만큼)."""
  driver_kph: float | None = None  # D on the set speed path
  written_kph: float | None = None  # the set speed path: the last number the sync wrote
  cap_kph: float | None = None  # the target path: the comma target (None: the TACC number)
  number_prev_kph: float | None = None  # the set speed / TACC number after the last engaged step

  def set_speed(self, sync: RoadLimitSync, *, now_ns: int, mode: int, limit_kph: float | None, is_metric: bool, engaged: bool,
                driving: bool, buttons: bool, set_kph: float, speed_kph: float) -> float | None:
    """One card step on the set speed path, after the cruise buttons and the accelerator sync: the new set speed or None."""
    if engaged:
      if self.number_prev_kph is not None:
        driver = abs(set_kph - self.number_prev_kph) > SET_EPS_KPH  # the buttons or the accelerator sync
      else:  # engaging: back at the number the sync wrote (RES) keeps D; another number (SET, a pedal resume) is D
        driver = self.driver_kph is None or self.written_kph is None or abs(set_kph - self.written_kph) > SET_EPS_KPH
      if driver:
        self.driver_kph = set_kph
    target = sync.update(now_ns=now_ns, mode=mode, limit_kph=limit_kph, is_metric=is_metric, engaged=engaged, driving=driving,
                         buttons=buttons, set_kph=set_kph)
    number = limit_number(limit_kph, is_metric)
    if (target is None and self.driver_kph is not None and number is not None and
        _following(sync, now_ns=now_ns, mode=mode, number=number, driving=driving, buttons=buttons)):
      limit_set = limit_set_kph(number, is_metric)
      back = min(self.driver_kph, limit_set)
      if back > set_kph + SET_EPS_KPH and limit_set <= speed_kph + BACK_UP_REACH_KPH:
        target = sync.set_prev_kph = back  # the sync's own change, not the driver's
    if target is not None:
      self.written_kph = target
    self.number_prev_kph = (set_kph if target is None else target) if engaged else None
    return target

  def target(self, sync: RoadLimitSync, *, now_ns: int, mode: int, limit_kph: float | None, is_metric: bool, engaged: bool,
             driving: bool, buttons: bool, set_kph: float, speed_kph: float) -> float | None:
    """One card step on the target path; set_kph is the car's set speed number (TACC). The comma target while engaged and under
    that number, else None (the TACC number as before)."""
    if engaged and self.cap_kph is not None and self.number_prev_kph is not None:
      moved = set_kph - self.number_prev_kph
      if abs(moved) > SET_EPS_KPH:  # the driver's wheel (1 B): the comma target moves as much
        self.cap_kph = max(self.cap_kph + moved, float(V_CRUISE_MIN))
    current = set_kph if self.cap_kph is None else min(self.cap_kph, set_kph)
    lowered = sync.update(now_ns=now_ns, mode=mode, limit_kph=limit_kph, is_metric=is_metric, engaged=engaged, driving=driving,
                          buttons=buttons, set_kph=current)
    number = limit_number(limit_kph, is_metric)
    if lowered is not None:
      self.cap_kph = lowered
    elif (self.cap_kph is not None and number is not None and
          _following(sync, now_ns=now_ns, mode=mode, number=number, driving=driving, buttons=buttons)):
      limit_set = limit_set_kph(number, is_metric)
      back = min(set_kph, limit_set)
      if back > current + SET_EPS_KPH and limit_set <= speed_kph + BACK_UP_REACH_KPH:
        self.cap_kph = sync.set_prev_kph = back  # the sync's own change, not the driver's
    if engaged and self.cap_kph is not None and self.cap_kph >= set_kph - SET_EPS_KPH:
      self.cap_kph = None  # at or over the TACC number: the TACC number as before
    self.number_prev_kph = set_kph if engaged else None
    return min(self.cap_kph, set_kph) if engaged and self.cap_kph is not None else None
