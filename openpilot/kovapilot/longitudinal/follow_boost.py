"""KOVA kova_drive10_1216 (janpoo 12/16 20:03:52 '선행 차량 추종시 … 1 2 3 4 단계 모두 좀 추종 가속을 조금 올릴 필요'): a little more
acceleration while following a lead that pulls away.

In 1.0 the planner takes the smallest of the lead MPC, the cruise, the driving model (e2e) and the speed caps
(longitudinal_planner.py). Following a lead that speeds up, the model candidate was the smallest nearly all the time (drive
00000828 12/16: 86 stretches, model 'e2e' source, our 0.29 to 0.74 m/s^2 against the lead's 0.64 to 0.91 m/s^2), so the gap grew and
the car felt slow at every gap level.

Here the model candidate alone gets a bias and a share of its own acceleration by the gap level (FOLLOW_BOOST), only while
  - we drive (2 m/s or more; the start from a stop stays with the launch profile),
  - a radar-matched lead (model probability 0.5 or more) drives away from us (0.5 m/s faster, its acceleration 0.2 m/s^2 or more;
    to keep it: 0.2 m/s faster and not braking),
  - the gap is at least the gap level's following distance (the lead MPC's own distance),
  - the model asks for no braking and no stop, and no speed cap, curve or lane change holds the plan.
The boost comes in at FOLLOW_BOOST_JERK and drops at once. The lead MPC and the cruise candidate stay in the minimum, so the car
never gets closer than the gap level's distance and never goes over the set speed; braking is never changed.
KOVA: 앞차가 멀어질 때(빨라질 때)만 모델 후보에 칸별로 조금 더함 — 앞차 MPC·크루즈는 그대로 최소값에 남아 간격·설정 속도는 안 넘음.
"""
from math import isfinite

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (get_T_FOLLOW, get_safe_obstacle_distance,
                                                                              get_stopped_equivalence_factor)

Personality = log.LongitudinalPersonality
# (bias m/s^2, share of the model's own acceleration) by gap level 1-4 (aggressive, standard, relaxed, moreRelaxed)
FOLLOW_BOOST = {
  Personality.aggressive: (0.20, 0.15),
  Personality.standard: (0.15, 0.10),
  Personality.relaxed: (0.12, 0.10),
  Personality.moreRelaxed: (0.10, 0.10),
}
FOLLOW_BOOST_DEFAULT = FOLLOW_BOOST[Personality.standard]
MIN_SPEED = 2.0            # m/s
LEAD_PROB = 0.5
START_REL_SPEED = 0.5      # m/s the lead is faster than us to start
HOLD_REL_SPEED = 0.2       # m/s to keep going
START_LEAD_ACCEL = 0.2     # m/s^2 the lead speeds up to start
HOLD_LEAD_ACCEL = 0.0      # m/s^2 to keep going (not braking)
FOLLOW_BOOST_JERK = 0.5    # m/s^3 the boost comes in at


def follow_boost_values(personality) -> tuple[float, float]:
  # the selfdriveState field reads as a capnp enum: compare, do not hash
  return next((v for level, v in FOLLOW_BOOST.items() if personality == level), FOLLOW_BOOST_DEFAULT)


def following_distance(v_ego: float, v_lead: float, personality) -> float:
  """The lead MPC's distance at these speeds for the gap level (long_mpc: safe obstacle distance - the lead's stopping one)."""
  t_follow = get_T_FOLLOW(personality if personality is not None else Personality.standard)
  return get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead)


class FollowBoost:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.active = False
    self.boost = 0.0

  def _gate(self, lead, v_ego: float, personality) -> bool:
    if lead is None or not getattr(lead, 'present', False) or not getattr(lead, 'radar', False):
      return False
    values = (lead.dRel, lead.vLead, lead.aLeadK, lead.modelProb)
    if not all(isfinite(v) for v in values) or lead.dRel <= 0.0 or lead.modelProb < LEAD_PROB:
      return False
    rel, acc = (START_REL_SPEED, START_LEAD_ACCEL) if not self.active else (HOLD_REL_SPEED, HOLD_LEAD_ACCEL)
    if lead.vLead - v_ego < rel or lead.aLeadK < acc:
      return False
    return lead.dRel >= following_distance(v_ego, lead.vLead, personality)

  def update(self, *, enabled: bool, lead, v_ego: float, a_e2e: float, should_stop_e2e: bool, held: bool, personality) -> float:
    """The model candidate: a_e2e, or a_e2e + the boost while following a lead that pulls away."""
    ok = (enabled and not held and not should_stop_e2e and isfinite(v_ego) and v_ego >= MIN_SPEED and isfinite(a_e2e) and
          a_e2e >= 0.0 and self._gate(lead, v_ego, personality))
    if not ok:
      self.reset()
      return a_e2e
    self.active = True
    bias, share = follow_boost_values(personality)
    target = bias + share * a_e2e
    self.boost = min(target, self.boost + FOLLOW_BOOST_JERK * self.dt)
    return a_e2e + self.boost
