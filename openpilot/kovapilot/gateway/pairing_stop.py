"""Physical owner registration only; do not use this to authorize other device actions."""

import math
import time

from openpilot.kovapilot.config.parked_setting import fresh_message


OFFROAD_ALERT = "Offroad_KovaLinkPairing"
SERVICES = ("carState", "carControl", "selfdriveState")
FRESH_NS = 500_000_000
# KOVA kova_kovaweb_1216 D1 (janpoo 12/16 09:3x 여쭤, 무답 = B): the comma-screen code for kovaweb's owner registration shows
# only stopped (P, or D with the brake held, disengaged) or offroad, as before (B). True = A: also while moving, small in a
# corner that no alert uses, for the same 2 minutes. KOVA: D1 스위치 — 무답 B(멈췄·시동 끔만), True 면 A(움직여도 작게).
CODE_WHILE_MOVING = False


def stopped(sm, now_ns):
  try:
    return _stopped(sm, now_ns)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False  # Unavailable or malformed vehicle data can never authorize or draw a code.


def _stopped(sm, now_ns):
  if not all(fresh_message(sm, now_ns, service) for service in SERVICES):
    return False
  car, cc, sd = (sm[s] for s in SERVICES)
  gear = str(car.gearShifter)
  return bool(car.canValid and car.standstill and math.isfinite(car.vEgo) and abs(car.vEgo) < 0.1 and
              (gear == "park" or (gear == "drive" and car.brakePressed)) and
              not (cc.enabled or cc.latActive or cc.longActive or sd.enabled or sd.active))


def may_show(sm, now_ns):
  """The code may show and be used: stopped (B), or with CODE_WHILE_MOVING (D1 A) whenever the vehicle data is fresh."""
  if stopped(sm, now_ns):
    return True
  try:
    return CODE_WHILE_MOVING and all(fresh_message(sm, now_ns, service) for service in SERVICES)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


class PairingStop:
  """Only the event loop reads the sockets. Request threads consume an expiring snapshot."""

  def __init__(self, offroad, sm, now=time.monotonic_ns):
    self.offroad, self.sm, self.now = offroad, sm, now
    self.until = -1

  def refresh(self):
    self.sm.update(0)
    now = self.now()
    self.until = min(self.sm.logMonoTime[s] for s in SERVICES) + FRESH_NS if may_show(self.sm, now) else -1

  def __call__(self):
    return self.offroad() or self.now() <= self.until
