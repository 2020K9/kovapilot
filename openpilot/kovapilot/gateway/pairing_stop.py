"""Physical owner registration only; do not use this to authorize other device actions."""

import math
import time

from openpilot.kovapilot.config.parked_setting import fresh_message


OFFROAD_ALERT = "Offroad_KovaLinkPairing"
SERVICES = ("carState", "carControl", "selfdriveState")
FRESH_NS = 500_000_000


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


class PairingStop:
  """Only the event loop reads the sockets. Request threads consume an expiring snapshot."""

  def __init__(self, offroad, sm, now=time.monotonic_ns):
    self.offroad, self.sm, self.now = offroad, sm, now
    self.until = -1

  def refresh(self):
    self.sm.update(0)
    now = self.now()
    self.until = min(self.sm.logMonoTime[s] for s in SERVICES) + FRESH_NS if stopped(self.sm, now) else -1

  def __call__(self):
    return self.offroad() or self.now() <= self.until
