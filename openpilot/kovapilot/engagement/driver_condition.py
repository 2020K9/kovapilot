"""The driver's belt and door: a driver condition, not a fault (janpoo 11/30 14:54, 14:56, 15:06).

openpilot turns itself off for an open door or an unlatched driver seatbelt (doorOpen, seatbeltNotLatched: SOFT_DISABLE
with NO_ENTRY). Always-on lateral took them for a system fault: in 000007b5 (4516.05 s, Park, standing still) unlatching
the belt turned it off with "TAKE CONTROL / Always-on Steering Off", also in 000007b1 and 000007b2. janpoo:

- stopped (P, R or N, or the car standing still): always-on lateral stays on and only pauses its steering, no alert, no
  sound; with the belt latched, the door closed and Drive it steers again by itself. The car events stay doorOpen and
  seatbeltNotLatched, so engaged cruise standing still with the door open disengages as before.
- driving (any other gear and moving) with openpilot steering (cruise engaged or always-on lateral on): steering and
  cruise go on and only warn, "Seatbelt Unlatched" or "Door Open" with a chime, never "TAKE CONTROL" or a disengagement:
  the events doorOpenDriving and seatbeltUnlatchedDriving have no disable type.
- the belt with cruise engaged in Drive also while standing still (janpoo 12/01 12:52 "the belt unlatched keeps cruise,
  only the warning"): stopping in traffic with the belt unlatched, or unlatching it there, keeps cruise with the belt
  warning (seatbeltUnlatchedDriving); before, it disengaged at every stop with "openpilot will disengage". Always-on
  lateral alone standing still stays the quiet pause above, P, R and N end cruise by the gear anyway, the door is unchanged.
- a new engagement stays refused while either is present (NO_ENTRY in both), with cruise standing by that also means
  no new cruise engagement with the belt unlatched (janpoo 11/30 14:13 criterion 7): the first engagement, the pedal
  resume after a brake and SET or RES all wait for the belt.
- a real fault at the same moment still turns always-on lateral off with "TAKE CONTROL" (always_lateral_runtime.py).

One condition (belt, door) and one state (stopped or driving, steering or not) pick the event, the car events
(selfdrive/car/car_events.py) and always-on lateral (bridges/always_lateral_runtime.py) both read it from here.
Panda safety reads neither the belt nor the door (opendbc safety), so its permission does not change.
sunnypilot MADS does the stopped part the same way (mads.py silentDoorOpen and silentSeatbeltNotLatched while standing
still), carrot does not look at the belt or the door for its always-on lateral at all.
"""
from opendbc.car.structs import car
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter

# Gears the driver selects to leave Drive: openpilot does not drive in them.
STOPPED_GEARS = (GearShifter.neutral, GearShifter.park, GearShifter.reverse)
# (carState field, event stopped or without openpilot steering, event while driving with openpilot steering)
DRIVER_CONDITIONS = (
  ("doorOpen", EventName.doorOpen, EventName.doorOpenDriving),
  ("seatbeltUnlatched", EventName.seatbeltNotLatched, EventName.seatbeltUnlatchedDriving),
)
DRIVER_CONDITION_EVENTS = frozenset(name for _, stopped, driving in DRIVER_CONDITIONS for name in (stopped, driving))
# Conditions that keep engaged cruise also standing still in Drive (janpoo 12/01 12:52: the belt; the door is not in it).
CRUISE_STANDSTILL_KEEP = frozenset(("seatbeltUnlatched",))


def stopped(CS) -> bool:
  """P, R or N, or the car standing still."""
  return CS.gearShifter in STOPPED_GEARS or CS.standstill


def driver_condition_events(CS, steering_engaged: bool, cruise_engaged: bool = False) -> list[int]:
  """The car events for the driver's belt and door. steering_engaged: openpilot engaged or always-on lateral on;
  cruise_engaged: openpilot engaged (cruise)."""
  driving = steering_engaged and not stopped(CS)
  cruise_in_drive = cruise_engaged and CS.gearShifter not in STOPPED_GEARS
  return [driving_event if driving or (cruise_in_drive and field in CRUISE_STANDSTILL_KEEP) else stopped_event
          for field, stopped_event, driving_event in DRIVER_CONDITIONS if getattr(CS, field)]
