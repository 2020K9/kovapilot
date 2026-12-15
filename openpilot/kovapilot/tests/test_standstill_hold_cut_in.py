"""Standstill hold and the cut-in car (kova_lead2_1202, janpoo 12/02 16:55 decision 2 B-1 + B-2).

The cut-in car is radarState leadTwo (present) nearer than leadOne or without leadOne, within my lane (|yRel| <= 1.5 m),
from a fresh valid radarState. B-1: while it still stands, the planner's start (the far lead driving off) does not let
go. B-2: without a first lead, it driving off lets go like the first lead does. A car in the next lane never lets go,
and the cut-in car disappearing alone does not let go. The accelerator and the brake work as before.
"""
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.longitudinal.lead_restart import MIN_DEPARTURE_MPS
from openpilot.kovapilot.longitudinal.standstill_hold import (CUT_IN_MAX_Y, GO_CONFIRM_NS, StandstillHold, cut_in_speed,
                                                              hold_inputs)
from openpilot.kovapilot.tests.test_standstill_hold import FRAME_NS, UPHILL, Car, soft_car

GO = {"enabled": True, "long_active": True, "stopping": False, "accel": 0.5}   # the planner starts
STOPPED = {"enabled": True, "long_active": True, "stopping": True, "accel": -0.5}
GO_FRAMES = GO_CONFIRM_NS // FRAME_NS + 1
STANDING, MOVING = 0.0, 1.0


def released_at(frames):
  return next((n for n, held in enumerate(frames) if not held), None)


# --- B-1: the far lead drives off, the near cut-in car still stands ---------------------------------------------------

@pytest.mark.parametrize("make", [lambda: soft_car(has_lead=True), lambda: Car(**STOPPED)])
def test_far_lead_drives_off_cut_in_standing_keeps_holding(make):
  car = make()                                         # soft hold (flat) or the engaged uphill hold
  assert all(car.frames(50, **STOPPED, has_lead=True, cut_in_v=STANDING))
  assert all(car.frames(1000, **GO, has_lead=True, cut_in_v=STANDING))       # 10 s: the planner goes, still held
  # the cut-in car drives off: lets go (the planner already went GO_CONFIRM_NS)
  assert not car.step(**GO, has_lead=True, cut_in_v=MOVING)


def test_cut_in_creeping_below_the_departure_speed_still_stands():
  car = soft_car(has_lead=True)
  assert all(car.frames(300, **GO, has_lead=True, cut_in_v=MIN_DEPARTURE_MPS - 0.01))
  assert not car.step(**GO, has_lead=True, cut_in_v=MIN_DEPARTURE_MPS)


# --- B-2: only the cut-in car, it drives off ---------------------------------------------------------------------------

def test_only_cut_in_car_drives_off_lets_go_like_the_first_lead():
  car = soft_car()
  assert all(car.frames(50, **STOPPED, cut_in_v=STANDING))
  assert all(car.frames(1000, **STOPPED, cut_in_v=STANDING))
  frames = car.frames(GO_FRAMES, **GO, cut_in_v=MOVING)
  first = soft_car()
  assert all(first.frames(1050, **STOPPED, has_lead=True))
  lead_frames = first.frames(GO_FRAMES, **GO, has_lead=True)
  assert frames == lead_frames                         # the same 0.2 s planner start as the first lead
  assert all(frames[:-1]) and not frames[-1]


def test_only_cut_in_car_standing_keeps_holding():
  car = soft_car()
  assert all(car.frames(1000, **GO, cut_in_v=STANDING))


# --- the next lane, a lost cut-in car ------------------------------------------------------------------------------------

def test_next_lane_car_drives_off_keeps_holding():
  # |yRel| > 1.5 m is not a cut-in car (cut_in_speed None): the soft hold without a first lead stays as before
  sm = radar_sm(two=lead(5.0, CUT_IN_MAX_Y + 0.1, MOVING))
  assert cut_in_speed(sm, NOW) is None
  car = soft_car()
  assert all(car.frames(1000, **GO, cut_in_v=cut_in_speed(sm, NOW)))


@pytest.mark.parametrize("has_lead", [False, True])
def test_cut_in_car_lost_alone_does_not_let_go(has_lead):
  car = soft_car(has_lead=has_lead)
  assert all(car.frames(50, **STOPPED, has_lead=has_lead, cut_in_v=STANDING))
  assert all(car.frames(1000, **GO, has_lead=has_lead, cut_in_v=None))      # lost (or radarState unusable): held
  assert not car.step(**GO, has_lead=has_lead, cut_in_v=MOVING)             # seen driving off again: lets go


def test_first_lead_only_as_before():
  car = soft_car()
  assert car.step(**STOPPED, has_lead=True)
  assert all(car.frames(100))
  frames = car.frames(GO_FRAMES, **GO, has_lead=True, cut_in_v=None)
  assert all(frames[:-1]) and not frames[-1]
  # a moving cut-in car with the first lead: as before
  car = soft_car()
  assert car.step(**STOPPED, has_lead=True)
  frames = car.frames(GO_FRAMES, **GO, has_lead=True, cut_in_v=MOVING)
  assert all(frames[:-1]) and not frames[-1]


def test_cut_in_seen_before_the_hold_does_not_stay():
  # a standing car in the lane seen while driving, gone before the stop: the hold lets go on the planner start as before
  car = Car(**GO, standstill=False, v_ego=3.0, a_ego=-0.5, cut_in_v=STANDING)
  assert not car.step()
  assert car.step(**STOPPED, standstill=True, v_ego=0.0, a_ego=0.0, cut_in_v=None)
  frames = car.frames(GO_FRAMES, **GO, cut_in_v=None)
  assert all(frames[:-1]) and not frames[-1]


def test_accelerator_and_brake_as_before_with_a_standing_cut_in():
  car = soft_car()
  assert car.step(**GO, cut_in_v=STANDING)
  assert not car.step(gas_pressed=True)                 # flat: the accelerator lets go at once
  car = soft_car(pitch_deg=UPHILL)
  assert car.step(**GO, cut_in_v=STANDING)
  assert not car.step(brake_pressed=True)               # the brake hands over at once


# --- cut_in_speed from radarState -----------------------------------------------------------------------------------------

NOW = 10_000_000_000


def lead(d, y, v, present=True):
  return SimpleNamespace(present=present, dRel=d, yRel=y, vLead=v)


NO_LEAD = lead(0.0, 0.0, 0.0, present=False)


def radar_sm(one=NO_LEAD, two=NO_LEAD, valid=True, alive=True, age_ns=50_000_000):
  return FakeSM({"radarState": SimpleNamespace(leadOne=one, leadTwo=two)}, valid, alive, NOW - age_ns)


class FakeSM(dict):
  def __init__(self, msgs, valid, alive, mono):
    super().__init__(msgs)
    self.valid = {"radarState": valid}
    self.alive = {"radarState": alive}
    self.logMonoTime = {"radarState": mono}


def test_cut_in_speed():
  assert cut_in_speed(radar_sm(two=lead(6.0, 0.3, 0.2)), NOW) == pytest.approx(0.2)                 # no first lead
  assert cut_in_speed(radar_sm(one=lead(12.0, 0.0, 0.0), two=lead(6.0, -1.2, 0.0)), NOW) == 0.0     # nearer
  assert cut_in_speed(radar_sm(one=lead(5.0, 0.0, 0.0), two=lead(6.0, 0.0, 0.0)), NOW) is None       # farther
  assert cut_in_speed(radar_sm(two=lead(6.0, CUT_IN_MAX_Y, 0.0)), NOW) == 0.0                        # lane edge
  assert cut_in_speed(radar_sm(two=lead(6.0, -CUT_IN_MAX_Y - 0.01, 0.0)), NOW) is None               # next lane
  assert cut_in_speed(radar_sm(one=lead(5.0, 0.0, 0.0)), NOW) is None                                # no second lead
  assert cut_in_speed(radar_sm(two=lead(6.0, float("nan"), 0.0)), NOW) is None
  ok = lead(6.0, 0.0, 0.0)
  assert cut_in_speed(radar_sm(two=ok, valid=False), NOW) is None                                   # invalid
  assert cut_in_speed(radar_sm(two=ok, alive=False), NOW) is None                                   # dead
  assert cut_in_speed(radar_sm(two=ok, age_ns=600_000_000), NOW) is None                            # old message
  assert cut_in_speed(radar_sm(two=ok, age_ns=-1), NOW) is None                                     # not this frame's


def test_hold_inputs_carry_the_cut_in_speed():
  from opendbc.car.structs import car
  CS = car.CarState.new_message(gearShifter="drive")
  CC = car.CarControl.new_message()
  assert hold_inputs(0, CS, CC, stopping=False, has_lead=False).cut_in_v is None
  assert hold_inputs(0, CS, CC, stopping=False, has_lead=False, cut_in_v=0.4).cut_in_v == pytest.approx(0.4)
  assert StandstillHold().cut_in_waiting is False
