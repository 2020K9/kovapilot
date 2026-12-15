"""Set speed when cruise engages again (janpoo 11/30 19:09, carrot's policy; longitudinal/resume_set_speed.py).

Before, the brake release engaged at the initial cruise speed (at least 40 km/h): released at 20 km/h, the car sped up
to 40, and at a stop behind a lead it also took 40 instead of the set speed of before. SET/- and the MAIN start took it
too (janpoo 11/30 20:25: the current speed, at least 8 km/h)."""
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CruiseAcceleratorSyncBridge
from openpilot.kovapilot.longitudinal.cruise_accelerator_sync import MIN_PRESS_SAMPLES
from openpilot.kovapilot.longitudinal.resume_set_speed import (MOMENT_WINDOW_STEPS, ResumeSetSpeed, Start,
                                                                resume_set_speed)
from openpilot.selfdrive.car.cruise import V_CRUISE_INITIAL, V_CRUISE_MIN, VCruiseHelper


def card_setup(*, is_metric=True, pcm=False):
  # card order: update_v_cruise, initialize_v_cruise and resume_set_speed on the engaging step, then the bridge
  helper = VCruiseHelper(car.CarParams(pcmCruise=pcm, openpilotLongitudinalControl=True))
  bridge = CruiseAcceleratorSyncBridge(helper)
  resume = ResumeSetSpeed()
  state = {"enabled_prev": False, "cs_prev": car.CarState.new_message()}

  def step(speed_kph, *, gas=False, brake=False, enabled=True, buttons=(), available=True):
    CS = car.CarState.new_message(vEgo=speed_kph * CV.KPH_TO_MS, vEgoCluster=speed_kph * CV.KPH_TO_MS, gasPressed=gas,
                                  brakePressed=brake, standstill=speed_kph == 0, cruiseState={"available": available},
                                  buttonEvents=[{"type": b, "pressed": p} for b, p in buttons])
    CC = car.CarControl.new_message(enabled=enabled, longActive=enabled and not gas)
    helper.update_v_cruise(CS, CC.enabled, is_metric=is_metric)
    if enabled and not state["enabled_prev"]:
      kept_kph = helper.v_cruise_kph_last
      helper.initialize_v_cruise(state["cs_prev"], V_CRUISE_INITIAL)
      resume.initialize(state["cs_prev"], helper, kept_kph=kept_kph, accelerator_alone=bridge.accelerator_alone(state["cs_prev"]),
                        is_metric=is_metric)
    resume.update(CS)
    bridge.update(CS, CC, inputs_valid=True, cruise_engaged=enabled and state["enabled_prev"], enabled=True,
                  stock_shadow=False, disengage_on_accelerator=False, is_metric=is_metric)
    state["enabled_prev"] = enabled
    state["cs_prev"] = CS
    return helper.v_cruise_kph

  return helper, resume, step


def engaged_at(step, set_kph):
  """Engaged with SET at set_kph (SET sets the current speed)."""
  step(set_kph, enabled=False)
  step(set_kph, enabled=False, buttons=[("decelCruise", True)])
  step(set_kph, enabled=False, buttons=[("decelCruise", False)])
  assert step(set_kph) == set_kph
  for _ in range(5):
    step(set_kph)


def brake_to(step, speed_kph):
  step(speed_kph, brake=True, enabled=False)
  for _ in range(20):
    step(speed_kph, brake=True, enabled=False)


def test_table():
  assert resume_set_speed(Start.BRAKE_MOVING, 23.0, 60.0) == 23.0
  assert resume_set_speed(Start.BRAKE_MOVING, 75.0, 60.0) == 75.0
  assert resume_set_speed(Start.BRAKE_STOPPED, 8.0, 60.0) == 60.0
  assert resume_set_speed(Start.BRAKE_STOPPED, 8.0, None) == 8.0
  assert resume_set_speed(Start.ACCELERATOR, 30.0, 60.0) == 30.0
  assert resume_set_speed(Start.ACCELERATOR, 80.0, 60.0) == 80.0
  assert resume_set_speed(Start.ACCELERATOR, 30.0, None) == 30.0
  assert resume_set_speed(Start.RESUME_BUTTON, 30.0, 60.0) == 60.0
  assert resume_set_speed(Start.RESUME_BUTTON, 70.0, 60.0) == 70.0
  assert resume_set_speed(Start.RESUME_BUTTON, 30.0, None) == 30.0
  assert resume_set_speed(Start.RESUME_BUTTON, 8.0, None) == 8.0
  assert resume_set_speed(Start.OTHER, 30.0, 60.0) == 30.0
  assert resume_set_speed(Start.OTHER, 30.0, None) == 30.0
  assert resume_set_speed(Start.OTHER, 8.0, 60.0) == 8.0


# 1. brake released while moving: the current speed
def test_brake_release_while_moving_sets_the_current_speed():
  for release_kph, shown in ((20.0, 20), (23.4, 23), (5.0, V_CRUISE_MIN), (55.6, 56)):
    _, resume, step = card_setup()
    engaged_at(step, 60)
    brake_to(step, release_kph)
    step(release_kph, enabled=False)  # the release
    for _ in range(30):  # pedal resume waits up to 0.5 s for panda
      step(release_kph, enabled=False)
    assert step(release_kph) == shown, release_kph
    assert resume.last_start == Start.BRAKE_MOVING


def test_brake_release_moving_without_a_set_speed_before_sets_the_current_speed():
  _, _, step = card_setup()
  step(20.0, enabled=False)
  brake_to(step, 20.0)
  step(20.0, enabled=False)
  assert step(20.0) == 20


def test_engagement_long_after_the_release_sets_the_current_speed():
  # no driver moment in the last MOMENT_WINDOW_STEPS: not a pedal start, the other rule: the current speed (before 40)
  _, resume, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 20.0)
  for _ in range(MOMENT_WINDOW_STEPS + 2):
    step(20.0, enabled=False)
  assert step(20.0) == 20
  assert resume.last_start == Start.OTHER


# 2. brake released at a stop (lead close, traffic): the set speed kept from before
def test_brake_release_at_a_stop_keeps_the_set_speed():
  # rlog 79c 2026-11-27 4674 s: set 54, stopped, the brake release engaged 1.19 s later at 40 (now 54)
  _, resume, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 30.0)
  brake_to(step, 0.0)
  step(0.0, enabled=False)
  for _ in range(118):
    step(0.0, enabled=False)
  assert step(0.0) == 60
  assert resume.last_start == Start.BRAKE_STOPPED


def test_brake_release_at_a_stop_without_a_set_speed_starts_at_the_minimum():
  _, _, step = card_setup()
  brake_to(step, 0.0)
  step(0.0, enabled=False)
  assert step(0.0) == V_CRUISE_MIN


def test_main_off_clears_the_kept_set_speed():
  _, _, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 0.0)
  step(0.0, brake=True, enabled=False, available=False)  # MAIN off
  step(0.0, brake=True, enabled=False)
  step(0.0, enabled=False)
  assert step(0.0) == V_CRUISE_MIN


# 3. accelerator: the current speed (carrot), then the held pedal raises it
def test_accelerator_below_the_kept_set_speed_sets_the_current_speed():
  _, resume, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 30.0)
  step(30.0, enabled=False)
  step(30.0, gas=True, enabled=False)
  assert step(30.0, gas=True) == 30
  assert resume.last_start == Start.ACCELERATOR


def test_accelerator_above_the_kept_set_speed_sets_the_current_speed_then_the_held_pedal_raises_it():
  # rlog 79c 2026-11-27 2621 s: set 43, driven to 60 without cruise, the accelerator release engaged: 60, not back to 43
  _, _, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 55.0)
  step(80.0, enabled=False)  # driven faster without cruise (a blinker, for example)
  step(80.0, gas=True, enabled=False)
  assert step(80.0, gas=True) == 80
  speed = 80.0
  for _ in range(MIN_PRESS_SAMPLES + 200):
    speed += 0.05
    step(speed, gas=True)
  assert step(speed, gas=True) == round(speed)
  assert step(speed) == round(speed)


def test_accelerator_tap_released_before_the_engagement():
  # pedal resume also engages at the accelerator release: the same rule, not the initial cruise speed
  _, resume, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 30.0)
  step(30.0, enabled=False)
  step(30.0, gas=True, enabled=False)
  step(30.0, gas=True, enabled=False)
  step(30.0, enabled=False)
  step(30.0, enabled=False)
  assert step(30.0) == 30
  assert resume.last_start == Start.ACCELERATOR


def test_accelerator_released_a_second_before_the_engagement():
  # rlog 79c 2026-11-27 2730 s: the release at 24.9 km/h engaged 1 s later at 40 km/h (now the current speed)
  _, resume, step = card_setup()
  engaged_at(step, 40)
  brake_to(step, 12.8)
  step(12.8, enabled=False)
  step(12.8, gas=True, enabled=False)
  for _ in range(30):
    step(20.0, gas=True, enabled=False)
  step(24.9, enabled=False)
  for _ in range(98):
    step(24.1, enabled=False)
  assert step(24.1) == 24
  assert resume.last_start == Start.ACCELERATOR


def test_accelerator_without_a_set_speed_sets_the_current_speed():
  for speed_kph, shown in ((0.0, V_CRUISE_MIN), (23.4, 23), (61.0, 61)):
    _, _, step = card_setup()
    step(speed_kph, enabled=False)
    step(speed_kph, gas=True, enabled=False)
    assert step(speed_kph, gas=True) == shown, speed_kph


# 4. RES: back to the set speed of before, the current speed when faster
def test_resume_button_returns_to_the_kept_set_speed():
  for speed_kph, shown in ((30.0, 60), (72.0, 72)):
    _, resume, step = card_setup()
    engaged_at(step, 60)
    brake_to(step, 30.0)
    step(speed_kph, enabled=False)
    step(speed_kph, enabled=False, buttons=[("accelCruise", True)])
    step(speed_kph, enabled=False, buttons=[("accelCruise", False)])
    assert step(speed_kph) == shown, speed_kph
    assert resume.last_start == Start.RESUME_BUTTON


def test_resume_button_after_a_brake_release_is_the_resume_rule():
  _, _, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 30.0)
  step(30.0, enabled=False)  # brake released, then RES before pedal resume engaged
  step(30.0, enabled=False, buttons=[("accelCruise", True)])
  step(30.0, enabled=False, buttons=[("accelCruise", False)])
  assert step(30.0) == 60


def test_first_resume_button_without_a_set_speed_before_sets_the_current_speed():
  # janpoo 11/30 21:57 2B: the first RES after starting (no set speed of before) sets the current speed like SET; before,
  # initialize_v_cruise took at least the initial cruise speed (40 km/h): RES at 20 km/h sped up to 40
  for speed_kph, shown in ((20.0, 20), (55.0, 55), (23.4, 23), (0.0, V_CRUISE_MIN)):
    _, resume, step = card_setup()
    step(speed_kph, enabled=False)
    step(speed_kph, enabled=False, buttons=[("accelCruise", True)])
    step(speed_kph, enabled=False, buttons=[("accelCruise", False)])
    assert step(speed_kph) == shown, speed_kph
    assert resume.last_start == Start.RESUME_BUTTON


# 5. SET, MAIN and other engagements: the current speed (janpoo 11/30 20:25; before at least 40 km/h)
def test_set_button_sets_the_current_speed():
  for speed_kph, shown in ((50.0, 50), (20.0, 20), (23.4, 23), (5.0, V_CRUISE_MIN)):
    _, resume, step = card_setup()
    engaged_at(step, 60)
    brake_to(step, speed_kph)
    step(speed_kph, enabled=False)  # brake released, then SET
    step(speed_kph, enabled=False, buttons=[("decelCruise", True)])
    step(speed_kph, enabled=False, buttons=[("decelCruise", False)])
    assert step(speed_kph) == shown, speed_kph
    assert resume.last_start == Start.OTHER


def test_set_button_without_a_set_speed_before_sets_the_current_speed():
  # SET at 20 km/h: 20 (before 40, the car sped up); at 50 km/h: 50; standing: the minimum 8
  for speed_kph, shown in ((20.0, 20), (50.0, 50), (0.0, V_CRUISE_MIN), (145.0 + 10.0, 145)):
    _, resume, step = card_setup()
    step(speed_kph, enabled=False)
    step(speed_kph, enabled=False, buttons=[("decelCruise", True)])
    step(speed_kph, enabled=False, buttons=[("decelCruise", False)])
    assert step(speed_kph) == shown, speed_kph
    assert resume.last_start == Start.OTHER
    for _ in range(5):  # the release does not step the set speed afterwards
      assert step(speed_kph) == shown, speed_kph


def test_set_button_at_a_stop_with_a_set_speed_before_sets_the_minimum():
  # standing behind a lead, SET: the current speed (8), not the set speed of before (only the brake release keeps it)
  _, _, step = card_setup()
  engaged_at(step, 60)
  brake_to(step, 0.0)
  step(0.0, enabled=False)
  step(0.0, enabled=False, buttons=[("decelCruise", True)])
  step(0.0, enabled=False, buttons=[("decelCruise", False)])
  assert step(0.0) == V_CRUISE_MIN


def test_set_button_with_the_accelerator_held_sets_the_current_speed():
  _, resume, step = card_setup()
  step(12.8, enabled=False)
  step(12.8, gas=True, enabled=False)
  step(12.8, gas=True, enabled=False, buttons=[("decelCruise", True)])
  step(12.8, gas=True, enabled=False, buttons=[("decelCruise", False)])
  assert step(12.8, gas=True) == 13
  assert resume.last_start == Start.OTHER


def test_main_press_sets_the_current_speed():
  for speed_kph, shown in ((20.0, 20), (0.0, V_CRUISE_MIN), (57.6, 58)):
    _, resume, step = card_setup()
    step(speed_kph, enabled=False, available=False)
    step(speed_kph, enabled=False, buttons=[("mainCruise", True)])
    step(speed_kph, enabled=False, buttons=[("mainCruise", False)])
    for _ in range(5):
      step(speed_kph, enabled=False)
    assert step(speed_kph) == shown, speed_kph
    assert resume.last_start == Start.OTHER


def test_main_press_after_a_brake_release_sets_the_current_speed():
  _, resume, step = card_setup()
  step(20.0, enabled=False)
  brake_to(step, 20.0)
  step(20.0, enabled=False)
  step(20.0, enabled=False, buttons=[("mainCruise", True)])
  step(20.0, enabled=False, buttons=[("mainCruise", False)])
  for _ in range(5):
    step(20.0, enabled=False)
  assert step(20.0) == 20
  assert resume.last_start == Start.OTHER


def test_imperial_set_button_uses_the_mph_grid():
  _, _, step = card_setup(is_metric=False)
  step(20.0, enabled=False)
  step(20.0, enabled=False, buttons=[("decelCruise", True)])
  step(20.0, enabled=False, buttons=[("decelCruise", False)])
  assert step(20.0) == round(20.0 * CV.KPH_TO_MPH) * round(CV.MPH_TO_KPH, 1)


def test_first_start_from_a_stop_starts_at_the_minimum():
  _, _, step = card_setup()
  step(0.0, enabled=False)
  step(0.0, gas=True, enabled=False)
  assert step(0.0, gas=True) == V_CRUISE_MIN


def test_imperial_brake_release_uses_the_mph_grid():
  _, _, step = card_setup(is_metric=False)
  engaged_at(step, 64)
  brake_to(step, 30.0)
  step(30.0, enabled=False)
  assert step(30.0) == round(30.0 * CV.KPH_TO_MPH) * round(CV.MPH_TO_KPH, 1)


def test_pcm_cruise_is_left_to_the_car():
  helper, resume, _ = card_setup(pcm=True)
  CS = car.CarState.new_message(vEgo=20 * CV.KPH_TO_MS, cruiseState={"available": True})
  helper.v_cruise_kph = 70
  resume.initialize(CS, helper, kept_kph=70, accelerator_alone=False, is_metric=True)
  assert helper.v_cruise_kph == 70
  assert resume.last_start == Start.OTHER
