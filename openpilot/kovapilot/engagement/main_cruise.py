"""MAIN start (engagement.auto_cruise, automatic cruise, Hyundai CAN FD angle steering with openpilot longitudinal).

janpoo 11/29 19:50: with the automatic cruise on, the driver MAIN press alone turns openpilot cruise on with the set speed
at the current speed, like the stock Ioniq 9 cruise (rlog 7a4, 2026-11-29: every driver MAIN press engaged the stock cruise
at once). Before, openpilot cruise waited for SET and the stock MAIN sync pressed the camera MAIN off again 1.5 s later.

The driver MAIN press toggles the openpilot MAIN (opendbc carstate driver_main_off, since f493d05a whatever the camera
MAIN shows, like carrot and sunnypilot; the camera is kept in HDA). The press turns the cruise on when carstate leaves
the cruise available after the press (the press turned the openpilot MAIN on; a press with it on, standby or engaged,
turns it off and makes the cruise unavailable) and openpilot is not engaged. Comma must be ready (CommaStartUp, the end
of "Getting Ready"): during it a MAIN press only turns the MAIN on, like SET would not engage either.
The start is requested at the release like SET, as a buttonEnable: every existing entry check (gear, doors,
seatbelt, brake, faults, no entry events) still applies in selfdrived, and the set speed starts like SET at the current
speed (card initialize_v_cruise). Panda (ALT_EXP_PEDAL_RESUME with angle steering) keeps the same MAIN toggle and allows
controls at the same release of the driver's own MAIN press, with the brake released and cruise available; the start
waits briefly for it and for comma ready.
Another cruise button in the press, the brake, a brake hold, leaving Drive or cruise unavailable cancel the start.
"""

from dataclasses import dataclass

AUTHORITY_WAIT_NS = 500_000_000  # wait for panda controlsAllowed after the release, like pedal resume


@dataclass(frozen=True)
class MainCruiseInputs:
  now_ns: int
  enabled: bool
  driving: bool                 # Drive and CAN valid
  cruise_available: bool        # after this step's MAIN press (opendbc driver_main_off)
  brake_pressed: bool
  hold: bool                    # brake hold (AVH) or parking brake
  main_pressed: bool            # a driver MAIN press event in this step
  main_released: bool           # a driver MAIN release event in this step
  other_button: bool            # another cruise button event pressed in this step
  authority: bool               # panda controls allowed
  entry_ok: bool                # no entry blocking event, initialized, CAN valid
  comma_ready: bool             # comma is ready after ignition (CommaStartUp.ready, end of "Getting Ready")


class MainCruiseStart:
  def __init__(self):
    self.on_press = False       # the MAIN press in progress turns the cruise on
    self.on_event = False       # this step's MAIN event belongs to such a press (not a driver cruise off)
    self.pending_until: int | None = None

  def update(self, i: MainCruiseInputs) -> bool:
    self.on_event = False
    if i.main_pressed:
      self.on_press = i.cruise_available and not i.enabled
      self.pending_until = None
      self.on_event = self.on_press
    if i.other_button:
      self.on_press = False
    if i.main_released:
      self.on_event = self.on_press
      if self.on_press:
        self.pending_until = i.now_ns + AUTHORITY_WAIT_NS
      self.on_press = False

    if self.pending_until is None:
      return False
    if (i.enabled or i.now_ns > self.pending_until or i.other_button or not i.driving or not i.cruise_available or
        i.brake_pressed or i.hold):
      self.pending_until = None
      return False
    if not (i.authority and i.entry_ok and i.comma_ready):
      return False
    self.pending_until = None
    return True
