"""IONIQ 9 (Hyundai CAN-FD angle) kova_takectlfix_1201: steerSaturated ('take control') comes from the car's own limits,
not from the low speed smoothing delay of the opendbc carcontroller (7bf segment 4, turning at 36 km/h).
The drive runs the real opendbc carcontroller and the real kovapilot latcontrol, like controlsd: the sent angle of the
last frame is compared with this frame's command, and the wheel follows the sent angle one frame later."""
import math
from types import SimpleNamespace

from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.carcontroller import ANGLE_FILTER_RC_BP, ANGLE_FILTER_RC_V, CarController
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, DBC
from opendbc.car.nissan.values import CAR as NISSAN
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarControl, CarParams, CarState as CarStateStruct, car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_angle import (STEER_ANGLE_SATURATION_THRESHOLD, LatControlAngle, angle_held_at_limit,
                                                                angle_steer_limited, get_angle_command_filter, steer_saturated_alert)

ENGAGE_FRAMES = 60  # past the opendbc engage grace (0.5 s)


def _ioniq9_params():
  fingerprint = gen_empty_fingerprint()
  can = CanBus(None, fingerprint)
  for requirement in (*CANFD_ANGLE_STEERING_PROFILE.required_messages, *CANFD_ANGLE_LONGITUDINAL_PROFILE.required_messages):
    fingerprint[getattr(can, requirement.role.value)][requirement.address] = requirement.dlc
  car_fw = [CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0])
            for (ecu, address, _), versions in FW_VERSIONS[CAR.HYUNDAI_IONIQ_9].items()]
  return CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), fingerprint, car_fw, False, False, False)


def _drive(speed, targets):
  """targets: wheel angle the planner asks for, one per frame. Returns per frame rows for the new and the old comparison."""
  CP = _ioniq9_params()
  assert CP.steerControlType == car.CarParams.SteerControlType.angle
  CP_reader = CP.as_reader()
  controller = CarController(DBC[CP.carFingerprint], CP)
  out = CarStateStruct()
  out.vEgo = speed
  out.vEgoRaw = speed
  out.cruiseState.enabled = True
  odb_CS = SimpleNamespace(out=out, lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
                           is_metric=True)
  CC = CarControl()
  CC.enabled = True
  CC.latActive = True

  VM = VehicleModel(CP)
  params = log.VehicleParameters.new_message()
  command_filter = get_angle_command_filter(CP_reader, DT_CTRL)
  assert command_filter is not None
  new_lac = LatControlAngle(CP_reader, CarInterface(CP), DT_CTRL)
  old_lac = LatControlAngle(CP_reader, CarInterface(CP), DT_CTRL)
  new_limited = old_limited = False
  sent_last = 0.0
  rows = []
  for target in targets:
    CS = car.CarState.new_message()
    CS.vEgo = speed
    CS.steeringAngleDeg = sent_last
    desired_curvature = -VM.calc_curvature(math.radians(target), speed, 0.0)
    _, angle_des, new_log = new_lac.update(True, CS, VM, params, new_limited, desired_curvature, False, 0.2)
    _, _, old_log = old_lac.update(True, CS, VM, params, old_limited, desired_curvature, False, 0.2)

    # selfdrived: undershooting while turning, or held at the 175 degree limit
    clipped_speed = max(speed, 0.3)
    actual_lateral_accel = -VM.calc_curvature(math.radians(CS.steeringAngleDeg), speed, 0.0) * clipped_speed ** 2
    desired_lateral_accel = desired_curvature * clipped_speed ** 2
    undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2
    turning = abs(desired_lateral_accel) > 1.0
    held = angle_held_at_limit(new_lac.angle_hold_limit, angle_des)

    # controlsd publish: this frame's command against the angle the car sent last frame
    command = command_filter.update(CC.latActive, CS.vEgo, CS.steeringAngleDeg, angle_des)
    new_limited = angle_steer_limited(command, sent_last)
    old_limited = angle_steer_limited(angle_des, sent_last)

    CC.actuators.steeringAngleDeg = angle_des
    odb_CS.out.steeringAngleDeg = sent_last
    actuators, _ = controller.update(CC.as_reader(), odb_CS, 0)
    rows.append(SimpleNamespace(request=angle_des, command=command, sent=actuators.steeringAngleDeg, sent_last=sent_last,
                                new_limited=new_limited, old_limited=old_limited,
                                new_alert=steer_saturated_alert(new_log.saturated, undershooting, turning, held),
                                old_alert=steer_saturated_alert(old_log.saturated, undershooting, turning, held)))
    sent_last = actuators.steeringAngleDeg
  return rows


def _ramp(start, end, rate, hold_s):
  frames = int(abs(end - start) / rate / DT_CTRL)
  ramp = [start + (end - start) * (i + 1) / frames for i in range(frames)]
  return [start] * ENGAGE_FRAMES + ramp + [end] * int(hold_s / DT_CTRL)


def _first(flags, start=0):
  return next((i for i in range(start, len(flags)) if flags[i]), None)


def test_filter_values_come_from_opendbc():
  CP = _ioniq9_params().as_reader()
  command_filter = get_angle_command_filter(CP, DT_CTRL)
  assert command_filter.rc_bp == ANGLE_FILTER_RC_BP and command_filter.rc_v == ANGLE_FILTER_RC_V
  # not steering: the smoothing sits on the measured angle, like the carcontroller
  assert command_filter.update(False, 5.0, 12.0, 80.0) == 12.0
  assert 12.0 < command_filter.update(True, 5.0, 12.0, 80.0) < 80.0
  # no smoothing from 20 m/s
  assert command_filter.update(True, 20.0, 12.0, 80.0) == 80.0
  # other cars: no filter, the raw request is compared as before
  nissan_CP = interfaces[NISSAN.NISSAN_LEAF].get_non_essential_params(NISSAN.NISSAN_LEAF)
  nissan_CP.steerControlType = car.CarParams.SteerControlType.angle
  assert get_angle_command_filter(nissan_CP.as_reader(), DT_CTRL) is None


def test_smoothing_delay_alone_no_alert():
  # 7bf segment 4: 36 km/h right turn, 0 to -86 degrees in 1.4 s (about 61 deg/s), inside the car's limits
  for sign in (-1, 1):
    rows = _drive(36 / 3.6, _ramp(0.0, sign * 86.0, 61.0, 2.0))
    # the old comparison counted the smoothing delay as limited and warned
    assert max(abs(r.request - r.sent_last) for r in rows) > STEER_ANGLE_SATURATION_THRESHOLD
    assert any(r.old_alert for r in rows)
    # the sent angle follows the smoothed command within the threshold: no limit, no alert
    assert max(abs(r.command - r.sent_last) for r in rows) < STEER_ANGLE_SATURATION_THRESHOLD
    assert not any(r.new_limited for r in rows)
    assert not any(r.new_alert for r in rows)


def test_lateral_accel_limit_past_timer_alerts():
  # a request past the car's lateral accel limit stays limited: the alert comes 0.4 s (steerLimitTimer) after the limit
  timer_frames = round(_ioniq9_params().steerLimitTimer / DT_CTRL)
  for speed, end in ((36 / 3.6, 150.0), (72 / 3.6, 60.0)):
    for sign in (-1, 1):
      rows = _drive(speed, _ramp(0.0, sign * end, 40.0, 3.0))
      limited = [r.new_limited for r in rows]
      first_limited = _first(limited)
      assert first_limited is not None
      # held past the limit for the rest of the drive
      assert all(limited[first_limited:])
      assert abs(rows[-1].sent) < end - 10.0
      first_alert = _first([r.new_alert for r in rows])
      assert first_alert is not None
      assert timer_frames <= first_alert - first_limited <= timer_frames + 2
      assert all(r.new_alert for r in rows[first_alert:])


def test_held_at_175_alerts():
  # 10 km/h, 300 degree request: held at 175 degrees, the alert comes at any speed
  for sign in (-1, 1):
    rows = _drive(10 / 3.6, _ramp(0.0, sign * 300.0, 100.0, 2.0))
    assert rows[-1].sent == sign * 175.0
    first_held = _first([abs(r.request) > 177.5 for r in rows])
    first_alert = _first([r.new_alert for r in rows])
    assert first_held is not None and first_alert is not None
    assert first_alert > first_held
    assert all(r.new_alert for r in rows[first_alert:])
