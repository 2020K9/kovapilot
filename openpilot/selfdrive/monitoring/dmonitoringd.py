#!/usr/bin/env python3
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_DMON, Ratekeeper, config_realtime_process
from openpilot.kovapilot.bridges.driver_monitoring import disabled_state_packet, reason_packet
from openpilot.kovapilot.addon import submaster as kova_msgs  # KOVA kova_up10_1215 5부 B: our messages read after theirs
from openpilot.kovapilot.config.driver_monitoring import (DRIVER_MONITORING_CONFIG, SESSION_DISABLED_PARAM,
                                                          DriverMonitoringDisableReason, disable_reason)
from openpilot.kovapilot.config.parked_setting import parked_for_settings, stopped_in_park
from openpilot.kovapilot.engagement.dm_session_disable import (DriverMonitoringSessionGesture,
                                                               SessionDisableContext, toggled_session_disabled)
from openpilot.selfdrive.monitoring.policy import DriverMonitoring

# KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): settings are read again by the clock, so a turn-off is seen with no model output.
# KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): 설정은 시각으로 약 2초마다 다시 읽음 — 모델 결과가 안 와도 꺼짐을 알아챔.
PARAMS_READ_INTERVAL_S = 2.0


def dmonitoringd_thread():
  config_realtime_process([0, 1, 2, 3], 5)

  params = Params()
  pm = messaging.PubMaster(['kovaDriverMonitoring', 'driverMonitoringState'])  # KOVA kova_up10_1215 5부 B: our reason just before it
  # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): wake on each model result like stock (a 20 Hz clock dropped one when the two lined up).
  # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): 순정처럼 모델 결과가 오면 깨어남 — 20 Hz 시계는 박자가 겹칠 때 결과 하나를 흘렸음.
  # KOVA kova_up10_1215 5부 B: kovaSelfdriveState (always-on lateral engaged, policy.py), not in the validity checks (its selfdriveState is)
  sm = kova_msgs.SubMaster(['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2', 'kovaSelfdriveState'],
                           poll='driverStateV2', ignore_alive=['kovaSelfdriveState'], ignore_avg_freq=['kovaSelfdriveState'],
                           ignore_valid=['kovaSelfdriveState'])
  car_state_sock = messaging.sub_sock('carState', conflate=False)
  car_control_sock = messaging.sub_sock('carControl', conflate=False)

  DM = DriverMonitoring(rhd_saved=params.get_bool("IsRhdDetected"), always_on=params.get_bool("AlwaysOnDM"))
  demo_mode = False
  session_gesture = DriverMonitoringSessionGesture(DRIVER_MONITORING_CONFIG)
  # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): the 20 Hz clock runs only while monitoring is off, new each time it turns off.
  # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): 20 Hz 시계는 감시 꺼짐 동안만 — 꺼짐으로 들어갈 때마다 새로 시작.
  rk = None
  reason = disable_reason(params)
  next_params_read = 0.

  # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): monitoring on = one step per model result; off = 20 Hz even with the model stopped.
  # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): 감시 켬 = 모델 결과 하나마다 한 번, 꺼짐 = 모델이 멈춰도 20 Hz.
  while True:
    if reason == DriverMonitoringDisableReason.NONE:
      rk = None
      sm.update()
    else:
      sm.update(0)
    now_ns = time.monotonic_ns()
    now = now_ns / 1e9

    for packet in messaging.drain_sock(car_control_sock, wait_for_one=False):
      if packet.valid and packet.carControl.cruiseControl.cancel:
        session_gesture.record_cancel_request(packet.logMonoTime / 1e9)

    dm_state = DM.get_state_packet(valid=True).driverMonitoringState
    selfdrive_fresh = (sm.all_checks(['selfdriveState']) and
                       0 <= now - sm.logMonoTime['selfdriveState'] / 1e9 < DRIVER_MONITORING_CONFIG.input_freshness_seconds)
    parked_now = parked_for_settings(sm, now_ns)
    if not (parked_now and selfdrive_fresh):
      session_gesture.reset()
    for packet in messaging.drain_sock(car_state_sock, wait_for_one=False):
      event_time = packet.logMonoTime / 1e9
      buttons = [(str(button.type), button.pressed) for button in packet.carState.buttonEvents]
      context = SessionDisableContext(
        now=now,
        event_time=event_time,
        can_valid=packet.valid and packet.carState.canValid,
        selfdrive_valid=selfdrive_fresh,
        selfdrive_enabled=sm['selfdriveState'].enabled,
        parked=parked_now and stopped_in_park(packet.carState),
        dm_lockout=dm_state.lockout,
        dm_alert_three=str(dm_state.alertLevel) == 'three',
        disable_reason=reason,
      )
      if session_gesture.update(context, buttons):
        disabled = toggled_session_disabled(reason)
        params.put_bool(SESSION_DISABLED_PARAM, disabled)
        reason = DriverMonitoringDisableReason.SESSION if disabled else DriverMonitoringDisableReason.NONE
        if not disabled:
          # Monitoring resumes from a fresh state, not from before it was turned off.
          DM = DriverMonitoring(rhd_saved=params.get_bool("IsRhdDetected"), always_on=params.get_bool("AlwaysOnDM"))
        break

    # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): about every 2 s by the clock (was every 40 ticks of the 20 Hz clock).
    # KOVA kova_dmfix_1208 (janpoo 12/08 17:08 'A'): 시각으로 약 2초마다(전에는 20 Hz 시계 40번마다).
    if now >= next_params_read:
      next_params_read = now + PARAMS_READ_INTERVAL_S
      reason = disable_reason(params)
      demo_mode = params.get_bool("IsDriverViewEnabled")
      DM.always_on = params.get_bool("AlwaysOnDM")

    if reason != DriverMonitoringDisableReason.NONE:
      if rk is None:
        rk = Ratekeeper(1 / DT_DMON, print_delay_threshold=None)
      kova_dat = reason_packet(reason, valid=True)  # KOVA
      dat = disabled_state_packet(reason, params.get_bool("IsRhdDetected"), valid=True)
      pm.send('kovaDriverMonitoring', kova_dat)  # KOVA
      pm.send('driverMonitoringState', dat)
      rk.keep_time()
      continue

    if not sm.updated['driverStateV2']:
      # iterate when model has new output
      continue

    valid = sm.all_checks()
    if demo_mode and sm.valid['driverStateV2']:
      DM.run_step(sm, demo=True)
    elif valid:
      DM.run_step(sm, demo=demo_mode)

    # publish
    kova_dat = reason_packet(DriverMonitoringDisableReason.NONE, valid=valid)  # KOVA
    dat = DM.get_state_packet(valid=valid)
    pm.send('kovaDriverMonitoring', kova_dat)  # KOVA
    pm.send('driverMonitoringState', dat)

    # save rhd virtual toggle every 5 mins
    if (sm['driverStateV2'].frameId % 6000 == 0 and not demo_mode and
     DM.wheelpos_offsetter.filtered_stat.n > DM.settings._WHEELPOS_FILTER_MIN_COUNT and
     DM.wheel_on_right == (DM.wheelpos_offsetter.filtered_stat.M > DM.settings._WHEELPOS_THRESHOLD)):
      params.put_bool("IsRhdDetected", DM.wheel_on_right)

def main():
  dmonitoringd_thread()


if __name__ == '__main__':
  main()
