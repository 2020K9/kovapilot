"""Recovery back to the set speed after a speed camera, speed bump or road limit while the set speed moves a little on every
frame (kova_limitsync_1203, janpoo 12/03 20:18 fix A).

carState.vCruise is the cluster set speed x the measured wheel / cluster speed ratio (ea42ac17f, 11/28), so it changes by a
few mm/s on almost every frame (rlog 7d1 19:52:04-21: 1,791 changes in 1,800 carState). The recovery ramp used to start
again from 0 s whenever it differed at all, and the cap stayed at the ended road limit (7d1 19:52:17-20).

KOVA: 되돌아가기 램프 — 설정 속도가 매 프레임 조금씩 흔들려도 제한·카메라가 끝나면 상한이 프로필 가속으로 설정 속도까지 올라가
끝나는지, 1 km/h 넘게 바뀌면 지금 상한에서 이어 가는지, 설정을 상한보다 낮추면 그 값으로 잘리고 끝나는지.
"""
import random

import pytest

from openpilot.kovapilot.bridges.camera_runtime import ROAD_LIMIT_KIND, ROAD_LIMIT_SOURCE, CameraRuntime
from openpilot.kovapilot.bridges.camera_shadow import CameraShadow
from openpilot.kovapilot.navigation.camera_input import CameraInput
from openpilot.kovapilot.navigation.camera_profile import RECOVERY_ACCEL_MPS2, STOCK_NAVI_DECEL_MPS2, speed_ramp
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_nav_speed_limit_group import can_event, hda_info

SEC = 1_000_000_000
FRAME_NS = 50_000_000  # plannerd samples on every model frame (20 Hz)
KPH = 1 / 3.6
JITTER = 0.01  # m/s, the largest move per frame below
PASS_NS = 300_000_000


def jitter(seed=7):
  """A set speed offset that moves by 0.001-0.01 m/s on every frame and is never the same twice in a row."""
  rng = random.Random(seed)
  sign = 1.0
  while True:
    sign = -sign
    yield sign * rng.uniform(0.001, JITTER)


def passed_camera(profile, *, source="vehicle", cruise=30.0):
  """A 15 m/s camera approached at 15 m/s and passed at PASS_NS: the recovery starts at 15 m/s."""
  shadow = CameraShadow(profile)
  report = None
  for sequence, distance, state in ((1, 400.0, "present"), (2, 20.0, "present"), (3, 0.0, "passed")):
    t = sequence * 100_000_000
    shadow.update(CameraInput(source=source, session="a", event_id="camera1", sequence=sequence, observed_ns=t, received_ns=t,
                              state=state, road_match=True, distance_m=distance, target_mps=15.0))
    report = shadow.observe(t, 15.0, cruise, None)
  assert [row["phase"] for row in report["cameras"]] == ["passed", "recovery"]
  assert report["cameras"][1]["speed_cap_mps"] == pytest.approx(15.0)
  return shadow


def recovery_cap(report):
  caps = [row["speed_cap_mps"] for row in report["cameras"] if row["phase"] == "recovery"]
  return caps[0] if caps else None


def run_recovery(shadow, cruise_at, *, seconds, ego=15.0):
  """Samples at 20 Hz after the pass: rows (t s after the pass, set speed, cap or None, selected candidate)."""
  rows = []
  offsets = jitter()
  for frame in range(1, int(seconds * 20) + 1):
    t = frame * FRAME_NS / SEC
    cruise = cruise_at(t) + next(offsets)
    report = shadow.observe(PASS_NS + frame * FRAME_NS, ego, cruise, None)
    rows.append((t, cruise, recovery_cap(report), report["selected_candidate"]))
  return rows


@pytest.mark.parametrize("profile", [1, 2, 3])
@pytest.mark.parametrize("source", ["vehicle", "kova_navi_app"])
def test_recovery_climbs_to_a_wiggling_set_speed_and_ends(profile, source):
  shadow = passed_camera(profile, source=source)
  ramp = speed_ramp(15.0, 30.0, RECOVERY_ACCEL_MPS2[profile])
  rows = run_recovery(shadow, lambda t: 30.0, seconds=ramp.duration_s + 2.0)
  climbing = [(t, cruise, cap) for t, cruise, cap, _ in rows if cap is not None]
  # The cap follows the profile ramp from 15 m/s (only cut by the set speed), not held at 15 m/s.
  for t, cruise, cap in climbing:
    assert cap == pytest.approx(min(ramp.sample(t)[1], cruise), abs=JITTER + 1e-6), t
  half = ramp.duration_s / 2
  assert max(cap for t, _, cap in climbing if t <= half) > ramp.sample(half)[1] - 0.05
  assert all(b >= a - 2 * JITTER for (_, _, a), (_, _, b) in zip(climbing, climbing[1:], strict=False))
  # It reaches the set speed and ends with the ramp: no cap is left once the recovery is over.
  end = next(t for t, _, cap, _ in rows if cap is None)
  assert end <= ramp.duration_s + 0.1
  assert climbing[-1][2] >= 30.0 - 0.1
  assert not shadow.recoveries
  assert all(selected is None for t, _, _, selected in rows if t >= end)


@pytest.mark.parametrize("move_kph", [2.0, -2.0, 10.0])
def test_a_set_speed_change_over_1_kph_continues_from_the_cap(move_kph):
  shadow = passed_camera(2)
  change_s = 5.0
  target = 30.0 + move_kph * KPH
  rows = run_recovery(shadow, lambda t: 30.0 if t < change_s else target, seconds=60.0)
  caps = {round(t, 2): cap for t, _, cap, _ in rows}
  before = caps[round(change_s - 0.05, 2)]
  assert 15.5 < before < 25.0  # well inside the ramp
  after = [cap for t, _, cap, _ in rows if change_s <= t < change_s + 1.0]
  # From the cap reached so far: neither back to the start speed nor held.
  assert after[0] >= before - 2 * JITTER
  assert all(b > a for a, b in zip(after, after[1:], strict=False))
  assert after[-1] > before + 0.05
  climbing = [cap for t, _, cap, _ in rows if cap is not None]
  assert all(b >= a - 2 * JITTER for a, b in zip(climbing, climbing[1:], strict=False))
  assert climbing[-1] >= target - 0.1
  assert rows[-1][2] is None and not shadow.recoveries


@pytest.mark.parametrize("lower_by", [1.0, 0.2])
def test_a_set_speed_below_the_cap_cuts_it_and_ends(lower_by):
  shadow = passed_camera(3)
  ramp = speed_ramp(15.0, 30.0, RECOVERY_ACCEL_MPS2[3])
  # 1.0 m/s below the cap in the middle of the ramp (a new, lower target); 0.2 m/s below it near the end of the ramp, where
  # that is less than 1 km/h from the ramp target (a small move that only cuts the ramp)
  cut_s = 8.0 if lower_by == 1.0 else round((ramp.duration_s - 0.3) * 20) / 20
  cap_at_cut = ramp.sample(cut_s)[1]
  if lower_by < 1.0:
    assert 30.0 - (cap_at_cut - lower_by) < KPH - 2 * JITTER
  rows = run_recovery(shadow, lambda t: 30.0 if t < cut_s else cap_at_cut - lower_by, seconds=cut_s + 3.0)
  at_cut = next((t, cruise, cap) for t, cruise, cap, _ in rows if t >= cut_s)
  assert at_cut[2] == pytest.approx(at_cut[1], abs=1e-9)  # cut to the set speed
  assert all(cap is None and selected is None for t, _, cap, selected in rows if t > at_cut[0])
  assert not shadow.recoveries


def follow(cap, v, dt, cruise):
  """Ego speed that follows a cap down exactly and climbs at up to 2 m/s^2 towards it or the set speed."""
  target = cruise if cap is None else min(cap, cruise)
  return min(v + 2.0 * dt, target) if target > v else target


def test_road_limit_ends_and_the_car_returns_to_the_set_speed():
  # rlog 7d1 19:52:05-21 shape: set speed 80.5 km/h (wheel units of the cluster 84), the limit 60 for 12 s, then 100.
  nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=True)
  runtime = CameraRuntime(2, decel_limit_mps2=0.5, jerk_limit_mps3=0.6, response_time_s=1.5,
                          estimated_distance_sources={ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2}, kind=ROAD_LIMIT_KIND)
  offsets = jitter(3)
  v, rows = 75.0 * KPH, []
  for frame in range(int(60 * 20)):
    now = SEC + frame * FRAME_NS
    t = frame * FRAME_NS / SEC
    if frame % 2 == 0:  # navcamd steps every 100 ms
      nav.handle_can(can_event(hda_info(60 if t < 12.0 else 100, 1), now))
      nav.update_speed(now, v)
      message = camera_message(nav.step(now))
      message.logMonoTime = now
      runtime.update(message.as_reader())
    cruise = 80.5 * KPH + next(offsets)
    cap = runtime.speed_cap(now, v, cruise)
    rows.append((t, v, cap, cruise))
    v = follow(cap, v, FRAME_NS / SEC, cruise)
  held = [cap for t, _, cap, _ in rows if 11.0 <= t < 12.0]
  assert held and all(cap == pytest.approx(60 * KPH, abs=1e-5) for cap in held)
  # After the limit ends the cap climbs at the profile 2 recovery and is gone at the set speed, the car back at it.
  ramp = speed_ramp(60 * KPH, 80.5 * KPH, RECOVERY_ACCEL_MPS2[2])
  after = [(t, cap) for t, _, cap, _ in rows if t >= 12.0]
  assert next(cap for t, cap in after if t >= 15.0) > 60 * KPH + 1.0
  gone = next(t for t, cap in after if cap is None)
  assert gone <= 12.0 + 0.3 + ramp.duration_s + 0.2
  assert all(cap is None for t, cap in after if t > gone)
  assert rows[-1][1] == pytest.approx(rows[-1][3], abs=2 * JITTER + 1e-6)
