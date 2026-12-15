"""KOVA kova_mobilecam_1215 5부 (janpoo 2026-12-15 16:39:54 'nMirror2도 앱이야. 순정 tmap 정보를 루팅된 롬에서 받아 릴레이 해주는거야
그래서 수정된 tmap과 기능이 동일하게 될텐데?', 17:43:33 'B 끝나면 바로 master-jh에 올려줘'): nMirror2 (UDP 3843) follows the same
switch, navigation.mobile_camera_slowdown — on, its mobile camera (cam_type 7) is taken exactly as the fixed one (0); off = as before.

  ① off: nMirror2 7 gives no event (as before)
  ② on: nMirror2 7 = nMirror2 0 = UDP 7706 7: the same events (60 km/h 300 m ahead -> present 300 m, 60) and SDI fields
  ③ on and off: every other type gives the same
  ④ on: with the section fields, 7 = 0 (the section, the camera as nSdiPlusType 0)
  ⑤ NavCamera.set_mobile_camera passes it to nMirror2; turned off while driving: cleared farther than 50 m, followed until passed
     within 50 m (as test_mobilecam_1215 test_5 for UDP 7706); off -> on from the next report
  ⑥ the switch stays when the phone is lost (lose)
  ⑦ on: the value rules of every type — text "7", 7.5 and true dropped, 7.0 as 7
KOVA: nMirror2 도 같은 칸 — 켬이면 이동식 7 = 고정식 0, 끔(기본)이면 지금 그대로."""
import pytest

from openpilot.kovapilot.navigation import kova_navi_nmirror as nm
from openpilot.kovapilot.navigation.kova_navi_udp import LOST_HOLD_M, MOBILE_CAMERA_TYPE, AppSection
from openpilot.kovapilot.navigation.navcamd import NavCamera
from openpilot.kovapilot.tests.test_kova_navi_nmirror import NETWORKS, SEC, WIFI, feed, logged, road
from openpilot.kovapilot.tests.test_mobilecam_1215 import rows
from openpilot.kovapilot.tests.test_navcamd_nmirror_main import TMAP_PHONE, legacy, present

CAMERA = {"road_limit_speed": 80, "cam_limit_speed": 60, "cam_limit_speed_left_dist": 300}
SECTION = {"road_limit_speed": 110, "section_limit_speed": 110, "section_left_dist": 12_000, "cam_limit_speed": 60,
           "cam_limit_speed_left_dist": 300}


def mirror(on: bool) -> NavCamera:
  nav = NavCamera(None, session="s")
  nav.set_mobile_camera(on)
  return nav


def seen(monkeypatch) -> list[dict]:
  """The SDI fields each nMirror2 report gives select_items (app_section gets the same dict)."""
  values = []
  original = nm.app_section
  monkeypatch.setattr(nm, "app_section", lambda fields: values.append(dict(fields)) or original(fields))
  return values


def report(nav, now_s: float, odo_m: float, **fields) -> list:
  """One nMirror2 road_limit at now_s s and odo_m m: the rows of that step."""
  nav.odo_m = odo_m
  feed(nav, road(road_limit_speed=80, **fields), int(now_s * SEC))
  return rows(nav.step(int(now_s * SEC)))


def drive(on: bool, fields: dict) -> list:
  nav = mirror(on)
  out = []
  for now_ns, odo_m in ((SEC, 0.0), (2 * SEC, 50.0)):
    nav.odo_m = odo_m
    feed(nav, road(**fields), now_ns)
    out.append((nav.step(now_ns), nav.app_section(now_ns)))
  return out


# ---- ① off -------------------------------------------------------------------------------------------------------------------
def test_1_off_the_nmirror_mobile_camera_is_ignored(monkeypatch):
  assert MOBILE_CAMERA_TYPE == 7 and nm.NmirrorApp().mobile_camera is False
  assert NavCamera(None, session="s").nmirror.mobile_camera is False  # off by default
  assert nm._sdi_type(7) == nm._sdi_type(7, False) == -1  # as before
  values = seen(monkeypatch)
  for nav in (NavCamera(None, session="s"), mirror(False)):
    feed(nav, road(cam_type=7, **CAMERA), SEC)
    assert nav.step(SEC) == [] and nav.choice.caught == "nmirror" and nav.app_section(SEC) == (None, SEC)
  assert values[0] == values[1] and values[0]["nSdiType"] == -1


# ---- ② on: the fixed camera ----------------------------------------------------------------------------------------------------
def test_2_on_the_nmirror_mobile_camera_is_the_fixed_camera(monkeypatch):
  values = seen(monkeypatch)
  got = {}
  for cam_type in (7, 0):
    nav = mirror(True)
    feed(nav, road(cam_type=cam_type, **CAMERA), SEC)
    first = nav.step(SEC)
    nav.update_speed(SEC, 15.0)
    nav.update_speed(SEC + SEC // 5, 15.0)
    got[cam_type] = first, nav.step(SEC + SEC // 5)
  assert got[7] == got[0] and logged(got[7][0]) == logged(got[0][0])
  assert present(got[7][0]) == [("present", 300, 60)] and present(got[7][1]) == [("present", 297, 60)]  # 3 m in 0.2 s
  assert values[0] == values[1] and values[0]["nSdiType"] == 0
  fixed_off = NavCamera(None, session="s")
  feed(fixed_off, road(cam_type=0, **CAMERA), SEC)
  assert fixed_off.step(SEC) == got[0][0]  # the fixed camera as before
  tmap = mirror(True)
  assert tmap.receive(legacy(nSdiType=7, nSdiSpeedLimit=60, nSdiDist=300), TMAP_PHONE, SEC, WIFI) == "accepted"
  assert tmap.step(SEC) == got[7][0]  # the same event as the modified TMAP (UDP 7706) with the switch on


# ---- ③ on and off: every other type the same ---------------------------------------------------------------------------------------
@pytest.mark.parametrize("cam_type", [0, 1, 2, 3, 8, 75, 76, 86, 87, 88, 89, 22, 4, -1, 5, 6, 9, 99, 1.5, "1", None])
def test_3_every_other_type_is_the_same_on_and_off(cam_type, monkeypatch):
  values = seen(monkeypatch)
  for extra in ({}, {"section_limit_speed": 110, "section_left_dist": 12_000}, {"is_highway": True},
                {"cam_rear_hold_dist": 80, "cam_distance_id": 1}):
    fields = {**CAMERA, "is_highway": False, **extra}
    if cam_type is not None:
      fields["cam_type"] = cam_type
    values.clear()
    off = drive(False, fields)
    off_values = list(values)
    values.clear()
    assert drive(True, fields) == off and values == off_values, fields


# ---- ④ on: with the section fields ----------------------------------------------------------------------------------------------
def test_4_on_with_the_section_fields_7_is_0(monkeypatch):
  values = seen(monkeypatch)
  got = {}
  for cam_type in (7, 0):
    nav = mirror(True)
    feed(nav, road(cam_type=cam_type, **SECTION), SEC)
    got[cam_type] = rows(nav.step(SEC)), nav.app_section(SEC)
  assert got[7] == got[0] == ([("section", "present", 0.0, 110.0)], (AppSection(110, 12_000.0), SEC))
  assert values[0] == values[1] and (values[0]["nSdiType"], values[0]["nSdiPlusType"], values[0]["nSdiPlusDist"]) == (nm.SECTION_TYPE, 0, 300)
  nav = mirror(False)
  feed(nav, road(cam_type=7, **SECTION), SEC)
  assert rows(nav.step(SEC)) == got[0][0] and values[2]["nSdiPlusType"] == -1  # off: the section alone, as before


# ---- ⑤ navcamd passes it; while driving -------------------------------------------------------------------------------------------
def test_5_set_mobile_camera_passes_it_to_nmirror_and_turned_off_far_is_cleared_near_is_followed_until_passed():
  nav = NavCamera(None, session="s")
  for on in (True, False, True):
    nav.set_mobile_camera(on)
    assert nav.nmirror.mobile_camera is nav.app.mobile_camera is nav.v2.mobile_camera is on
  mobile = {"cam_type": 7, "cam_limit_speed": 60}
  far = mirror(True)
  assert report(far, 1, 0.0, **mobile, cam_limit_speed_left_dist=300) == [("camera", "present", 300.0, 60.0)]
  far.set_mobile_camera(False)  # nMirror2 still reports it 200 m ahead: no longer followed, farther than 50 m -> cleared at once
  assert 200.0 > LOST_HOLD_M
  assert report(far, 2, 100.0, **mobile, cam_limit_speed_left_dist=200) == [("camera", "clear", 0.0, 0.0)]
  assert report(far, 3, 120.0, **mobile, cam_limit_speed_left_dist=180) == []
  near = mirror(True)
  report(near, 1, 0.0, **mobile, cam_limit_speed_left_dist=300)
  assert report(near, 2, 260.0, **mobile, cam_limit_speed_left_dist=40) == [("camera", "present", 40.0, 60.0)]
  near.set_mobile_camera(False)  # 40 m ahead: followed by wheel distance until passed, then nothing
  assert report(near, 3, 270.0, **mobile, cam_limit_speed_left_dist=30) == [("camera", "present", 30.0, 60.0)]
  assert report(near, 4, 301.0, **mobile, cam_limit_speed_left_dist=1) == [("camera", "passed", -1.0, 60.0)]
  assert report(near, 6, 330.0) == []
  later = mirror(False)  # off -> on: from the next report
  assert report(later, 1, 0.0, **mobile, cam_limit_speed_left_dist=600) == []
  later.set_mobile_camera(True)
  assert report(later, 2, 20.0, **mobile, cam_limit_speed_left_dist=580) == [("camera", "present", 580.0, 60.0)]


# ---- ⑥ the phone lost: the switch stays -------------------------------------------------------------------------------------------
def test_6_the_switch_stays_when_the_phone_is_lost():
  app = nm.NmirrorApp(mobile_camera=True)
  app.lose()
  assert app.mobile_camera is True
  nav = mirror(True)
  assert report(nav, 1, 0.0, cam_type=7, cam_limit_speed=60, cam_limit_speed_left_dist=300) == [("camera", "present", 300.0, 60.0)]
  nav.receive_nmirror(None, 2 * SEC, NETWORKS)  # a socket error: lost at once
  nav.step(2 * SEC)
  assert nav.choice.caught is None and nav.nmirror.peer is None and nav.nmirror.mobile_camera is True
  assert report(nav, 3, 0.0, cam_type=7, cam_limit_speed=60, cam_limit_speed_left_dist=250) == [("camera", "present", 250.0, 60.0)]


# ---- ⑦ on: the value rules of every type ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("cam_type", ["7", 7.5, True, float("nan"), [7]])
def test_7_on_text_7_7_5_and_true_are_dropped(cam_type):
  assert nm._sdi_type(cam_type, True) == -1
  nav = mirror(True)
  feed(nav, road(cam_type=cam_type, **CAMERA), SEC)
  assert nav.step(SEC) == [] and nav.choice.caught == "nmirror"


def test_7_on_7_0_is_7_as_1_0_is_1():
  assert nm._sdi_type(7.0, True) == nm._sdi_type(7, True) == nm._sdi_type(0) == 0 and nm._sdi_type(1.0) == 1
  nav = mirror(True)
  feed(nav, road(cam_type=7.0, **CAMERA), SEC)
  assert present(nav.step(SEC)) == [("present", 300, 60)]
