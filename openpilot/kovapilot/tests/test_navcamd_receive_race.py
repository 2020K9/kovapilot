"""KOVA navcamd: an app item stamped just after the step clock is still the live app (2026-11-30 drive 000007ba).

The v2 server thread stamps items while navcamd steps; in segments 16-17 lastReceivedMonoTime was 0.6-1.9 ms after the
step time, the step saw no app, and the road limit was reported passed and started again as a new event every 20-60 s.

KOVA: 받은 시각이 단계 시각보다 조금 늦어도(서버 스레드 경합) 앱이 끊긴 것으로 보지 않음 → 도로 제한이 지금 것 하나만 감."""
from openpilot.kovapilot.navigation.kova_navi_v2 import RECEIVED_AHEAD_NS, received_within
from openpilot.kovapilot.navigation.navcamd import NavCamera
from openpilot.kovapilot.tests.test_navcamd_v2 import App, SEC


def road(events):
  return [(e["eventId"], e["state"], round(e["targetMps"] * 3.6)) for e in events if e["source"] == "road_limit"]


def test_received_within():
  assert received_within(SEC, SEC, 0)
  assert received_within(SEC, SEC + 1_900_000, SEC)  # 1.9 ms after the step clock (000007ba 989.73 s)
  assert received_within(SEC, SEC + RECEIVED_AHEAD_NS, SEC)
  assert not received_within(SEC, SEC + RECEIVED_AHEAD_NS + 1, SEC)
  assert not received_within(10 * SEC, SEC, SEC)


def test_road_limit_stays_one_event_when_an_item_arrives_during_the_step():
  nav = NavCamera(None, session="s", road_limit=True)
  app = App(nav)
  app.send("speed", {"road_limit_kph": 60}, 0)
  first = road(nav.step(0))
  assert first == [("road-1", "present", 60)]
  now = 0
  for i in range(1, 60):
    now = i * SEC // 10
    # the app sends every 0.2 s; every 2 s an update is stamped 1.9 ms after this step's clock
    if i % 2 == 0:
      app.send("speed", {"road_limit_kph": 60}, now + (1_900_000 if i % 20 == 0 else -1_000_000))
    events = road(nav.step(now))
    assert events == [("road-1", "present", 60)], (i, events)
    assert nav.v2_live
  assert nav.navigation(now)["source"] == "kovaNaviV2"


def test_road_limit_still_ends_when_the_app_stops():
  nav = NavCamera(None, session="s", road_limit=True)
  app = App(nav)
  app.send("speed", {"road_limit_kph": 60}, 0)
  nav.step(0)
  later = 5 * SEC
  assert road(nav.step(later)) == [("road-1", "passed", 60)]
  assert not nav.v2_live
