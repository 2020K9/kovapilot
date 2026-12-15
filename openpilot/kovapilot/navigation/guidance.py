"""Navigation values by what the followed app gave, not by its name (kova_navfill_1215).

guidance_reported() is the one rule every reader of kovaNavigation guidance uses (nav_turn, nav_blinker, free_accel,
vw_meb_cluster, the gateway): the followed app reports turn-by-turn guidance. The WebSocket v2 app always does and its messages
stay byte for byte as before (GUIDED_SOURCES, no field); any other app while kovaNavigation.guidanceReported is set (navcamd sets
it while that app's guide values are fresh). False: no guidance values at all (nav_turn None); true while not guiding, off route
or without a guide point: guidance with no turn ahead (nav_turn []). A message logged before the field reads false.

AppFrame is what one receiver gives navcamd, the same shape for every app; navcamd.navigation writes it as kovaNavigation.
AppReceiver is what a further app's receiver keeps to (navcamd.EXTRA_RECEIVERS): a new app (Naver, ...) is one receiver file, one
EXTRA_RECEIVERS line and one KovaNavigation.Source name; choosing it (the first caught), counting down and the 4 s loss stay
navcamd's, as for the apps before.

KOVA kova_navfill_1215 (janpoo 12/15 16:49:01 '준비는 모두 해두고 값이 없으면 안쓰면 되잖아? 이후 네이버지도나 다른 네비게이션이
붙을 수도 있고 연결 길이 달라질 수도 있는데?', 16:54:43 'A'): 앱 이름 대신 그 칸 값 — 안내를 보내는 앱인지 한 곳에서 정함,
받는 쪽은 같은 꼴(AppFrame)을 내고, 새 앱은 받는 쪽 하나 + 목록 한 줄 + 출처 이름 하나.
"""
from dataclasses import dataclass

# Sources whose kovaNavigation always carried guidance, before guidanceReported existed; their messages stay as they were.
GUIDED_SOURCES = ("kovaNaviV2",)


def guidance_reported(navigation) -> bool:
  """The followed app reports turn-by-turn guidance (see the module); raises as reading navigation.source does."""
  return str(navigation.source) in GUIDED_SOURCES or bool(getattr(navigation, "guidanceReported", False))


@dataclass(frozen=True)
class AppFrame:
  """What the followed app gave. A receiver fills only what its app sends, checked by the v2 rules (kova_navi_v2: parse_guide,
  the route counts, the lane values), and leaves the rest as here: None / 0 / False is 'not sent', the schema default stays.
  Distances counted down with wheel distance: the current guide point from current_received_ns (navcamd's anchor, as for v2),
  signal / crossroad as (m at the report, navcamd odo m then)."""
  app_version: str | None = None  # None: no text in the message
  guidance: bool = False  # guidance_active .. remaining_time_s are the app's (kovaNavigation guidanceReported unless GUIDED_SOURCES)
  guidance_active: bool = False
  off_route: bool = False
  current: object = None  # kova_navi_v2.Guide
  current_received_ns: int | None = None
  next: object = None  # kova_navi_v2.Guide; its distance_m counts from the current guide point
  route_valid: bool = False
  remaining_distance_m: int = 0
  remaining_time_s: int = 0
  road_limit_kph: int | None = None  # None: the app sends none (navcamd follows a sent one, road_limit_choice)
  lane_count: int = 0
  current_lane: int = 0
  lane_guide: object = None  # kova_navi_v2.LaneGuide
  signal: tuple[float, float] | None = None
  crossroad: tuple[float, float] | None = None
  app_speed_kph: float | None = None  # recorded only


class AppReceiver:
  """A further app for navcamd (EXTRA_RECEIVERS). Called once per navcamd step (0.1 s); never blocks or raises.
  - poll(): read the link without waiting; while blocked (another app is followed) read and send nothing, drop what comes;
    look for the app only while searching (no app caught). True while caught: a packet with values within 4 s
    (kova_navi_udp.APP_TIMEOUT_NS). Cameras, sections and bumps go to tracker.observe (kova_navi_udp select_items rules).
  - frame(): its last values (AppFrame), guide values only while fresh (4 s, kova_navi_v2.ITEM_TIMEOUT_NS).
  - lose(): forget the phone and its values. last_packet_ns: its last packet (kovaNavigation lastReceivedMonoTime)."""
  name = "app"  # the AppChoice name
  source = "none"  # the KovaNavigation.Source name while followed
  last_packet_ns: int | None = None

  def poll(self, now_ns: int, odo_m: float, tracker, *, searching: bool, blocked: bool) -> bool:
    return False

  def frame(self, now_ns: int) -> AppFrame:
    return AppFrame()

  def lose(self) -> None:
    self.last_packet_ns = None
