"""KOVA kova_navoff_1211 (janpoo 12/11 14:31:13 '그냥 콤마에서 길안내를 꺼두자. 지우진 말고 쓰지 않게.'): the comma screen's own route
guidance, the stock navigation (alpha), is switched off by the one constant below and its code stays. The driving page's route panel
and the clock page's route screen are not drawn (the side panel and the clock as without guidance), navd and mapsd do not run (no map
tiles fetched) and the developer toggle 'navigation (alpha)' is hidden, also with NavigationEnabled 1 and a destination set. The
navigation app's speed limits, cameras, speed bumps and turns (kovaNavigation from navcamd), what reads them and the KovaLink app's
guidance do not change. To use the route guidance again set NAVIGATION_OFF = False: NavigationEnabled decides as before.

KOVA: 콤마 화면 길 안내(순정 navigation (alpha))를 아래 상수 하나로 끔 — 코드는 남김. 운전 화면 길 안내 칸·시계 화면 길 안내를 안
그림(길 안내 없을 때처럼 왼쪽 판·시계), navd·mapsd 안 띄움(지도 받기 0), 개발자 'navigation (alpha)' 토글 숨김 — NavigationEnabled 1·
목적지가 있어도. 앱의 제한·카메라·방지턱·회전 정보(navcamd 의 kovaNavigation)·그걸 읽는 것·KovaLink 앱 길 안내는 그대로.
다시 쓰려면 NAVIGATION_OFF = False(지금처럼 NavigationEnabled 를 따름).
"""

NAVIGATION_OFF = True  # janpoo 12/11 14:31:13 · False: NavigationEnabled decides as before / 지금처럼 NavigationEnabled 를 따름


def navigation_enabled(params) -> bool:
  """NavigationEnabled, never while NAVIGATION_OFF (read at each call). NAVIGATION_OFF 면 늘 거짓, 아니면 NavigationEnabled 그대로."""
  return not NAVIGATION_OFF and params.get_bool("NavigationEnabled")
