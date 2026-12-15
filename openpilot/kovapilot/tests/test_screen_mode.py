"""주행 중 화면(display.onroad_screen_mode): 0 주행·1 시계 설정 읽기, 시계 글자(콤마 시간대), 무작위 자리, 새로 뜸 판정.
kova_clockimpl_1203, janpoo 12/03 14:11 (1 A, 2 B, 3 B, 4, 5, 6 B). 날짜 줄 영문 `2026.12.03 THU`: kova_clockui_1203 (janpoo 12/03 17:08).

Onroad screen mode: the tolerant reader, the catalog entry and store round trip, the clock text in the OS time zone (the date
in English), the random place inside the margins and when the clock counts as newly shown.
"""
import calendar
import os
import random
import time

import pytest

from openpilot.kovapilot.config.kova_params import KovaParamsStore, KovaParamsValidationError, load_bundled_catalog
from openpilot.kovapilot.display import screen_mode
from openpilot.kovapilot.display.screen_mode import (
  APPEARED,
  CLOCK_MARGIN,
  CLOCK_REPLACE_INTERVAL,
  DEFAULT_SCREEN_MODE,
  INVALID_DATE_TEXT,
  INVALID_TIME_TEXT,
  MOVE,
  REPLACE_MIN_MOVE,
  SCREEN_MODE_CLOCK,
  SCREEN_MODE_DRIVING,
  SCREEN_MODE_KEY,
  SCREEN_MODES,
  TZSET_INTERVAL,
  WEEKDAYS,
  Appearance,
  Area,
  ClockPlace,
  LocalClock,
  clock_text,
  load_screen_mode,
  place_block,
  place_block_away,
  screen_mode_from_values,
)


class MemoryBackend:
  def __init__(self, value=None):
    self.value = value

  def get(self, key):
    return self.value

  def put(self, key, value, block=False):
    self.value = value


class FakeParams:
  def __init__(self, value=None, exc=None):
    self.value = value
    self.exc = exc

  def get(self, key):
    if self.exc is not None:
      raise self.exc
    return self.value


@pytest.fixture
def tz():
  """set the process time zone like the comma's /etc/localtime would, and put it back afterwards"""
  old = os.environ.get("TZ")

  def set_tz(name):
    os.environ["TZ"] = name
    time.tzset()

  yield set_tz
  if old is None:
    os.environ.pop("TZ", None)
  else:
    os.environ["TZ"] = old
  time.tzset()


# --- 설정 읽기 / the setting -----------------------------------------------------------------------------------------

@pytest.mark.parametrize("values, expected", [
  (None, SCREEN_MODE_DRIVING),
  ([], SCREEN_MODE_DRIVING),
  ({}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: 0}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: 1}, SCREEN_MODE_CLOCK),
  ({SCREEN_MODE_KEY: 2}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: -1}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: True}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: 1.0}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: "1"}, SCREEN_MODE_DRIVING),
  ({SCREEN_MODE_KEY: None}, SCREEN_MODE_DRIVING),
  ({"display.onroad_brightness_mode": 1}, SCREEN_MODE_DRIVING),
])
def test_reader_is_tolerant(values, expected):
  assert screen_mode_from_values(values) == expected


def test_load_screen_mode_never_raises():
  assert load_screen_mode(FakeParams(exc=RuntimeError("boom"))) == DEFAULT_SCREEN_MODE
  assert load_screen_mode(FakeParams(None)) == DEFAULT_SCREEN_MODE
  assert load_screen_mode(FakeParams("not json")) == DEFAULT_SCREEN_MODE
  assert load_screen_mode(FakeParams({"schemaVersion": 1, "revision": 3})) == DEFAULT_SCREEN_MODE
  assert load_screen_mode(FakeParams({"schemaVersion": 1, "revision": 3, "values": {SCREEN_MODE_KEY: 1}})) == SCREEN_MODE_CLOCK
  assert DEFAULT_SCREEN_MODE == SCREEN_MODE_DRIVING == 0


def test_catalog_entry_matches_the_approved_contract():
  catalog = load_bundled_catalog()
  settings = {item["key"]: item for item in catalog["settings"]}
  item = settings[SCREEN_MODE_KEY]
  assert item["groupId"] == "display"
  assert item["type"] == "enum" and tuple(item["options"]) == SCREEN_MODES == (0, 1) and item["defaultValue"] == 0
  assert item["optionTitles"] == {"0": {"ko": "주행", "en": "Driving"}, "1": {"ko": "시계", "en": "Clock"}}
  assert item["title"] == {"ko": "주행 중 화면", "en": "Onroad screen"}
  assert set(item["description"]) == {"ko", "en"} and all(item["description"].values())
  assert (item["access"], item["risk"], item["applyPolicy"], item["savePolicy"], item["availability"]) == \
         ("readWrite", "display", "immediate", "anytime", "available")
  # a selection list in KovaLink, not a switch
  assert "control" not in item and not item.get("dependencies")
  # next to the brightness settings, above them
  assert item["order"] < settings["display.onroad_brightness_mode"]["order"] < settings["display.onroad_brightness_fixed"]["order"]


def test_screen_mode_changes_while_driving_and_round_trips_to_the_ui_reader():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.initialize_storage()
  assert backend.value["values"][SCREEN_MODE_KEY] == 0
  assert load_screen_mode(FakeParams(backend.value)) == SCREEN_MODE_DRIVING
  for revision, mode in enumerate((1, 0, 1)):
    document = store.update(SCREEN_MODE_KEY, mode, revision, is_offroad=False)
    assert document["revision"] == revision + 1
    assert load_screen_mode(FakeParams(backend.value)) == mode
  item = next(s for s in store.document()["settings"] if s["key"] == SCREEN_MODE_KEY)
  assert type(item["value"]) is int and item["value"] == 1
  # nothing else moved
  assert backend.value["values"]["display.onroad_brightness_mode"] == 0
  assert backend.value["values"]["display.onroad_brightness_fixed"] == 100


@pytest.mark.parametrize("value", [2, -1, True, 1.0, "1", None])
def test_store_rejects_invalid_screen_modes(value):
  with pytest.raises(KovaParamsValidationError):
    KovaParamsStore(MemoryBackend()).update(SCREEN_MODE_KEY, value, 0, is_offroad=False)


# --- 시계 글자 / the clock text -------------------------------------------------------------------------------------

def _utc(y, mo, d, h, mi, s):
  return float(calendar.timegm((y, mo, d, h, mi, s, 0, 0, 0)))


@pytest.mark.parametrize("zone, instant, expected", [
  # 2026-12-03 05:05:33 UTC is a Thursday
  ("Asia/Seoul", (2026, 12, 3, 5, 5, 33), ("14:05:33", "2026.12.03 THU")),
  ("UTC", (2026, 12, 3, 5, 5, 33), ("05:05:33", "2026.12.03 THU")),
  # midnight in Seoul is 15:00 UTC
  ("Asia/Seoul", (2026, 12, 2, 14, 59, 59), ("23:59:59", "2026.12.02 WED")),
  ("Asia/Seoul", (2026, 12, 2, 15, 0, 0), ("00:00:00", "2026.12.03 THU")),
  ("UTC", (2026, 12, 2, 15, 0, 0), ("15:00:00", "2026.12.02 WED")),
  # the year ends 9 hours earlier in Seoul
  ("Asia/Seoul", (2026, 12, 31, 14, 59, 59), ("23:59:59", "2026.12.31 THU")),
  ("Asia/Seoul", (2026, 12, 31, 15, 0, 0), ("00:00:00", "2027.01.01 FRI")),
  ("UTC", (2026, 12, 31, 23, 59, 59), ("23:59:59", "2026.12.31 THU")),
  ("UTC", (2027, 1, 1, 0, 0, 0), ("00:00:00", "2027.01.01 FRI")),
  ("Asia/Seoul", (2027, 1, 1, 0, 0, 0), ("09:00:00", "2027.01.01 FRI")),
  # a leap day and the day after it, every weekday once
  ("Asia/Seoul", (2028, 2, 28, 15, 0, 1), ("00:00:01", "2028.02.29 TUE")),
  ("UTC", (2028, 2, 29, 23, 59, 59), ("23:59:59", "2028.02.29 TUE")),
  ("Asia/Seoul", (2028, 2, 29, 15, 0, 0), ("00:00:00", "2028.03.01 WED")),
  ("UTC", (2026, 11, 30, 12, 0, 0), ("12:00:00", "2026.11.30 MON")),
  ("UTC", (2026, 12, 1, 12, 0, 0), ("12:00:00", "2026.12.01 TUE")),
  ("UTC", (2026, 12, 4, 12, 0, 0), ("12:00:00", "2026.12.04 FRI")),
  ("UTC", (2026, 12, 5, 12, 0, 0), ("12:00:00", "2026.12.05 SAT")),
  ("UTC", (2026, 12, 6, 12, 0, 0), ("12:00:00", "2026.12.06 SUN")),
])
def test_clock_text_in_the_os_time_zone(tz, zone, instant, expected):
  tz(zone)
  assert clock_text(time.localtime(_utc(*instant))) == expected


def test_invalid_time_text():
  # janpoo 12/03 17:08 (kova_clockui_1203): the dashed time only, no Korean words, an empty date line
  assert clock_text(None) == (INVALID_TIME_TEXT, INVALID_DATE_TEXT) == ("--:--:--", "")


def test_the_clock_writes_english_only():
  # the weekday in English capitals in the digits' font (Inter): no Hangul anywhere on the clock, so no Hangul font
  assert WEEKDAYS == ("MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN")
  dates = [clock_text(time.gmtime(_utc(2026, 12, d, 0, 0, 0)))[1] for d in range(1, 8)]
  assert sorted(date.split(" ")[1] for date in dates) == sorted(WEEKDAYS)
  assert all(len(date) == len("2026.12.03 THU") for date in dates)
  texts = dates + list(clock_text(None)) + list(clock_text(time.gmtime(_utc(2027, 1, 1, 23, 59, 59))))
  assert all(text.isascii() for text in texts)
  assert not hasattr(screen_mode, "CLOCK_HANGUL") and not hasattr(screen_mode, "WEEKDAYS_KO")


class FakeTime:
  def __init__(self):
    self.t = 1000.0
    self.tzsets = 0
    self.valid = True
    self.valid_checks = 0

  def monotonic(self):
    return self.t

  def tzset(self):
    self.tzsets += 1

  def time_valid(self):
    self.valid_checks += 1
    return self.valid


def test_local_clock_reads_the_time_zone_once_a_minute_and_checks_validity_once_a_second():
  fake = FakeTime()
  clock = LocalClock(monotonic=fake.monotonic, tzset=fake.tzset, time_valid=fake.time_valid)
  assert clock.now() is not None
  assert (fake.tzsets, fake.valid_checks) == (1, 1)
  for _ in range(20):  # one second of frames
    fake.t += 0.049
    clock.now()
  assert (fake.tzsets, fake.valid_checks) == (1, 1)
  fake.t += 0.05
  clock.now()
  assert (fake.tzsets, fake.valid_checks) == (1, 2)
  fake.t += TZSET_INTERVAL
  clock.now()
  assert fake.tzsets == 2


def test_local_clock_waits_for_a_set_wall_clock():
  fake = FakeTime()
  fake.valid = False
  clock = LocalClock(monotonic=fake.monotonic, tzset=fake.tzset, time_valid=fake.time_valid)
  assert clock.now() is None
  fake.valid = True
  fake.t += 0.5
  assert clock.now() is None  # checked again after a second
  fake.t += 0.5
  assert clock.now() is not None


def test_a_changed_os_time_zone_shows_within_a_minute_without_a_restart(tz):
  tz("UTC")
  fake = FakeTime()
  clock = LocalClock(monotonic=fake.monotonic, time_valid=lambda: True)  # the real tzset and localtime
  assert clock.now().tm_gmtoff == 0
  os.environ["TZ"] = "Asia/Seoul"  # what a new /etc/localtime does: nothing reads it until tzset
  fake.t += TZSET_INTERVAL / 2
  assert clock.now().tm_gmtoff == 0
  fake.t += TZSET_INTERVAL / 2
  assert clock.now().tm_gmtoff == 9 * 3600


def test_the_module_does_not_fix_an_offset():
  source = open(screen_mode.__file__, encoding="utf-8").read()
  assert "timedelta(hours=9)" not in source and "Asia/Seoul" not in source


# --- 자리 / the place ------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("area, block", [
  (Area(72, 0, 464, 240), (361, 121)),  # the mici clock area and about the clock's block
  (Area(0, 0, 464, 240), (100, 40)),
  (Area(10, 20, 300, 200), (268, 168)),  # fits exactly: one place only
])
def test_place_is_always_inside_the_margins_and_uses_the_whole_range(area, block):
  rng = random.Random(1203)
  xs, ys = set(), set()
  for _ in range(5000):
    x, y = place_block(area, *block, rng)
    assert area.x + CLOCK_MARGIN <= x and x + block[0] <= area.x + area.width - CLOCK_MARGIN
    assert area.y + CLOCK_MARGIN <= y and y + block[1] <= area.y + area.height - CLOCK_MARGIN
    assert type(x) is int and type(y) is int
    xs.add(x)
    ys.add(y)
  assert min(xs) == area.x + CLOCK_MARGIN and max(xs) == area.x + area.width - CLOCK_MARGIN - block[0]
  assert min(ys) == area.y + CLOCK_MARGIN and max(ys) == area.y + area.height - CLOCK_MARGIN - block[1]


def test_a_block_that_does_not_fit_is_centered_on_that_axis():
  rng = random.Random(3)
  for _ in range(100):
    x, y = place_block(Area(0, 0, 464, 240), 440, 100, rng)
    assert x == (464 - 440) // 2 and CLOCK_MARGIN <= y <= 240 - CLOCK_MARGIN - 100
    x, y = place_block(Area(0, 0, 464, 240), 100, 230, rng)
    assert y == (240 - 230) // 2 and CLOCK_MARGIN <= x <= 464 - CLOCK_MARGIN - 100


def test_places_differ_between_appearances():
  rng = random.Random(7)
  places = {place_block(Area(72, 0, 464, 240), 361, 121, rng) for _ in range(50)}
  assert len(places) > 40


# --- 새로 뜸 / newly shown ------------------------------------------------------------------------------------------

def test_appeared_only_when_it_was_not_drawn_the_frame_before():
  seen = Appearance(replace_interval=None)
  t = 0.0
  assert seen.update(1, t) == APPEARED
  for frame in range(2, 20 * 3600 * 2):  # two hours of frames at 20 Hz without moves
    t += 0.05
    assert seen.update(frame, t) is None
  # the page was away for 3 frames (another page, Driving mode, route guidance)
  assert seen.update(frame + 4, t + 0.2) == APPEARED
  assert seen.update(frame + 5, t + 0.25) is None


def test_appeared_after_a_gap_in_time_with_contiguous_frames():
  # the screen turned off: no frames counted, time went on
  seen = Appearance()
  assert seen.update(10, 0.0) == APPEARED
  assert seen.update(11, 0.05) is None
  assert seen.update(12, 30.0) == APPEARED


def test_moves_every_ten_minutes_while_shown_and_an_appearance_restarts_the_wait():
  assert CLOCK_REPLACE_INTERVAL == 600.0  # ⑧ B, janpoo 12/03 14:29
  seen = Appearance()
  events = []
  t, frame = 0.0, 0
  events.append((t, seen.update(frame, t)))
  for _ in range(20 * 1500):  # 25 minutes
    frame += 1
    t = frame * 0.05
    event = seen.update(frame, t)
    if event is not None:
      events.append((t, event))
  assert [e for _, e in events] == [APPEARED, MOVE, MOVE]
  assert [when for when, _ in events] == pytest.approx([0.0, 600.0, 1200.0], abs=0.051)
  # gone for a second at 1300 s: appears again, the next move is 10 minutes after that
  frame += 20
  t = 1301.0
  assert seen.update(frame, t) == APPEARED
  later = []
  for _ in range(20 * 700):
    frame += 1
    t += 0.05
    if seen.update(frame, t) is not None:
      later.append(t)
  assert later == pytest.approx([1901.0], abs=0.051)


@pytest.mark.parametrize("area, block", [(Area(0, 0, 464, 240), (361, 121)), (Area(0, 0, 464, 240), (100, 40))])
def test_place_stays_ten_minutes_then_moves_inside_the_margins(area, block):
  place = ClockPlace(random.Random(31))
  size = (area.width, area.height)
  offsets = []
  frame, t = 0, 0.0
  first = place.update(frame, t, size, block)
  offsets.append((t, first))
  for _ in range(20 * 60 * 60 * 2):  # two hours
    frame += 1
    t = frame * 0.05
    x, y = place.update(frame, t, size, block)
    assert CLOCK_MARGIN <= x <= area.width - CLOCK_MARGIN - block[0] and CLOCK_MARGIN <= y <= area.height - CLOCK_MARGIN - block[1]
    if (x, y) != offsets[-1][1]:
      offsets.append((t, (x, y)))
  # it moved only at every 10 minutes, each time at least REPLACE_MIN_MOVE away
  assert [when for when, _ in offsets] == pytest.approx([600.0 * k for k in range(13)], abs=0.051)
  for (_, a), (_, b) in zip(offsets, offsets[1:], strict=False):
    assert (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 >= REPLACE_MIN_MOVE ** 2


def test_a_move_that_cannot_go_far_enough_stays():
  # the block fits with 10 px to spare: never 24 px away, so it stays
  area = Area(0, 0, 200, 100)
  rng = random.Random(5)
  previous = (CLOCK_MARGIN + 5, CLOCK_MARGIN)
  for _ in range(200):
    assert place_block_away(area, 200 - 2 * CLOCK_MARGIN - 10, 100 - 2 * CLOCK_MARGIN, rng, previous) == previous
  # with room it always goes far enough and stays inside
  for _ in range(2000):
    x, y = place_block_away(Area(0, 0, 464, 240), 361, 121, rng, (40, 60))
    assert (x - 40) ** 2 + (y - 60) ** 2 >= REPLACE_MIN_MOVE ** 2
    assert CLOCK_MARGIN <= x <= 464 - CLOCK_MARGIN - 361 and CLOCK_MARGIN <= y <= 240 - CLOCK_MARGIN - 121


def test_a_new_area_or_block_size_is_placed_again():
  place = ClockPlace(random.Random(2))
  place.update(0, 0.0, (464, 240), (361, 121))
  x, y = place.update(1, 0.05, (300, 200), (100, 40))
  assert CLOCK_MARGIN <= x <= 300 - CLOCK_MARGIN - 100 and CLOCK_MARGIN <= y <= 200 - CLOCK_MARGIN - 40
