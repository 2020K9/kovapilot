#!/usr/bin/env python3
"""KOVA kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B' — 기록 칸 모으기): an old rlog in the new record. Our fields that were inside
four comma messages are our own messages now (cereal/custom.capnp, Event @107~110, each sent just before its comma message), and our
four events that were at @154~157 sit in the fork's reserved events (@111~114, the same names). This reads an old rlog with the frozen
schema it was written with (old_cereal/: master-jh 2284bc3f7, or the 1.0 branch before B, c50da336e) and writes it in the new one:
- selfdriveState, modelV2, longitudinalPlan, driverMonitoringState: our fields go to a kovaSelfdriveState / kovaModelMeta /
  kovaLongitudinalPlan / kovaDriverMonitoring event right before it (same logMonoTime and valid); the comma message as it was, with
  our old fields at their defaults (no old bits left where comma may put a field later; master-jh: comma 1.0 lockoutUntilRestart and
  sleepAlert1Count, where our disableReason was, read false and 0);
- kovaCameraEvents (its list in the events field of custom.KovaCameraEvents), kovaNavigation, kovaLaneLine, kovaRoadLimitSync: the same
  bytes in their new places (the structs are the same);
- master-jh only: onroadEvents by event name (comma 1.0 gave @106 to sleepWarning, ours moved to @116);
- every other event as it was.
Enum values are moved by name, and by number where the old schema has no name for them (kept as they were).
Used by the replays of B (old logs through the new code; --from v10 reads them as the code before B did) and to read old drives
(--from master-jh, the default). usage:
  python -m openpilot.kovapilot.tools.migrate_kova_fields <old rlog[.zst]> <new rlog[.zst]> [--from master-jh|v10]
KOVA: 옛 rlog → 새 기록(우리 칸은 우리 메시지로, 우리 이벤트는 포크 빈자리로) — 옛 schema 는 old_cereal/ 에 얼려 둔 것으로 읽음.
"""
import os
import sys

import capnp

from openpilot.cereal import custom
from openpilot.cereal import log as new_log

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCES = {"master-jh": "master_jh_2284bc3f7", "v10": "v10_c50da336e"}

# comma message -> (our message, where our fields were (None: the message itself), our fields)
FIELDS = {
  "selfdriveState": ("kovaSelfdriveState", None,
                     ("alwaysOnLateralEngaged", "alwaysOnLateralActive", "alwaysOnLateralDriverOff", "kovaPreparing", "personalityLevels")),
  "modelV2": ("kovaModelMeta", "meta",
              ("kovaAutoLaneChange", "kovaLaneChangeBlocked", "kovaLaneChangeAvailableLeft", "kovaLaneChangeAvailableRight",
               "kovaTurnSignal", "kovaLaneCentering", "kovaLaneCenteringAccel", "kovaLaneCameraRelease", "kovaSteerHold")),
  "longitudinalPlan": ("kovaLongitudinalPlan", None, ("kovaStoppedLeadBrake", "kovaLeadGo", "kovaLimitTargetKph", "kovaLimitReason")),
  "driverMonitoringState": ("kovaDriverMonitoring", None, ("disableReason",)),
}
# our four events -> their struct (kovaCameraEvents: its list items)
MOVED = {"kovaCameraEvents": custom.KovaCameraEvent, "kovaNavigation": custom.KovaNavigation, "kovaLaneLine": custom.KovaLaneLine,
         "kovaRoadLimitSync": custom.KovaRoadLimitSync}
_schemas: dict = {}
_defaults: dict = {}


def old_schema(source: str):
  """the frozen log schema of an old rlog (old_cereal/<source>/log.capnp with its own custom, deprecated and car.capnp)"""
  if source not in _schemas:
    path = os.path.join(HERE, "old_cereal", SOURCES[source])
    _schemas[source] = capnp.load(os.path.join(path, "log.capnp"), imports=[path])
  return _schemas[source]


def _value(v):
  """an old reader's field value for a new builder: enums by name (the new schema's number), by number where the old schema has no
  name for it (kept as it was)"""
  if type(v).__name__ == "_DynamicEnum":
    try:
      return str(v)
    except RuntimeError:  # pycapnp 'Member was null': a number with no name
      return v.raw
  return v


def _ours(struct, which: str):
  """the struct holding our fields in the comma message `which` (an old Event reader or builder's member)"""
  inner = FIELDS[which][1]
  return struct if inner is None else getattr(struct, inner)


def _old_defaults(source: str, which: str) -> dict:
  """our fields of `which` in the old schema and their defaults (from a new old-schema message)"""
  key = (source, which)
  if key not in _defaults:
    fresh = _ours(old_schema(source).Event.new_message().init(which), which)
    names = set(fresh.schema.fieldnames)
    _defaults[key] = {f: _value(getattr(fresh, f)) for f in FIELDS[which][2] if f in names}
  return _defaults[key]


def kova_event(ev, which: str):
  """our message (a new Event builder) with our fields of the old comma message `which` of the old event ev"""
  name, _, fields = FIELDS[which]
  src = _ours(getattr(ev, which), which)
  kev = new_log.Event.new_message(logMonoTime=ev.logMonoTime, valid=ev.valid)
  dst = kev.init(name)
  names = set(src.schema.fieldnames)
  for field in fields:
    if field in names:
      setattr(dst, field, _value(getattr(src, field)))
  return kev


def comma_event(ev, which: str, source: str) -> bytes:
  """the old comma message `which` as it was, our old fields at their defaults (bytes)"""
  b = ev.as_builder()
  dst = _ours(getattr(b, which), which)
  for field, default in _old_defaults(source, which).items():
    setattr(dst, field, default)
  return b.to_bytes()


def _set_same(dst, key, src, new_type):
  """dst[key] (a struct field name or a list index) = the old struct reader src read as new_type (the same struct: its bytes as they are)"""
  with new_type.from_bytes(src.as_builder().to_bytes()) as r:
    if isinstance(key, int):
      dst[key] = r
    else:
      setattr(dst, key, r)


def moved_event(ev, which: str):
  """one of our four events in its new place (a new Event builder)"""
  nev = new_log.Event.new_message(logMonoTime=ev.logMonoTime, valid=ev.valid)
  if which == "kovaCameraEvents":
    old_items = ev.kovaCameraEvents
    items = nev.init("kovaCameraEvents").init("events", len(old_items))
    for i, item in enumerate(old_items):
      _set_same(items, i, item, MOVED[which])
  else:
    _set_same(nev, which, getattr(ev, which), MOVED[which])
  return nev


def onroad_events_by_name(ev):
  """master-jh onroadEvents with each event name by name in the new schema (a number with no name kept as it was)"""
  nev = new_log.Event.new_message(logMonoTime=ev.logMonoTime, valid=ev.valid)
  items = nev.init("onroadEvents", len(ev.onroadEvents))
  for i, item in enumerate(ev.onroadEvents):
    _set_same(items, i, item, new_log.OnroadEvent)
    try:
      items[i].name = _value(item.name)
    except capnp.KjException:  # a name the new schema has not: the number as it was
      pass
  return nev


def migrate_bytes(data: bytes, source: str = "v10", keep=None) -> bytes:
  """the rlog bytes in the new record; keep: the old event names to keep (None: all)"""
  old = old_schema(source)
  out = []
  for ev in old.Event.read_multiple_bytes(data):
    which = ev.which()
    if keep is not None and which not in keep:
      continue
    if which in FIELDS:
      out.append(kova_event(ev, which).to_bytes())
      out.append(comma_event(ev, which, source))
    elif which in MOVED:
      out.append(moved_event(ev, which).to_bytes())
    elif source == "master-jh" and which == "onroadEvents":
      out.append(onroad_events_by_name(ev).to_bytes())
    else:
      out.append(ev.as_builder().to_bytes())
  return b"".join(out)


def _read(path: str) -> bytes:
  with open(path, "rb") as f:
    data = f.read()
  if path.endswith(".zst"):
    import zstandard
    data = zstandard.ZstdDecompressor().stream_reader(data).read()
  return data


def main(argv) -> int:
  source = "master-jh"
  if "--from" in argv:
    i = argv.index("--from")
    source = argv[i + 1] if i + 1 < len(argv) else ""
    argv = argv[:i] + argv[i + 2:]
  if len(argv) != 2 or source not in SOURCES:
    print(__doc__)
    return 2
  data = migrate_bytes(_read(argv[0]), source)
  if argv[1].endswith(".zst"):
    import zstandard
    data = zstandard.ZstdCompressor().compress(data)
  with open(argv[1], "wb") as f:
    f.write(data)
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
