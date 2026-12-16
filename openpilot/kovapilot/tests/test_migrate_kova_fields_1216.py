"""kova_up10_1215 5부 B (janpoo 12/16 13:11:22 '1. B'): kovapilot/tools/migrate_kova_fields.py - an old rlog (master-jh 2284bc3f7, or the
1.0 branch before B c50da336e) in the new record: our fields of the four comma messages in our messages just before them with the
same values, the comma messages the same otherwise (our old fields cleared), our four events in their new places, the rest the same."""
import zstandard

import pytest

from openpilot.cereal import custom, log
from openpilot.kovapilot.tools import migrate_kova_fields as mig

OURS = {  # comma message -> our values in the old message
  "selfdriveState": {"alwaysOnLateralEngaged": True, "alwaysOnLateralActive": True, "alwaysOnLateralDriverOff": True,
                     "kovaPreparing": True, "personalityLevels": 4},
  "modelV2": {"kovaAutoLaneChange": "returning", "kovaLaneChangeBlocked": True, "kovaLaneChangeAvailableLeft": True,
              "kovaLaneChangeAvailableRight": True, "kovaTurnSignal": "right", "kovaLaneCentering": "fading",
              "kovaLaneCenteringAccel": -0.25, "kovaLaneCameraRelease": "wouldRelease", "kovaSteerHold": True},
  "longitudinalPlan": {"kovaStoppedLeadBrake": True, "kovaLeadGo": 2, "kovaLimitTargetKph": 57, "kovaLimitReason": 3},
  "driverMonitoringState": {"disableReason": "session"},
}
STOCK = {  # comma fields that stay as they were
  "selfdriveState": {"enabled": True, "personality": "aggressive", "alertText1": "x"},
  "modelV2": {"frameId": 7, "meta": {"engagedProb": 0.5, "laneChangeState": "laneChangeStarting"}},
  "longitudinalPlan": {"aTarget": -1.5, "hasLead": True, "fcw": True},
  "driverMonitoringState": {"alwaysOn": True, "lockoutCount": 2},
}
NAV = {"source": "kovaNaviLegacy", "appVersion": "1.2.3", "lastReceivedMonoTime": 5, "guidanceActive": True}


def same(got, value):
  if isinstance(value, float):
    return got == pytest.approx(value)
  return (str(got) if isinstance(value, str) else got) == value


def _stock(which, source):
  d = {k: (dict(v) if isinstance(v, dict) else v) for k, v in STOCK[which].items()}
  if which == "driverMonitoringState" and source == "v10":
    d["lockoutUntilRestart"] = True  # comma 1.0 @16 (master-jh: ours there)
  return d


def old_log(source):
  old = mig.old_schema(source)
  evs = []
  for i, (which, ours) in enumerate(OURS.items()):
    d = _stock(which, source)
    if which == "modelV2":
      d["meta"].update(ours)
    else:
      d.update(ours)
    evs.append(old.Event.new_message(logMonoTime=1000 + i, valid=i % 2 == 0, **{which: d}))
  evs.append(old.Event.new_message(logMonoTime=2000, valid=True, kovaCameraEvents=[{"source": "kovaNavi", "eventId": "e1", "sequence": 3}]))
  evs.append(old.Event.new_message(logMonoTime=2001, valid=False, kovaNavigation=NAV))
  evs.append(old.Event.new_message(logMonoTime=2002, valid=True, kovaLaneLine={"frameId": 9, "leftType": 1, "leftConf": 0.5}))
  evs.append(old.Event.new_message(logMonoTime=2003, valid=True, kovaRoadLimitSync={"mode": 2, "limitNumber": 80, "follows": True}))
  evs.append(old.Event.new_message(logMonoTime=2004, valid=True, carState={"vEgo": 12.5, "leftBlinker": True}))
  evs.append(old.Event.new_message(logMonoTime=2005, valid=True,
                                   onroadEvents=[{"name": "alwaysLateralEngaged", "enable": True}, {"name": "stockFcw", "warning": True}]))
  return evs, b"".join(e.to_bytes() for e in evs)


@pytest.mark.parametrize("source", ["master-jh", "v10"])
def test_old_log_in_the_new_record(source):
  old_evs, data = old_log(source)
  new = list(log.Event.read_multiple_bytes(mig.migrate_bytes(data, source)))
  assert [e.which() for e in new] == ["kovaSelfdriveState", "selfdriveState", "kovaModelMeta", "modelV2", "kovaLongitudinalPlan",
                                      "longitudinalPlan", "kovaDriverMonitoring", "driverMonitoringState", "kovaCameraEvents",
                                      "kovaNavigation", "kovaLaneLine", "kovaRoadLimitSync", "carState", "onroadEvents"]
  for i, (which, ours) in enumerate(OURS.items()):
    kova, comma, before = new[2 * i], new[2 * i + 1], old_evs[i]
    # ours: just before, the same time and validity, the same values
    assert (kova.logMonoTime, kova.valid, comma.logMonoTime, comma.valid) == (before.logMonoTime, before.valid) * 2
    msg = getattr(kova, kova.which())
    for field, value in ours.items():
      assert same(getattr(msg, field), value), (which, field)
    # the comma message the same
    stock = getattr(comma, which)
    for field, value in _stock(which, source).items():
      if isinstance(value, dict):
        for k, v in value.items():
          assert same(getattr(getattr(stock, field), k), v), (which, field, k)
      else:
        assert same(getattr(stock, field), value), (which, field)
    # and no old bits of ours left in it: read with the old schema, our fields are their defaults
    with mig.old_schema(source).Event.from_bytes(comma.as_builder().to_bytes()) as again:
      for field, default in mig._old_defaults(source, which).items():
        got = getattr(mig._ours(getattr(again, which), which), field)
        assert mig._value(got) == default, (which, field)
  # master-jh: comma 1.0 lockoutUntilRestart is @16 where our disableReason was
  assert new[7].driverMonitoringState.lockoutUntilRestart is (source == "v10")
  assert new[6].kovaDriverMonitoring.disableReason == custom.KovaDriverMonitoring.DisableReason.session
  # our four events in their new places
  assert [(e.source, e.eventId, e.sequence) for e in new[8].kovaCameraEvents.events] == [("kovaNavi", "e1", 3)]
  assert new[9].kovaNavigation.to_dict() == old_evs[5].kovaNavigation.to_dict() and new[9].valid is False
  assert new[10].kovaLaneLine.to_dict() == old_evs[6].kovaLaneLine.to_dict()
  assert new[11].kovaRoadLimitSync.to_dict() == old_evs[7].kovaRoadLimitSync.to_dict()
  # the rest the same; master-jh onroadEvents by name (comma 1.0 gave our @106 to sleepWarning)
  assert new[12].carState.vEgo == 12.5 and new[12].carState.leftBlinker
  assert [str(e.name) for e in new[13].onroadEvents] == ["alwaysLateralEngaged", "stockFcw"]
  assert [e.raw for e in (n.name for n in new[13].onroadEvents)] == [
    log.OnroadEvent.EventName.alwaysLateralEngaged, log.OnroadEvent.EventName.stockFcw]


def test_keep():
  _, data = old_log("v10")
  new = list(log.Event.read_multiple_bytes(mig.migrate_bytes(data, "v10", {"modelV2", "carState"})))
  assert [e.which() for e in new] == ["kovaModelMeta", "modelV2", "carState"]


@pytest.mark.parametrize("source", ["master-jh", "v10"])
def test_numbers_with_no_name_are_kept(source):
  # some old logs hold enum numbers the schema has no name for (three replay logs of radarwhy_1202): moved as numbers
  old = mig.old_schema(source)
  model = old.Event.new_message(logMonoTime=1, modelV2={"frameId": 3})
  model.modelV2.meta.kovaAutoLaneChange = 999
  model.modelV2.meta.kovaTurnSignal = "left"
  nav = old.Event.new_message(logMonoTime=2, kovaNavigation={"appVersion": "v"})
  nav.kovaNavigation.source = 77
  onroad = old.Event.new_message(logMonoTime=3)
  items = onroad.init("onroadEvents", 2)
  items[0].name = 999
  items[1].name = "stockFcw"
  data = b"".join(e.to_bytes() for e in (model, nav, onroad))
  new = list(log.Event.read_multiple_bytes(mig.migrate_bytes(data, source)))
  assert [e.which() for e in new] == ["kovaModelMeta", "modelV2", "kovaNavigation", "onroadEvents"]
  assert new[0].kovaModelMeta.kovaAutoLaneChange.raw == 999 and str(new[0].kovaModelMeta.kovaTurnSignal) == "left"
  assert new[1].modelV2.frameId == 3
  assert new[2].kovaNavigation.source.raw == 77 and new[2].kovaNavigation.appVersion == "v"
  assert new[3].onroadEvents[0].name.raw == 999 and str(new[3].onroadEvents[1].name) == "stockFcw"


def test_command_line_zst(tmp_path):
  _, data = old_log("master-jh")
  src, dst = tmp_path / "old.zst", tmp_path / "new.zst"
  src.write_bytes(zstandard.ZstdCompressor().compress(data))
  assert mig.main([str(src), str(dst)]) == 0  # --from master-jh by default
  assert zstandard.ZstdDecompressor().stream_reader(dst.read_bytes()).read() == mig.migrate_bytes(data, "master-jh")
  assert mig.main([str(src), str(dst), "--from", "older"]) == 2


def test_the_frozen_schemas_load_with_the_new_one():
  # their IDs are their own (old_cereal/README.md: master-jh XOR 'Kova_old', v10 XOR 'Kova_v10'), so all three load in one process
  for source in mig.SOURCES:
    old = mig.old_schema(source)
    assert old.Event.schema.node.id != log.Event.schema.node.id
    assert "kovaNavigation" in old.Event.schema.union_fields and "kovaNavigation" in log.Event.schema.union_fields
  assert mig.old_schema("master-jh").Event.schema.node.id != mig.old_schema("v10").Event.schema.node.id
