"""KOVA addon for selfdrive/controls/radard.py: our lead picks — a point at the bumper never matches the model lead, the stock camera
SCC object as a lead (kova_sccport_1206 C) and a radar track cutting in from a side lane (radar_cut_in.py).

The stock radard keeps the import, the bumper check in match_vision_to_track, get_lead's three keyword arguments and one call
(kova_lead), RadarD's two helpers (kova_radard_parts) and one call for both leads (kova_leads). Same code and order as when it
was inside radard.py.
KOVA: radard 우리 앞차 고르기 — 순정 radard.py 는 가져오기 + 부르는 줄만.
"""
from openpilot.kovapilot.longitudinal.radar_cut_in import RadarCutIn
from openpilot.kovapilot.longitudinal.stopped_scc_lead import SCC_TRACK_ID, SccLead, without_scc

# KOVA: a radar point at or behind our front bumper (dRel below MATCH_MIN_DREL) is not an object ahead of us. When it is the best match
# for the model lead, the model lead is used (as for a match that is not sane). Hyundai CAN-FD group 3 reports cars
# driving beside us, and objects with a too long OBJECT_LENGTH, with their rear behind the bumper; opendbc clamps that
# to dRel 0.0 (radar_interface.py) and keeps the point for the side lane checks. Matched to the model lead such a point
# made false FCWs (2026-12-01 drive 000007c0: a car 3.2 m to the side twice, a lead the stock SCC saw 3.5-5.4 m ahead
# once, all at dRel 0.0). The group 3 distance has 0.1 m steps; a rear exactly at the bumper can also come out as
# 1.7e-16 m from float rounding, so anything below half a step counts as at the bumper.
MATCH_MIN_DREL = 0.05  # m


def kova_radard_parts():
  """RadarD's helpers: the cut-in judgement and the SCC lead (kova_sccport_1206 C)."""
  return RadarCutIn(), SccLead()


def kova_lead(lead_dict, lead_msg, v_ego: float, ready: bool, track, lead_prob: float, cut_in=None, scc_lead=None, scc_track=None):
  """get_lead after the stock radar / vision lead, before the low speed tracks."""
  # KOVA kova_sccport_1206 C (janpoo 12/06 13:29:52): without a lead matched to a radar track (a vision-only lead or none) the stock
  # camera SCC point leads when it agrees with the model lead (a) or stands where the model sees a car closing in (c, then held: d)
  # (kovapilot/longitudinal/stopped_scc_lead.py SccLead). The cut-in and the low speed tracks below as before (they never see it).
  # KOVA: 레이더로 맞춘 앞차가 없을 때만 순정 SCC 물체를 카메라와 맞으면(a) 또는 서 있는데 카메라가 다가오는 차로 보면(c, 쥠 d) 앞차로.
  if scc_lead is not None and ready:
    scc = scc_lead.lead_one(scc_track, lead_msg, v_ego, radar_lead=track is not None)
    if scc is not None:
      lead_dict = scc.get_RadarState(lead_prob)

  # KOVA: a radar track entering our path from a side lane (radar_cut_in.py) leads before the model reports it
  if cut_in is not None and ((not lead_dict["present"]) or cut_in.dRel < lead_dict["dRel"]):
    lead_dict = cut_in.get_RadarState()
  return lead_dict


def kova_leads(radard, sm, rr, leads_v3, model_v_ego, get_lead):
  """RadarD.update's two leads (radard = the RadarD, get_lead = the stock radard.get_lead)."""
  # KOVA kova_sccport_1206 C: the stock camera SCC point (opendbc hyundai radar_interface.py SCC_TRACK_ID) leads only through
  # SccLead; the model match, the cut-in, the low speed lead and the ordinary leadTwo run on the tracks without it, as before
  tracks = without_scc(radard.tracks)
  scc_track = radard.tracks.get(SCC_TRACK_ID)
  cut_in_id = radard.cut_in.update(sm.logMonoTime["modelV2"] * 1e-9, tracks, sm["modelV2"], radard.v_ego, rr.errors) if radard.ready else None
  lead_one = get_lead(radard.v_ego, radard.ready, tracks, leads_v3[0], model_v_ego, radard.lead_prob_filters[0].x, low_speed_override=True,
                      cut_in=tracks.get(cut_in_id) if cut_in_id is not None else None, scc_lead=radard.scc_lead, scc_track=scc_track)
  lead_two = get_lead(radard.v_ego, radard.ready, tracks, leads_v3[1], model_v_ego, radard.lead_prob_filters[1].x, low_speed_override=False)
  # KOVA kova_sccport_1206 C b: the SCC point the model lead supports, nearer than leadOne, is leadTwo unless leadTwo is nearer
  # KOVA: 카메라가 받쳐 주는 순정 SCC 물체가 첫째 앞차보다 1 m 넘게 가까우면 둘째 앞차(더 가까운 둘째 앞차는 그대로).
  if radard.ready and radard.scc_lead.lead_two(scc_track, leads_v3[0], lead_one) and \
     (not lead_two['present'] or scc_track.dRel < lead_two['dRel']):
    lead_two = scc_track.get_RadarState(radard.lead_prob_filters[1].x)
  return lead_one, lead_two
