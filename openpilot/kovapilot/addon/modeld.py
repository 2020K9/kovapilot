"""KOVA addon for selfdrive/modeld/modeld.py: what modeld adds for kovapilot (kova_up10_1215 5부, RESULT4 3절 — modeld hook).

The stock modeld keeps its own lines (comma 1.0's) and calls these, marked # KOVA:
- the model choice record (ModelChoice): the KovaLink vehicle info (kova_vehinfo_1201) and the chosen eGPU model's sha256 checked
  before the big model loads (kova_modelsel_impl_1202) — one object made after the stock Params, calls around the big and small loads,
  the run and the fallback;
- our lane change parts around the stock DesireHelper (lane_parts, before_desire, lane_change_meta, LaneCurvature): the turn signal
  the driver lit (NavBlinker), AutoLaneChange, the modelV2.meta fields, lane centering, the curve assist, the return and the settle.
  modeld makes AutoLaneChange, NavBlinker and LaneCentering through lane_parts with its own names (tests replace them there).
The NaN hold of the big model (kovapilot/models/output_hold.py: OutputHold around model.run, StateBackup after the warmup) stays as its
calling lines in modeld. Same code and order as when it was inside modeld.py.
KOVA: modeld 우리 몫 — 모델 고르기 기록·차선 변경 meta·곡률(순정 modeld 엔 부르는 줄만, 참기는 부르는 줄 그대로).
"""
import time

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral.lane_centering import corrected_curvature
from openpilot.kovapilot.lateral.lane_centering import model_key as lane_centering_model_key
from openpilot.kovapilot.vehicle.model_provenance import BIG, LOCAL, ModelProvenance
from openpilot.selfdrive.modeld.helpers import BigModelMismatch, check_big_model_file, selected_big_sha


def selected_target() -> str:
  """KOVA kova_jetlink_1218: target of the selected big model ('jetson' for a JetLink model, else 'egpu')."""
  try:
    from openpilot.kovapilot.models.model_library import selected_target as target
    return target()
  except Exception:
    return "egpu"

# KOVA: our services modeld reads (the stock SubMaster list + these): selfdriveState (AutoLaneChange), radarTracks (the side lane
# radar check), kovaNavigation (steering.auto_blinker)
# KOVA kova_up10_1215 5부 B: + our selfdriveState fields (NavBlinker) and our monitoring off reason (AutoLaneChange)
KOVA_SERVICES = ["selfdriveState", "radarTracks", "kovaNavigation", "kovaSelfdriveState", "kovaDriverMonitoring"]
# KOVA kova_up10_1215 5부 B: our modelV2.meta fields in kovaModelMeta, made and sent just before modelV2
KOVA_PUBS = ["kovaModelMeta"]


def new_meta():
  import openpilot.cereal.messaging as messaging
  return messaging.new_message('kovaModelMeta')


class ModelChoice:
  """KOVA kova_vehinfo_1201: record only what was loaded and runs, for the KovaLink vehicle info; never raises.
  KOVA kova_modelsel_impl_1202: which chosen eGPU model this modeld uses (none = the bundled one), its file checked before loading."""

  def __init__(self, params, chestnut: bool, chestnut_compiled):
    self.provenance = ModelProvenance(params)
    self.big_sha = selected_big_sha()
    self.big_target = selected_target()  # KOVA kova_jetlink_1218: 'jetson' for a JetLink model, else 'egpu'
    self.jetson = self.big_target == "jetson" and bool(chestnut)
    try:
      params.put_bool("KovaJetlinkBig", self.jetson)  # selfdrived/hardwared treat a running Jetson big model as present
    except Exception:
      pass
    self.provenance.select(self.big_sha)
    if not chestnut:
      self.provenance.big_unavailable("not_detected" if chestnut_compiled() else "not_built")
    self.big_failure = "load_failed"

  def big_factory(self, stock):
    """KOVA kova_jetlink_1218: the big ModelState class to build (JetLinkModelState for a Jetson model)."""
    if self.jetson:
      from openpilot.kovapilot.models.jetlink_model import JetLinkModelState
      return JetLinkModelState
    return stock

  def wait_for_chestnut(self, wait_for_chestnut) -> None:
    if self.jetson:
      return  # the Jetson is not a chestnut USB device; the JetLink child waits for its own link
    try:
      wait_for_chestnut()
    except TimeoutError:
      self.big_failure = "egpu_absent"
      raise

  def check_big(self, path) -> None:
    check_big_model_file(path, self.big_sha)

  def big_load_error(self) -> bool:
    """In the big loader's except: True when it was the chosen model's file check (logged here), else the stock log follows."""
    import sys
    if isinstance(sys.exc_info()[1], BigModelMismatch):
      self.big_failure = "sha_mismatch"
      cloudlog.exception("big model file is not the chosen model")
      return True
    return False

  def big_begin(self, path) -> None:
    self.provenance.begin_load(BIG, path)

  def big_end(self, model, timed_out: bool, path) -> None:
    if model is None:
      self.provenance.failed(BIG, "load_timeout" if timed_out else self.big_failure)
    else:
      self.provenance.loaded(BIG, path)

  def load_small(self, load, path):
    self.provenance.begin_load(LOCAL, path)
    model = load()
    self.provenance.loaded(LOCAL, path)
    return model

  def running(self, chestnut: bool) -> None:
    self.provenance.run(BIG if chestnut else LOCAL)
    self.provenance.start_hashes()

  def fell_back(self) -> None:
    self.provenance.failed(BIG)
    self.provenance.run(LOCAL)

  def handed_over(self) -> None:
    """KOVA kova_smallfirst_1217: the small model ran first and the big one takes over now (kovapilot/models/small_first.py)."""
    self.provenance.run(BIG)


def lane_parts(CP, params, AutoLaneChange, NavBlinker, LaneCentering):
  """(AutoLaneChange, NavBlinker, LaneCentering) of this modeld, from the classes modeld names."""
  ALC = AutoLaneChange(CP, params)
  NB = NavBlinker(CP, params)
  # KOVA kova_lcfix_1206: NavBlinker reads the one-touch hold of AutoLaneChange as it is (none with the setting off; None
  # where a test stands in for AutoLaneChange)
  NB.hold_source = getattr(ALC, "one_touch_hold", None)
  # KOVA steering.lane_centering (kovapilot/lateral/lane_centering.py); steering.lane_centering_low learns for this car and
  # the model running (kova_lclowflag_1205)
  LCN = LaneCentering(params, car=CP.carFingerprint)
  return ALC, NB, LCN


def before_desire(sm, modelv2_send, DH, ALC, NB, lane_change_prob):
  """(the driver's carState, now_ns) for DesireHelper.update, after AutoLaneChange.update."""
  # KOVA steering.auto_blinker: the lamp openpilot lights is not the driver's turn signal (nav_blinker.py)
  now_ns = time.monotonic_ns()
  driver_cs = NB.driver_blinkers(sm['carState'])
  ALC.update(sm, modelv2_send.modelV2, DH.lane_change_state, lane_change_prob, driver_cs, now_ns)
  return driver_cs, now_ns


def lane_change_meta(sm, kova_meta, DH, ALC, NB, now_ns):
  """Our lane change fields of kovaModelMeta (were modelV2.meta, kova_up10_1215 5부 B) after DesireHelper."""
  kova_meta.kovaTurnSignal = NB.update(sm, now_ns, DH.lane_change_state, DH.lane_change_direction)
  kova_meta.kovaAutoLaneChange = ALC.publish_state(DH.lane_change_state)
  kova_meta.kovaLaneChangeBlocked = ALC.lane_change_blocked(DH.lane_change_state, DH.lane_change_direction)
  kova_meta.kovaLaneChangeAvailableLeft = lane_change_available(ALC, sm['carState'], log.LaneChangeDirection.left)
  kova_meta.kovaLaneChangeAvailableRight = lane_change_available(ALC, sm['carState'], log.LaneChangeDirection.right)
  # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): no steering back until the model ends the lane change the
  # driver ended during the Tesla steering pause (AutoLaneChange.steer_hold; controlsd passes it in CarControl.kovaSteerHold)
  # KOVA kova_teslasoftovimpl_1211 4차: 붙듦을 controlsd 로(테슬라 차 쪽이 쉼처럼 조향 0) · 다른 차는 늘 거짓
  kova_meta.kovaSteerHold = bool(getattr(ALC, "steer_hold", False))


class LaneCurvature:
  """Lane centering, the curve assist, the return and the settle on top of the model curvature, after the meta fields."""

  def __init__(self):
    self.lcn_chestnut = None  # model.chestnut when LCN last took its model
    self.last_curvature = None  # modelV2.action.desiredCurvature sent the frame before (the return limits its change)

  def update(self, sm, modelv2_send, kova_meta, DH, ALC, LCN, driver_cs, v_ego, action, prev_action, chestnut, models: ModelChoice):
    """The curvature sent (modelV2.action.desiredCurvature written in place); returns prev_action (the return's when it acts)."""
    last_curvature = self.last_curvature
    # KOVA steering.lane_centering: a small curvature toward the ego lane centre on top of the model curvature (prev_action
    # keeps the model's own); 0.0 and the curvature untouched with the setting off; the return below still overwrites it
    # KOVA steering.lane_centering_low: what it learns belongs to the model running, known once its sha256 is (the chosen
    # eGPU model's at once, else the file hash KovaModelProvenance takes after the loads); a fallback is another model
    if LCN.model_key is None or chestnut != self.lcn_chestnut:
      self.lcn_chestnut = chestnut
      LCN.set_model_key(lane_centering_model_key(chestnut, models.big_sha, models.provenance.record()))
    centering = LCN.update_modeld(sm, modelv2_send.modelV2, driver_cs, DH.lane_change_state, ALC, v_ego, kova_meta)
    LCN.publish(kova_meta)
    if centering != 0.0:
      modelv2_send.modelV2.action.desiredCurvature = corrected_curvature(action.desiredCurvature, centering)
    # KOVA kova_lcfix_1203 (curve A): before crossing, in a curve, a bounded curvature toward the target lane centre where
    # the model steers less that way (AutoLaneChange.assist_curvature, 0.0 otherwise); prev_action keeps the model's own
    assist = ALC.assist_curvature(modelv2_send.modelV2, v_ego, DH.lane_change_state)
    if assist != 0.0:
      modelv2_send.modelV2.action.desiredCurvature = float(modelv2_send.modelV2.action.desiredCurvature) + assist
    return_curvature = ALC.return_curvature(modelv2_send.modelV2, v_ego, last_curvature)
    if return_curvature is None:
      # KOVA kova_lcsettle_1204 (B): after crossing, to the centre of the new lane when the model goes on toward the next
      # lane (AutoLaneChange.settle_curvature, None otherwise); sent and kept in prev_action like the return
      return_curvature = ALC.settle_curvature(modelv2_send.modelV2, v_ego, last_curvature)
    if return_curvature is not None:
      modelv2_send.modelV2.action.desiredCurvature = return_curvature
      prev_action = log.ModelDataV2.Action(desiredCurvature=return_curvature, desiredAcceleration=action.desiredAcceleration,
                                           shouldStop=action.shouldStop)
    self.last_curvature = float(modelv2_send.modelV2.action.desiredCurvature)
    return prev_action
