"""KOVA kova_smallfirst_1217: the small model first, the big (eGPU) model taken over at a standstill or with nothing engaged.

janpoo 12/17 08:08:24 (thread 1582889120886292511): D1 '응' (a switch, off by default: the small model runs at once, the big one
goes on loading behind and takes over when it is ready), D3 '자연스럽게 넘어간다면 안막아도 될듯' (nothing held back after the
hand-over), D4 '측정한 뒤 문제가 있는지 먼저 확인' (no rule going back to waiting for the big model: the lines below measure it, the
stock modeldLagging stays), D5 (the tinygrad compile cache untouched); D2 after the carrot and sunny look (kova_d2peer_1217):
janpoo 09:17:12 'B 로만 진행해' - the hand-over only at a full standstill or with nothing engaged (never while engaged and moving,
never while the driver steers), the model's steering curvature and its acceleration joined over JOIN_SECONDS from that frame.
The parent 12/17 09:0x: four carrot ways, each turned off by one constant (on by default): (a) fresh car inputs
(CHECK_FRESH_INPUTS), (b) a full standstill (STRICT_STANDSTILL), (c) the small model's late frames counted while the big one
loads (COUNT_LATE), (d) the big model run on zeros before it takes over (PRE_RUN). On the 07:31 start of 12/17 the big model took
28.0 s and Getting Ready 28.7 s; the start of 00:34 that ran the small model only had Getting Ready for 5.0 s (kova_readyslow_1217).

With the switch on (SMALL_MODEL_FIRST_KEY, under the labs switch, read once when modeld starts) and an eGPU:
1. modeld loads the small model first and runs it at once. The stock big model loader thread starts after it, and a watcher thread
   (made before modeld turns realtime, so the threads it starts keep normal scheduling) waits for it as the stock join did
   (BIG_MODEL_TIMEOUT), runs it PRE_RUNS times on zeros (PRE_RUN), records the load (KovaModelProvenance) and gives it to the frame
   loop - or keeps the small model for this start when a pre-run is slow or fails.
2. ChestnutLoading stays set while the small model runs (the screen shows the big model loading). selfdrived (the same switch)
   counts a live small model modelV2 as not loading: bigModelLoading does not block the entry, and modeldLagging and the comm checks
   come back 5 s after the small model started, as they do after a stock load (kovapilot/addon/selfdrived.py).
3. Each frame with the big model ready, handover_reason() says whether this is the moment: not while the driver steers; at once
   with neither steering nor acceleration active ('not_engaged', also while moving) or at a full standstill ('standstill');
   otherwise ('driving') the small model goes on, no limit. Then only with fresh car inputs (CHECK_FRESH_INPUTS). The waits are
   logged when they change and once a minute; the wait in seconds goes into the hand-over line.
4. From the hand-over modeld's action (the model's own, before our additions) is joined over JOIN_SECONDS: the curvature as
   + (the small model's before - the big model's at the hand-over) * (1 - n/N) (joined()); the acceleration (JOIN_ACCEL) as if the
   0.3 s smoothing took a target going from the small model's last value to the big model's in a straight line over the same
   frames, shouldStop judged on that target. At a standstill modeld holds the curvature (MIN_LAT_CONTROL_SPEED), so both models
   send the held one: nothing to join there, the start is a stock start. Our lane centering and curve assist go on top as before,
   the lane change return still overwrites. modeld's prev_action keeps the model's own values.
5. A big model error after the hand-over takes the stock way back to the small model (ChestnutActive False, bigModelFailed). A big
   model that does not load (or takes more than BIG_MODEL_TIMEOUT, or fails its pre-runs) leaves the small model running: one line,
   ChestnutLoading off, ChestnutActive untouched (no bigModelFailed: the big model never drove), no onroad cycle retry.
Off (or no eGPU): SmallFirst says so (enabled False) and nothing here runs; modeld and selfdrived are as before.
kova_smallthread_1217 (the car 12/17 19:36, switch on: modeld died 2.28 s after the small model started, 'usage of device CPU
disallowed'): the big model loader and the watcher run with tinygrad flags of their own (tinygrad_threads.own_flags, copied from
modeld's main thread when each thread is made); the frame loop keeps the shared ones as before.
kova_carrotproc_1217 (janpoo 22:14:31 'carrot의 방식대로', 22:31:57 'A', 23:26:53 '추천대로'; BIG_PROCESS): the big ModelState is built
and run in a child process modeld starts (big_model_proc.py, through big_model() in the loader thread): modeld's threads do not run
tinygrad for it any more and never open the eGPU; the pre-runs are judged on the child's own run (PRE_RUN_TIMING, kova_carrotfinal_1218),
the round trip modeld sees (the frame copy, the signal, the child's run, the answer) still logged; from the hand-over the child
takes modeld's core and priority; when modeld leaves the big model (a failure before or after the hand-over) the child is ended and no
new one starts in this start.
kova_logfix_1218 (the car 12/18 07:53, 2a5368a15: the pre-run line's own field 'error' made cloudlog.event raise TypeError, the
watcher took it for a failure - watch_failed - and the big model was ended): the lines go through log_lines.write, which never
raises (a field of a fixed name renamed, a short line when the whole one fails); the pre-run's exception name is run_error.

KOVA: 켜면(실험실 아래, 시동 때 한 번 읽음) 작은 모델 먼저 바로 → 큰 모델은 뒤에서(다 되면 가짜 입력 5번 시험) → 장푸님 09:17 'B':
완전 정차 또는 맞물림 꺼짐(달리는 중 포함)일 때만, 핸들 누름·차 입력 낡음이면 기다림, 맞물려 달리는 동안은 작은 모델 계속(상한 없음).
넘김부터 2초 동안 모델 조향 곡률·목표 가속(정차 판단 포함) 이어 붙임(우리 덧곡률은 그 위에 지금처럼, 차선 변경 복귀는 그대로 덮어씀).
넘긴 뒤 큰 모델 오류 = 지금 길. 큰 모델 실패·60초 넘음·시험 느림 = 작은 모델로 계속(bigModelFailed 0). 끄면 지금과 똑같음.
넘김 조건·잇기는 이 파일 위 상수·함수 한 자리(carrot ⓐ~ⓓ·가속 잇기 각각 상수로 끔).
kova_smallthread_1217: 큰 모델 실·지켜보는 실은 tinygrad 표시(ContextVar 값)를 실마다 따로 — 차 12/17 19:36 'usage of device CPU disallowed'.
kova_carrotproc_1217: 큰 모델은 modeld 가 띄운 자식 프로세스에서(BIG_PROCESS) — 부모는 eGPU 를 안 열고, 가짜 입력 시험은 자식 안 실행 시간으로
판정(kova_carrotfinal_1218, 부모가 본 왕복은 줄에 그대로), 넘길 때 자식이 modeld 자리(7번·FIFO 54)로, 큰 모델을 놓으면 자식 끝냄(그 시동 다시 안 띄움).
kova_logfix_1218: 기록 줄은 log_lines.write 로(어떤 경우에도 예외 안 던짐) — 차 12/18 07:53 가짜 입력 줄의 'error' 칸이 고정 칸과 겹쳐 watch_failed.
가짜 입력 예외 이름 칸 = run_error.
"""
import math
import threading
import time
from collections.abc import Callable

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import log_lines
from openpilot.kovapilot.models.tinygrad_threads import own_flags
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop

SMALL_MODEL_FIRST_KEY = "labs.small_model_first"

# ---- the hand-over rule, in one place (janpoo 12/17 09:17:12 'B') ------------------------------------------------------------
# KOVA: 넘김 조건·잇기 — 바꿀 때는 여기만
STRICT_STANDSTILL = True  # carrot (b): a standstill is carState.standstill with |vEgo| < STRICT_STANDSTILL_SPEED / False: vEgo < 0.3
STRICT_STANDSTILL_SPEED = 0.01  # m/s
STANDSTILL_SPEED = 0.3  # m/s: the standstill with STRICT_STANDSTILL off (modeld holds the curvature below it)
CHECK_FRESH_INPUTS = True  # carrot (a): FRESH_INPUTS valid and newer than FRESH_S at the hand-over / 차 입력 새것일 때만
FRESH_INPUTS = ("carState", "selfdriveState", "carControl")
FRESH_S = 0.25
COUNT_LATE = True  # carrot (c): the loading line counts the small model's late frames (no going back to waiting, D4) / 늦음 셈
LATE_WORK_S = 0.050  # one frame's model work (modelExecutionTime) over this
LATE_GAP_S = 0.100  # the time between two modelV2 over this
PRE_RUN = True  # carrot (d): the big model run PRE_RUNS times on zeros once loaded (its warmup: the memory cleared each time); the last
                # PRE_RUN_CHECKED each under PRE_RUN_MAX_S or it does not take over this start / 넘기기 전 가짜 입력 시험
PRE_RUNS = 5
PRE_RUN_CHECKED = 3
PRE_RUN_MAX_S = 0.050  # one frame (the big model ran 41.6 ms a frame on average on 12/17 07:31, kova_readyslow_1217)
# kova_carrotproc_1217: with the big model in its child process a pre-run is judged on one of three times. 'child' (the default,
# kova_carrotfinal_1218: janpoo 12/18 05:27:29 '다 하고' = the parent's ⑦ B): the child's own run, what a frame takes in the child
# (the frame copy and the signal after the hand-over come on top, 0.2-0.6 ms on the worker); 'round_trip' (K1-d, the default before):
# what this thread sees - the frame copy, the signal, the child's run, the answer and this thread's wake-up, which can wait for the
# small model's frame in modeld (the GIL; a frame after the hand-over is run by modeld's realtime thread, no such wait); 'answer': until the
# child's answer went (the round trip without this thread's wake-up). Without a child (BIG_PROCESS False) the round trip as before.
# The pre-run line keeps all three (ms = the round trip, child_ms, answer_ms); judged names the one used when it is not the round trip.
# KOVA: 가짜 입력 판정 시간 — 자식 안 실행(기본, ⑦ B) / 부모가 본 왕복(앞 기본) / 자식 답이 나간 때까지. 줄에는 셋 다.
PRE_RUN_TIMING = "child"
JOIN_SECONDS = 2.0  # the model curvature and acceleration joined over this (0: no join) / 이어 붙이는 초
JOIN_ACCEL = True  # janpoo B (the parent 09:1x): the acceleration and shouldStop joined too / 목표 가속·정차 판단도 이어 붙임
JOIN_ACCEL_DONE = 0.005  # m/s^2: the acceleration join ends once its part is under this after JOIN_SECONDS
LOADING_CLEAR_FRAMES = 20  # big model frames sent before ChestnutLoading goes off (the screen sees modelV2.big first)
DEFER_LOG_S = 1.0  # a waiting line at most this often (only when the reasons change) / 기다림 줄은 까닭 바뀔 때만
DEFER_REPEAT_S = 60.0  # and once a minute with the same reasons (a long highway) / 같은 까닭이면 1분에 한 번
SUMMARY_S = 1.0  # the small model's line while the big one loads / 불러오는 동안 1초 요약
# kova_carrotproc_1217 (janpoo 22:31:57 'A'): the big model in a child process (big_model_proc.py); False: in the loader thread as
# 18f40ca42. KOVA: 큰 모델을 따로 프로세스에서 — 끄면(False) 18f40ca42 의 실 꼴 그대로
BIG_PROCESS = True

LOADING, READY, BIG, DONE = "loading", "ready", "big", "done"


def read_small_model_first(params) -> int:
  """The saved SMALL_MODEL_FIRST_KEY (0 off, 1 on). Never raises: 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[SMALL_MODEL_FIRST_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def small_model_first_running(params) -> bool:
  """The switch as the car runs it: on only with the labs switch on too (the definition's one judgement,
  config/setting_conditions.py). modeld and selfdrived read it once when they start. Never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import setting_effective
    return setting_effective(bundled_setting(SMALL_MODEL_FIRST_KEY), kova_values(params)) == 1
  except Exception:
    return False


def standstill(v_ego: float, car_standstill: bool) -> bool:
  """carrot (b) with STRICT_STANDSTILL: the car says it stands and |vEgo| < STRICT_STANDSTILL_SPEED; else vEgo < STANDSTILL_SPEED.
  KOVA: 정차 — 완전 정차(차가 섰다고 함·0.01 m/s 밑) 또는(끄면) 0.3 m/s 밑."""
  if STRICT_STANDSTILL:
    return bool(car_standstill) and abs(v_ego) < STRICT_STANDSTILL_SPEED
  return v_ego < STANDSTILL_SPEED


def handover_reason(*, lat_active: bool, long_active: bool, v_ego: float, car_standstill: bool,
                    steering_pressed: bool) -> tuple[str | None, list[str]]:
  """janpoo 09:17 B: (why the hand-over is now, or None; what holds it back). Never while the driver steers ('steering'); at once
  with neither steering nor acceleration active ('not_engaged', also while moving) or at a standstill ('standstill',
  standstill()); else ('driving': engaged and moving, rolling included) it waits. KOVA: B — 핸들 누름 기다림, 맞물림 꺼짐·완전 정차
  넘김, 맞물려 움직이는 동안(굴러가는 것도) 기다림."""
  if steering_pressed:
    return None, ["steering"]
  if not (lat_active or long_active):
    return "not_engaged", []
  if standstill(v_ego, car_standstill):
    return "standstill", []
  return None, ["driving"]


def stale_inputs(sm, now_ns: int) -> list[str]:
  """carrot (a): the FRESH_INPUTS that are not valid or older than FRESH_S (sm: modeld's SubMaster). KOVA: 새것 아닌 차 입력."""
  limit = int(FRESH_S * 1e9)
  return [s for s in FRESH_INPUTS if not (sm.valid[s] and 0 <= now_ns - sm.logMonoTime[s] <= limit)]


def pre_run_ok(seconds: list[float], error: str | None) -> bool:
  """carrot (d): all PRE_RUNS ran and the last PRE_RUN_CHECKED each took at most PRE_RUN_MAX_S. KOVA: 가짜 입력 시험 통과."""
  return error is None and len(seconds) == PRE_RUNS and all(s <= PRE_RUN_MAX_S for s in seconds[-PRE_RUN_CHECKED:])


def join_frames() -> int:
  """The frames of the join (JOIN_SECONDS at the model rate). KOVA: 이어 붙이는 장 수(2초 = 40장)."""
  return max(0, int(round(JOIN_SECONDS / DT_MDL)))


def joined(value: float, delta: float, n: int, frames: int) -> float:
  """The curvature n frames after the hand-over: delta (the small model's before - the big model's at the hand-over) going down to 0
  in a straight line over frames, then the value as it is. KOVA: 넘김 n 장 뒤 곡률 = 그 장 값 + 차이 x (1 - n/장 수)."""
  if n >= frames or frames <= 0:
    return value
  return value + delta * (1. - n / frames)


def _cloudlog_line(phase: str, fields: dict) -> None:
  # error: logmessaged keeps it in the qlog too (errorLogMessage); modelV2 itself is not in the qlog. kova_logfix_1218: never raises
  # (log_lines.write) - a log line is never a failure of the big model
  log_lines.write(cloudlog, "kova_smallfirst", phase, fields, error=True)


def _round(value):
  return round(value, 6) if isinstance(value, float) else value


class SmallFirst:
  """modeld's side of the switch. Off (enabled False): begin() says so and pick()/join() hand back what they get."""

  def __init__(self, enabled: bool, *, params=None, models=None, clock: Callable[[], float] = time.monotonic,
               clock_ns: Callable[[], int] = time.monotonic_ns, timer: Callable[[], float] = time.perf_counter,
               log_line: Callable[[str, dict], None] | None = None, long_smooth_s: float = 0.3, timeout: float = 60.):
    self.enabled = bool(enabled)
    self.params = params
    self.models = models  # modeld's ModelChoice (kovapilot/addon/modeld.py): the KovaModelProvenance record
    self.clock = clock
    self.clock_ns = clock_ns  # logMonoTime's clock (CHECK_FRESH_INPUTS)
    self.timer = timer  # the pre-runs (PRE_RUN)
    self.log_line = log_line if log_line is not None else _cloudlog_line
    # modeld's acceleration smoothing (LONG_SMOOTH_SECONDS): the share of a step it takes in one frame
    self.alpha = 1. - math.exp(-DT_MDL / long_smooth_s) if long_smooth_s > 0 else 1.
    self.timeout = timeout
    self.frames = join_frames()
    self.state = LOADING if self.enabled else DONE
    self.t0 = clock()  # modeld's 'loading model'
    self.t_big: float | None = None  # the big loader started
    self.t_ready: float | None = None  # the frame loop saw the big model ready
    self.result: tuple | None = None  # (model or None, load seconds, failure) - written once by the watcher thread
    self.watcher: threading.Thread | None = None
    self.big = None
    self.n = 0  # big model frames sent since the hand-over
    self.delta = 0.  # the curvature join
    self.acc_gap = 0.  # the acceleration join: the step of the smoothing's target at the hand-over
    self.acc_part = 0.  # ... and its part in the acceleration sent
    self.acc_prev = 0.  # modeld's own smoothed acceleration the frame before (its smoothing's input)
    self.acc_done = True
    self.handover: dict = {}
    self.loading_cleared = False
    # the small model's frame before: its own curvature and acceleration (modeld's action, before our additions)
    self.last_base: float | None = None
    self.last_accel: float | None = None
    self._defer_t: float | None = None
    self._defer_waits: list[str] | None = None
    self._sum: dict | None = None
    self._sum_fid: int | None = None
    self._sum_last_t: float | None = None
    self.proc = None  # kova_carrotproc_1217: the big model's child process (big_model_proc.BigProcess), when there is one
    self._gpu = None  # modeld's ChestnutGpuState (gpu_state)

  @classmethod
  def from_params(cls, params, chestnut: bool, models=None, long_smooth_s: float = 0.3, timeout: float = 60.) -> "SmallFirst":
    """modeld: on with an eGPU (CHESTNUT) and the switch on (read once, here). KOVA: eGPU 있고 스위치 켬일 때만."""
    return cls(bool(chestnut) and small_model_first_running(params), params=params, models=models, long_smooth_s=long_smooth_s,
               timeout=timeout)

  def big_model(self, factory: Callable, cam_w: int, cam_h: int):
    """kova_carrotproc_1217: modeld's big ModelState (load_big, in the loader thread). On with BIG_PROCESS and a factory a fresh
    process can name (the stock ModelState): built and run in a child process, its proxy back (waits for the child's load);
    otherwise (off, or a stand-in that only lives here) factory(cam_w, cam_h, True) as before.
    KOVA: 켜면 큰 모델을 자식 프로세스에서 만들고 대리 객체를 돌려줌, 끄면 지금 그대로."""
    if self.enabled and BIG_PROCESS:
      from openpilot.kovapilot.models import big_model_proc
      spec = big_model_proc.factory_spec(factory)
      if spec is not None:
        self.proc = big_model_proc.BigProcess(spec, cam_w, cam_h)
        self.proc.start()
        return self.proc.wait_loaded(self.timeout)
    return factory(cam_w, cam_h, True)

  def gpu_state(self, chestnut_state) -> None:
    """kova_carrotproc_1217: modeld's ChestnutGpuState (made before OutputHold watches it). On with BIG_PROCESS its eGPU metrics
    come from the child process (modeld does not open the eGPU); off nothing. KOVA: 켜면 eGPU 온도·전력은 자식이 읽은 값."""
    if not (self.enabled and BIG_PROCESS) or chestnut_state is None:
      return
    from openpilot.kovapilot.models import big_model_proc
    self._gpu = chestnut_state
    big_model_proc.install_gpu_send(chestnut_state, lambda: self.big if hasattr(self.big, "kova_child") else None)

  def _stop_big(self, reason: str) -> None:
    """kova_carrotproc_1217: the child process ended (never waits; its PID only), none started again this start (D3 A)."""
    if self.proc is not None:
      self.proc.stop(reason)

  def thread_target(self, fn: Callable) -> Callable:
    """modeld's big model loader thread target (called where modeld makes the thread): on, fn with tinygrad flags of its own
    (tinygrad_threads.own_flags, kova_smallthread_1217); off, fn itself. KOVA: 켜면 큰 모델 실의 tinygrad 표시를 따로."""
    return own_flags(fn) if self.enabled else fn

  # ---- start-up --------------------------------------------------------------------------------------------------------
  def begin(self, loader: threading.Thread, get_big: Callable, path) -> bool:
    """modeld right after the stock big loader started: off False (modeld joins as before); on a watcher waits for it (no
    waiting here) and True. KOVA: 켜면 기다리지 않음(지켜보는 실이 기다림)."""
    if not self.enabled:
      return False
    self.t_big = self.clock()
    self.log_line("small_loaded", {"t_s": round(self.t_big - self.t0, 2)})
    # kova_smallthread_1217: its own tinygrad flags (its pre-runs compile and realize), copied here in modeld's main thread
    self.watcher = threading.Thread(target=own_flags(self._watch), args=(loader, get_big, path), name="kova-smallfirst-watch",
                                    daemon=True)
    self.watcher.start()
    return True

  def _watch(self, loader: threading.Thread, get_big: Callable, path) -> None:
    """The stock join, behind: the pre-runs (PRE_RUN), then the load recorded like modeld does after its join and the big file
    hashed from here (this thread was made before modeld turned realtime; a thread made after would take its core and priority)."""
    model, reason = None, None
    try:
      loader.join(self.timeout)
      timed_out = loader.is_alive()
      if timed_out:
        self._stop_big("load_timeout")  # kova_carrotproc_1217: a child still loading is ended (the loader thread then ends too)
      model = None if timed_out else get_big()
      pre = self._pre_run(model) if model is not None and PRE_RUN else None
      if self.models is not None:
        self.models.big_end(model, timed_out, path)  # loaded: also when a pre-run keeps it out (the load itself was fine)
        if model is not None:
          self.models.provenance.start_hashes()
      if model is None:
        reason = "load_timeout" if timed_out else getattr(self.models, "big_failure", "load_failed")
      elif pre is not None and not pre_run_ok(*pre):
        model, reason = None, "pre_run_failed" if pre[1] is not None else "pre_run_slow"
    except Exception:
      cloudlog.exception("kova_smallfirst: the big model watcher failed")
      model, reason = None, "watch_failed"
    load_s = self.clock() - (self.t_big if self.t_big is not None else self.t0)
    self.result = (model, round(load_s, 2), reason)

  def _pre_run(self, model) -> tuple[list[float], str | None]:
    """carrot (d): the big model's warmup (zeros in, the memory cleared after) PRE_RUNS times, each timed; one line."""
    seconds, error = [], None
    child = hasattr(model, "kova_child")  # kova_carrotproc_1217: the child's own run and its answer time too (PRE_RUN_TIMING judges)
    child_ms, answer_ms = [], []
    if child:
      from openpilot.kovapilot.models import big_model_proc
      if not big_model_proc.RT_AT_HANDOVER:
        model.kova_go_realtime()
    for _ in range(PRE_RUNS):
      t0 = self.timer()
      try:
        model.warmup()
      except Exception as e:
        error = type(e).__name__
        break
      seconds.append(self.timer() - t0)
      if child:
        child_ms.append(None if model.last_child_s is None else round(model.last_child_s * 1e3, 1))
        answer_ms.append(None if model.last_answer_s is None else round(model.last_answer_s * 1e3, 1))
    # kova_logfix_1218: the exception's name is run_error ('error' is the line's own: cloudlog.event raised on it, the car 12/18 07:53)
    fields = {"ms": [round(s * 1e3, 1) for s in seconds], "run_error": error, "ok": pre_run_ok(seconds, error),
              "max_ms": PRE_RUN_MAX_S * 1e3, "checked": PRE_RUN_CHECKED}
    if child:
      fields["child_ms"] = child_ms  # the child's own run
      fields["answer_ms"] = answer_ms  # until the child's answer went (the copy, the signal, the run, the answer: no wake-up here)
      if PRE_RUN_TIMING in ("answer", "child"):
        seconds = [9. if a is None else a / 1e3 for a in (answer_ms if PRE_RUN_TIMING == "answer" else child_ms)]
        fields.update({"judged": PRE_RUN_TIMING, "ok": pre_run_ok(seconds, error)})
    self.log_line("pre_run", fields)
    return seconds, error

  # ---- each frame, before the model runs -----------------------------------------------------------------------------------
  def pick(self, model, sm, DH, v_ego: float, chestnut_state=None):
    """The model for this frame: the big one from the hand-over on, else the one modeld has. (DH: modeld's DesireHelper, not used
    by the B rule.)"""
    if self.state == DONE:
      return model
    if self.state == BIG:
      if not getattr(model, "chestnut", False):
        self._fell_back()  # the stock fallback took the small model back
      return model
    if self.state == LOADING:
      if self.result is None:
        return model
      self._loaded()
      if self.state != READY:
        return model
    cc, cs = sm['carControl'], sm['carState']
    reason, waits = handover_reason(lat_active=bool(cc.latActive), long_active=bool(cc.longActive), v_ego=v_ego,
                                    car_standstill=bool(cs.standstill), steering_pressed=bool(cs.steeringPressed))
    if reason is not None and CHECK_FRESH_INPUTS and (stale := stale_inputs(sm, self.clock_ns())):
      reason, waits = None, [f"stale_{s}" for s in stale]
    now = self.clock()
    if reason is None:
      self._deferred(waits, now)
      return model
    self._hand_over(reason, now, v_ego, cc, chestnut_state)
    return self.big

  def _loaded(self) -> None:
    model, load_s, reason = self.result
    now = self.clock()
    if model is not None:
      self.big, self.state, self.t_ready = model, READY, now
      self.log_line("big_loaded", {"load_s": load_s, "t_s": round(now - self.t0, 2)})
    else:
      self.state = DONE
      self._put("ChestnutLoading", False)
      self.log_line("big_failed", {"reason": reason, "load_s": load_s, "t_s": round(now - self.t0, 2)})
      self._stop_big(reason or "big_failed")  # kova_carrotproc_1217: a child kept out (a slow pre-run) is ended

  def _deferred(self, waits: list[str], now: float) -> None:
    """A waiting line when the reasons change (at most once a DEFER_LOG_S) and once a DEFER_REPEAT_S with the same ones."""
    if self._defer_t is not None:
      if now - self._defer_t < DEFER_LOG_S:
        return
      if waits == self._defer_waits and now - self._defer_t < DEFER_REPEAT_S:
        return
    self._defer_t, self._defer_waits = now, list(waits)
    self.log_line("deferred", {"waits": list(waits), "waited_s": round(now - self.t_ready, 2) if self.t_ready is not None else None})

  def _hand_over(self, reason: str, now: float, v_ego: float, cc, chestnut_state) -> None:
    self.state, self.n = BIG, 0
    self.handover = {"reason": reason, "t_s": round(now - self.t0, 2),
                     "waited_s": round(now - self.t_ready, 2) if self.t_ready is not None else None,
                     "v": round(float(v_ego), 3), "lat": bool(cc.latActive), "long": bool(cc.longActive)}
    self._put("ChestnutActive", True)
    if hasattr(self.big, "kova_child"):  # kova_carrotproc_1217: the child's metrics for this send, modeld's place for the child
      from openpilot.kovapilot.models import big_model_proc
      self.big.kova_gpu = chestnut_state if chestnut_state is not None else self._gpu
      if big_model_proc.RT_AT_HANDOVER:
        self.big.kova_go_realtime()
    if chestnut_state is not None:
      chestnut_state.big = True
      chestnut_state.sends = 0  # the eGPU metrics read at its next send, as at a stock start
    if self.models is not None:
      self.models.handed_over()

  def _fell_back(self) -> None:
    self.state = DONE
    if not self.loading_cleared:
      self._put("ChestnutLoading", False)
      self.loading_cleared = True
    self.log_line("fell_back", {"frames": self.n, "t_s": round(self.clock() - self.t0, 2)})
    self._stop_big("fell_back")  # kova_carrotproc_1217: the stock fallback took the small model back - the child is ended

  # ---- each frame with a model output: modeld's action right after prev_action = action ----------------------------------------
  def join(self, action, chestnut: bool, v_ego: float, frame_id: int | None = None, exec_s: float | None = None,
           drop_ratio: float | None = None):
    """modeld's action to send (fill_model_msg, then our additions on top in LaneCurvature): from the hand-over on its curvature
    and (JOIN_ACCEL) acceleration and shouldStop joined (a new Action), else the action itself. prev_action keeps the model's own.
    frame_id, exec_s, drop_ratio (meta_main.frame_id, model_execution_time, frame_drop_ratio) feed the loading line.
    KOVA: 보낼 모델 행동 — 넘김부터 곡률·가속·정차 판단 이어 붙임, 우리 덧곡률은 그 위에."""
    if self.state == DONE:
      return action
    if not chestnut:
      if self.state == BIG:
        self._fell_back()
        return action
      self.last_base, self.last_accel = float(action.desiredCurvature), float(action.desiredAcceleration)
      if frame_id is not None:
        self._summary(frame_id, exec_s or 0., (drop_ratio or 0.) * 100.)
      return action
    if self.state != BIG:
      return action
    k_big, a_big = float(action.desiredCurvature), float(action.desiredAcceleration)
    if self.n == 0:
      self.delta = (self.last_base - k_big) if self.last_base is not None and self.frames > 0 else 0.
      prev = self.last_accel if self.last_accel is not None else a_big
      # the smoothing's target stepped at the hand-over by (its output before - its new output) / alpha (the raw gap); joined, the
      # target starts from the small model's last acceleration and goes to the big model's in a straight line
      self.acc_gap = (prev - a_big) / self.alpha if JOIN_ACCEL and self.frames > 0 else 0.
      self.acc_part, self.acc_prev, self.acc_done = 0., prev, self.acc_gap == 0.
      self._log_handover(action, v_ego)
    k_out = joined(k_big, self.delta, self.n, self.frames)
    a_out, stop_out = a_big, action.shouldStop
    if not self.acc_done:
      ramp = max(0., 1. - self.n / self.frames)
      raw = (a_big - (1. - self.alpha) * self.acc_prev) / self.alpha  # the big model's target this frame (modeld's smoothing input)
      self.acc_part = self.alpha * self.acc_gap * ramp + (1. - self.alpha) * self.acc_part
      a_out = a_big + self.acc_part
      stop_out = should_stop(v_ego, raw + self.acc_gap * ramp)  # modeld judges shouldStop on the target, so on the joined one
      self.acc_done = ramp == 0. and abs(self.acc_part) < JOIN_ACCEL_DONE
    self.acc_prev = a_big
    self.n += 1
    if self.n == LOADING_CLEAR_FRAMES and not self.loading_cleared:
      self._put("ChestnutLoading", False)
      self.loading_cleared = True
    if self.n == self.frames:
      self.log_line("joined", {"frames": self.n, "t_s": round(self.clock() - self.t0, 2), "acc_part": round(self.acc_part, 4)})
    if self.n >= max(self.frames, LOADING_CLEAR_FRAMES) and self.acc_done:
      self.state = DONE
    if k_out == k_big and a_out == a_big and stop_out == action.shouldStop:
      return action
    return log.ModelDataV2.Action(desiredCurvature=float(k_out), desiredAcceleration=float(a_out), shouldStop=bool(stop_out))

  def _log_handover(self, action, v_ego: float) -> None:
    a_big = float(action.desiredAcceleration)
    da = None if self.last_accel is None else self.last_accel - a_big
    fields = dict(self.handover)
    fields.update({"dk": self.delta, "dlat": self.delta * v_ego * v_ego, "k_prev": self.last_base,
                   "k_big": float(action.desiredCurvature), "da": da, "da_gap": None if da is None else da / self.alpha,
                   "a_prev": self.last_accel, "a_big": a_big, "stop_big": bool(action.shouldStop), "join_s": JOIN_SECONDS,
                   "join_accel": JOIN_ACCEL})
    self.log_line("handover", {k: _round(v) for k, v in fields.items()})

  def _summary(self, frame_id: int, work: float, drop_perc: float) -> None:
    """One line a second while the big model loads: the small model's frames and run time (modelV2 modelExecutionTime,
    frameDropPerc as modeld filters it); with COUNT_LATE (carrot c) also its late frames: work over LATE_WORK_S, a gap between two
    outputs over LATE_GAP_S, dropped camera frames (frameId gaps). Nothing else is done with them (D4).
    KOVA: 불러오는 동안 작은 모델 1초 요약."""
    now = self.clock()
    fid = int(frame_id)
    s = self._sum
    if s is None:
      s = self._sum = {"t": now, "frames": 0, "ms": 0., "max": 0., "work": 0, "gap": 0, "camera": 0, "gap_max": 0.}
    if self._sum_fid is not None and fid > self._sum_fid + 1:
      s["camera"] += fid - self._sum_fid - 1
    if self._sum_last_t is not None:
      gap = now - self._sum_last_t
      s["gap"] += gap > LATE_GAP_S
      s["gap_max"] = max(s["gap_max"], gap)
    self._sum_fid, self._sum_last_t = fid, now
    s["frames"] += 1
    s["ms"] += work * 1e3
    s["max"] = max(s["max"], work * 1e3)
    s["work"] += work > LATE_WORK_S
    if now - s["t"] >= SUMMARY_S:
      line = {"state": self.state, "t_s": round(now - self.t0, 2), "frames": s["frames"],
              "exec_ms_mean": round(s["ms"] / s["frames"], 1), "exec_ms_max": round(s["max"], 1), "drop_perc": round(drop_perc, 2)}
      if COUNT_LATE:
        line.update({"late_work": s["work"], "late_gap": s["gap"], "late_camera": s["camera"], "gap_ms_max": round(s["gap_max"] * 1e3, 1)})
      self.log_line("loading", line)
      self._sum = None

  def _put(self, key: str, value: bool) -> None:
    if self.params is None:
      return
    try:
      self.params.put_bool(key, value)
    except Exception:
      cloudlog.exception(f"kova_smallfirst: {key} write failed")
