"""KOVA kova_carrotproc_1217: the big (eGPU) model built and run in a process of its own that modeld starts (the switch on).

janpoo 12/17 22:14:31 (글 1583110145473253529) 'carrot의 방식대로 적용해보자' and 22:31:57 (글 1583114530928464084) 'A' (the plan
1583112964335214613): only the big model in a child process; the small model first and the B hand-over as they are; back to the
small model when the child dies or is late. 23:26:53 (글 1583128358059905125) '추천대로': the frame wait 0.100 s (D2 A), no new
child after a failure in this start (D3 A), the same switch (D4 A); no free core on the comma (core 6 has plannerd and radard), so the
child takes modeld's own place from the hand-over (D1 B). carrot (ajouatom/openpilot carrot-wip d5727364) is the reference only
(ADR-0003): its eGPU model runs in a worker process modeld starts, two camera frames copied into shared memory, one signal, the answer
within a time limit. None of its code is here; this is ours.

modeld's big model loader thread (as before; made before modeld turns realtime) builds the stock ModelState through
SmallFirst.big_model(): with the switch on that starts `python -m openpilot.kovapilot.models.big_model_worker` - a new interpreter,
not a fork, so modeld's tinygrad, devices and threads are not copied - which builds the same class (named by its module and name)
and runs it. modeld then never opens the eGPU and never runs tinygrad for the big model:
- shared memory: one memfd (no name: nothing in /dev/shm, the kernel frees it with the last mapping) - the two camera frames, then
  the room for the answer (the stock ModelState.run output dict, pickled);
- the signal: one AF_UNIX SOCK_SEQPACKET socket pair, (op, seq, args) each way; an answer of another seq is dropped;
- BigModelProxy stands in for the ModelState (chestnut True): run() copies the frames, sends RUN and waits at most FRAME_WAIT_S,
  raising as ModelState.run does ('model output not finite' with kova_nonfinite set; any other error, a late answer or a child that
  ended as RuntimeError: modeld's stock fallback to the small model);
- RemoteBackup stands in for output_hold.StateBackup: the copy of the model memory lives in the child (saved there after each good
  frame); OutputHold asks it to check and roll back as before;
- the eGPU metrics of chestnutGpuState are read by the child (the stock ChestnutGpuState there) when modeld's send would read them;
- the child is ended (its Popen PID only: STOP, then terminate, then kill, STOP_WAIT_S apart) when modeld leaves the big model;
  a reaper thread (made with the child, before realtime) waits for it, so no zombie;
- the child ends itself when modeld is gone (its socket closes or its parent pid changes);
- a child that is still alive from a modeld before (PIDFILE: its pid and start time) means no new one: the small model this start.
kova_logfix_1218: its lines (and the child's) go through log_lines.write - never raising, no field of a fixed name.
KOVA: 켜면 큰 모델은 modeld 가 띄운 자식(새 파이썬)에서 만들고 돌림 — 부모는 eGPU 를 안 열고, 장마다 카메라 두 장을 이름 없는 공유 메모리에
베끼고 신호 → 0.100초 안 답, 늦거나 죽으면 지금 '큰 모델 실패' 길로 작은 모델. 기억칸 여분도 자식 안. 자식은 부모가 죽으면 스스로 끝남.
"""
import importlib
import json
import mmap
import os
import pickle
import select
import socket
import subprocess
import sys
import threading
import time
from collections.abc import Callable

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import log_lines

WORKER_MODULE = "openpilot.kovapilot.models.big_model_worker"
FRAME_WAIT_S = 0.100  # janpoo D2 A: a frame's answer at most this late, else the big model failed (the stock fallback)
FIRST_FRAME_WAIT_S = 0.5  # the first frame after the hand-over (the child has just moved to its frame core; carrot 20 s)
CALL_WAIT_S = 1.0  # a pre-run (warmup), the NaN frame's check, the desire rollback
LOAD_WAIT_S = 60.  # the build, its first warmup and the memory copy (modeld's BIG_MODEL_TIMEOUT; the watcher ends the child at it)
STOP_WAIT_S = 0.5  # STOP, then SIGTERM, then SIGKILL this far apart
# where the child runs. D1 (janpoo 23:26:53 '추천대로', the parent 23:27: no free core -> B): loading and the pre-runs as carrot's
# background recovery (SCHED_OTHER, nice +10, cores 0-3 - the silver ones on a comma 3X), from the hand-over modeld's own place
# (core 7, SCHED_FIFO 54: modeld waits for the answer, so the two take turns). RT_AT_HANDOVER False: that place already once loaded.
LOAD_CORES = (0, 1, 2, 3)
LOAD_NICE = 10
RUN_CORE = 7
RUN_PRIO = 54
RT_AT_HANDOVER = True
OUT_MAX = 4 << 20  # the answer room (bytes)
PIDFILE = "/tmp/kova_bigmodel_child.json"
SMU_EVERY = 100  # ChestnutGpuState.send reads the eGPU metrics at the sends % 100 == 1

_DEAD = "the big model process ended"


def _log(phase: str, **fields) -> None:
  # error: logmessaged keeps it in the qlog too (errorLogMessage), as small_first's lines; kova_logfix_1218: never raises (log_lines)
  log_lines.write(cloudlog, "kova_bigproc", phase, fields, side="modeld", error=True)


def factory_spec(factory) -> str | None:
  """'module:qualname' when a fresh process can import factory by that name and gets the same object (the stock ModelState);
  None (build it here, as before) for anything else, e.g. a test's stand-in object."""
  mod, name = getattr(factory, "__module__", None), getattr(factory, "__qualname__", None)
  if not isinstance(mod, str) or not isinstance(name, str) or "<" in name:
    return None
  if mod == "__main__":
    spec = getattr(sys.modules.get("__main__"), "__spec__", None)
    mod = getattr(spec, "name", None)
    if not mod:
      return None
  try:
    obj = importlib.import_module(mod)
    for part in name.split("."):
      obj = getattr(obj, part)
  except Exception:
    return None
  return f"{mod}:{name}" if obj is factory else None


def frame_size(cam_w: int, cam_h: int) -> int:
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
  return stride * (y_height + uv_height)  # ModelState.frame_copy_size


def proc_start_time(pid: int) -> int | None:
  """Field 22 of /proc/<pid>/stat (the start time in clock ticks since boot), None when there is no such process."""
  try:
    with open(f"/proc/{pid}/stat", "rb") as f:
      data = f.read()
    return int(data[data.rindex(b")") + 2:].split()[19])
  except Exception:
    return None


def previous_child_alive(path: str | None = None) -> dict | None:
  """The child a modeld before left (PIDFILE) when that very process (the same start time) is still alive, else None (and the
  stale file goes)."""
  path = path or PIDFILE
  try:
    with open(path) as f:
      rec = json.load(f)
    pid, start = int(rec["pid"]), int(rec["start"])
  except FileNotFoundError:
    return None
  except Exception:
    rec, pid, start = None, None, None
  if pid is not None and proc_start_time(pid) == start:
    return rec
  try:
    os.unlink(path)
  except OSError:
    pass
  return None


class BigProcess:
  """One child: started by start() from the thread that loads the big model, then wait_loaded() gives its proxy."""

  def __init__(self, spec: str, cam_w: int, cam_h: int, *, pidfile: str | None = None, log: Callable | None = None,
               python: str | None = None, extra_env: dict | None = None):
    self.spec, self.cam_w, self.cam_h = spec, cam_w, cam_h
    self.pidfile, self.log = pidfile or PIDFILE, log or _log  # read when made (not when this module was imported)
    self.python = python or sys.executable
    self.extra_env = dict(extra_env or {})
    self.fsz = frame_size(cam_w, cam_h)
    self.answer_at = -(-2 * self.fsz // mmap.PAGESIZE) * mmap.PAGESIZE
    self.size = self.answer_at + OUT_MAX
    self.proc: subprocess.Popen | None = None
    self.sock: socket.socket | None = None
    self.mm: mmap.mmap | None = None
    self.exited = threading.Event()
    self.stop_asked = threading.Event()
    self.stop_reason: str | None = None
    self.returncode: int | None = None
    self.seq = 0
    self.t_start: float | None = None
    self.proxy: BigModelProxy | None = None
    self.lock = threading.Lock()  # one call on the socket at a time (the loader, the watcher, the frame loop never overlap; a guard)

  # ---- start ---------------------------------------------------------------------------------------------------------------
  def start(self) -> None:
    if (old := previous_child_alive(self.pidfile)) is not None:
      self.log("previous_child_alive", pid=old.get("pid"), ppid=old.get("ppid"))
      raise RuntimeError(f"previous_child_alive: the big model process {old.get('pid')} of a modeld before is still alive")
    fd = os.memfd_create("kova_bigmodel", os.MFD_CLOEXEC)
    try:
      os.ftruncate(fd, self.size)
      self.mm = mmap.mmap(fd, self.size)
      parent_sock, child_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
      env = dict(os.environ)
      paths = []
      for p in sys.path:
        p = p or os.getcwd()
        if p not in paths and os.path.isdir(p):
          paths.append(p)
      env["PYTHONPATH"] = os.pathsep.join(paths)
      env.update(self.extra_env)
      args = [self.python, "-m", WORKER_MODULE, "--fd-mem", str(fd), "--fd-sock", str(child_sock.fileno()), "--size", str(self.size),
              "--fsz", str(self.fsz), "--answer-at", str(self.answer_at), "--cam", f"{self.cam_w}x{self.cam_h}",
              "--factory", self.spec, "--parent", str(os.getpid()), "--load-cores", ",".join(str(c) for c in LOAD_CORES),
              "--load-nice", str(LOAD_NICE)]
      self.t_start = time.monotonic()
      try:
        self.proc = subprocess.Popen(args, pass_fds=(fd, child_sock.fileno()), close_fds=True, env=env, stdin=subprocess.DEVNULL)
      finally:
        child_sock.close()
      self.sock = parent_sock
    finally:
      os.close(fd)  # the mapping stays
    pid = self.proc.pid
    try:
      with open(self.pidfile, "w") as f:
        json.dump({"pid": pid, "start": proc_start_time(pid), "ppid": os.getpid()}, f)
    except Exception:
      cloudlog.exception("kova_bigproc: pid file write failed")
    # both made here, in the loader thread (normal scheduling, before modeld turns realtime): they only wait
    threading.Thread(target=self._reap, name="kova-bigproc-reap", daemon=True).start()
    threading.Thread(target=self._stopper, name="kova-bigproc-stop", daemon=True).start()
    self.log("spawned", pid=pid, factory=self.spec, cam=f"{self.cam_w}x{self.cam_h}", shm_mb=round(self.size / 1e6, 1))

  def _reap(self) -> None:
    code = self.proc.wait()
    self.returncode = code
    try:
      with open(self.pidfile) as f:
        if int(json.load(f)["pid"]) == self.proc.pid:
          os.unlink(self.pidfile)
    except Exception:
      pass
    try:
      self.log("ended", pid=self.proc.pid, code=code, reason=self.stop_reason,
               t_s=round(time.monotonic() - self.t_start, 2) if self.t_start is not None else None)
    finally:
      self.exited.set()

  def _stopper(self) -> None:
    self.stop_asked.wait()
    if self.exited.wait(STOP_WAIT_S):
      return
    if not self.exited.is_set():
      self.proc.terminate()
    if self.exited.wait(STOP_WAIT_S):
      return
    if not self.exited.is_set():
      self.proc.kill()

  def stop(self, reason: str) -> None:
    """Never waits (the frame loop may call it): STOP to the child, the stopper thread follows up with SIGTERM/SIGKILL."""
    if self.proc is None or self.stop_asked.is_set():
      return
    self.stop_reason = reason
    try:
      self.sock.send(pickle.dumps(("STOP", 0, None)), socket.MSG_DONTWAIT)
    except Exception:
      pass
    self.stop_asked.set()

  # ---- calls -----------------------------------------------------------------------------------------------------------------
  def send(self, op: str, args=None) -> int:
    self.seq += 1
    self.sock.send(pickle.dumps((op, self.seq, args), protocol=pickle.HIGHEST_PROTOCOL))
    return self.seq

  def wait(self, op: str, seq: int, timeout: float) -> tuple:
    """The answer (op, seq, status, child_s, nbytes, extra) to (op, seq) within timeout; others are dropped."""
    end = time.monotonic() + timeout
    while True:
      left = end - time.monotonic()
      if left <= 0:
        raise TimeoutError(f"the big model process did not answer {op} {seq} in {timeout:.3f} s")
      r, _, _ = select.select([self.sock], [], [], left)
      if not r:
        continue
      data = self.sock.recv(1 << 16)
      if not data:
        raise RuntimeError(f"{_DEAD} (code {self.returncode})")
      answer = pickle.loads(data)
      if answer[0] == op and answer[1] == seq:
        return answer

  def call(self, op: str, args=None, timeout: float = CALL_WAIT_S) -> tuple:
    with self.lock:
      if self.exited.is_set() or self.stop_asked.is_set():
        raise RuntimeError(f"{_DEAD} (code {self.returncode})")
      return self.wait(op, self.send(op, args), timeout)

  def answer(self, nbytes: int):
    return pickle.loads(self.mm[self.answer_at:self.answer_at + nbytes]) if nbytes else None

  def wait_loaded(self, timeout: float = LOAD_WAIT_S) -> "BigModelProxy":
    try:
      answer = self.wait("LOADED", 0, timeout)
    except Exception:
      self.stop("load_failed")
      raise
    _, _, status, child_s, _, extra = answer
    if status != "OK":
      self.stop("load_failed")
      raise RuntimeError(f"the big model process failed to load: {extra.get('error')}")
    self.log("loaded", pid=self.proc.pid, load_s=round(child_s, 2), rss_mb=extra.get("rss_mb"))
    self.proxy = BigModelProxy(self, extra)
    return self.proxy


class BigModelProxy:
  """The ModelState of the big model as modeld uses it (chestnut True), run in the child."""

  chestnut = True

  def __init__(self, bp: BigProcess, info: dict):
    self.kova_child = bp
    self.vision_input_names = tuple(info["vision_input_names"])
    self.output_slices = info.get("output_slices")
    self.frame_copy_size = bp.fsz
    self.frames = np.ndarray((2, bp.fsz), dtype=np.uint8, buffer=bp.mm, offset=0)
    self.kova_nonfinite = None
    self.kova_backend = info.get("backend", "egpu")  # KOVA kova_jetlink_1218: 'jetlink' has no AMD SMU to read
    self.kova_gpu = None  # modeld's ChestnutGpuState (SmallFirst.gpu_state): the eGPU metrics asked of the child for its sends
    self.kova_smu = None  # the child's last read {"metrics": {...}, "valid": bool}
    self.kova_rt = False
    self.kova_frames = 0  # frames run since the hand-over (the first gets FIRST_FRAME_WAIT_S)
    self.last_child_s: float | None = None
    self.last_wait_s: float | None = None
    self.last_answer_s: float | None = None  # from the start of the call (the frame copy) to when the child sent its answer
    self.backup: RemoteBackup | None = None

  @property
  def kova_pid(self) -> int:
    return self.kova_child.proc.pid

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    bp = self.kova_child
    for i, key in enumerate(self.vision_input_names):
      np.copyto(self.frames[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size))
    gpu = self.kova_gpu
    smu = after_enqueue is not None and gpu is not None and self.kova_backend != "jetlink" and \
      bool(getattr(gpu, "big", False)) and (getattr(gpu, "sends", 0) + 1) % SMU_EVERY == 1
    args = {"tf": {k: np.asarray(transforms[k], dtype=np.float32) for k in self.vision_input_names},
            "in": {k: np.array(v) for k, v in inputs.items()}, "smu": smu}
    wait = FIRST_FRAME_WAIT_S if self.kova_frames == 0 else FRAME_WAIT_S
    self.kova_frames += 1
    t0 = time.perf_counter()
    m0 = time.monotonic()
    try:
      _, _, status, child_s, nbytes, extra = bp.call("RUN", args, wait)
    except TimeoutError as e:
      self.last_wait_s = time.perf_counter() - t0
      bp.log("late", pid=bp.proc.pid, frame=self.kova_frames, waited_ms=round(self.last_wait_s * 1e3, 1), limit_ms=wait * 1e3)
      raise RuntimeError(f"the big model process late: {e}") from None
    self.last_wait_s, self.last_child_s = time.perf_counter() - t0, child_s
    self.last_answer_s = extra["t"] - m0 if "t" in extra else None
    if extra.get("smu") is not None:
      self.kova_smu = extra["smu"]
    if extra.get("save_failed") and self.backup is not None:
      self.backup.save_failed = extra["save_failed"]
    if self.backup is not None and extra.get("saves") is not None:
      self.backup.saves = extra["saves"]
    if after_enqueue is not None and extra.get("enq"):
      after_enqueue()  # the stock run calls it between the enqueue and the output read: here once the child got there
    if status == "OK":
      return bp.answer(nbytes)
    if status == "NONFINITE":
      self.kova_nonfinite = bp.answer(nbytes)
      raise RuntimeError("model output not finite")
    raise RuntimeError(f"big model process: {extra.get('error')}")

  def warmup(self) -> None:
    """The stock warmup in the child (zeros in, the memory cleared after); the zero frames copied here too, as a frame is."""
    m0 = time.monotonic()
    self.frames[:] = 0
    _, _, status, child_s, _, extra = self.kova_child.call("WARMUP", None, LOAD_WAIT_S if self.last_child_s is None else CALL_WAIT_S)
    self.last_child_s = child_s
    self.last_answer_s = extra["t"] - m0 if "t" in extra else None
    if status != "OK":
      raise RuntimeError(f"big model process warmup: {extra.get('error')}")

  def kova_remote_backup(self) -> "RemoteBackup | None":
    """output_hold.StateBackup.build for this proxy: the copy of the memory made in the child; None when it cannot be made
    (a NaN frame then switches to the small model, as before)."""
    _, _, status, _, _, extra = self.kova_child.call("BACKUP", None, LOAD_WAIT_S)
    if status != "OK" or extra.get("none"):
      return None
    self.backup = RemoteBackup(self, extra)
    return self.backup

  def kova_go_realtime(self) -> None:
    """The frame core and priority for the child (one way, never waits: the child applies it before the next call)."""
    if self.kova_rt:
      return
    self.kova_rt = True
    try:
      self.kova_child.send("RT", {"core": RUN_CORE, "prio": RUN_PRIO})
    except Exception:
      cloudlog.exception("kova_bigproc: realtime request failed")

  def kova_stop(self, reason: str) -> None:
    self.kova_child.stop(reason)


class RemoteBackup:
  """output_hold.StateBackup as OutputHold uses it, its buffers in the child (saved there after each good frame)."""

  def __init__(self, proxy: BigModelProxy, info: dict):
    self.proxy = proxy
    self.names = tuple(info.get("names", ()))
    self.float_names = tuple(info.get("float_names", ()))
    self.nbytes = info.get("nbytes")
    self.saves = 0
    self.save_failed: str | None = None

  def save(self) -> None:
    # done by the child right after each good frame; a failure there comes back with the next answer
    if self.save_failed:
      raise RuntimeError(f"memory backup failed in the big model process: {self.save_failed}")

  def check(self, rollback: bool, t_ms: dict) -> tuple:
    _, _, status, _, _, extra = self.proxy.kova_child.call("CHECK", {"rollback": bool(rollback)}, CALL_WAIT_S)
    t_ms.update(extra.get("t_ms") or {})
    if status != "OK":
      return None, None, None, f"c_count_failed_{extra.get('error_type', 'RemoteError')}"
    return tuple(extra["res"])

  def restore_desire(self) -> None:
    _, _, status, _, _, extra = self.proxy.kova_child.call("RESTORE_DESIRE", None, CALL_WAIT_S)
    if status != "OK":
      raise RuntimeError(f"desire rollback failed in the big model process: {extra.get('error')}")


def install_gpu_send(chestnut_state, get_proxy: Callable) -> None:
  """chestnutGpuState with the big model in the child: where the stock send would read the eGPU metrics (it cannot here: modeld
  does not open the eGPU) it takes the ones the child read for this frame, then the stock send fills and sends the message."""
  stock_send = chestnut_state.send

  def send() -> None:
    proxy = get_proxy()
    if proxy is not None and chestnut_state.big and (chestnut_state.sends + 1) % SMU_EVERY == 1:
      smu, proxy.kova_smu = proxy.kova_smu, None
      if smu is not None and smu.get("valid") and smu.get("metrics"):
        chestnut_state.metrics = dict(smu["metrics"])
        chestnut_state.valid = True
      elif smu is not None and not smu.get("valid"):
        if chestnut_state.valid:
          cloudlog.error("chestnut state read failed (the big model process)")
        chestnut_state.valid = False
        chestnut_state.metrics.clear()
    stock_send()
  chestnut_state.send = send
