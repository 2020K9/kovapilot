"""KOVA kova_carrotproc_1217: the big (eGPU) model's own process - started by modeld (kovapilot/models/big_model_proc.py), never alone.

`python -m openpilot.kovapilot.models.big_model_worker --fd-mem M --fd-sock S ...`: a new interpreter that
1. checks its parent is the modeld that started it, takes the loading scheduling (cores --load-cores, nice --load-nice, SCHED_OTHER;
   every thread and process it makes from here gets the same) and a guard thread that ends it the moment modeld is gone;
2. builds the big model with the stock class modeld names (--factory, e.g. openpilot.selfdrive.modeld.modeld:ModelState) - its
   tinygrad, its eGPU, its flags are this process's only - and says LOADED (or why not);
3. then does what modeld asks, one call at a time, in order: WARMUP (the stock warmup), BACKUP (output_hold.StateBackup of its memory),
   RUN (the two frames from the shared memory through the stock ModelState.run; the answer pickled into the answer room; the memory
   saved after a good frame), CHECK / RESTORE_DESIRE (the NaN frame, StateBackup.check / restore_desire), RT (the frame core and
   priority, its main thread only), STOP.
Its lines: cloudlog 'kova_bigproc' (side 'child'): start, loaded, backup, rt, late (a frame over LATE_S: the first, then once a
minute with the counts), stop, failed (step, why) / died with the reason - kova_logfix_1218: through log_lines.write (never raising;
the failure's text is why: 'error' is the line's own, so cloudlog.event raised on it and the line was lost).
KOVA: 큰 모델 자식 프로세스 몸 — modeld 가 띄움. 불러오기·데우기·장마다 실행·NaN 기억칸·SMU 읽기, 부모가 사라지면 곧바로 끝.
"""
import argparse
import gc
import importlib
import mmap
import os
import pickle
import select
import socket
import sys
import threading
import time
import traceback

import numpy as np

LATE_S = 0.050  # a frame's run in here over this counts late (one frame at 20 Hz)
LATE_LOG_S = 60.  # the late line at most this often after the first


def _log(phase: str, **fields) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    from openpilot.kovapilot.models import log_lines
    log_lines.write(cloudlog, "kova_bigproc", phase, fields, side="child", error=True)
  except Exception:
    pass


def _rss_mb() -> float | None:
  try:
    with open("/proc/self/status") as f:
      for line in f:
        if line.startswith("VmRSS:"):
          return round(int(line.split()[1]) / 1024, 1)
  except Exception:
    pass
  return None


def _resolve(spec: str):
  mod, name = spec.split(":", 1)
  obj = importlib.import_module(mod)
  for part in name.split("."):
    obj = getattr(obj, part)
  return obj


def _guard(sock: socket.socket, parent: int) -> None:
  """Ends this process when modeld is gone: its end of the socket closed (POLLHUP/POLLRDHUP, nothing read here) or a new parent."""
  p = select.poll()
  p.register(sock.fileno(), select.POLLRDHUP | select.POLLHUP | select.POLLERR)
  while True:
    events = p.poll(1000)
    if events or os.getppid() != parent:
      _log("died", reason="parent_gone", ppid=os.getppid())
      os._exit(0)


class _NullPM:
  def send(self, *a, **k):
    pass


class Worker:
  def __init__(self, args):
    self.args = args
    self.sock = socket.socket(fileno=args.fd_sock)
    self.mm = mmap.mmap(args.fd_mem, args.size)
    os.close(args.fd_mem)
    self.frames = np.ndarray((2, args.fsz), dtype=np.uint8, buffer=self.mm, offset=0)
    self.model = None
    self.backup = None
    self.saves = 0
    self.save_failed: str | None = None
    self.gpu = None
    self.frames_run = self.late = 0
    self.exec_max = 0.
    self.late_t: float | None = None

  def reply(self, op, seq, status, child_s=0., nbytes=0, extra=None) -> None:
    extra = dict(extra or {})
    extra["t"] = time.monotonic()  # when the answer went (CLOCK_MONOTONIC: the same clock in modeld)
    self.sock.send(pickle.dumps((op, seq, status, float(child_s), int(nbytes), extra), protocol=pickle.HIGHEST_PROTOCOL))

  def put_answer(self, obj) -> int:
    data = pickle.dumps(obj, protocol=pickle.HIGHEST_PROTOCOL)
    room = len(self.mm) - self.args.answer_at
    if len(data) > room:
      raise RuntimeError(f"the answer ({len(data)} B) is bigger than its room ({room} B)")
    self.mm[self.args.answer_at:self.args.answer_at + len(data)] = data
    return len(data)

  # ---- 2. build -------------------------------------------------------------------------------------------------------------
  def build(self) -> bool:
    t0 = time.monotonic()
    try:
      factory = _resolve(self.args.factory)
      try:
        from tinygrad.runtime.ops_amd import AMDDevice
        AMDDevice.wait_timeout_ms = 3000  # as modeld main() with an eGPU
      except Exception:
        pass
      cam_w, cam_h = (int(x) for x in self.args.cam.split("x"))
      self.model = factory(cam_w, cam_h, True)
      if getattr(self.model, "frame_copy_size", self.args.fsz) != self.args.fsz:
        raise RuntimeError(f"frame size {self.model.frame_copy_size} != {self.args.fsz}")
    except Exception as e:
      text = f"{type(e).__name__}: {e}"
      _log("failed", step="build", why=text, tb=traceback.format_exc(limit=8))
      self.reply("LOADED", 0, "ERROR", time.monotonic() - t0, 0, {"error": text})
      return False
    info = {"vision_input_names": list(getattr(self.model, "vision_input_names", ("img", "big_img"))),
            "output_slices": getattr(self.model, "output_slices", None), "rss_mb": _rss_mb(),
            "backend": getattr(self.model, "kova_backend", "egpu")}  # KOVA kova_jetlink_1218
    load_s = time.monotonic() - t0
    _log("loaded", load_s=round(load_s, 2), rss_mb=info["rss_mb"])
    self.reply("LOADED", 0, "OK", load_s, 0, info)
    return True

  # ---- 3. calls -------------------------------------------------------------------------------------------------------------
  def smu_read(self) -> dict:
    if self.gpu is None:
      from openpilot.selfdrive.modeld.modeld import ChestnutGpuState
      self.gpu = ChestnutGpuState(_NullPM(), True)
    self.gpu.sends = 0  # its next send reads (sends % 100 == 1)
    self.gpu.send()
    return {"metrics": dict(self.gpu.metrics), "valid": bool(self.gpu.valid)}

  def on_run(self, seq, a) -> None:
    m = self.model
    bufs = {name: self.frames[i] for i, name in enumerate(m.vision_input_names)}
    state = {"enq": False, "smu": None}

    def after_enqueue():
      state["enq"] = True
      if a.get("smu"):
        try:
          state["smu"] = self.smu_read()
        except Exception as e:
          state["smu"] = {"metrics": {}, "valid": False, "error": type(e).__name__}
    status, payload, error = "OK", None, None
    t0 = time.perf_counter()
    try:
      payload = m.run(bufs, a["tf"], a["in"], after_enqueue)
    except RuntimeError as e:
      bad = getattr(m, "kova_nonfinite", None)
      if bad is not None and str(e) == "model output not finite":
        status, payload = "NONFINITE", bad
        m.kova_nonfinite = None
      else:
        status, error = "ERROR", f"{type(e).__name__}: {e}"
    except Exception as e:
      status, error = "ERROR", f"{type(e).__name__}: {e}"
    dt = time.perf_counter() - t0
    nbytes = 0
    if status != "ERROR":
      try:
        nbytes = self.put_answer(payload)
      except Exception as e:
        status, error = "ERROR", f"{type(e).__name__}: {e}"
    extra = {"enq": state["enq"], "smu": state["smu"], "saves": self.saves, "save_failed": self.save_failed}
    if error is not None:
      extra["error"] = error
      _log("failed", step="run", seq=seq, why=error)
    self.reply("RUN", seq, status, dt, nbytes, extra)
    self._count(dt)
    if status == "OK" and self.backup is not None and self.save_failed is None:
      try:
        self.backup.save()  # as OutputHold does after each good frame, here after the answer went
        self.saves += 1
      except Exception as e:
        self.save_failed = type(e).__name__
        _log("failed", step="save", why=f"{type(e).__name__}: {e}")

  def _count(self, dt: float) -> None:
    self.frames_run += 1
    self.exec_max = max(self.exec_max, dt)
    if dt > LATE_S:
      self.late += 1
      now = time.monotonic()
      if self.late_t is None or now - self.late_t >= LATE_LOG_S:
        self.late_t = now
        _log("late", frames=self.frames_run, late=self.late, ms=round(dt * 1e3, 1), max_ms=round(self.exec_max * 1e3, 1))

  def on_call(self, op, seq, a) -> None:
    t0 = time.perf_counter()
    try:
      if op == "WARMUP":
        self.model.warmup()
        extra = {}
      elif op == "BACKUP":
        from openpilot.kovapilot.models.output_hold import StateBackup
        self.backup = StateBackup.build(self.model)
        self.model.kova_hold_backup = self.backup
        if self.backup is None:
          extra = {"none": True}
        else:
          extra = {"names": list(self.backup.names), "float_names": list(self.backup.float_names), "nbytes": self.backup.nbytes}
        _log("backup", made=self.backup is not None)
      elif op == "CHECK":
        t_ms: dict = {}
        res = self.backup.check(bool(a["rollback"]), t_ms)
        extra = {"res": list(res), "t_ms": t_ms}
      elif op == "RESTORE_DESIRE":
        self.backup.restore_desire()
        extra = {}
      else:
        raise RuntimeError(f"unknown call {op}")
    except Exception as e:
      _log("failed", step=op.lower(), why=f"{type(e).__name__}: {e}")
      self.reply(op, seq, "ERROR", time.perf_counter() - t0, 0, {"error": f"{type(e).__name__}: {e}", "error_type": type(e).__name__})
      return
    self.reply(op, seq, "OK", time.perf_counter() - t0, 0, extra)

  def on_rt(self, a) -> None:
    got = {}
    try:
      os.sched_setaffinity(0, {int(a["core"])})
      got["core"] = sorted(os.sched_getaffinity(0))
    except Exception as e:
      got["core_error"] = type(e).__name__
    try:
      os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(int(a["prio"])))
      got["policy"], got["prio"] = os.sched_getscheduler(0), os.sched_getparam(0).sched_priority
    except Exception as e:
      got["prio_error"] = type(e).__name__
    _log("rt", asked=a, **got)

  def loop(self) -> None:
    while True:
      data = self.sock.recv(1 << 16)
      if not data:
        _log("died", reason="socket_closed")
        return
      op, seq, a = pickle.loads(data)
      if op == "RUN":
        self.on_run(seq, a)
      elif op == "RT":
        self.on_rt(a)
      elif op == "STOP":
        _log("stop", frames=self.frames_run, late=self.late, max_ms=round(self.exec_max * 1e3, 1))
        return
      else:
        self.on_call(op, seq, a)


def main(argv=None) -> int:
  ap = argparse.ArgumentParser()
  for name in ("--fd-mem", "--fd-sock", "--size", "--fsz", "--answer-at", "--parent"):
    ap.add_argument(name, type=int, required=True)
  ap.add_argument("--cam", required=True)
  ap.add_argument("--factory", required=True)
  ap.add_argument("--load-cores", default="")
  ap.add_argument("--load-nice", type=int, default=0)
  args = ap.parse_args(argv)
  # 1. the parent, then the loading scheduling (before any thread of this process: they all take it)
  if os.getppid() != args.parent:
    return 3
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.bind(daemon="kova_bigmodel")  # its lines apart from modeld's in the logs
  except Exception:
    pass
  got = {}
  if args.load_cores:
    try:
      os.sched_setaffinity(0, {int(c) for c in args.load_cores.split(",")})
    except Exception as e:
      got["cores_error"] = type(e).__name__
  if args.load_nice:
    try:
      os.nice(args.load_nice)
    except Exception as e:
      got["nice_error"] = type(e).__name__
  gc.disable()  # as modeld
  w = Worker(args)
  threading.Thread(target=_guard, args=(w.sock, args.parent), name="kova-bigproc-guard", daemon=True).start()
  _log("start", pid=os.getpid(), ppid=args.parent, cores=sorted(os.sched_getaffinity(0)), nice=os.nice(0), factory=args.factory,
       python=sys.version.split()[0], **got)
  if not w.build():
    return 1
  try:
    w.loop()
  except KeyboardInterrupt:
    pass
  except Exception as e:
    _log("died", reason=f"{type(e).__name__}: {e}", tb=traceback.format_exc(limit=8))
    return 2
  finally:
    # KOVA kova_jetlink_1218: close the model (a JetLink link unbinds its USB gadget) when the child stops
    close = getattr(w.model, "close", None)
    if callable(close):
      try:
        close()
      except Exception:
        pass
  return 0


if __name__ == "__main__":
  sys.exit(main())
