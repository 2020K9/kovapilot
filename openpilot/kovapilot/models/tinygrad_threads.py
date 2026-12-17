"""KOVA kova_smallthread_1217: tinygrad's flags of their own for the two threads the small model first switch starts.

janpoo 12/17 19:51:18 (thread 1582889120886292511) 'A로 하고 수정 끝나면 push해줘' = the parent's A of 19:48: each thread its own flags,
changed only with the switch on, the car's death made again first on the worker with the real tinygrad.
The car (12/17 19:36, c7f73a37e, the switch on): the small model ran 0.69 s after modeld started and 2.28 s later modeld died in the
frame loop's small model (ModelState.run -> run_warp -> CapturedJit -> link_linear -> Device['CPU']) with
'AssertionError: usage of device CPU disallowed'; the three starts with the switch off before it were fine.
Why (made again on the worker, kova_smallthread_1217 REPRO.md): tinygrad (9ae5c0bd) keeps one value per flag for the whole process
(helpers.ContextVar: ALLOW_DEVICE_USAGE, DEV, BEAM, NO_MEMORY_PLANNER, ...), and Context sets it on the way in and puts back on the
way out what it saw on the way in. With the switch on three threads use tinygrad at once: modeld's frame loop (the small model every
frame), the stock big model loader (load_oob's Context(DEV=...), Tensor.compile's and the codegen's Context(ALLOW_DEVICE_USAGE=0)) and
the watcher (its pre-runs). A flag lowered in one thread is seen by the others (the frame loop's Device[...] asserts), and two threads
going in and out of the same flag out of turn leave it lowered for good.

own_flags(fn) - called only with the switch on (SmallFirst): a copy of every flag's value as it is now, taken in the calling thread
(modeld's main thread, outside any Context), and fn run with that copy as the running thread's own. Context and direct sets inside that
thread change its copy only; every other thread (the frame loop) keeps the shared values as before, and the thread's copy goes when fn
returns. The first call turns the value of tinygrad's ContextVar (and _DEV's _value, where DEV keeps its targets) into a property that
reads and writes the running thread's copy when it has one and the shared value otherwise (as before); a flag made inside such a
thread (or made anywhere after the copy was taken) is shared with its value as made, a later set inside such a thread stays in it.
Off (never called): tinygrad is not touched. Never raises: if tinygrad cannot be
set up so, fn as it is (the old way) and one log line.
KOVA: 스위치 켰을 때만 — 큰 모델 실·지켜보는 실이 tinygrad 표시(ContextVar 값)를 실마다 따로 가짐(실을 만들 때 주 실 값을 베껴
그 실 안에서만 바뀜). 주 실(장마다 작은 모델)은 지금과 같은 값. 끄면 손 0.
"""
import threading
from collections.abc import Callable

from openpilot.common.swaglog import cloudlog

_MISSING = object()


class _Own(threading.local):
  flags: dict | None = None  # this thread's copy: (id(var), stored attribute) -> value, None = the shared values


_own = _Own()
_lock = threading.Lock()
_installed: list[tuple[type, str, object]] = []  # (class, attribute, what the class had there) - put back by uninstall()
_stored: dict[type, str] = {}  # a flag class -> the attribute its value is stored in
UNISOLATED: list[str] = []  # flags whose class keeps its value elsewhere (left shared; none in tinygrad 9ae5c0bd)


class _ThreadValue:
  """The stored value of a flag: the running thread's copy when it has one, else the flag's own (shared) one."""

  def __init__(self, attr: str, default=_MISSING):
    self.attr, self.default = attr, default

  def __get__(self, obj, objtype=None):
    if obj is None:
      if self.default is _MISSING:
        raise AttributeError(self.attr)
      return self.default
    flags = _own.flags
    if flags is not None:
      value = flags.get((id(obj), self.attr), _MISSING)
      if value is not _MISSING:
        return value
    try:
      return obj.__dict__[self.attr]
    except KeyError:
      if self.default is _MISSING:
        raise AttributeError(self.attr) from None
      return self.default

  def __set__(self, obj, value):
    flags = _own.flags
    if flags is not None:
      key = (id(obj), self.attr)
      # this thread's copy; a flag made after the copy was taken: its first value (its making) shared, any later set here only
      if key in flags or self.attr in obj.__dict__:
        flags[key] = value
        return
    obj.__dict__[self.attr] = value


def _stored_attr(cls: type, base: type) -> str | None:
  """Where a flag of class cls keeps its value: ContextVar's 'value' (an instance attribute), or for a class that has its own value
  property over a class attribute _value (tinygrad's _DEV: DEV, HCQ_RUNTIME_DEV) that '_value'; None for any other kind."""
  for klass in cls.__mro__:
    if klass is base:
      return "value"
    if "value" in klass.__dict__:
      return "_value" if isinstance(klass.__dict__["value"], property) and "_value" in klass.__dict__ else None
  return None


def _install() -> bool:
  """Once: the stored values made per thread (see the module text). False (nothing changed) if tinygrad's flags are not of the
  known kind."""
  from tinygrad.helpers import ContextVar
  with _lock:
    if _installed:
      return True
    if isinstance(ContextVar.__dict__.get("value", _MISSING), _ThreadValue):
      return True
    if "value" in ContextVar.__dict__:  # not the tinygrad this was made for
      return False
    classes = {type(v) for v in ContextVar._cache.values()}
    plan = []
    for cls in sorted(classes, key=lambda c: len(c.__mro__)):
      attr = _stored_attr(cls, ContextVar)
      if attr == "_value":
        plan.append((cls, "_value", cls.__dict__["_value"]))
      _stored[cls] = attr
    UNISOLATED[:] = sorted(k for k, v in ContextVar._cache.items() if _stored.get(type(v)) is None)
    ContextVar.value = _ThreadValue("value")
    _installed.append((ContextVar, "value", _MISSING))
    for cls, attr, had in plan:
      setattr(cls, attr, _ThreadValue(attr, had))
      _installed.append((cls, attr, had))
    if UNISOLATED:
      cloudlog.error(f"kova_smallthread: tinygrad flags left shared: {UNISOLATED}")
    return True


def _snapshot() -> dict:
  """Every flag's value as the calling thread sees it now (lists copied: DEV's targets)."""
  from tinygrad.helpers import ContextVar
  snap = {}
  for var in list(ContextVar._cache.values()):
    cls = type(var)
    attr = _stored.get(cls, _stored_attr(cls, ContextVar))
    if attr is None:
      continue
    value = getattr(var, attr)
    snap[(id(var), attr)] = list(value) if isinstance(value, list) else value
  return snap


def own_flags(fn: Callable) -> Callable:
  """fn to run in a thread of its own with its own copy of tinygrad's flags as they are now in the calling thread (call it where the
  thread is made, outside any Context). Never raises: fn itself (the shared flags, as before) when that cannot be set up.
  KOVA: 이 실만의 tinygrad 표시 사본으로 fn 을 돌림(사본은 부르는 실의 지금 값)."""
  try:
    if not _install():
      cloudlog.error("kova_smallthread: tinygrad's ContextVar is not the kind known here, the thread shares the flags")
      return fn
    snap = _snapshot()
  except Exception:
    cloudlog.exception("kova_smallthread: no flags of its own for the thread, it shares them")
    return fn

  def run(*args, **kwargs):
    _own.flags = dict(snap)
    try:
      return fn(*args, **kwargs)
    finally:
      _own.flags = None
  run.__name__ = getattr(fn, "__name__", "run")
  run.__qualname__ = getattr(fn, "__qualname__", "run")
  run.kova_own_flags = True
  return run


def installed() -> bool:
  """True once own_flags turned the flags' values into per thread ones (never with the switch off)."""
  return bool(_installed)


def uninstall() -> None:
  """Tests: tinygrad's flag classes as they were (the shared values stay where they are)."""
  with _lock:
    while _installed:
      cls, attr, had = _installed.pop()
      if had is _MISSING:
        delattr(cls, attr)
      else:
        setattr(cls, attr, had)
    _stored.clear()
    UNISOLATED.clear()
