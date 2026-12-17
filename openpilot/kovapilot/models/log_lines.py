"""KOVA kova_logfix_1218: our model log lines - kova_smallfirst (small_first.py) and kova_bigproc (big_model_proc.py, big_model_worker.py)
- written so that a line never raises.

The car 12/18 07:53 (2a5368a15, janpoo's comma, the switch on; the first start that got to the pre-runs): the pre-run line had a field
'error' next to the line's own error=True, so cloudlog.event raised TypeError ('SwagLogger.event() got multiple values for keyword
argument error'), the watcher took that for a failure (big_failed watch_failed) and the big model's child was ended for that start.
The child's failure lines (step, error) were dropped without a trace for the same reason. The rule, in this one place:
- FIXED: the names a line sets itself - cloudlog.event's own `event`, then `phase`, `side`, `error` (error=True: logmessaged keeps
  the line in the qlog too). The callers never use them for a field: a pre-run's exception name is `run_error`, a failure's text
  `why`; any other field of a FIXED name (or of a fixed one the line passes) is written as `<name>_field`.
- a line that still fails (a value or a handler that raises) is tried once more short - the fixed names and `log_failed` (the
  exception's type name) - then dropped: a log line never becomes a failure of the big model.
KOVA: 우리 모델 기록 줄(kova_smallfirst·kova_bigproc)은 어떤 경우에도 밖으로 예외를 안 던짐 — 고정 칸(event·phase·side·error)과 같은 이름은
칸 이름으로 안 씀(가짜 입력 예외 이름 = run_error, 실패 글 = why, 그 밖에 겹치면 <이름>_field), 그래도 실패하면 짧은 줄(log_failed) 한 번 더,
그것도 안 되면 조용히 넘어감 — 기록 실패가 큰 모델 실패가 되지 않게.
"""
FIXED = ("event", "phase", "side", "error")
RENAMED = "_field"  # a field of a FIXED name: '<name>_field'


def fields_of(fields, fixed=FIXED) -> dict:
  """The fields as a line writes them: names as text, a name in fixed (or one already taken) moved to '<name>_field'."""
  out: dict = {}
  for key, value in dict(fields or {}).items():
    key = str(key)
    while key in fixed or key in out:
      key += RENAMED
    out[key] = value
  return out


def write(logger, event: str, phase: str, fields=None, **fixed) -> bool:
  """One line: logger.event(event, phase=phase, **fixed, **the fields) (fixed: e.g. error=True, side='child'). Never raises: when
  it fails it is tried once more short (event, phase, fixed, log_failed), then dropped. True when the whole line went."""
  try:
    logger.event(event, phase=phase, **fixed, **fields_of(fields, FIXED + tuple(fixed)))
    return True
  except Exception as e:
    try:
      logger.event(event, phase=phase, **fixed, log_failed=type(e).__name__)
    except Exception:
      pass
  return False
