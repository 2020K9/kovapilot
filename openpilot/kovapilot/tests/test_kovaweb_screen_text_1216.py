"""kovaweb screen text (kova_kovaweb_1216_fix2 [전달 화면 글], fix1 남은 것): every word the comma sends for the page to show has
its Korean line in kovaweb.js - the detail of a failed Git candidate check (git_stage.check_candidate), the boot apply of reserved
values that did not finish (settings document reservedApply = KovaParamsStore.apply_problem). The words are read from the code
itself (ast), so a new word without its line fails here - the form of test_git_stage_guard_1216
test_every_stage_reason_reads_in_korean_on_kovaweb.
KOVA: 화면 글 — 낱말마다 한국말(코드에서 낱말을 뽑아 대조), '막았다' 말 0(D9 답 전).
KOVA kovaweb_1216 Git 통합(부모 12/16): 비서실장님 Git 고침(d6ca64075·e9b257a45·2b5900996)으로 바뀐 낱말을 따름 — 검사 낱말에
trackedMode·trackedType·symlinkContent 더함(조건식 낱말도 뽑음), 큰 파일 낱말(lfsFailed)·보호 코드 빈틈(guard_gap)·못 받은 취소
(cancelDeferred) 글 더함, 부팅이 미룬 기록(bootDeferred)은 이제 안 쓰므로 그 글이 없어야 함(옛 시험
 test_a_boot_that_waited_reads_in_korean_on_kovaweb → test_a_boot_that_waited_leaves_no_word_for_the_page).
"""
import ast
import inspect
import re
import textwrap
from pathlib import Path

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import git_stage

STATIC = Path(git_stage.__file__).parent / "kovaweb" / "static"
HANGUL = re.compile(r"[가-힣]")


def _lines(name: str) -> dict[str, str]:
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  block = re.search(rf"const {name} = \{{(.*?)\}};", js, re.S)
  assert block is not None, name
  return dict(re.findall(r'(\w+): "([^"]*)"', block.group(1)))


def _tree(obj) -> ast.AST:
  return ast.parse(textwrap.dedent(inspect.getsource(obj)))


def _constants(node) -> set[str]:
  """A word given as a constant or as `a if ... else b` (both constant)."""
  if isinstance(node, ast.Constant) and isinstance(node.value, str):
    return {node.value}
  if isinstance(node, ast.IfExp):
    return _constants(node.body) | _constants(node.orelse)
  return set()


def _failed_details(reason: str) -> set[str]:
  """Every detail of StageFailed('<reason>', '<word>', ...) in git_stage."""
  return {w for node in ast.walk(_tree(git_stage)) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
          node.func.id == "StageFailed" and len(node.args) >= 2 and isinstance(node.args[0], ast.Constant) and
          node.args[0].value == reason for w in _constants(node.args[1])}


def _check_details() -> set[str]:
  """Every detail a failed candidate check carries: StageFailed('integrityFailed', '<word>', ...) and the status kinds."""
  words = _failed_details("integrityFailed")
  for node in ast.walk(_tree(git_stage)):
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "get" and
        isinstance(node.func.value, ast.Dict) and all(isinstance(k, ast.Constant) and isinstance(k.value, bytes) for k in node.func.value.keys)):
      # the porcelain status kinds: {b"??": ..., b"!!": ...}.get(kind, <tracked content>)
      words |= {v.value for v in node.func.value.values} | {node.args[1].value}
  return words


def test_every_check_detail_reads_in_korean_on_kovaweb():
  words = _check_details()
  # the list of check_candidate's docstring and boot's running commit (fix1 고침 2) — Git 통합: trackedMode·trackedType·symlinkContent 더함
  assert words == {"head", "tree", "trackedContent", "trackedMode", "trackedType", "symlinkContent", "untrackedFile", "ignoredFile",
                   "lfsContent", "submoduleMissing", "submoduleHead", "gitError", "timeout", "runningHead"}
  lines = _lines("STAGE_DETAIL")
  assert words <= set(lines), words - set(lines)
  assert all(HANGUL.search(lines[w]) for w in words), {w: lines[w] for w in words if not HANGUL.search(lines[w])}


def test_every_large_file_detail_reads_in_korean_on_kovaweb():
  words = _failed_details("lfsFailed")
  assert words == {"trustedClientMissing", "trustedClientFailed", "payloadMissing"}
  lines = _lines("STAGE_DETAIL")
  assert words <= set(lines), words - set(lines)
  assert all(HANGUL.search(lines[w]) for w in words)


def test_every_guard_gap_reads_in_korean_on_kovaweb():
  """guard_gap answers '<script>:<word>'; the page shows the script name and the Korean line of the word."""
  gaps = set()
  for node in ast.walk(_tree(git_stage.guard_gap)):
    if isinstance(node, ast.Return) and isinstance(node.value, ast.JoinedStr):
      last = node.value.values[-1]
      assert isinstance(last, ast.Constant) and last.value.startswith(":"), ast.unparse(node)
      gaps.add(last.value[1:])
  assert gaps == {"missing", "notExecutable", "dir", "guardBlock", "order", "manager", "chain"}
  lines = _lines("GUARD_GAP")
  assert gaps <= set(lines) and all(HANGUL.search(lines[w]) for w in gaps)
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  assert 'stage.reason === "guardUnsupported"' in js and "GUARD_GAP[gap[2]]" in js


def test_a_boot_that_waited_leaves_no_word_for_the_page():
  """A boot that finds the stage busy leaves the candidate for the next boot without writing state (Git 통합) - so there is
  no bootDeferred word, and the page keeps no line for it."""
  waited = {node.values[node.keys.index(key)].value for node in ast.walk(_tree(git_stage.boot)) if isinstance(node, ast.Dict)
            for key in node.keys if isinstance(key, ast.Constant) and key.value == "bootDeferred"}
  assert waited == set()
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  assert "bootDeferred" not in js.replace("(bootDeferred)", "") and "STAGE_DEFERRED" not in js


def test_a_cancel_answer_says_whether_it_was_taken():
  """git_stage.cancel answers cancelRequested (taken while preparing) or cancelDeferred (not taken); the page says which."""
  deferred = set()
  for node in ast.walk(_tree(git_stage.cancel)):
    if isinstance(node, ast.Dict):
      for key, value in zip(node.keys, node.values, strict=True):
        if isinstance(key, ast.Constant) and key.value == "cancelDeferred":
          deferred |= _constants(value)
  assert deferred == {"busy"}
  lines = _lines("CANCEL_DEFERRED")
  assert deferred <= set(lines) and all(HANGUL.search(lines[w]) for w in deferred)
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  body = js[js.index("async function gitCancel"):]
  body = body[:body.index("\n}\n")]
  assert "answer.cancelDeferred" in body and "answer.cancelRequested" in body and "다음 부팅에 들어가지 않습니다" in body


def test_an_unfinished_reserved_apply_reads_in_korean_on_kovaweb():
  states = set()
  for node in ast.walk(_tree(KovaParamsStore.apply_problem)):
    if isinstance(node, ast.Dict):
      for key, value in zip(node.keys, node.values, strict=True):
        if isinstance(key, ast.Constant) and key.value == "state":
          states |= {v.value for v in ((value.body, value.orelse) if isinstance(value, ast.IfExp) else (value,))}
  assert states == {"unfinished", "mixed"}
  lines = _lines("RESERVED_APPLY")
  assert states <= set(lines) and all(HANGUL.search(lines[s]) for s in states)
  # D9 (a boot left mixed) is not decided: the page says what is so and what to do, never that something was stopped
  assert not any("막" in lines[s] for s in states)
  js = (STATIC / "kovaweb.js").read_text(encoding="utf-8")
  assert "doc.reservedApply" in js and "problem.keys" in js  # mixed names the settings that hold the new value
  assert 'id="kw-settings-apply"' in (STATIC / "index.html").read_text(encoding="utf-8")
