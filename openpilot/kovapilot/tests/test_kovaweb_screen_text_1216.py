"""kovaweb screen text (kova_kovaweb_1216_fix2 [전달 화면 글], fix1 남은 것): every word the comma sends for the page to show has
its Korean line in kovaweb.js - the detail of a failed Git candidate check (git_stage.check_candidate), the boot that left a
candidate for the next one (bootDeferred) and the boot apply of reserved values that did not finish (settings document
reservedApply = KovaParamsStore.apply_problem). The words are read from the code itself (ast), so a new word without its line
fails here - the form of test_git_stage_guard_1216 test_every_stage_reason_reads_in_korean_on_kovaweb.
KOVA: 화면 글 — 낱말마다 한국말(코드에서 낱말을 뽑아 대조), '막았다' 말 0(D9 답 전).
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


def _check_details() -> set[str]:
  """Every detail a failed candidate check carries: StageFailed('integrityFailed', '<word>', ...) and the status kinds."""
  words = set()
  for node in ast.walk(_tree(git_stage)):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "StageFailed" and len(node.args) >= 2:
      reason, detail = node.args[0], node.args[1]
      if isinstance(reason, ast.Constant) and reason.value == "integrityFailed" and isinstance(detail, ast.Constant):
        words.add(detail.value)
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "get" and
        isinstance(node.func.value, ast.Dict) and all(isinstance(k, ast.Constant) and isinstance(k.value, bytes) for k in node.func.value.keys)):
      # the porcelain status kinds: {b"??": ..., b"!!": ...}.get(kind, <tracked content>)
      words |= {v.value for v in node.func.value.values} | {node.args[1].value}
  return words


def test_every_check_detail_reads_in_korean_on_kovaweb():
  words = _check_details()
  # the list of check_candidate's docstring and boot's running commit (fix1 고침 2)
  assert words == {"head", "tree", "trackedContent", "untrackedFile", "ignoredFile", "lfsContent", "submoduleMissing",
                   "submoduleHead", "gitError", "timeout", "runningHead"}
  lines = _lines("STAGE_DETAIL")
  assert words <= set(lines), words - set(lines)
  assert all(HANGUL.search(lines[w]) for w in words), {w: lines[w] for w in words if not HANGUL.search(lines[w])}


def test_a_boot_that_waited_reads_in_korean_on_kovaweb():
  waited = {node.values[node.keys.index(key)].value for node in ast.walk(_tree(git_stage.boot)) if isinstance(node, ast.Dict)
            for key in node.keys if isinstance(key, ast.Constant) and key.value == "bootDeferred"}
  assert waited == {"busy"}
  lines = _lines("STAGE_DEFERRED")
  assert waited <= set(lines) and all(HANGUL.search(lines[w]) for w in waited)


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
