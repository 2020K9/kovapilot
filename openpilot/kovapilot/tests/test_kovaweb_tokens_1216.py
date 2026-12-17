"""kovaweb design tokens (kova_kovaweb_1216, janpoo 12/16 09:06 '디자인은 링크와 콤마 웹이 같은 톤앤매너로').

One token file, the same bytes in both repositories: kovapilot openpilot/kovapilot/gateway/kovaweb/static/kova_design_tokens.json
and kovalink docs/design/kova_design_tokens.json (its test pins the same SHA-256 and checks KovaTheme against the values).
Here: the file is that file, and every --kova-* value of kovaweb.css is its value.
KOVA: 웹 CSS 값 = 토큰 파일 값, 토큰 파일 = 링크 저장소와 같은 지문.
"""
import hashlib
import json
import re
from pathlib import Path

from openpilot.kovapilot.gateway import kovaweb

STATIC = Path(kovaweb.__file__).resolve().parent / "static"
TOKENS = STATIC / "kova_design_tokens.json"
CSS = STATIC / "kovaweb.css"
# the same constant as kovalink test/kova_design_tokens_test.dart
TOKENS_SHA256 = "912b11ce93438ec83713778b6990ef6faf7367711e425405dca905d9c35531a9"


def _block(name: str) -> dict[str, str]:
  text = CSS.read_text(encoding="utf-8")
  match = re.search(rf"/\* kova-tokens:{name}:begin \*/(.*?)/\* kova-tokens:{name}:end \*/", text, re.S)
  assert match is not None, name
  pairs = re.findall(r"--kova-([A-Za-z0-9-]+):\s*([^;]+);", match.group(1))
  names = [n for n, _ in pairs]
  assert len(names) == len(set(names)), f"{name}: a variable twice"
  return {n: v.strip() for n, v in pairs}


def _expected_light(tokens) -> dict[str, str]:
  want = dict(tokens["color"]["light"])
  for group in ("radius", "size", "space", "font"):
    for key, value in tokens[group].items():
      want[f"{group}-{key}"] = f"{value}px"
  return want


def test_token_file_is_the_shared_one():
  assert hashlib.sha256(TOKENS.read_bytes()).hexdigest() == TOKENS_SHA256


def test_light_block_is_every_token_value():
  tokens = json.loads(TOKENS.read_text(encoding="utf-8"))
  assert _block("light") == _expected_light(tokens)


def test_dark_block_is_every_dark_color():
  tokens = json.loads(TOKENS.read_text(encoding="utf-8"))
  assert set(tokens["color"]["dark"]) == set(tokens["color"]["light"])
  assert _block("dark") == tokens["color"]["dark"]


def test_stylesheet_uses_only_defined_tokens():
  tokens = json.loads(TOKENS.read_text(encoding="utf-8"))
  defined = set(_expected_light(tokens))
  used = set(re.findall(r"var\(--kova-([A-Za-z0-9-]+)\)", CSS.read_text(encoding="utf-8")))
  assert used and used <= defined, used - defined
  # nothing outside the two token blocks sets a token
  outside = re.sub(r"/\* kova-tokens:(light|dark):begin \*/.*?/\* kova-tokens:\1:end \*/", "", CSS.read_text(encoding="utf-8"),
                   flags=re.S)
  assert re.search(r"--kova-[A-Za-z0-9-]+\s*:", outside) is None


def test_state_names_point_at_colors():
  tokens = json.loads(TOKENS.read_text(encoding="utf-8"))
  assert set(tokens["state"]) == {"waiting", "error", "success", "warning"}
  assert all(color in tokens["color"]["light"] for color in tokens["state"].values())
