"""Lab access key: KovaLink adds kovapilot's lab public key to the comma's SSH keys (kova_labkey_1204).

KovaLink shows a key button next to its VPN item (janpoo6427 2026-12-04 18:52). kovapilot carries the key
(config/lab_access_key.pub, a release may change it); the comma's sshd reads the stock GithubSshKeys param as the
comma user's authorized keys (AuthorizedKeysFile /data/params/d/GithubSshKeys). The key is written only when the owner
asks (POST /v1/lab-access/install), offroad or stopped in Park with openpilot disengaged. Nothing adds it by itself
(no boot, start or timer): when the settings screen fetches the GitHub keys again or removes them, the key stays
missing until the owner asks again.

The keys file is read as bytes, line by line, the way sshd reads it. Only a line whose key (type word and decoded key
data) is the current key or one listed in config/lab_access_keys_retired.pub is looked at; the comment is never used to
pick a line, a line that cannot be read is never removed, and every other byte (line ends, order, comments, options)
stays as it was.
"""

from __future__ import annotations

import asyncio
import base64
import binascii
import hashlib
import os
import socket
import stat
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from openpilot.common.swaglog import cloudlog


KEYS_PARAM = "GithubSshKeys"
SSH_PARAM = "SshEnabled"
SSH_USER = "comma"
CONFIG_DIRECTORY = Path(__file__).resolve().parents[1] / "config"
KEY_FILE = CONFIG_DIRECTORY / "lab_access_key.pub"
RETIRED_FILE = CONFIG_DIRECTORY / "lab_access_keys_retired.pub"

# The key type words of OpenSSH authorized_keys lines. A line with another word is not read as a key (kept as it is).
KEY_TYPES = frozenset({
  b"ssh-ed25519", b"ssh-rsa", b"ssh-dss", b"ecdsa-sha2-nistp256", b"ecdsa-sha2-nistp384", b"ecdsa-sha2-nistp521",
  b"sk-ssh-ed25519@openssh.com", b"sk-ecdsa-sha2-nistp256@openssh.com",
  b"ssh-ed25519-cert-v01@openssh.com", b"ssh-rsa-cert-v01@openssh.com", b"ssh-dss-cert-v01@openssh.com",
  b"ecdsa-sha2-nistp256-cert-v01@openssh.com", b"ecdsa-sha2-nistp384-cert-v01@openssh.com",
  b"ecdsa-sha2-nistp521-cert-v01@openssh.com", b"sk-ssh-ed25519-cert-v01@openssh.com",
  b"sk-ecdsa-sha2-nistp256-cert-v01@openssh.com",
})
_SPACES = frozenset(b" \t")
_QUOTE = ord('"')
_BACKSLASH = ord("\\")

INSTALLED = "installed"  # the current key is there and no retired key
MISSING = "missing"  # neither the current key nor a retired key
OUTDATED = "outdated"  # a retired key is still there (with or without the current key): install replaces it


class LabAccessUnavailable(Exception):
  """kovapilot's key files are missing or wrong, or the comma's keys could not be read, saved or read back (HTTP 503)."""


class LabAccessBlocked(Exception):
  """Not offroad and not stopped in Park with openpilot disengaged (HTTP 409)."""


@dataclass(frozen=True)
class SshKey:
  kind: bytes  # type word, e.g. b"ssh-ed25519"
  blob: bytes  # decoded key data
  comment: bytes  # what follows the key data on its line
  options: bool  # options come before the key on its line

  @property
  def identity(self) -> tuple[bytes, bytes]:
    return self.kind, self.blob

  @property
  def fingerprint(self) -> str:
    # what `ssh-keygen -lf` prints: SHA256 of the key data, base64 without padding
    return "SHA256:" + base64.b64encode(hashlib.sha256(self.blob).digest()).decode("ascii").rstrip("=")


@dataclass(frozen=True)
class LabKeys:
  current: SshKey
  line: bytes  # the key file's line, written as it is
  retired: frozenset[tuple[bytes, bytes]]

  @property
  def comment(self) -> str | None:
    return self.current.comment.decode("utf-8", "replace") or None


@dataclass(frozen=True)
class InstallPlan:
  content: bytes
  added: bool  # the current key line was appended
  replaced: int  # retired key lines removed


def _skip_spaces(line: bytes, index: int) -> int:
  while index < len(line) and line[index] in _SPACES:
    index += 1
  return index


def _word_end(line: bytes, index: int) -> int:
  while index < len(line) and line[index] not in _SPACES:
    index += 1
  return index


def _key_at(line: bytes, start: int) -> tuple[bytes, bytes, int] | None:
  """(type word, key data, end of the base64 word) of a key starting at [start], else None."""
  end = _word_end(line, start)
  kind = line[start:end]
  if kind not in KEY_TYPES:
    return None
  data_start = _skip_spaces(line, end)
  data_end = _word_end(line, data_start)
  if data_end == data_start:
    return None
  try:
    blob = base64.b64decode(line[data_start:data_end], validate=True)
  except (binascii.Error, ValueError):
    return None
  # the key data starts with its own type name (an SSH string); sshd refuses a line where the two differ
  if len(blob) < 4 or blob[4:4 + int.from_bytes(blob[:4], "big")] != kind:
    return None
  return kind, blob, data_end


def _options_end(line: bytes, start: int) -> int | None:
  """End of the options before a key, as sshd skips them: a space or tab inside double quotes does not end them, and a
  backslash before a quote keeps it inside. None when a quote is not closed."""
  quoted = False
  index = start
  while index < len(line) and (quoted or line[index] not in _SPACES):
    if line[index] == _BACKSLASH and index + 1 < len(line) and line[index + 1] == _QUOTE:
      index += 1
    elif line[index] == _QUOTE:
      quoted = not quoted
    index += 1
  return None if quoted else index


def read_line(line: bytes) -> SshKey | None:
  """The key of one authorized_keys line (without its line end), as sshd reads it: the key at the start, else after the
  options. None for an empty line, a comment or a line that is not a readable key."""
  start = _skip_spaces(line, 0)
  if start == len(line) or line[start] == ord("#"):
    return None
  found = _key_at(line, start)
  options = False
  if found is None:
    end = _options_end(line, start)
    if end is None:
      return None
    found = _key_at(line, _skip_spaces(line, end))
    if found is None:
      return None
    options = True
  kind, blob, data_end = found
  return SshKey(kind, blob, line[data_end:].strip(b" \t"), options)


def split_lines(content: bytes) -> list[bytes]:
  """Each line with its own b"\\n" (sshd reads up to it); a last line without one stays without."""
  lines = content.split(b"\n")
  last = lines.pop()
  return [line + b"\n" for line in lines] + ([last] if last else [])


def line_text(line: bytes) -> bytes:
  """What is read of a line: without its b"\\n" and a b"\\r" before it (a CRLF file)."""
  line = line[:-1] if line.endswith(b"\n") else line
  return line[:-1] if line.endswith(b"\r") else line


def _is_blank_or_comment(text: bytes) -> bool:
  stripped = text.strip(b" \t")
  return not stripped or stripped.startswith(b"#")


def _well_formed(key: SshKey) -> bool:
  # kovapilot's own key line: an ed25519 key is its type name and 32 bytes (RFC 8709)
  return key.kind != b"ssh-ed25519" or (len(key.blob) == 51 and key.blob[15:19] == (32).to_bytes(4, "big"))


def load_keys(key_file: Path = KEY_FILE, retired_file: Path = RETIRED_FILE) -> LabKeys:
  """kovapilot's lab key (one key line and its b"\\n") and the keys it replaced (one key line each, # comments)."""
  try:
    key_content = key_file.read_bytes()
    retired_content = retired_file.read_bytes()
  except OSError as exc:
    raise LabAccessUnavailable("kovapilot's lab access key files cannot be read") from exc
  line = key_content[:-1]
  current = read_line(line) if key_content.endswith(b"\n") else None
  if (current is None or current.options or not _well_formed(current) or b"\n" in line or b"\r" in line
      or line != line.strip(b" \t")):
    raise LabAccessUnavailable("kovapilot's lab access key file is not one key line")
  retired = set()
  for raw in split_lines(retired_content):
    text = line_text(raw)
    if _is_blank_or_comment(text):
      continue
    key = read_line(text)
    if key is None:
      raise LabAccessUnavailable("kovapilot's retired lab access keys cannot be read")
    retired.add(key.identity)
  if current.identity in retired:
    raise LabAccessUnavailable("kovapilot's lab access key is also listed as retired")
  return LabKeys(current, line, frozenset(retired))


def _identities(content: bytes) -> set[tuple[bytes, bytes]]:
  return {key.identity for key in (read_line(line_text(line)) for line in split_lines(content)) if key is not None}


def key_state(content: bytes, keys: LabKeys) -> str:
  found = _identities(content)
  if found & keys.retired:
    return OUTDATED
  return INSTALLED if keys.current.identity in found else MISSING


def plan_install(content: bytes, keys: LabKeys) -> InstallPlan:
  """The keys file after an install: each line holding a retired key goes (with its line end), the current key line is
  appended when no line holds it (after a b"\\n" when the content does not end with one). Every other byte stays."""
  kept, replaced, present = [], 0, False
  for line in split_lines(content):
    key = read_line(line_text(line))
    if key is not None and key.identity in keys.retired:
      replaced += 1
      continue
    present = present or (key is not None and key.identity == keys.current.identity)
    kept.append(line)
  new = b"".join(kept)
  if not present:
    if new and not new.endswith(b"\n"):
      new += b"\n"
    new += keys.line + b"\n"
  return InstallPlan(new, not present, replaced)


def keep_owner(path: Path, before: os.stat_result | None) -> None:
  """Params.put renames a new file into place (mkstemp: mode 0600, owned by this process). sshd reads the file as the
  comma user. Running as root, give it back its owner (a new file: the owner of the params folder); keep the old mode
  without group or other write."""
  after = os.stat(path)
  if before is None:
    folder = os.stat(path.parent)
    uid, gid, mode = folder.st_uid, folder.st_gid, stat.S_IMODE(after.st_mode) & ~0o022
  else:
    uid, gid, mode = before.st_uid, before.st_gid, stat.S_IMODE(before.st_mode) & ~0o022
  if os.geteuid() == 0 and (after.st_uid, after.st_gid) != (uid, gid):
    os.chown(path, uid, gid)
  if stat.S_IMODE(after.st_mode) != mode:
    os.chmod(path, mode)


class LabAccess:
  """GET /v1/lab-access and POST /v1/lab-access/install (gateway/app.py: owner token only).

  [can_change] is the condition of the VPN registration ("offroad, or in Park and disengaged"), read on the event loop;
  [params] is a Params (GithubSshKeys and SshEnabled), used in a worker thread under one lock."""

  def __init__(self, params, can_change: Callable[[], bool], *, key_file: Path = KEY_FILE, retired_file: Path = RETIRED_FILE,
               hostname: Callable[[], str] = socket.gethostname):
    self.params = params
    self.can_change = can_change
    self.key_file = key_file
    self.retired_file = retired_file
    self.hostname = hostname
    self.lock = asyncio.Lock()

  def _hostname(self) -> str | None:
    try:
      name = self.hostname()
    except OSError:
      return None
    return name if isinstance(name, str) and name else None

  def _path(self) -> Path:
    return Path(self.params.get_param_path(KEYS_PARAM))

  def _read(self) -> tuple[bytes, os.stat_result | None]:
    # the bytes as they are (Params.get decodes a STRING param and returns None for other bytes); a file that cannot
    # be read is never written over
    try:
      with open(self._path(), "rb") as handle:
        return handle.read(), os.fstat(handle.fileno())
    except FileNotFoundError:
      return b"", None
    except OSError as exc:
      raise LabAccessUnavailable("the comma's SSH keys cannot be read") from exc

  def _snapshot(self) -> tuple[LabKeys, bytes, os.stat_result | None, bool, str | None]:
    keys = load_keys(self.key_file, self.retired_file)
    content, info = self._read()
    return keys, content, info, bool(self.params.get_bool(SSH_PARAM)), self._hostname()

  def _write(self, content: bytes, before: os.stat_result | None) -> None:
    try:
      # GithubSshKeys is a STRING param: Params.put takes text, UTF-8 gives back the same bytes
      text = content.decode("utf-8")
    except UnicodeDecodeError as exc:
      raise LabAccessUnavailable("the comma's SSH keys are not UTF-8 text") from exc
    try:
      self.params.put(KEYS_PARAM, text, block=True)
      again = self.params.get(KEYS_PARAM)
    except Exception as exc:
      raise LabAccessUnavailable("the comma's SSH keys could not be saved") from exc
    if again is None or again.encode("utf-8") != content:
      raise LabAccessUnavailable("the comma's SSH keys read back differently after saving")
    try:
      keep_owner(self._path(), before)
    except OSError as exc:
      raise LabAccessUnavailable("the comma's SSH keys file owner could not be kept") from exc

  def _enable_ssh(self) -> None:
    try:
      self.params.put_bool(SSH_PARAM, True, block=True)
      enabled = self.params.get_bool(SSH_PARAM)
    except Exception as exc:
      raise LabAccessUnavailable("SSH could not be turned on") from exc
    if not enabled:
      raise LabAccessUnavailable("SSH could not be turned on")

  def _install(self) -> tuple[LabKeys, bytes, bool, str | None, InstallPlan, bool]:
    keys, content, info, ssh, hostname = self._snapshot()
    plan = plan_install(content, keys)
    if plan.content != content:
      self._write(plan.content, info)
    # SSH only after the key is in: a failed key write leaves SSH as it was
    ssh_enabled = not ssh
    if ssh_enabled:
      self._enable_ssh()
    content, _ = self._read()
    if key_state(content, keys) != INSTALLED:
      raise LabAccessUnavailable("the lab access key is not in the comma's SSH keys after saving")
    return keys, content, bool(self.params.get_bool(SSH_PARAM)), hostname, plan, ssh_enabled

  @staticmethod
  def _document(keys: LabKeys, content: bytes, ssh: bool, hostname: str | None, can_change: bool, tailscale) -> dict:
    return {
      "key": {"state": key_state(content, keys), "comment": keys.comment, "fingerprint": keys.current.fingerprint},
      "ssh": {"enabled": ssh, "user": SSH_USER, "willEnable": not ssh},
      "hostname": hostname,
      "tailscale": tailscale.lab_view() if tailscale is not None else None,
      "canChange": can_change,
    }

  async def status(self, tailscale=None) -> dict:
    """Read only: no write in any case."""
    async with self.lock:
      can_change = bool(self.can_change())
      keys, content, _, ssh, hostname = await asyncio.to_thread(self._snapshot)
    return self._document(keys, content, ssh, hostname, can_change, tailscale)

  async def install(self, tailscale=None, *, any_state: bool = False) -> dict:
    # KOVA kova_kovaweb_1216: any_state = kovaweb (after its login, at any vehicle state, janpoo 12/16 09:06); KovaLink's own
    # request kept the Park/offroad condition (that route is refused now, gateway/app.py LINK_WRITES)
    async with self.lock:
      if not any_state and not self.can_change():
        raise LabAccessBlocked
      try:
        keys, content, ssh, hostname, plan, ssh_enabled = await asyncio.to_thread(self._install)
      except LabAccessUnavailable as exc:
        cloudlog.warning(f"kova_lab_access_install failed: {exc}")
        raise
      can_change = bool(self.can_change())
    # one line: no key or other line of the file in the log
    cloudlog.event("kova_lab_access_install", fingerprint=keys.current.fingerprint, added=plan.added, replaced=plan.replaced,
                   sshEnabled=ssh_enabled)
    document = self._document(keys, content, ssh, hostname, can_change, tailscale)
    document["changed"] = {"added": plan.added, "replaced": plan.replaced, "sshEnabled": ssh_enabled}
    return document
