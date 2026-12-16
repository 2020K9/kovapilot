"""fix4: real raw bytes, lock serialization and exact known guard; harmless shell only."""
import fcntl
import os
import subprocess
from pathlib import Path

import pytest

from openpilot.kovapilot.gateway import git_stage
from openpilot.kovapilot.tests.test_git_stage_guard_1216 import World, fingerprint, g, real_launch


@pytest.fixture
def world(tmp_path, monkeypatch):
  monkeypatch.setenv("UPDATER_STAGING_ROOT", str(tmp_path / "safe_staging"))
  monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
  monkeypatch.setenv("GIT_CONFIG_KEY_0", "protocol.file.allow")
  monkeypatch.setenv("GIT_CONFIG_VALUE_0", "always")
  return World(tmp_path)


def checked(repo, scratch):
  scratch.mkdir(exist_ok=True)
  git_stage.check_candidate(repo, g(repo, 'rev-parse', 'HEAD'), g(repo, 'rev-parse', 'HEAD^{tree}'), scratch=scratch)


@pytest.fixture
def rawrepo(tmp_path):
  repo = tmp_path / 'raw'
  repo.mkdir()
  g(repo, 'init', '-q', '-b', 'master')
  (repo / 'a.txt').write_bytes(b'original\n')
  (repo / '.gitignore').write_text('*.log\n')
  (repo / 'link').symlink_to('a.txt')
  (repo / 'nested').mkdir()
  (repo / 'nested/data').write_bytes(b'data\n')
  real_launch(repo)
  g(repo, 'add', '.')
  g(repo, 'commit', '-qm', 'raw')
  return repo


@pytest.mark.parametrize('attribute', ['tracked', 'info', 'global', 'text'])
def test_clean_normalization_cannot_hide_bytes_or_execute(rawrepo, tmp_path, attribute):
  marker = tmp_path / 'FILTER_RAN'
  if attribute == 'tracked':
    (rawrepo / '.gitattributes').write_text('a.txt filter=evil\n')
    g(rawrepo, 'add', '.gitattributes')
    g(rawrepo, 'commit', '-qm', 'attrs')
  elif attribute == 'info':
    (rawrepo / '.git/info/attributes').write_text('a.txt filter=evil\n')
  elif attribute == 'global':
    attr = tmp_path / 'global-attributes'
    attr.write_text('a.txt filter=evil\n')
    g(rawrepo, 'config', 'core.attributesFile', str(attr))
  else:
    (rawrepo / '.git/info/attributes').write_text('a.txt text\n')
  g(rawrepo, 'config', 'filter.evil.clean', f'touch {marker}; printf "original\\n"')
  g(rawrepo, 'config', 'filter.evil.required', 'true')
  (rawrepo / 'a.txt').write_bytes(b'original\r\n' if attribute == 'text' else b'TAMPERED\n')
  with pytest.raises(git_stage.StageFailed) as exc:
    checked(rawrepo, tmp_path / 'scratch')
  assert (exc.value.reason, exc.value.detail, exc.value.path) == ('integrityFailed', 'trackedContent', 'a.txt')
  assert not marker.exists()


@pytest.mark.parametrize('change,detail,path', [
  ('mode', 'trackedMode', 'a.txt'),
  ('symlink-target', 'symlinkContent', 'link'),
  ('symlink-to-file', 'trackedType', 'link'),
  ('file-to-symlink', 'trackedType', 'a.txt'),
  ('directory-to-symlink', 'trackedType', 'nested'),
  ('fifo', 'trackedType', 'a.txt'),
  ('ignored', 'ignoredFile', 'hidden.log'),
  ('nested-extra', 'untrackedFile', 'nested/extra'),
  ('nested-git', 'untrackedFile', 'nested/.git'),
  ('skip-worktree', 'trackedContent', 'a.txt'),
])
def test_physical_tree_not_git_configuration(rawrepo, tmp_path, change, detail, path):
  if change == 'mode':
    g(rawrepo, 'config', 'core.filemode', 'false')
    (rawrepo / 'a.txt').chmod(0o755)
  elif change == 'symlink-target':
    (rawrepo / 'link').unlink()
    (rawrepo / 'link').symlink_to('nested/data')
  elif change == 'symlink-to-file':
    (rawrepo / 'link').unlink()
    (rawrepo / 'link').write_text('a.txt')
  elif change == 'file-to-symlink':
    (rawrepo / 'a.txt').unlink()
    (rawrepo / 'a.txt').symlink_to('nested/data')
  elif change == 'directory-to-symlink':
    (rawrepo / 'nested/data').unlink()
    (rawrepo / 'nested').rmdir()
    (rawrepo / 'nested').symlink_to(tmp_path)
  elif change == 'fifo':
    (rawrepo / 'a.txt').unlink()
    os.mkfifo(rawrepo / 'a.txt')
  elif change == 'skip-worktree':
    g(rawrepo, 'update-index', '--skip-worktree', 'a.txt')
    (rawrepo / 'a.txt').write_bytes(b'TAMPERED\n')
  else:
    (rawrepo / path).write_text('extra\n')
  with pytest.raises(git_stage.StageFailed) as exc:
    checked(rawrepo, tmp_path / 'scratch')
  assert (exc.value.detail, exc.value.path) == (detail, path)


def test_valid_symlinks_and_raw_bytes_do_not_change_candidate(rawrepo, tmp_path):
  before = fingerprint(rawrepo)
  checked(rawrepo, tmp_path / 'scratch')
  assert fingerprint(rawrepo) == before


def test_filter_tampered_candidate_never_boots(world):
  world.ready()
  candidate = world.stage / git_stage.NEXT
  marker = world.tmp / 'BOOT_FILTER_RAN'
  (candidate / '.git/info/attributes').write_text('a.txt filter=evil\n')
  g(candidate, 'config', 'filter.evil.clean', f'touch {marker}; printf "a\\n"')
  (candidate / 'a.txt').write_text('TAMPERED\n')
  assert git_stage.boot(world.running, r=world.stage) is False
  assert git_stage.read_state(world.stage)['detail'] == 'trackedContent'
  assert fingerprint(world.running) == world.before
  assert not marker.exists()


def test_cancel_during_boot_validation_does_not_delete_or_change_state(world, monkeypatch):
  world.ready()
  real = git_stage.check_candidate
  observed = []
  def during_check(*args, **kwargs):
    real(*args, **kwargs)
    before = (world.stage / git_stage.STATE).read_bytes()
    reply = git_stage.cancel(world.stage)
    assert reply['cancelDeferred'] == 'busy'
    assert (world.stage / git_stage.STATE).read_bytes() == before
    assert (world.stage / git_stage.RECORD).exists()
    assert (world.stage / git_stage.NEXT).is_dir()
    observed.append(True)
  monkeypatch.setattr(git_stage, 'check_candidate', during_check)
  assert git_stage.boot(world.running, r=world.stage) is True
  assert observed == [True]
  assert fingerprint(world.stage / git_stage.PREVIOUS) == world.before


def test_cancel_holds_lock_through_record_delete_and_state(world, monkeypatch):
  world.ready()
  original = git_stage._remove
  checked_lock = []
  def removing(path):
    if path == world.stage / git_stage.NEXT:
      with open(world.stage / 'lock', 'a') as contender:
        with pytest.raises(BlockingIOError):
          fcntl.flock(contender, fcntl.LOCK_EX | fcntl.LOCK_NB)
      assert git_stage.boot(world.running, r=world.stage) is False
      checked_lock.append(True)
    original(path)
  monkeypatch.setattr(git_stage, '_remove', removing)
  assert git_stage.cancel(world.stage)['phase'] == 'cancelled'
  assert checked_lock == [True]
  assert not (world.stage / git_stage.NEXT).exists()
  assert not (world.stage / git_stage.RECORD).exists()
  assert fingerprint(world.running) == world.before


def test_active_prepare_accepts_cancel_without_mutating_state(world, monkeypatch):
  real = git_stage._check_cancel
  seen = []
  def request(r):
    if not seen:
      before = (r / git_stage.STATE).read_bytes()
      assert git_stage.cancel(r)['cancelRequested'] is True
      assert (r / git_stage.STATE).read_bytes() == before
      seen.append(True)
    real(r)
  monkeypatch.setattr(git_stage, '_check_cancel', request)
  state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage)
  assert state['phase'] == 'cancelled'
  assert not (world.stage / git_stage.TMP).exists()
  assert fingerprint(world.running) == world.before


@pytest.mark.parametrize('old,new', [
  (b'if ! KOVA_LINK_BUILD_GUARD=1', b'if KOVA_LINK_BUILD_GUARD=1'),
  (b'if [ -f "$kova_link_dir/previous" ]', b'if [ ! -f "$kova_link_dir/previous" ]'),
  (b'buildFailed', b'otherReason'),
  (b'setsid python3', b'echo python3'),
])
def test_guard_block_modification_is_rejected(rawrepo, old, new):
  launch = rawrepo / git_stage.LAUNCH
  launch.write_bytes(launch.read_bytes().replace(old, new))
  assert git_stage.guard_gap(rawrepo) == 'launch_chffrplus.sh:guardBlock'


@pytest.mark.parametrize('build_status', [0, 1])
def test_exact_guard_in_harmless_shell_harness(tmp_path, build_status):
  # Execute only the accepted block, NEVER either real launcher or real manager.
  # Every external operation is a shell function or a tiny test-created build stub.
  manager = tmp_path / 'openpilot/system/manager'
  manager.mkdir(parents=True)
  (manager / 'build.py').write_text(f'#!/bin/sh\nexit {build_status}\n')
  (manager / 'build.py').chmod(0o755)
  guard = tmp_path / 'guard'
  guard.mkdir()
  (guard / 'previous').touch()
  (guard / 'guard.py').touch()
  trace = tmp_path / 'trace'
  harness = '''#!/bin/bash
set -u
DIR="$1"
kova_link_dir="$DIR/guard"
TRACE="$DIR/trace"
python3() { printf '%s\\n' "$2" >> "$TRACE"; [ "$2" != rollback ]; }
setsid() { "$@"; }
launch() {
'''+git_stage.GUARD_BLOCK.decode().replace('> /tmp/kova_link_watch.log', '> "$DIR/watch.log"')+'''
wait
}
cd "$DIR"
launch
'''
  subprocess.run(['bash', '-c', harness, 'harness', str(tmp_path)], check=True, capture_output=True, timeout=10)
  assert trace.read_text().splitlines() == (['mark', 'watch'] if build_status == 0 else ['mark', 'rollback', 'watch'])


def _lfs_fixture(repo, tmp_path, *, cache=True):
  import hashlib
  from openpilot.common.basedir import BASEDIR
  trusted = tmp_path / "trusted"
  trusted.mkdir()
  g(trusted, "init", "-q")
  (trusted / "lfs.py").write_bytes(Path(BASEDIR, "lfs.py").read_bytes())
  payload = b"actual model bytes" * 100
  oid = hashlib.sha256(payload).hexdigest()
  pointer = f"version https://git-lfs.github.com/spec/v1\noid sha256:{oid}\nsize {len(payload)}\n".encode()
  (repo / "model.bin").write_bytes(pointer)
  (repo / ".lfsconfig").write_text("[lfs]\n fetchexclude = *\n")
  (repo / "lfs.py").write_text("raise RuntimeError()\n")
  g(repo, "add", ".")
  g(repo, "commit", "-qm", "LFS fixture")
  if cache:
    obj = trusted / ".git/lfs/objects" / oid[:2] / oid[2:4] / oid
    obj.parent.mkdir(parents=True)
    obj.write_bytes(payload)
  return trusted, payload, pointer


def test_lfs_uses_trusted_client_never_candidate(rawrepo, tmp_path):
  trusted, payload, _ = _lfs_fixture(rawrepo, tmp_path)
  before = fingerprint(trusted)
  assert git_stage._lfs(trusted, rawrepo) == ""
  assert (rawrepo / "model.bin").read_bytes() == payload
  assert fingerprint(trusted) == before
  git_stage.check_candidate(rawrepo, g(rawrepo, "rev-parse", "HEAD"), g(rawrepo, "rev-parse", "HEAD^{tree}"),
                            scratch=tmp_path, required_lfs="")


@pytest.mark.parametrize('available', [False, True])
def test_missing_or_candidate_lfs_client_fails_closed(rawrepo, tmp_path, available):
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path)
  if available:
    trusted = rawrepo
  else:
    (trusted / "lfs.py").unlink()
  with pytest.raises(git_stage.StageFailed) as exc:
    git_stage._lfs(trusted, rawrepo)
  assert (exc.value.reason, exc.value.detail) == ('lfsFailed', 'trustedClientMissing')


def test_nested_submodule_is_recursively_checked(world):
  world.ready()
  candidate = world.stage / git_stage.NEXT
  sub = candidate / 'sub'
  g(sub, 'submodule', 'add', '-q', str(world.tmp / 'sub.git'), 'nested')
  g(sub, 'commit', '-qam', 'nested submodule fixture')
  g(candidate, 'add', 'sub')
  g(candidate, 'commit', '-qm', 'nested fixture')
  checked(candidate, world.tmp / 'recursive-scratch')
  (sub / 'nested/s.txt').write_text('TAMPERED\n')
  with pytest.raises(git_stage.StageFailed) as exc:
    checked(candidate, world.tmp / 'recursive-scratch')
  assert (exc.value.detail, exc.value.path) == ('trackedContent', 'sub/nested/s.txt')


def test_committed_inverted_guard_never_prepares(world):
  work = world.tmp / 'work'
  launch = work / git_stage.LAUNCH
  launch.write_bytes(launch.read_bytes().replace(b'if ! KOVA_LINK_BUILD_GUARD=1', b'if KOVA_LINK_BUILD_GUARD=1'))
  g(work, 'commit', '-qam', 'inverted condition fixture')
  # Local temporary bare fixture only, no external publication.
  g(work, 'push', str(world.tmp / 'origin.git'), 'dev')
  state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage)
  assert (state['phase'], state['reason'], state['detail']) == ('failed', 'guardUnsupported', 'launch_chffrplus.sh:guardBlock')
  assert not (world.stage / git_stage.NEXT).exists()
  assert not (world.stage / git_stage.RECORD).exists()
  assert fingerprint(world.running) == world.before


def test_declared_guard_limit_is_not_arbitrary_shell_proof(rawrepo):
  # Known limitation is explicit: byte support is not arbitrary reachability analysis.
  launch = rawrepo / git_stage.LAUNCH
  text = launch.read_bytes()
  launch.write_bytes(text.replace(git_stage.GUARD_BLOCK, b'  if false; then\n' + git_stage.GUARD_BLOCK + b'  fi\n'))
  assert git_stage.guard_gap(rawrepo) is None
  assert 'not a shell parser' in git_stage.guard_gap.__doc__


def test_cancel_when_no_stage_exists(tmp_path):
  root = tmp_path / 'new-stage'
  assert git_stage.cancel(root)['phase'] == 'cancelled'
  assert git_stage.read_state(root)['phase'] == 'cancelled'


def test_empty_untracked_directory_is_rejected(rawrepo, tmp_path):
  (rawrepo / 'empty').mkdir()
  with pytest.raises(git_stage.StageFailed) as exc:
    checked(rawrepo, tmp_path / 'scratch')
  assert (exc.value.detail, exc.value.path) == ('untrackedFile', 'empty')


@pytest.mark.parametrize('where', ['prepare', 'boot'])
def test_mode_mismatch_blocks_both_entry_points(world, where):
  def tamper(candidate):
    g(candidate, 'config', 'core.filemode', 'false')
    (candidate / 'a.txt').chmod(0o755)
  if where == 'prepare':
    state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage, tamper=tamper)
  else:
    world.ready()
    tamper(world.stage / git_stage.NEXT)
    assert git_stage.boot(world.running, r=world.stage) is False
    state = git_stage.read_state(world.stage)
  assert (state['reason'], state['detail'], state['path']) == ('integrityFailed', 'trackedMode', 'a.txt')
  assert fingerprint(world.running) == world.before


def test_boot_rechecks_inverted_guard_from_old_prepare(world, monkeypatch):
  work = world.tmp / 'work'
  launch = work / git_stage.LAUNCH
  launch.write_bytes(launch.read_bytes().replace(b'if ! KOVA_LINK_BUILD_GUARD=1', b'if KOVA_LINK_BUILD_GUARD=1'))
  g(work, 'commit', '-qam', 'inverted old-prepare fixture')
  g(work, 'push', str(world.tmp / 'origin.git'), 'dev')
  with monkeypatch.context() as old:
    old.setattr(git_stage, 'guard_gap', lambda folder: None)
    world.ready()
  assert git_stage.boot(world.running, r=world.stage) is False
  state = git_stage.read_state(world.stage)
  assert (state['reason'], state['detail']) == ('guardUnsupported', 'launch_chffrplus.sh:guardBlock')
  assert fingerprint(world.running) == world.before


def test_required_pointer_fails_even_successful_client(rawrepo, tmp_path):
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path)
  (trusted / 'lfs.py').write_text('def pull(exclude=None):\n  pass\ndef git(*a, **k):\n  return b""\n')
  assert git_stage._lfs(trusted, rawrepo) == ''
  with pytest.raises(git_stage.StageFailed) as exc:
    git_stage.check_candidate(rawrepo, g(rawrepo, 'rev-parse', 'HEAD'), g(rawrepo, 'rev-parse', 'HEAD^{tree}'),
                              scratch=tmp_path, required_lfs='')
  assert (exc.value.reason, exc.value.detail, exc.value.path) == ('lfsFailed', 'payloadMissing', 'model.bin')


def test_trusted_optional_exclusion_only(rawrepo, tmp_path):
  trusted, _, pointer = _lfs_fixture(rawrepo, tmp_path)
  optional = rawrepo / git_stage.LFS_OPTIONAL
  optional.parent.mkdir(parents=True)
  optional.write_bytes(pointer)
  g(rawrepo, 'add', '.')
  g(rawrepo, 'commit', '-qm', 'optional model fixture')
  g(trusted, 'config', 'lfs.fetchexclude', git_stage.LFS_OPTIONAL)
  exclude = git_stage._lfs(trusted, rawrepo)
  assert exclude == git_stage.LFS_OPTIONAL
  assert optional.read_bytes() == pointer
  git_stage.check_candidate(rawrepo, g(rawrepo, 'rev-parse', 'HEAD'), g(rawrepo, 'rev-parse', 'HEAD^{tree}'),
                            scratch=tmp_path, required_lfs=exclude)
  g(trusted, 'config', 'lfs.fetchexclude', '*')
  assert git_stage._lfs_exclude(trusted) == ''


def test_actual_trusted_client_http_transport(rawrepo, tmp_path):
  import http.server
  import threading
  trusted, payload, _ = _lfs_fixture(rawrepo, tmp_path, cache=False)
  seen = []
  class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
      seen.append(self.path)
      self.send_response(200)
      self.end_headers()
      self.wfile.write(payload)
    def log_message(self, *args):
      pass
  server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
  thread = threading.Thread(target=server.serve_forever)
  thread.start()
  # Execute the real committed download_http/download_one/pull path; replace only
  # the trusted source's URL literal so traffic stays on the loopback fake bucket.
  client = trusted / 'lfs.py'
  client.write_text(client.read_text().replace('https://huggingface.co', f'http://127.0.0.1:{server.server_port}'))
  try:
    git_stage._lfs(trusted, rawrepo)
  finally:
    server.shutdown()
    thread.join()
    server.server_close()
  assert len(seen) == 1 and seen[0].startswith('/buckets/commaai/openpilot-lfs/resolve/sha256/')
  assert (rawrepo / 'model.bin').read_bytes() == payload


def test_corrupt_same_size_cached_payload_fails_hash(rawrepo, tmp_path):
  trusted, payload, _ = _lfs_fixture(rawrepo, tmp_path)
  obj = next((trusted / '.git/lfs/objects').glob('??/??/*'))
  obj.write_bytes(b'X' * len(payload))
  git_stage._lfs(trusted, rawrepo)
  with pytest.raises(git_stage.StageFailed) as exc:
    git_stage.check_candidate(rawrepo, g(rawrepo, 'rev-parse', 'HEAD'), g(rawrepo, 'rev-parse', 'HEAD^{tree}'),
                              scratch=tmp_path, required_lfs='')
  assert exc.value.detail == 'lfsContent'


def test_full_prepare_real_client_and_boot_missing_payload(world):
  from openpilot.common.basedir import BASEDIR
  import hashlib
  source = world.tmp / 'work'
  payload = b'font bytes' * 200
  oid = hashlib.sha256(payload).hexdigest()
  pointer = f'version https://git-lfs.github.com/spec/v1\noid sha256:{oid}\nsize {len(payload)}\n'.encode()
  (source / 'font.ttf').write_bytes(pointer)
  (source / '.lfsconfig').write_text('[lfs]\n fetchexclude = *\n')
  (source / 'lfs.py').write_text('raise RuntimeError("candidate client")\n')
  g(source, 'add', '.')
  g(source, 'commit', '-qm', 'real preparation LFS')
  g(source, 'push', str(world.tmp / 'origin.git'), 'dev')
  (world.running / 'lfs.py').write_bytes(Path(BASEDIR, 'lfs.py').read_bytes())
  obj = world.running / '.git/lfs/objects' / oid[:2] / oid[2:4] / oid
  obj.parent.mkdir(parents=True)
  obj.write_bytes(payload)
  world.before = fingerprint(world.running)
  world.ready()
  candidate = world.stage / git_stage.NEXT
  assert (candidate / 'font.ttf').read_bytes() == payload
  assert fingerprint(world.running) == world.before
  (candidate / 'font.ttf').write_bytes(pointer)
  assert git_stage.boot(world.running, r=world.stage) is False
  assert git_stage.read_state(world.stage)['detail'] == 'payloadMissing'
  assert fingerprint(world.running) == world.before


def test_cancel_requested_just_before_publish_prevents_ready(world, monkeypatch):
  real = git_stage.disk_free
  calls = []
  def free(path):
    calls.append(True)
    if len(calls) == 2:
      assert git_stage.cancel(world.stage)['cancelRequested'] is True
    return real(path)
  state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage, free=free)
  assert state['phase'] == 'cancelled'
  assert not (world.stage / git_stage.RECORD).exists()
  assert not (world.stage / git_stage.NEXT).exists()


def test_cancel_writer_cannot_ack_during_ready_publication(world, monkeypatch):
  import threading
  started, finished = threading.Event(), threading.Event()
  replies, threads = [], []
  real = git_stage._write_json
  def cancel_thread():
    started.set()
    replies.append(git_stage.cancel(world.stage))
    finished.set()
  def publish(path, value):
    if path == world.stage / git_stage.RECORD:
      thread = threading.Thread(target=cancel_thread)
      threads.append(thread)
      thread.start()
      assert started.wait(5)
      # Gate is held across final cancel check and ready publication.
      with open(world.stage / 'cancel.lock', 'a') as probe:
        with pytest.raises(BlockingIOError):
          fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
      assert not finished.is_set()
    return real(path, value)
  monkeypatch.setattr(git_stage, '_write_json', publish)
  state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage)
  for thread in threads:
    thread.join(5)
    assert not thread.is_alive()
  assert state['phase'] == 'ready'
  assert not replies[0].get('cancelRequested')
  assert not (world.stage / 'cancel').exists()


def test_guard_finalizers_hold_stage_lock(world, monkeypatch):
  world.ready()
  assert git_stage.boot(world.running, r=world.stage)
  real = git_stage._remove
  seen = []
  def remove(path):
    with open(world.stage / 'lock', 'a') as lock:
      with pytest.raises(BlockingIOError):
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    seen.append(path)
    real(path)
  monkeypatch.setattr(git_stage, '_remove', remove)
  assert git_stage.rollback(world.running, 'buildFailed')
  assert seen


def test_installed_holds_stage_lock(world, monkeypatch):
  world.ready()
  assert git_stage.boot(world.running, r=world.stage)
  real = git_stage._remove
  def remove(path):
    with open(world.stage / 'lock', 'a') as lock:
      with pytest.raises(BlockingIOError):
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    real(path)
  monkeypatch.setattr(git_stage, '_remove', remove)
  git_stage.installed(world.running)
  assert git_stage.read_state(world.stage)['phase'] == 'installed'


def test_unsupported_trusted_download_fails_closed(rawrepo, tmp_path):
  import http.server
  import threading
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path, cache=False)
  class Missing(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
      self.send_error(404)
    def log_message(self, *args):
      pass
  server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Missing)
  thread = threading.Thread(target=server.serve_forever)
  thread.start()
  client = trusted / 'lfs.py'
  client.write_text(client.read_text().replace('https://huggingface.co', f'http://127.0.0.1:{server.server_port}'))
  try:
    with pytest.raises(git_stage.StageFailed) as exc:
      git_stage._lfs(trusted, rawrepo)
  finally:
    server.shutdown()
    thread.join()
    server.server_close()
  assert (exc.value.reason, exc.value.detail) == ('lfsFailed', 'trustedClientFailed')


def test_spawn_does_not_publish_unowned_state(world, monkeypatch):
  world.ready()
  class Proc:
    def wait(self):
      pass
  def start(*args, **kwargs):
    assert git_stage._locked(world.stage)
    assert kwargs["pass_fds"]
    assert git_stage.read_state(world.stage)["phase"] == "preparing"
    assert git_stage.read_state(world.stage)["jobId"]
    return Proc()
  monkeypatch.setattr(git_stage.subprocess, 'Popen', start)
  git_stage.spawn(world.running, {'branch': 'dev'}, r=world.stage)
  assert not git_stage._locked(world.stage)  # fake child did not inherit descriptor


def test_zero_exit_no_payload_cannot_prepare_ready(world, monkeypatch):
  import hashlib
  source = world.tmp / 'work'
  payload = b'missing updater'
  oid = hashlib.sha256(payload).hexdigest()
  (source / 'updater').write_text(f'version https://git-lfs.github.com/spec/v1\noid sha256:{oid}\nsize {len(payload)}\n')
  (source / '.lfsconfig').write_text('[lfs]\n fetchexclude = *\n')
  g(source, 'add', '.')
  g(source, 'commit', '-qm', 'required updater fixture')
  g(source, 'push', str(world.tmp / 'origin.git'), 'dev')
  (world.running / 'lfs.py').write_text('def pull(exclude=None):\n  pass\ndef git(*a, **k):\n  return b""\n')
  world.before = fingerprint(world.running)
  state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage)
  assert (state['phase'], state['reason'], state['detail']) == ('failed', 'lfsFailed', 'payloadMissing')
  assert not (world.stage / git_stage.NEXT).exists()
  assert not (world.stage / git_stage.RECORD).exists()
  assert fingerprint(world.running) == world.before
