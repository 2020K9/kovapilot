"""Accepted cancellation covers admission, delayed child startup and ready publication."""
import contextlib
import errno
import json
import os
from pathlib import Path

import pytest

from openpilot.kovapilot.gateway import git_stage
from openpilot.kovapilot.tests import test_git_stage_fix4_1216 as fixtures
from openpilot.kovapilot.tests.test_git_stage_fix4_1216 import _lfs_fixture, g

world = fixtures.world
rawrepo = fixtures.rawrepo


def test_r1_acknowledged_cancel_before_start_gate(world, monkeypatch):
  git_stage.write_state({'phase': 'preparing', 'pid': 999999}, world.stage)
  real = git_stage._request_lock
  replies = []
  @contextlib.contextmanager
  def gate(r):
    if not replies:
      replies.append(None)
      replies[0] = git_stage.cancel(r)
    with real(r):
      yield
  monkeypatch.setattr(git_stage, '_request_lock', gate)
  state = git_stage.prepare(world.running, {'branch': 'dev'}, r=world.stage)
  assert replies[0]['cancelRequested'] is True
  assert state['phase'] == 'cancelled'
  assert not (world.stage / git_stage.RECORD).exists()
  assert not (world.stage / git_stage.NEXT).exists()


def test_r2_cancel_after_spawn_before_child_ownership(world, monkeypatch):
  # Duplicate the inherited descriptor to model the child's open-file description,
  # but run prepare only after spawn returns and cancel has acknowledged the job.
  launch = {}
  class Proc:
    def wait(self):
      pass
  def popen(args, **kwargs):
    launch['job'] = json.loads(args[-2]) if kwargs.get('pass_fds') else json.loads(args[-1])
    launch['fd'] = os.dup(kwargs['pass_fds'][0]) if kwargs.get('pass_fds') else None
    return Proc()
  monkeypatch.setattr(git_stage.subprocess, 'Popen', popen)
  git_stage.spawn(world.running, {'branch': 'dev'}, r=world.stage)
  reply = git_stage.cancel(world.stage)
  monkeypatch.undo()
  state = git_stage.prepare(world.running, launch['job'], r=world.stage,
                            **({'_lock_fd': launch['fd']} if launch['fd'] is not None else {}))
  assert reply.get('cancelRequested') or reply['phase'] == 'cancelled'
  assert state['phase'] == 'cancelled'
  assert not (world.stage / git_stage.RECORD).exists()
  assert not (world.stage / git_stage.NEXT).exists()


def test_real_spawn_cancel_and_fresh_job(world):
  proc = git_stage.spawn(world.running, {'branch': 'dev'}, r=world.stage)
  reply = git_stage.cancel(world.stage)
  assert reply.get('cancelRequested') or reply['phase'] == 'cancelled'
  assert proc.wait(timeout=60) == 1
  assert git_stage.read_state(world.stage)['phase'] == 'cancelled'
  assert not (world.stage / git_stage.RECORD).exists()
  # A distinct request after completed cancellation is not permanently poisoned.
  proc = git_stage.spawn(world.running, {'branch': 'dev'}, r=world.stage)
  assert proc.wait(timeout=60) == 0
  assert git_stage.read_state(world.stage)['phase'] == 'ready'


def test_spawn_failure_releases_ownership(world, monkeypatch):
  def fail(*args, **kwargs):
    raise OSError('cannot spawn')
  monkeypatch.setattr(git_stage.subprocess, 'Popen', fail)
  with pytest.raises(OSError):
    git_stage.spawn(world.running, {'branch': 'dev'}, r=world.stage)
  assert not git_stage._locked(world.stage)
  assert git_stage.read_state(world.stage)['reason'] == 'prepareFailed'


@pytest.mark.parametrize('mode', ['preflight', 'copy', 'client'])
def test_lfs_space_failures_are_no_space(rawrepo, tmp_path, monkeypatch, mode):
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path)
  if mode == 'preflight':
    monkeypatch.setattr(git_stage, 'disk_free', lambda path: git_stage.MARGIN)
  elif mode == 'copy':
    def full(*args, **kwargs):
      raise OSError(errno.ENOSPC, 'full')
    monkeypatch.setattr(git_stage.shutil, 'copyfile', full)
  else:
    (trusted / 'lfs.py').write_text('import errno\ndef git(*a,**k): return b""\ndef pull(exclude): raise OSError(errno.ENOSPC,"full")\n')
  with pytest.raises(git_stage.StageFailed) as exc:
    git_stage._lfs(trusted, rawrepo)
  assert exc.value.reason == 'noSpace'


def test_symlink_trusted_client_rejected(rawrepo, tmp_path):
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path)
  client = trusted / 'lfs.py'
  client.rename(trusted / 'real.py')
  client.symlink_to('real.py')
  with pytest.raises(git_stage.StageFailed) as exc:
    git_stage._lfs(trusted, rawrepo)
  assert exc.value.detail == 'trustedClientMissing'


def test_refresh_with_global_git_options_does_not_run(rawrepo, tmp_path):
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path)
  (trusted / 'lfs.py').write_text('''def git(*args, **kwargs):
  raise RuntimeError("refresh escaped")
def pull(exclude):
  assert git("-C", ".", "update-index", "--really-refresh") == b""
  assert git("--literal-pathspecs", "update-index", "--refresh") == b""
''')
  git_stage._lfs(trusted, rawrepo)


def test_optional_unique_cache_not_copied_and_full_boot(world):
  import hashlib
  from openpilot.common.basedir import BASEDIR
  work = world.tmp / 'work'
  optional = work / git_stage.LFS_OPTIONAL
  optional.parent.mkdir(parents=True)
  payloads = [('font.ttf', b'required font'), (git_stage.LFS_OPTIONAL, b'optional big model')]
  for name, payload in payloads:
    oid = hashlib.sha256(payload).hexdigest()
    (work / name).write_text(f'version https://git-lfs.github.com/spec/v1\noid sha256:{oid}\nsize {len(payload)}\n')
    cached = world.running / '.git/lfs/objects' / oid[:2] / oid[2:4] / oid
    cached.parent.mkdir(parents=True, exist_ok=True)
    cached.write_bytes(payload)
  optional_oid = hashlib.sha256(payloads[1][1]).hexdigest()
  (work / '.lfsconfig').write_text('[lfs]\n fetchexclude = *\n')
  g(work, 'add', '.')
  g(work, 'commit', '-qm', 'optional full path')
  g(work, 'push', str(world.tmp / 'origin.git'), 'dev')
  (world.running / 'lfs.py').write_bytes(Path(BASEDIR, 'lfs.py').read_bytes())
  g(world.running, 'config', 'lfs.fetchexclude', git_stage.LFS_OPTIONAL)
  world.ready()
  candidate = world.stage / git_stage.NEXT
  assert (candidate / 'font.ttf').read_bytes() == payloads[0][1]
  assert (candidate / git_stage.LFS_OPTIONAL).read_bytes().startswith(b'version https://git-lfs')
  assert not (candidate / '.git/lfs/objects' / optional_oid[:2] / optional_oid[2:4] / optional_oid).exists()
  assert git_stage.boot(world.running, r=world.stage)
  assert (world.running / 'font.ttf').read_bytes() == payloads[0][1]
  assert (world.running / git_stage.LFS_OPTIONAL).read_bytes().startswith(b'version https://git-lfs')


def test_cancel_at_spawn_admission_gate_survives(world, monkeypatch):
  git_stage.write_state({'phase': 'preparing', 'pid': 999999}, world.stage)
  real = git_stage._request_lock
  replies = []
  @contextlib.contextmanager
  def gate(r):
    if not replies:
      replies.append(None)
      replies[0] = git_stage.cancel(r)
    with real(r):
      yield
  monkeypatch.setattr(git_stage, '_request_lock', gate)
  proc = git_stage.spawn(world.running, {'branch': 'dev'}, r=world.stage)
  assert replies[0]['cancelRequested'] is True
  assert proc.wait(timeout=60) == 1
  assert git_stage.read_state(world.stage)['phase'] == 'cancelled'
  assert not (world.stage / git_stage.RECORD).exists()


def test_space_preflight_without_local_cache(rawrepo, tmp_path, monkeypatch):
  trusted, _, _ = _lfs_fixture(rawrepo, tmp_path, cache=False)
  monkeypatch.setattr(git_stage, 'disk_free', lambda path: git_stage.MARGIN)
  with pytest.raises(git_stage.StageFailed) as exc:
    git_stage._lfs(trusted, rawrepo)
  assert exc.value.reason == 'noSpace'


def test_optional_oid_still_copied_when_required_elsewhere(rawrepo, tmp_path):
  trusted, payload, pointer = _lfs_fixture(rawrepo, tmp_path)
  optional = rawrepo / git_stage.LFS_OPTIONAL
  optional.parent.mkdir(parents=True)
  optional.write_bytes(pointer)
  g(rawrepo, 'add', '.')
  g(rawrepo, 'commit', '-qm', 'shared oid')
  g(trusted, 'config', 'lfs.fetchexclude', git_stage.LFS_OPTIONAL)
  git_stage._lfs(trusted, rawrepo)
  assert (rawrepo / 'model.bin').read_bytes() == payload
  assert optional.read_bytes() == pointer
  assert len(list((rawrepo / '.git/lfs/objects').glob('??/??/*'))) == 1
