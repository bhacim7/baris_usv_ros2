"""Tests for which code runs (usv_core.version)."""

import os

from usv_core import version

A, B = 'a20b5160' + '0' * 32, 'b17b4790' + '1' * 32


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def test_a_branch_a_packed_branch_and_a_commit_by_itself(tmp_path):
    git = str(tmp_path)
    assert version.code_version(git) == ('', '')
    assert version.describe(git).startswith('not known')
    write(tmp_path / 'HEAD', 'ref: refs/heads/main\n')
    write(tmp_path / 'packed-refs', f'# pack-refs with: peeled\n{B} refs/heads/main\n')
    assert version.code_version(git) == ('b17b479', 'main')
    write(tmp_path / 'refs' / 'heads' / 'main', A + '\n')        # the loose one is the newer
    assert version.code_version(git) == ('a20b516', 'main')
    assert version.describe(git) == 'a20b516 (main)'
    write(tmp_path / 'HEAD', B + '\n')
    assert version.code_version(git) == ('b17b479', '')


def test_pulled_after_the_build(tmp_path):
    git, ws = tmp_path / 'git', tmp_path / 'ws'
    assert version.stale_build(str(git), str(ws)) is None
    write(git / 'logs' / 'HEAD', '')
    write(ws / 'build' / 'usv_nodes' / 'colcon_build.rc', '0')
    os.utime(git / 'logs' / 'HEAD', (100, 100))
    os.utime(ws / 'build' / 'usv_nodes' / 'colcon_build.rc', (200, 200))
    assert version.stale_build(str(git), str(ws)) is False
    os.utime(git / 'logs' / 'HEAD', (300, 300))
    assert version.stale_build(str(git), str(ws)) is True
