"""
Which code this computer runs (2026-12-30: three computers, and nobody could say which). ROS-free.

The repository's .git is read as files (the containers get it read-only at /repo.git: the compose
files), git itself is not needed:

  code_version(git)       ('a20b516', 'main'), ('', '') = not known
  stale_build(git, ws)    whether something was pulled after the last colcon build: new files and
                          messages are not in the build then

telemetry_bridge says it in its log (so it is in every recording) and to the GCS, which says so
when a boat's is not its own.
"""

import os

GIT = '/repo.git'
SHORT = 7


def _text(*path):
    try:
        with open(os.path.join(*path), encoding='utf-8') as f:
            return f.read()
    except (OSError, UnicodeDecodeError):
        return ''


def _time(*path):
    try:
        return os.path.getmtime(os.path.join(*path))
    except OSError:
        return None


def code_version(git=GIT):
    """Return (the commit's first digits, the branch) checked out; '' = not known."""
    head = _text(git, 'HEAD').strip()
    if not head.startswith('ref: '):
        return head[:SHORT], ''                   # a commit checked out by itself
    ref = head[len('ref: '):]
    commit = _text(git, *ref.split('/')).strip()
    if not commit:                                # refs that git has packed
        for line in _text(git, 'packed-refs').splitlines():
            if line.endswith(' ' + ref):
                commit = line.split()[0]
    return commit[:SHORT], ref.partition('refs/heads/')[2]


def stale_build(git=GIT, ws='/ws', package='usv_nodes'):
    """Return whether the code moved (git pull) after the last colcon build; None = not known."""
    moved = _time(git, 'logs', 'HEAD')
    built = _time(ws, 'build', package, 'colcon_build.rc')
    return None if moved is None or built is None else moved > built


def describe(git=GIT):
    commit, branch = code_version(git)
    if not commit:
        return 'not known (no /repo.git: docker compose up -d)'
    return commit + (f' ({branch})' if branch else '')
