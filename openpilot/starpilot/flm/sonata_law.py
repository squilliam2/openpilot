"""Which Sonata steering law drove a recording.

The controller revision in the log changes with every software update, and most updates leave the Sonata's steering alone: those
drives keep counting. A change in the Sonata's own steering files (constants, policy, lane damping) makes the car steer
differently, so the law gets its own name at the end of the revision. Drives with another name, or from before laws were
named, cannot qualify or confirm an automatic change. The parked review can separately show original proposals
from a named version when the recorded numeric settings match.
"""
from functools import cache
import hashlib
from pathlib import Path

MARK = ':sonata-'


@cache
def current_law(lateral=None):
  lateral = Path(__file__).resolve().parents[1] / 'lateral' if lateral is None else Path(lateral)
  # sonata_hybrid_* is StarPilot's own controller, a different mode.
  paths = [path for path in sorted(lateral.glob('sonata_*.py')) if not path.name.startswith('sonata_hybrid_')]
  if not 1 <= len(paths) <= 32:
    raise ValueError('Sonata steering sources required')
  result = hashlib.sha256()
  for path in paths:
    result.update(path.name.encode())
    result.update(hashlib.sha256(path.read_bytes()).digest())
  return result.hexdigest()[:16]


def named(revision, mode):
  return revision + MARK + current_law() if mode == 'sonata' else revision


def recorded_law(revision):
  """Empty for a log from before laws were named."""
  return revision.partition(MARK)[2] if type(revision) is str else ''


def other_law(group, scope):
  """True when these windows were steered by another Sonata law than the one the review is for.

  A drive without any steering metadata names no law. Its findings stay what they were: shown, never automatic.
  """
  if type(scope) is not dict or scope.get('controller_mode') != 'sonata':
    return False
  metadata = group.get('original_metadata')
  laws = group.get('sonata_laws', ()) if metadata is None else (recorded_law(metadata.get('controller_revision')),)
  return any(law != recorded_law(scope.get('controller_revision')) for law in laws)


def other_law_drive(assessment, scope):
  """True when nothing in this drive or segment was steered by the present Sonata law."""
  own = getattr(assessment, 'single_drive', None) or assessment
  groups = (*own.groups, *own.diagnostic_groups)
  return bool(groups) and all(other_law(group, scope) for group in groups)
