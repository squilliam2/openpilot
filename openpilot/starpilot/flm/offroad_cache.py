"""Small, user-owned immutable assessment cache; contains NO live authority."""

import base64
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile
import zlib

MAX_DOCUMENT = 4 * 1024 * 1024
# A long recording can cross the physical document limit on window evidence
# alone. Keep its canonical SHA and all evidence, with bounded inflation only
# for worker reports. Plain documents, indexes and total disk limits stay put.
MAX_REPORT = 2 * MAX_DOCUMENT
_REPORT_KINDS = ('completed_assessment', 'partial_assessment', 'identity_review', 'next_drive_trial', 'next_drive_outcome')
_PACKED = b'{"flm_zlib_v1":"'
MAX_FILES = 128
MAX_TOTAL = 64 * 1024 * 1024
MAX_CHECKPOINTS = 8
MAX_CHECKPOINT_BYTES = 32768
MAX_REVIEWS_BYTES = 16 * 1024 * 1024
MAX_HISTORICAL_BYTES = 2 * 1024 * 1024
MAX_HISTORICAL_REVIEWS = 512


def _pairs(rows):
  result = {}
  for key, value in rows:
    if key in result:
      raise ValueError('Duplicate cache field')
    result[key] = value
  return result


def _report(value):
  body = value.get('assessment') if type(value) is dict and value.get('kind') in _REPORT_KINDS else None
  return (type(body) is dict and type(body.get('version')) is int and body['version'] == 1
          and type(body.get('route')) is dict and type(body.get('groups')) is list and type(body.get('counts')) is dict)


def _pack(raw):
  if len(raw) <= MAX_DOCUMENT:
    return raw
  packed = _PACKED + base64.b64encode(zlib.compress(raw, 6)) + b'"}'
  if len(packed) > MAX_DOCUMENT:
    raise ValueError('Assessment document bound')
  return packed


def _unpack(raw):
  if not raw.startswith(_PACKED) or not raw.endswith(b'"}'):
    raise ValueError('Assessment content changed')
  data = raw[len(_PACKED):-2]
  try:
    packed = base64.b64decode(data, validate=True)
    stream = zlib.decompressobj()
    body = stream.decompress(packed, MAX_REPORT + 1)
  except (ValueError, zlib.error) as error:
    raise ValueError('Invalid packed assessment') from error
  if (not MAX_DOCUMENT < len(body) <= MAX_REPORT or not stream.eof or stream.unused_data or stream.unconsumed_tail
      or base64.b64encode(packed) != data):
    raise ValueError('Invalid packed assessment')
  return body


def directory_for_params(params):
  """Persistent user-owned cache, isolated by the actual Params namespace."""
  namespace = Path(params.get_param_path('AutomaticSteeringProfiles')).parent.resolve(strict=True)
  info = namespace.stat()
  if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid():
    raise ValueError('Actual Params namespace must belong to the runtime user')
  identity = hashlib.sha256(os.fsencode(namespace)).hexdigest()[:24]
  return namespace.parent / ('.flm-offroad-' + identity)


def _historical_review(entry):
  """Keep only the recorded drive's own, source-bound suggestions for display."""
  from openpilot.starpilot.flm.offroad_route import LOCAL_ID
  from openpilot.starpilot.flm.offroad_store import MAX_ROUTE_STEP, RouteScope
  from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds

  result, binding = entry['result'], entry['binding']
  record = binding['assessment']
  scope = RouteScope(**record['current_scope']).validate()
  receipt = record['route']
  route = result['completed_route']
  partial = binding['kind'] == 'partial_assessment'
  stamp = 'last_intact_wall_ns' if partial else 'completed_wall_ns'
  vehicle = record.get('vehicle', result.get('vehicle'))
  settings = record.get('review_settings_sha256')
  digests = [result['source_sha256'], result['assessment_sha256']]
  if settings is not None:
    digests.append(settings)
  if (binding['kind'] not in ('completed_assessment', 'partial_assessment') or result['partial_drive'] is not partial
      or not LOCAL_ID.fullmatch(route) or receipt['route_id'] != route or receipt['source_sha256'] != result['source_sha256']
      or receipt['cp_sha256'] != scope.cp_sha256 or type(receipt[stamp]) is not int or not 0 < receipt[stamp] < 2**63
      or any(type(d) is not str or len(d) != 64 or d.strip('0123456789abcdef') for d in digests)
      or (vehicle is not None and (type(vehicle) is not str or not 0 < len(vehicle) <= 128 or result.get('vehicle', vehicle) != vehicle))):
    raise ValueError('Inconsistent historical review source')

  rows = result['drive_recommendations']
  if type(rows) is not list or len(rows) > len(ROUTE_NAMES):
    raise ValueError('Invalid historical review rows')
  saved = []
  seen = set()
  for row in rows:
    name = row['parameter']
    if name not in ROUTE_NAMES or name in seen:
      raise ValueError('Invalid historical coordinate')
    seen.add(name)
    base, target, count, reason = row.get('baseline'), row.get('target'), row.get('whole_windows'), row.get('reason')
    low, high = route_bounds(name)
    if (type(base) in (float, int) and type(target) in (float, int) and low <= base <= high and low <= target <= high
        and 1e-12 < abs(target - base) <= MAX_ROUTE_STEP + 1e-12 and type(count) is int and 0 < count < 2**63
        and type(reason) is str and 0 < len(reason) <= 240 and reason not in (
          'conflicting_recorded_candidates', 'heldout_profile_does_not_support_training_step', 'controller_checks_did_not_support_change')):
      saved.append({'parameter': name, 'baseline': base, 'target': target, 'whole_windows': count, 'reason': reason})
  if not saved:
    return None
  vote = {k: result[k] for k in ('vehicle', 'completed_route', 'source_sha256', 'assessment_sha256', 'partial_drive') if k in result}
  vote['drive_recommendations'] = saved
  proof = {k: record[k] for k in ('current_scope', 'review_settings_sha256', 'vehicle') if k in record}
  proof['route'] = {k: receipt[k] for k in ('route_id', 'source_sha256', 'cp_sha256', stamp)}
  if receipt.get('truncated_tail') is True:
    proof['route']['truncated_tail'] = True
  return {'result': vote, 'binding': {'kind': binding['kind'], 'assessment': proof}}


def review_for_checkpoint(fingerprint, result):
  """Prefer exact findings to duplicate display data in a large rolling checkpoint."""
  def fits():
    # Reserve the optional review revision before signing the compact result.
    value = {'input_fingerprint': fingerprint, 'result': dict(result, review_revision='0' * 64)}
    return len(json.dumps(value, separators=(',', ':'), allow_nan=False).encode()) <= MAX_CHECKPOINT_BYTES

  if fits():
    return result
  # The full, source-bound assessment and drive votes remain unchanged. Galaxy
  # only shows the first 16 omissions and uses recommendations over legacy rows.
  result = dict(result)
  if len(result.get('omitted_segments', ())) > 16:
    result['omitted_segments'] = result['omitted_segments'][:16]
    if fits():
      return result
  if 'recommendations' in result and result.get('suggestions'):
    result.pop('suggestions')
    if fits():
      return result
  result.pop('recorded_tracking', None)
  return result


class AssessmentCache:
  def __init__(self, directory, *, create=True):
    self.directory = Path(directory)
    if create:
      self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    self._owned()

  def _owned(self):
    s = self.directory.lstat()
    if not stat.S_ISDIR(s.st_mode) or s.st_uid != os.geteuid() or s.st_mode & 0o022:
      raise ValueError('Private assessment directory ownership changed')

  def _read(self, name, maximum=MAX_DOCUMENT):
    self._owned()
    fd = os.open(self.directory / name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
      before = os.fstat(fd)
      if not stat.S_ISREG(before.st_mode) or before.st_uid != os.geteuid() or before.st_mode & 0o022 or not 0 < before.st_size <= maximum:
        raise ValueError('Invalid assessment cache file')
      raw = os.read(fd, maximum + 1)
      after = os.fstat(fd)
      if (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns) != (after.st_dev, after.st_ino, after.st_size, after.st_mtime_ns) or len(
        raw
      ) != before.st_size:
        raise ValueError('Assessment cache changed')
    finally:
      os.close(fd)
    return raw

  def _content(self, digest):
    if type(digest) is not str or len(digest) != 64 or digest.strip('0123456789abcdef'):
      raise ValueError('Exact assessment hash required')
    raw = self._read(digest + '.json')
    if hashlib.sha256(raw).hexdigest() == digest:
      return raw
    body = _unpack(raw)
    if hashlib.sha256(body).hexdigest() != digest:
      raise ValueError('Assessment content changed')
    return body

  def get(self, digest):
    raw = self._content(digest)
    value = json.loads(raw, object_pairs_hook=_pairs)
    if len(raw) > MAX_DOCUMENT and not _report(value):
      raise ValueError('Invalid packed assessment')
    if type(value) is not dict:
      raise ValueError('Assessment object required')
    return value

  def _write(self, name, raw, *, maximum=MAX_DOCUMENT):
    self._owned()
    if not 0 < len(raw) <= maximum:
      raise ValueError('Assessment document bound')
    temporary = None
    try:
      fd, temporary = tempfile.mkstemp(prefix='.assessment-', dir=self.directory)
      with os.fdopen(fd, 'wb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
      self._owned()
      os.replace(temporary, self.directory / name)
      fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
      try:
        os.fsync(fd)
      finally:
        os.close(fd)
    finally:
      if temporary is not None:
        Path(temporary).unlink(missing_ok=True)

  def put(self, value):
    raw = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if len(raw) > MAX_DOCUMENT and (len(raw) > MAX_REPORT or not _report(value)):
      raise ValueError('Assessment document bound')
    digest = hashlib.sha256(raw).hexdigest()
    if (self.directory / (digest + '.json')).exists():
      if self._content(digest) != raw:
        raise ValueError('Assessment hash collision')
      return digest
    stored = _pack(raw)
    self._capacity(len(stored))
    self._write(digest + '.json', stored)
    return digest

  def _capacity(self, size, files=1):
    total = count = 0
    for p in self.directory.iterdir():
      if p.name in ('latest.json', 'inputs.json', 'reviewed-inputs.json', 'route-reviews.json', 'historical-reviews.json',
                    'steering-observations.json', 'steering-intervals.json', 'last-display.json', 'older-inputs.json'):
        continue
      if not p.name.endswith('.json'):
        raise ValueError('Unexpected assessment directory contents')
      s = p.lstat()
      if not stat.S_ISREG(s.st_mode) or s.st_uid != os.geteuid():
        raise ValueError('Foreign assessment file')
      total += s.st_size
      # Consumed-start markers must survive retirement; they are not assessments.
      count += not (p.name.startswith('trial-') and len(p.name) == 75 and not p.name[6:-5].strip('0123456789abcdef'))
    if count + files > MAX_FILES or total + size > MAX_TOTAL:
      raise ValueError('Assessment cache full')

  def retire(self, protected, *, authorized):
    """Parked-only retirement of unreferenced derived documents, never trial claims."""
    self._owned()
    try:
      self._capacity(4 * MAX_DOCUMENT, files=4)
      return 0
    except ValueError as error:
      if str(error) != 'Assessment cache full':
        raise
    for digest in protected:
      self.get(digest)
    documents = {}
    for path in self.directory.iterdir():
      if len(path.name) == 69 and path.suffix == '.json' and not path.stem.strip('0123456789abcdef'):
        documents[path.stem] = path.lstat()

    # A recording may hold hundreds of thousands of scalar observations.
    # Retain just the matching document names, not a temporary set per leaf.
    def collect(value, found):
      if type(value) is str:
        if value in documents:
          found.add(value)
      elif type(value) is dict:
        for item in value.values():
          collect(item, found)
      elif type(value) is list:
        for item in value:
          collect(item, found)

    def references(value):
      found = set()
      collect(value, found)
      return found

    keep = references(list(protected)) | references(self.checkpoints())
    # Keep recent reports available even if newer resource failures filled the checkpoints.
    ordered = sorted(documents, key=lambda name: (documents[name].st_mtime_ns, name), reverse=True)
    keep.update(ordered[:MAX_CHECKPOINTS])
    pending = list(keep)
    while pending:
      linked = references(self.get(pending.pop())) - keep
      keep.update(linked)
      pending.extend(linked)
    removed = 0
    for digest in reversed(ordered):
      try:
        self._capacity(4 * MAX_DOCUMENT, files=4)
        break
      except ValueError as error:
        if str(error) != 'Assessment cache full':
          raise
      if digest in keep:
        continue
      self.get(digest)  # Only retire intact immutable documents.
      if not authorized():
        raise ValueError('Assessment retirement no longer permitted')
      self._owned()
      path = self.directory / (digest + '.json')
      current, before = path.lstat(), documents[digest]
      fields = ('st_dev', 'st_ino', 'st_mode', 'st_uid', 'st_size', 'st_mtime_ns')
      if any(getattr(current, field) != getattr(before, field) for field in fields):
        raise ValueError('Assessment changed before retirement')
      path.unlink()
      removed += 1
    if removed:
      fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
      try:
        os.fsync(fd)
      finally:
        os.close(fd)
    self._capacity(4 * MAX_DOCUMENT, files=4)
    return removed

  def claim_trial(self, digest, session):
    """Durably consume one provisional start; any previous claim refuses."""
    if (
      type(digest) is not str
      or len(digest) != 64
      or digest.strip('0123456789abcdef')
      or type(session) is not str
      or len(session) != 32
      or session.strip('0123456789abcdef')
    ):
      raise ValueError('Exact trial analysis and source session required')
    self._owned()
    name = 'trial-' + digest + '.json'
    raw = json.dumps({'analysis_sha256': digest, 'vehicle_session': session}, sort_keys=True, separators=(',', ':')).encode()
    if os.path.lexists(self.directory / name):
      return False
    self._capacity(len(raw), files=0)
    try:
      fd = os.open(self.directory / name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    except FileExistsError:
      return False
    # An interrupted/partial claim deliberately remains consumed.
    with os.fdopen(fd, 'wb') as stream:
      stream.write(raw)
      stream.flush()
      os.fsync(stream.fileno())
    fd = os.open(self.directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)
    return self._read(name) == raw

  @staticmethod
  def _checkpoint(value):
    if (
      type(value) is not dict
      or set(value) != {'input_fingerprint', 'result'}
      or type(value['input_fingerprint']) is not str
      or len(value['input_fingerprint']) != 64
      or value['input_fingerprint'].strip('0123456789abcdef')
      or type(value['result']) is not dict
      or any(type(value['result'].get(k)) is not str or len(value['result'][k]) > 512 for k in ('status', 'reason'))
    ):
      raise ValueError('Invalid completed-drive checkpoint')
    return value

  def latest(self):
    try:
      return self._checkpoint(json.loads(self._read('latest.json', MAX_CHECKPOINT_BYTES), object_pairs_hook=_pairs))
    except FileNotFoundError:
      return None

  def checkpoints(self):
    try:
      rows = json.loads(self._read('inputs.json', MAX_CHECKPOINTS * MAX_CHECKPOINT_BYTES + 32), object_pairs_hook=_pairs)
    except FileNotFoundError:
      rows = []
    if type(rows) is not list or len(rows) > MAX_CHECKPOINTS:
      raise ValueError('Bounded completed-drive history required')
    rows = [self._checkpoint(row) for row in rows]
    if len({row['input_fingerprint'] for row in rows}) != len(rows):
      raise ValueError('Duplicate completed-drive fingerprint')
    latest = self.latest()
    if latest is not None:
      rows = [row for row in rows if row['input_fingerprint'] != latest['input_fingerprint']] + [latest]
    return rows[-MAX_CHECKPOINTS:]

  def checkpoint(self, value):
    self._checkpoint(value)
    raw = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if len(raw) > MAX_CHECKPOINT_BYTES and 'review_revision' in value['result']:
      # Optional failed-drive display data cannot crowd out the actual checkpoint.
      value = dict(value, result={k: v for k, v in value['result'].items() if k not in ('pending_review', 'review_revision')})
      raw = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if len(raw) > MAX_CHECKPOINT_BYTES:
      raise ValueError('Assessment checkpoint bound')
    rows = [row for row in self.checkpoints() if row['input_fingerprint'] != value['input_fingerprint']] + [value]
    self._write('inputs.json', json.dumps(rows[-MAX_CHECKPOINTS:], sort_keys=True, separators=(',', ':'), allow_nan=False).encode())
    self._write('latest.json', raw)

  def route_reviews(self, *, maximum=MAX_REVIEWS_BYTES):
    """Compact original votes and bindings. Never a native assessment or a trial receipt."""
    from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES

    try:
      raw = self._read('route-reviews.json', min(maximum, MAX_REVIEWS_BYTES))
    except FileNotFoundError:
      return {}
    wrapper = json.loads(raw, object_pairs_hook=_pairs)
    if type(wrapper) is not dict or type(wrapper.get('reviews')) is not dict or len(wrapper['reviews']) > MAX_ROOT_ENTRIES:
      raise ValueError('Invalid route reviews')
    encoded = json.dumps(wrapper['reviews'], sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if hashlib.sha256(encoded).hexdigest() != wrapper.get('sha256'):
      raise ValueError('Route review history changed')
    return wrapper['reviews']

  def historical_reviews(self):
    """Displaced per-controller display records. Never a source for current review or acceptance."""
    try:
      raw = self._read('historical-reviews.json', MAX_HISTORICAL_BYTES)
    except FileNotFoundError:
      return {}
    try:
      wrapper = json.loads(raw, object_pairs_hook=_pairs)
      reviews = wrapper['reviews']
      if type(reviews) is not dict or len(reviews) > MAX_HISTORICAL_REVIEWS:
        raise ValueError('Historical review count bound')
      encoded = json.dumps(reviews, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
      if hashlib.sha256(encoded).hexdigest() != wrapper['sha256']:
        raise ValueError('Historical review history changed')
      for digest, entry in reviews.items():
        if digest != entry['result']['assessment_sha256'] or _historical_review(entry) != entry:
          raise ValueError('Inconsistent historical review')
      return reviews
    except (AttributeError, KeyError, TypeError, OverflowError, RecursionError) as exc:
      raise ValueError('Invalid historical reviews') from exc

  def _keep_historical_review(self, route, old, current):
    from openpilot.starpilot.flm.offroad_store import RouteScope

    previous = old['binding']['assessment']['current_scope']
    if previous['controller_revision'] == current['controller_revision'] or not old['result']['drive_recommendations']:
      return
    scope = RouteScope(**current).validate()
    entry = _historical_review(old)
    if entry is None or entry['result']['completed_route'] != route:
      return
    retained = entry['binding']['assessment']
    if scope.cp_sha256 != previous['cp_sha256'] or scope.reset_generation != previous['reset_generation']:
      return
    digest = entry['result']['assessment_sha256']
    # Compact route bindings survive ordinary retirement. When the original is still
    # present, a corrupt document or a contradictory binding disqualifies the copy.
    try:
      document = self.get(digest)
    except FileNotFoundError:
      pass
    else:
      original = document['assessment']
      if (document['kind'] != entry['binding']['kind'] or any(original.get(k) != v for k, v in retained.items() if k != 'route')
          or any(original['route'].get(k) != v for k, v in retained['route'].items())):
        return
    history = self.historical_reviews()
    if digest in history:
      return
    candidates = {k: v for k, v in history.items() if v['result']['completed_route'] != route
                  or v['binding']['assessment']['current_scope'] != previous}
    candidates[digest] = entry

    def order(key):
      receipt = candidates[key]['binding']['assessment']['route']
      return receipt.get('completed_wall_ns', receipt.get('last_intact_wall_ns')), key

    kept = {}
    remaining = MAX_HISTORICAL_BYTES - 128
    for key in sorted(candidates, key=order, reverse=True)[:MAX_HISTORICAL_REVIEWS]:
      size = len(json.dumps({key: candidates[key]}, sort_keys=True, separators=(',', ':'), allow_nan=False).encode())
      if size <= remaining:
        kept[key] = candidates[key]
        remaining -= size
    if kept == history or digest not in kept:
      return
    encoded = json.dumps(kept, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    raw = b'{"sha256":"' + hashlib.sha256(encoded).hexdigest().encode() + b'","reviews":' + encoded + b'}'
    self._write('historical-reviews.json', raw, maximum=MAX_HISTORICAL_BYTES)

  def remember_review(self, result):
    from openpilot.starpilot.flm.offroad_route import LOCAL_ID
    from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES

    route = result.get('completed_route')
    if (type(route) is not str or not LOCAL_ID.fullmatch(route) or 'drive_recommendations' not in result
        or result.get('route_skipped') or 'assessment_sha256' not in result):
      return
    doc = self.get(result['assessment_sha256'])
    if doc.get('kind') not in ('partial_assessment', 'completed_assessment'):
      return
    assessment = doc['assessment']
    receipt = assessment['route']
    partial = doc['kind'] == 'partial_assessment'
    if (receipt['route_id'] != route or receipt['source_sha256'] != result['source_sha256']
        or partial != bool(result.get('partial_drive')) or 'current_scope' not in assessment):
      return
    reviews = self.route_reviews()
    old = reviews.get(route)
    if old and partial and (not old['result']['partial_drive'] or
        old['binding']['assessment']['route']['last_intact_wall_ns'] > receipt['last_intact_wall_ns']):
      return
    fields = ('current_scope', 'vehicle', 'review_settings_sha256', 'recommendation_policy', 'steering_calibration', 'wander_coordinates',
              'straight_conflicts', 'wander_bands')
    from openpilot.starpilot.flm.review_settings import review_evidence_bounds
    binding = {k: assessment[k] for k in fields if k in assessment}
    binding['first_evidence_ns'], binding['last_evidence_ns'] = review_evidence_bounds(assessment)
    binding['route'] = {k: receipt[k] for k in ('route_id', 'source_sha256', 'cp_sha256', 'completed_wall_ns', 'last_intact_wall_ns') if k in receipt}
    if receipt.get('truncated_tail') is True:
      binding['route']['truncated_tail'] = True
    if binding['current_scope'].get('controller_mode') == 'sonata' and receipt.get('segments'):
      # The full assessment ages out. Keep only the original digests for de-duplicating
      # automatic votes, never for reconstructing or authorizing a steering command.
      from openpilot.starpilot.flm.offroad_route import original_segment_hashes

      intact = receipt.get('decoded_segments') if partial else None
      hashes = original_segment_hashes(receipt['segments'], intact=intact)
      if hashes:
        binding['route']['segment_hashes'] = sorted(hashes)
    vote = {k: result[k] for k in ('vehicle', 'completed_route', 'source_sha256', 'assessment_sha256') if k in result}
    vote.update(partial_drive=partial, drive_recommendations=result['drive_recommendations'])
    reviews[route] = {'result': vote, 'binding': {'kind': doc['kind'], 'assessment': binding}}
    if len(reviews) > MAX_ROOT_ENTRIES:
      raise ValueError('Route review count bound')
    encoded = json.dumps(reviews, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    if len(encoded) + 128 > MAX_REVIEWS_BYTES:
      # Existing reviews take precedence over this optional index. Older votes whose
      # provenance ages out remain visible and cannot authorize an automatic trial.
      for review in reviews.values():
        review['binding']['assessment']['route'].pop('segment_hashes', None)
      encoded = json.dumps(reviews, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    raw = b'{"sha256":"' + hashlib.sha256(encoded).hexdigest().encode() + b'","reviews":' + encoded + b'}'
    if old:
      try:
        self._keep_historical_review(route, old, binding['current_scope'])
      except (OSError, ValueError, TypeError, KeyError, AttributeError, RecursionError, OverflowError):
        pass  # A missing or damaged optional display archive cannot prevent an active assessment.
    self._write('route-reviews.json', raw, maximum=MAX_REVIEWS_BYTES)

  def review_document(self, digest):
    """Galaxy may check a compact source binding after the full analysis ages out."""
    try:
      return self.get(digest)
    except FileNotFoundError:
      for item in self.route_reviews().values():
        if item['result']['assessment_sha256'] == digest:
          binding = item['binding']
          # Reuse the original bounds after the full assessment has aged out.
          proof = binding['assessment']
          return dict(binding, compact_bounds=(proof.get('first_evidence_ns', 0), proof.get('last_evidence_ns', 0)))
      raise

  def reviewed_inputs(self, *, older=False):
    from openpilot.starpilot.flm.offroad_route import LOCAL_ID
    from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES

    try:
      entries = json.loads(self._read('older-inputs.json' if older else 'reviewed-inputs.json', MAX_ROOT_ENTRIES * 100), object_pairs_hook=_pairs)
    except FileNotFoundError:
      return {}
    if (type(entries) is not dict or len(entries) > MAX_ROOT_ENTRIES
        or any(not LOCAL_ID.fullmatch(route) or type(digest) is not str or len(digest) != 64
               or digest.strip('0123456789abcdef') for route, digest in entries.items())):
      raise ValueError('Invalid reviewed-drive inventory')
    return entries

  def mark_reviewed(self, entries, *, older=False):
    from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES

    raw = json.dumps(entries, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    self._write('older-inputs.json' if older else 'reviewed-inputs.json', raw, maximum=MAX_ROOT_ENTRIES * 100)


def trial_origin(cache, digest):
  for _ in range(8):
    value = cache.get(digest)
    if value.get('kind') == 'next_drive_trial':
      return digest, value
    if value.get('kind') != 'next_drive_outcome':
      break
    digest = value['trial_analysis_sha256']
  raise ValueError('Bounded original next-drive trial lineage required')


def trial_document(cache, digest):
  return trial_origin(cache, digest)[1]

