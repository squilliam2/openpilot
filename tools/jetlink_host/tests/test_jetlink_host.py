"""The laptop-side Jetlink scripts, run against a fake sysfs and fake tools."""
import json
import os
import re
import shutil
import signal
import subprocess
import time
from pathlib import Path

import pytest

LINUX = Path(__file__).resolve().parents[1] / 'linux'
WINDOWS = Path(__file__).resolve().parents[1] / 'windows'


def write(path: Path, text: str, mode: int = 0o644) -> Path:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(text)
  path.chmod(mode)
  return path


def plug(usb: Path, name: str, vid: str, pid: str):
  write(usb / name / 'idVendor', vid + '\n')
  write(usb / name / 'idProduct', pid + '\n')


def now() -> float:
  """Wall-clock seconds: file times and /proc's btime are in these."""
  return time.time()  # noqa: TID251


def age(path: Path, seconds: float):
  t = now() - seconds
  os.utime(path, (t, t))


def wait_for(check, timeout=5.0):
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    if check():
      return True
    time.sleep(0.05)
  return check()


@pytest.fixture
def keepawake(tmp_path):
  usb = tmp_path / 'usb'
  usb.mkdir()
  holds = tmp_path / 'holds'
  # stands in for systemd-inhibit: records its arguments while it holds
  inhibit = write(tmp_path / 'inhibit', f'''#!/usr/bin/env bash
echo "$@" > {holds}
trap 'rm -f {holds}; kill $!; exit 0' TERM
sleep 1000 & wait
''', 0o755)
  env = dict(os.environ, JETLINK_SYS_USB=str(usb), JETLINK_INHIBIT=str(inhibit),
             JETLINK_AWAKE_POLL_S='0.1', JETLINK_AWAKE_GRACE_S='2')  # whole seconds: 1-2 s
  proc = subprocess.Popen([str(LINUX / 'jetlink-keepawake')], env=env, stdout=subprocess.PIPE, text=True)
  yield usb, holds, proc
  proc.send_signal(signal.SIGTERM)
  proc.wait(timeout=5)


def test_keepawake_holds_lid_and_sleep_while_the_comma_is_plugged_in(keepawake):
  usb, holds, proc = keepawake
  plug(usb, '1-1', '046d', 'c52b')  # some mouse
  time.sleep(0.4)
  assert not holds.exists()

  plug(usb, '2-1', '1209', '0001')
  assert wait_for(holds.exists)
  args = holds.read_text()
  assert '--what=sleep:idle:handle-lid-switch' in args and '--mode=block' in args


def test_keepawake_lets_go_only_after_the_grace_period(keepawake):
  usb, holds, proc = keepawake
  plug(usb, '2-1', '1209', '0001')
  assert wait_for(holds.exists)
  for f in (usb / '2-1').iterdir():
    f.unlink()
  (usb / '2-1').rmdir()
  time.sleep(0.5)
  assert holds.exists(), 'a comma that drops off the bus briefly keeps the laptop awake'
  assert wait_for(lambda: not holds.exists(), timeout=4)


def test_keepawake_releases_on_stop(keepawake):
  usb, holds, proc = keepawake
  plug(usb, '2-1', '1209', '0001')
  assert wait_for(holds.exists)
  proc.send_signal(signal.SIGTERM)
  proc.wait(timeout=5)
  assert wait_for(lambda: not holds.exists())


def perf(tmp_path, action, **env):
  # no server: stop asks systemctl for one, which here says there is none
  run_env = dict(os.environ, JETLINK_PERF_STATE_DIR=str(tmp_path / 'run'), JETLINK_SYS_CPU=str(tmp_path / 'cpu'),
                 JETLINK_PLATFORM_PROFILE_FILE=str(tmp_path / 'platform_profile'), JETLINK_SYSTEMCTL='true')
  run_env.update(env)
  return subprocess.run([str(LINUX / 'jetlink-host-perf'), action], env=run_env, check=True, capture_output=True, text=True)


def test_host_perf_sets_and_puts_back(tmp_path):
  cpu = tmp_path / 'cpu'
  epp = [write(cpu / 'cpufreq' / f'policy{i}' / 'energy_performance_preference', 'balance_power\n') for i in range(2)]
  fast = write(cpu / 'cpu0' / 'cpuidle' / 'state1' / 'latency', '2\n')
  slow = write(cpu / 'cpu0' / 'cpuidle' / 'state3' / 'latency', '250\n')
  write(fast.parent / 'disable', '0\n')
  write(slow.parent / 'disable', '0\n')
  profile = write(tmp_path / 'platform_profile', 'balanced\n')
  write(tmp_path / 'platform_profile_choices', 'low-power balanced performance\n')

  # by default: only the preference, never the power limit
  perf(tmp_path, 'start')
  assert all(f.read_text() == 'performance\n' for f in epp)
  assert profile.read_text() == 'balanced\n'
  assert (slow.parent / 'disable').read_text() == '0\n'
  perf(tmp_path, 'start')  # a second start keeps the first saved values
  perf(tmp_path, 'stop')
  assert all(f.read_text() == 'balance_power\n' for f in epp)

  perf(tmp_path, 'start', JETLINK_PERF_PLATFORM_PROFILE='performance', JETLINK_PERF_MAX_CSTATE_US='100')
  assert profile.read_text() == 'performance\n'
  assert (slow.parent / 'disable').read_text() == '1\n'
  assert (fast.parent / 'disable').read_text() == '0\n'
  perf(tmp_path, 'stop')
  assert profile.read_text() == 'balanced\n'
  assert (slow.parent / 'disable').read_text() == '0\n'
  assert all(f.read_text() == 'balance_power\n' for f in epp)


def test_host_perf_ignores_a_profile_the_laptop_lacks(tmp_path):
  profile = write(tmp_path / 'platform_profile', 'balanced\n')
  write(tmp_path / 'platform_profile_choices', 'quiet balanced\n')
  out = perf(tmp_path, 'start', JETLINK_PERF_PLATFORM_PROFILE='performance').stdout
  assert profile.read_text() == 'balanced\n'
  assert 'has no' in out


def test_install_and_uninstall(tmp_path):
  calls = tmp_path / 'systemctl.log'
  systemctl = write(tmp_path / 'systemctl', f'''#!/usr/bin/env bash
echo "$@" >> {calls}
case "$1" in is-enabled|is-active) exit 0 ;; esac
''', 0o755)
  env = dict(os.environ, JETLINK_HOST_ROOT=str(tmp_path / 'root'), JETLINK_SYSTEMCTL=str(systemctl))
  # the installer re-runs itself under sudo unless it is root; the container runs tests as root
  if os.geteuid() != 0:
    pytest.skip('needs root to run without sudo')
  subprocess.run([str(LINUX / 'install.sh')], env=env, check=True, capture_output=True, text=True)
  root = tmp_path / 'root'
  dropin = root / 'etc/systemd/system/jetlink-server.service.d/60-starpilot-host.conf'
  assert 'Nice=-10' in dropin.read_text()
  assert 'Environment=JETLINK_TRT_SPLIT=1' in dropin.read_text()
  assert 'jetlink-host-perf watch' in (root / 'etc/systemd/system/jetlink-host-perf.service').read_text()
  assert os.access(root / 'usr/local/libexec/starpilot-jetlink/jetlink-keepawake', os.X_OK)
  settings = root / 'etc/jetlink/starpilot-host.env'
  assert 'JETLINK_AWAKE_GRACE_S=900' in settings.read_text()
  log = calls.read_text()
  assert 'enable jetlink-host-perf.service' in log
  assert 'restart jetlink-server.service' in log

  settings.write_text('JETLINK_AWAKE_GRACE_S=60\n')
  subprocess.run([str(LINUX / 'install.sh')], env=env, check=True, capture_output=True)
  assert settings.read_text() == 'JETLINK_AWAKE_GRACE_S=60\n', 'your settings are never overwritten'

  subprocess.run([str(LINUX / 'install.sh'), '--uninstall'], env=env, check=True, capture_output=True)
  assert not dropin.exists()
  assert not (root / 'usr/local/libexec/starpilot-jetlink').exists()
  assert settings.exists()


def unit_settings(path: Path) -> dict[str, list[str]]:
  """key -> values of a systemd unit or drop-in, comments left out."""
  out: dict[str, list[str]] = {}
  for line in path.read_text().splitlines():
    line = line.strip()
    if line and not line.startswith(('#', '[')):
      key, _, value = line.partition('=')
      out.setdefault(key, []).append(value)
  return out


def test_server_dropin_never_makes_the_whole_service_real_time():
  # The server builds engines in a thread of its own process: real time for
  # the whole service would be minutes of real-time CPU per build.
  conf = unit_settings(LINUX / '60-starpilot-host.conf')
  assert 'CPUSchedulingPolicy' not in conf and 'CPUSchedulingPriority' not in conf
  assert 'IOSchedulingClass' not in conf and 'IOSchedulingPriority' not in conf
  assert conf['Nice'] == ['-10']
  assert conf['Environment'] == ['JETLINK_TRT_SPLIT=1']

  # real time comes from the watcher, which runs exactly while the server does
  perf = unit_settings(LINUX / 'jetlink-host-perf.service')
  libexec = '/usr/local/libexec/starpilot-jetlink/jetlink-host-perf'
  assert perf['Type'] == ['simple']
  assert perf['ExecStartPre'] == [f'{libexec} start']
  assert perf['ExecStart'] == [f'{libexec} watch']
  assert perf['ExecStopPost'] == [f'{libexec} stop']
  assert perf['PartOf'] == ['jetlink-server.service'] and perf['WantedBy'] == ['jetlink-server.service']
  assert '-/etc/jetlink/server.env' in perf['EnvironmentFile']  # JETLINK_CACHE_DIR


def task_stat(tid: int, comm: str, nice: int = -10, policy: int = 0, rt_priority: int = 0, start: int = 0) -> str:
  """A /proc/<pid>/task/<tid>/stat line with the fields the watcher reads."""
  fields = ['0'] * 50  # fields 3 to 52
  fields[0] = 'S'
  fields[16] = str(nice)  # 19
  fields[19] = str(start)  # 22, clock ticks after boot
  fields[37] = str(rt_priority)  # 40
  fields[38] = str(policy)  # 41: 0 SCHED_OTHER, 1 SCHED_FIFO, 2 SCHED_RR
  return f'{tid} ({comm}) ' + ' '.join(fields) + '\n'


FAKE_CHRT = """#!/usr/bin/env python3
import glob, os, sys
args = sys.argv[1:]
with open(os.environ['CHRT_LOG'], 'a') as log:
  log.write(' '.join(args) + '\\n')
policy = {'-r': 2, '-o': 0}[args[0]]
for path in glob.glob(os.environ['JETLINK_PROC'] + '/*/task/' + args[3] + '/stat'):
  with open(path) as f:
    head, rest = f.read().rsplit(') ', 1)
  fields = rest.split()
  fields[37] = args[2] if policy == 2 else '0'
  fields[38] = str(policy)
  # whole, as the watcher and the test read it
  with open(path + '.new', 'w') as f:
    f.write(head + ') ' + ' '.join(fields) + '\\n')
  os.replace(path + '.new', path)
"""


class FakeServer:
  """A fake /proc with jetlink-server (pid 100) started 500 s ago, its
  threads, and a fake chrt and systemctl for the watcher."""

  def __init__(self, tmp_path: Path, chrt: str = FAKE_CHRT, systemctl: str = ''):
    self.proc = tmp_path / 'proc'
    hz = int(subprocess.run(['getconf', 'CLK_TCK'], capture_output=True, text=True, check=True).stdout)
    write(self.proc / 'stat', f'cpu 0 0 0 0\nbtime {int(now()) - 1000}\n')
    self.start = 500 * hz
    write(self.proc / '100' / 'stat', task_stat(100, 'jetlink-server', start=self.start))
    self.task(100, 'jetlink-server')
    self.task(101, 'jetlink-usb')
    self.chrt_log = tmp_path / 'chrt.log'
    chrt_bin = write(tmp_path / 'chrt', chrt, 0o755)
    systemctl_bin = write(tmp_path / 'systemctl', '#!/usr/bin/env bash\n' + systemctl +
                          '[ "$*" = "show -p MainPID --value jetlink-server.service" ] && echo 100\n', 0o755)
    self.engines = tmp_path / 'cache' / 'engines'
    self.engines.mkdir(parents=True)
    self.env = dict(os.environ, JETLINK_PROC=str(self.proc), JETLINK_CHRT=str(chrt_bin), CHRT_LOG=str(self.chrt_log),
                    JETLINK_SYSTEMCTL=str(systemctl_bin), JETLINK_RT_POLL_S='0.05', JETLINK_CACHE_DIR=str(tmp_path / 'cache'))

  def task(self, tid, comm, **kw):
    # whole, as the watcher reads it
    stat = write(self.proc / '100' / 'task' / str(tid) / 'stat.new', task_stat(tid, comm, start=self.start, **kw))
    stat.replace(stat.with_name('stat'))

  def policy(self, tid):
    fields = (self.proc / '100' / 'task' / str(tid) / 'stat').read_text().rsplit(') ', 1)[1].split()
    return int(fields[38]), int(fields[37])

  def all_are(self, want, tids=(100, 101)):
    return lambda: all(self.policy(t) == want for t in tids)

  def watch(self):
    return subprocess.Popen([str(LINUX / 'jetlink-host-perf'), 'watch'], env=self.env, stdout=subprocess.PIPE, text=True)


def test_host_perf_watch_gives_real_time_while_serving_and_not_while_building(tmp_path):
  fake = FakeServer(tmp_path)
  policy, all_are, task, engines = fake.policy, fake.all_are, fake.task, fake.engines
  proc = fake.proc
  task(102, 'jetlink-page', nice=19)  # the server lowered it itself
  task(103, 'cuda-EvtHandlr', policy=1, rt_priority=5)  # not ours to change
  watcher = fake.watch()
  try:
    # serving: the frame path at round-robin 20
    assert wait_for(all_are((2, 20)))
    assert policy(102) == (0, 0) and policy(103) == (1, 5)

    # a build or a load: the whole server at normal scheduling, the job's thread too
    task(104, 'jetlink-build', policy=2, rt_priority=20)
    assert wait_for(all_are((0, 0), (100, 101, 104)))
    shutil.rmtree(proc / '100' / 'task' / '104')
    assert wait_for(all_are((2, 20)))

    # a build's staging directory made since the server started counts too;
    # one that a killed build left before it started does not
    staging = engines / 'tmpAB12CD34'
    staging.mkdir()
    assert wait_for(all_are((0, 0)))
    age(staging, 3600)
    assert wait_for(all_are((2, 20)))

    # a thread that lowered itself after it was made real time goes back
    task(102, 'jetlink-page', nice=19, policy=2, rt_priority=20)
    assert wait_for(all_are((0, 0), (102,)))
  finally:
    watcher.send_signal(signal.SIGTERM)
    out = watcher.communicate(timeout=5)[0]
  assert watcher.returncode == 0
  # stopping puts every thread back
  assert all(policy(t) == (0, 0) for t in (100, 101, 102))
  assert policy(103) == (1, 5)
  assert 'round-robin real time 20' in out and 'normal scheduling until it is done' in out


def test_host_perf_stop_puts_back_threads_a_killed_watch_left_at_real_time(tmp_path):
  fake = FakeServer(tmp_path)
  fake.task(100, 'jetlink-server', policy=2, rt_priority=20)
  fake.task(101, 'jetlink-usb', policy=2, rt_priority=20)
  fake.task(103, 'cuda-EvtHandlr', policy=1, rt_priority=5)
  perf(tmp_path, 'stop', **{k: v for k, v in fake.env.items() if k.startswith(('JETLINK_', 'CHRT_'))})
  assert fake.all_are((0, 0))()
  assert fake.policy(103) == (1, 5)


def test_host_perf_watch_stopped_before_its_first_sleep_puts_threads_back(tmp_path):
  # systemd's stop can come while the first look still asks systemctl, when
  # no sleep has started yet
  asked = tmp_path / 'asked'
  fake = FakeServer(tmp_path, systemctl=f'[ -e {asked} ] || {{ touch {asked}; sleep 0.5; }}\n')
  fake.task(101, 'jetlink-usb', policy=2, rt_priority=20)
  watcher = fake.watch()
  try:
    assert wait_for(asked.exists)
    watcher.send_signal(signal.SIGTERM)
    out = watcher.communicate(timeout=5)[0]
  finally:
    if watcher.poll() is None:
      watcher.kill()
      watcher.communicate()
  assert watcher.returncode == 0
  assert 'normal scheduling again' in out
  assert fake.policy(101) == (0, 0)


def test_host_perf_watch_asks_once_when_the_kernel_refuses_real_time(tmp_path):
  refusing = '#!/usr/bin/env bash\necho "$@" >> "$CHRT_LOG"\necho "chrt: failed to set pid $4\'s policy: Operation not permitted" >&2\nexit 1\n'
  fake = FakeServer(tmp_path, chrt=refusing)
  watcher = fake.watch()
  try:
    assert wait_for(fake.chrt_log.exists)
    time.sleep(0.5)  # ten looks
  finally:
    watcher.send_signal(signal.SIGTERM)
    out = watcher.communicate(timeout=5)[0]
  assert fake.chrt_log.read_text().count('-r -p 20') == 1
  assert 'refused real-time scheduling' in out
  assert 'serves: its threads run at round-robin' not in out


SHAS = {name: name * 64 for name in 'abc'}

# `models prepare` as the real one behaves: it builds only an engine that is
# not there, and makes its model the server's pick and preload. HANG builds
# forever; FAIL fails after the build, with the new engine in place.
FAKE_SERVER = """#!/usr/bin/env bash
if [ "$2" = inventory ]; then cat "$FAKE_DIR/inventory.json"; exit 0; fi
echo "$2 $3 split=$JETLINK_TRT_SPLIT $*" >> "$FAKE_DIR/server.log"
[ "$2" = prepare ] || exit 0
sha=$3 cache=$5
engine="$cache/engines/${sha:0:16}.trt10.test"
if [ -e "$engine.plan" ]; then echo "already built" >&2; exit 0; fi
echo "{\\"sha256\\": \\"$sha\\"}" > "$cache/pick.json"
echo "{\\"sha256\\": \\"$sha\\"}" > "$cache/last-loaded.json"
mkdir -p "$cache/engines/tmp$$"
case " ${HANG:-} " in *" $sha "*) touch "$FAKE_DIR/building"; exec sleep 1000 ;; esac
echo "new $sha" > "$engine.plan"
echo '{"split": true}' > "$engine.json"
rmdir "$cache/engines/tmp$$"
case " ${FAIL:-} " in *" $sha "*) echo "TensorRT: out of memory" >&2; exit 1 ;; esac
exit 0
"""


class Resplit:
  """A cache with three whole engines (b already split), a fake
  jetlink-server, and a fake systemctl that says the server runs."""

  def __init__(self, tmp_path: Path):
    self.cache = tmp_path / 'cache'
    self.engines = self.cache / 'engines'
    artifacts = []
    for name, sha in SHAS.items():
      plan = self.engines / f'{sha[:16]}.trt10.test.plan'
      write(plan, f'old {name}\n')
      write(plan.with_suffix('.json'), json.dumps({'split': name == 'b', 'old': name}))
      artifacts.append({'sha256': sha, 'path': str(plan), 'backend': 'trt', 'key': plan.stem})
    self.last_loaded = {'sha256': SHAS['a'], 'frame_skip': 4}
    self.pick = {'sha256': SHAS['a'], 'by': 'comma'}
    write(self.cache / 'last-loaded.json', json.dumps(self.last_loaded))
    write(self.cache / 'pick.json', json.dumps(self.pick))
    write(tmp_path / 'inventory.json', json.dumps({'loaded': None, 'last_loaded': SHAS['a'], 'models': [], 'artifacts': artifacts}))
    self.calls = tmp_path / 'server.log'
    self.building = tmp_path / 'building'
    server = write(tmp_path / 'jetlink-server', FAKE_SERVER, 0o755)
    env_file = write(tmp_path / 'server.env', f'JETLINK_CACHE_DIR={self.cache}\nJETLINK_BACKEND=trt\n' +
                     'JETLINK_TENSORRT="--tensorrt-libs /opt/jetlink/tensorrt/x"\n')
    self.systemctl_log = tmp_path / 'systemctl.log'
    write(tmp_path / 'bin' / 'systemctl', f'#!/usr/bin/env bash\necho "$@" >> {self.systemctl_log}\nexit 0\n', 0o755)
    self.env = dict(os.environ, JETLINK_ENV_FILE=str(env_file), JETLINK_SERVER_BIN=str(server), FAKE_DIR=str(tmp_path),
                    PATH=f"{tmp_path / 'bin'}:{os.environ['PATH']}")
    self.before = self.files()

  def files(self):
    return {p.name: p.read_bytes() for p in self.engines.iterdir() if p.is_file()}

  def engine(self, name):
    stem = f'{SHAS[name][:16]}.trt10.test'
    return (self.engines / f'{stem}.plan').read_text(), json.loads((self.engines / f'{stem}.json').read_text())

  def run(self, *args, **env):
    return subprocess.run([str(LINUX / 'resplit.sh'), *args], env=dict(self.env, **env), capture_output=True, text=True)

  def leftovers(self):
    return sorted([p.name for p in self.cache.iterdir() if p.name.startswith('.resplit.') and p.is_dir()] +
                  [p.name for p in self.engines.iterdir() if p.name.startswith('tmp')])

  def as_before(self):
    """The pick and the preload as they were, and the server started again."""
    assert json.loads((self.cache / 'pick.json').read_text()) == self.pick
    assert json.loads((self.cache / 'last-loaded.json').read_text()) == self.last_loaded
    assert self.systemctl_log.read_text().splitlines() == ['is-active --quiet jetlink-server', 'stop jetlink-server',
                                                          'start jetlink-server']


@pytest.fixture
def resplit(tmp_path):
  if os.geteuid() != 0:
    pytest.skip('needs root to run without sudo')
  return Resplit(tmp_path)


def test_resplit_prepares_only_engines_not_split_and_the_last_used_last(resplit):
  r = resplit.run()
  assert r.returncode == 0, r.stderr
  lines = resplit.calls.read_text().splitlines()
  # c then a (the one used last); b is already split
  assert [line.split()[:2] for line in lines] == [['prepare', SHAS['c']], ['prepare', SHAS['a']]]
  assert all('split=1' in line for line in lines)
  assert '--tensorrt-libs /opt/jetlink/tensorrt/x' in lines[0]
  assert resplit.engine('c') == (f"new {SHAS['c']}\n", {'split': True})
  assert resplit.engine('a') == (f"new {SHAS['a']}\n", {'split': True})
  assert resplit.engine('b') == ('old b\n', {'split': True, 'old': 'b'})
  assert resplit.leftovers() == []
  resplit.as_before()


def test_resplit_keeps_the_old_engine_when_a_build_fails(resplit):
  stale = resplit.engines / 'tmpSTALE'  # a killed build's from before: not resplit's to delete
  stale.mkdir()
  age(stale, 3600)
  r = resplit.run(FAIL=SHAS['c'])
  assert r.returncode == 1
  assert 'out of memory' in r.stderr and 'its old engine is back' in r.stderr
  # c is exactly as it was; a, after it, is still prepared
  assert resplit.engine('c') == ('old c\n', {'split': False, 'old': 'c'})
  assert resplit.engine('a') == (f"new {SHAS['a']}\n", {'split': True})
  assert resplit.leftovers() == ['tmpSTALE']
  resplit.as_before()


def test_resplit_stopped_mid_build_puts_the_engine_back_and_starts_the_server(resplit):
  proc = subprocess.Popen([str(LINUX / 'resplit.sh')], env=dict(resplit.env, HANG=SHAS['c']),
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
  try:
    assert wait_for(resplit.building.exists, timeout=10)
    proc.send_signal(signal.SIGTERM)
    err = proc.communicate(timeout=10)[1]
  finally:
    if proc.poll() is None:
      proc.kill()
      proc.communicate()
  assert proc.returncode == 143
  assert 'Stopped while preparing' in err
  # the build it stopped is gone with its staging directory
  assert resplit.files() == resplit.before
  assert resplit.leftovers() == []
  resplit.as_before()


def test_resplit_says_so_when_the_server_does_not_start_again(resplit):
  systemctl = resplit.env['PATH'].split(':')[0] + '/systemctl'
  write(Path(systemctl), f'#!/usr/bin/env bash\necho "$@" >> {resplit.systemctl_log}\n[ "$1" != start ]\n', 0o755)
  r = resplit.run()
  assert r.returncode == 1
  assert 'Could not start jetlink-server again' in r.stderr
  assert resplit.engine('c') == (f"new {SHAS['c']}\n", {'split': True})
  resplit.as_before()


def test_resplit_puts_back_engines_a_killed_run_left_aside(resplit):
  # a power cut mid-build: c's engine was aside, and a's was aside but has
  # been built again since
  aside = resplit.cache / '.resplit.XyZ123'
  for name in 'ca':
    for p in resplit.engines.glob(f'{SHAS[name][:16]}.*'):
      write(aside / SHAS[name][:16] / p.name, p.read_text())
  for p in resplit.engines.glob(f"{SHAS['c'][:16]}.*"):
    p.unlink()
  stem = f"{SHAS['a'][:16]}.trt10.test"
  (resplit.engines / f'{stem}.plan').write_text('built since\n')
  (resplit.engines / f'{stem}.json').write_text('{"split": true}')
  r = resplit.run(SHAS['b'])  # b only
  assert r.returncode == 0, r.stderr
  assert f"Put back the engine of {SHAS['c'][:16]}" in r.stdout
  assert f"Put back the engine of {SHAS['a'][:16]}" not in r.stdout
  assert resplit.engine('c') == ('old c\n', {'split': False, 'old': 'c'})
  assert resplit.engine('a') == ('built since\n', {'split': True})
  assert resplit.leftovers() == []


def test_resplit_puts_back_a_sidecar_a_killed_run_moved_without_its_plan(resplit):
  # killed between the two moves: the sidecar aside, the plan still in place
  sidecar = resplit.engines / f"{SHAS['b'][:16]}.trt10.test.json"
  write(resplit.cache / '.resplit.Kil123' / SHAS['b'][:16] / sidecar.name, sidecar.read_text())
  sidecar.unlink()
  r = resplit.run()
  assert r.returncode == 0, r.stderr
  assert f"Put back the engine of {SHAS['b'][:16]}" in r.stdout
  # whole again with its sidecar, b is split already and is not built again
  assert resplit.engine('b') == ('old b\n', {'split': True, 'old': 'b'})
  assert [line.split()[1] for line in resplit.calls.read_text().splitlines()] == [SHAS['c'], SHAS['a']]
  assert resplit.leftovers() == []


PS1 = WINDOWS / 'jetlink-keepawake.ps1'


def ps1_code() -> str:
  """The script without its help block, comments and string literals."""
  text = re.sub(r'<#.*?#>', '', PS1.read_text(), flags=re.S)
  text = re.sub(r"@'.*?'@", "''", text, flags=re.S)
  text = re.sub(r"'[^'\n]*'", "''", text)
  text = re.sub(r'"[^"\n]*"', '""', text)
  return '\n'.join(line.split('#', 1)[0] for line in text.splitlines())


def test_keepawake_ps1_runs_native_commands_only_through_its_helper():
  # Windows PowerShell 5.1 turns each line a native command writes to a
  # redirected stderr into an error record, and ErrorActionPreference Stop
  # makes that terminating: usbipd's "info:" lines would end the watcher.
  code = ps1_code()
  assert re.search(r"^\$ErrorActionPreference = ''", code, re.M), 'the script sets its preference (Stop)'
  helper = re.search(r'^function Invoke-Native\b.*?^}', code, re.M | re.S)
  assert helper, 'Invoke-Native is defined'
  body = helper.group(0)
  raw = PS1.read_text()
  assert re.search(r"^\$ErrorActionPreference = 'Stop'", raw, re.M)
  raw_helper = re.search(r'^function Invoke-Native\b.*?^}', raw, re.M | re.S).group(0)
  assert "$ErrorActionPreference = 'Continue'" in raw_helper, 'the helper runs native commands with Continue'
  assert re.search(r'try \{\s*\$out = @\(& \$Exe @Arguments 2>&1\)\s*\$code = \$LASTEXITCODE', body)
  assert 'catch' in body and 'Write-Log' in body and 'return $code' in body
  rest = code[:helper.start()] + code[helper.end():]
  assert not re.search(r'\d>', rest), 'no stderr redirect outside Invoke-Native'
  assert not re.search(r'&\s*(usbipd|powercfg|\$)', rest), 'no native call outside Invoke-Native'
  for m in re.finditer(r'\b(usbipd|powercfg)\b', rest):
    before = rest[max(0, m.start() - 20):m.start()]
    assert before.endswith(('Invoke-Native ', 'Get-Command ')), f'{m.group(1)} called directly: ...{before}{m.group(1)}'
  # one round's error is logged and the next round tries again
  watch = re.search(r'^function Invoke-Watch\b.*?^}', code, re.M | re.S).group(0)
  assert re.search(r'while \(\$true\) \{\s*try \{.*?\} catch \{.*?Write-Log.*?\}\s*Start-Sleep', watch, re.S)
  # and nothing before the loop ends it either
  before_loop = watch.split('while ($true)')[0]
  assert 'Exit-Hold' in before_loop
  for m in re.finditer(r'Exit-Hold', before_loop):
    assert before_loop[:m.start()].endswith('try { '), 'Exit-Hold before the loop is caught'
  # Set-PowerIndex says whether powercfg took the values; that never goes
  # to the output, where Enter-Hold's caller would print it
  for m in re.finditer(r'\bSet-PowerIndex\b', rest):
    before = rest[max(0, m.start() - 9):m.start()]
    assert before.endswith(('$null = ', '-not (', 'function ')), f'...{before}Set-PowerIndex'


PS_HARNESS = r"""
param([string]$Script, [string]$Data)
$ErrorActionPreference = 'Stop'
$env:LOCALAPPDATA = $Data
New-Item -ItemType Directory -Force -Path (Join-Path $Data 'StarPilot') | Out-Null
$global:calls = New-Object System.Collections.ArrayList
$global:list = 'warn'
# Stand-ins for the native commands. What usbipd writes to stderr goes out
# through Write-Error: under the caller's Stop that throws, as a redirected
# native stderr line does in Windows PowerShell 5.1.
function global:usbipd {
  [void]$global:calls.Add('usbipd ' + ($args -join ' '))
  switch ($args[0]) {
    'list' {
      if ($global:list -eq 'throw') { $global:list = 'warn'; throw 'usbipd crashed' }
      if ($global:list -eq 'fail') { Write-Error 'usbipd: error: the usbipd service is not running'; $global:LASTEXITCODE = 1; return }
      Write-Error "usbipd: warning: Unknown USB filter 'edevmon' may be incompatible with this software."
      'BUSID  VID:PID    DEVICE                                                        STATE'
      '1-3    8087:0026  Intel(R) Wireless Bluetooth(R)                                Not shared'
      "2-1    1209:0001  USB Input Device                                              $global:state"
      ''
      'Persisted:'
      $global:LASTEXITCODE = 0
    }
    'attach' { Write-Error "usbipd: info: Using WSL distribution 'Ubuntu' to attach."; $global:LASTEXITCODE = 0 }
    'policy' { Write-Error "usbipd: error: Unrecognized command or argument 'policy'."; $global:LASTEXITCODE = 1 }
    'bind' { $global:LASTEXITCODE = 0 }
  }
}
$global:state = 'Shared'
. $Script | Out-Null

'== list'
$c = Get-Comma
"comma $($c.busid) $($c.state)"
'== attach'
Connect-Comma $c
'== list fails twice'
$global:list = 'fail'
"comma $(Get-Comma) $(Get-Comma)"
$global:list = 'warn'

'== watch'
# off Windows there is no kernel32 and no wsl.exe
$global:holds = 0
function Enter-Hold { $global:holds++; if ($global:holds -eq 1) { throw 'a file Windows holds' }; $script:Holding = $true }
function Exit-Hold { }
function Confirm-WslRunning { }
$global:list = 'throw'
$global:calls.Clear()
$global:rounds = 0
function Start-Sleep { $global:rounds++; if ($global:rounds -ge 4) { throw 'end of test' } }
try { Invoke-Watch } catch { "watch ended: $($_.Exception.Message) after $global:rounds rounds" }
'attaches ' + @($global:calls | Where-Object { $_ -like 'usbipd attach*' }).Count

'== install on usbipd 4.1'
$global:state = 'Not shared'
$global:calls.Clear()
foreach ($name in 'New-ScheduledTaskAction', 'New-ScheduledTaskTrigger', 'New-ScheduledTaskPrincipal', 'New-ScheduledTaskSettingsSet',
                  'Stop-ScheduledTask', 'Register-ScheduledTask', 'Start-ScheduledTask') {
  Set-Item -Path "function:global:$name" -Value ([scriptblock]::Create("[void]`$global:calls.Add('$name')"))
}
# Test-Admin asks Windows; here it says yes
$copy = Join-Path $Data 'install.ps1'
Set-Content -Path $copy -Value ((Get-Content -Raw $Script) -replace 'function Test-Admin \{', "function Test-Admin {`n  return `$true")
# Keep Write-Host status lines in the log section, separate from the call trace.
try { & $copy -Install 6>$null } catch { "install threw: $($_.Exception.Message)" }
$global:calls
'== log'
Get-Content (Join-Path $Data 'StarPilot/jetlink-keepawake.log')
"""


def test_keepawake_ps1_survives_usbipd_stderr_and_errors(tmp_path):
  pwsh = os.environ.get('JETLINK_PWSH') or shutil.which('pwsh') or shutil.which('powershell')
  if not pwsh:
    pytest.skip('needs PowerShell (pwsh, or JETLINK_PWSH)')
  harness = write(tmp_path / 'harness.ps1', PS_HARNESS)
  r = subprocess.run([pwsh, '-NoProfile', '-NonInteractive', '-File', str(harness), '-Script', str(PS1), '-Data', str(tmp_path)],
                     capture_output=True, text=True, timeout=120)
  out = re.sub(r'^\d{4}-\d\d-\d\d \d\d:\d\d:\d\d ', '', r.stdout, flags=re.M)
  sections = dict(re.findall(r'^== (.*?)\n(.*?)(?=^== |\Z)', out, re.M | re.S))
  assert set(sections) == {'list', 'attach', 'list fails twice', 'watch', 'install on usbipd 4.1', 'log'}, r.stdout + r.stderr
  assert 'comma 2-1 Shared' in sections['list']
  assert 'attached the comma (2-1) to WSL' in sections['attach']
  # a failure is logged once until it changes, and is not an error
  log = sections['log']
  assert log.count('usbipd list failed (exit 1): usbipd: error: the usbipd service is not running') == 1
  # the watcher kept going past usbipd throwing and Enter-Hold throwing
  assert 'watch ended: end of test after 4 rounds' in sections['watch']
  # The first list fails. All three later rounds attach before Enter-Hold,
  # including the one where saving the power settings fails.
  assert 'attaches 3' in sections['watch']
  assert 'error, trying again: a file Windows holds' in log
  # usbipd before 4.2 has no policy command: it binds by port and installs the task
  install = sections['install on usbipd 4.1']
  assert 'install threw' not in install
  assert install.split() == ['usbipd', 'policy', 'add', '--effect', 'Allow', '--operation', 'AutoBind', '--hardware-id', '1209:0001',
                             'usbipd', 'list', 'usbipd', 'bind', '--busid', '2-1',
                             'New-ScheduledTaskAction', 'New-ScheduledTaskTrigger', 'New-ScheduledTaskPrincipal',
                             'New-ScheduledTaskSettingsSet', 'Stop-ScheduledTask', 'Register-ScheduledTask', 'Start-ScheduledTask']
  assert 'shared the comma (2-1) with WSL' in log and 'installed:' in log


def test_scripts_parse():
  for script in ('jetlink-keepawake', 'jetlink-host-perf', 'install.sh', 'resplit.sh', 'bench.sh'):
    subprocess.run(['bash', '-n', str(LINUX / script)], check=True)
