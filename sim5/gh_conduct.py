"""Runs on GitHub after each sim-lab round and starts the next one, so the coordinate search keeps going with no
local machine. Same rules as the local orchestrator (sim5/gh_cd.py): round a tries every coordinate at two step sizes
in both directions; round b tries combinations of the improving moves and keeps the best if it beats the current
point. Nothing here touches the car software; a result is only shipped after a separate validation.

Stops by itself (the owner's rule: run only until the Sonata controller is clearly better than StarPilot):
- target reached: the current point is better than StarPilot by at least TARGET_MARGIN (5 %) in every one of the ~162
  areas scored (1-90 mph in 11 speed bands by road shape, turn and curve stress, every road scenario: lane changes,
  roundabouts, hairpins, ramps, winding roads, gusts, banked curves, speed bumps), so no area is ahead only by a
  hair that rounding or noise could undo; or
- no longer improving: the last STALL_ITERS iterations together improved the score by less than STALL_GAIN, even
  after taking bigger steps MAX_KICKS times to get out of a local best (the owner: keep tuning until the best values
  are found, since tuning one area moves others).
State lives on branch sim-results under conductor/ (state.json, log.txt, best.json).
Usage: gh_conduct.py <finished round file> <sim-results checkout> <next round file to write>
Exit 0: a next round was written. Exit 3: nothing to do (not a conducted round, stopped, or finished)."""
import sys, os, json, time
import numpy as np
sys.path.insert(0, '/home/claude/sim5')
import opt18 as O

N = len(O.NAMES)
TARGET_MARGIN = 0.05  # owner: 5 % better than StarPilot in every area if possible (never accept under 2 %)
STALL_ITERS = 5
STALL_GAIN = 0.005  # 0.5 % of the score
MAX_KICKS = 4
LIM = np.array([10.0 if name.startswith('tdb') else 5.0 if name.startswith('es') else 10.0 if name[:2] in ('kd', 'cl', 'os') and name[2:].isdigit() else 4.0 for name in O.NAMES])


def round_a(x, steps, mults=(1.0, 0.5)):
  cands = [('x', x)]
  for i in range(N):
    for mult in mults:
      for sgn in (1, -1):
        y = x.copy(); y[i] = np.clip(y[i] + sgn * mult * steps[i], -LIM[i], LIM[i])
        if not np.array_equal(y, x):
          cands.append((f'{O.NAMES[i]}|{sgn * mult:+.1f}', y))
  return cands


def round_b(x, order, it):
  combos, acc = [], np.zeros(N)
  for k, (name, fv, d) in enumerate(order[:16]):
    acc = acc + d
    for scale in (1.0, 0.6):
      combos.append((f'top{k + 1}x{scale}', np.clip(x + scale * acc, -LIM, LIM)))
  rng = np.random.default_rng(it)
  for j in range(12):
    pick = [d for (name, fv, d) in order[:16] if rng.random() < 0.5]
    if pick:
      combos.append((f'rand{j}', np.clip(x + sum(pick), -LIM, LIM)))
  combos.append(('single_best', x + order[0][2]))
  return combos


def worse_count(c):
  return sum(row[-1] > 1 for row in c['tab'])


def main(round_path, res_dir, next_path):
  st_path = f'{res_dir}/conductor/state.json'
  if not os.path.exists(st_path):
    print('no conductor state'); return 3
  st = json.load(open(st_path))
  rd = json.load(open(round_path))
  # A search started with fewer settings carries on: new settings start at 0 (no change), with a normal step.
  st['x'] = O.pad(st['x']); st['steps'] = list(map(float, st['steps'])) + [1.0] * (N - len(st['steps']))
  for c in rd['candidates']:
    c['x'] = O.pad(c['x'])
  if not st.get('active') or rd['round'] != st.get('pending'):
    print('not a conducted round:', rd['round'], st.get('pending'), st.get('active')); return 3
  log_lines = []
  log = lambda s: (log_lines.append(s), print(s))
  res = {c['id']: c for c in json.load(open(f"{res_dir}/results/{rd['round']}.json"))['candidates']}
  cands = {c['id']: np.array(c['x'], dtype=float) for c in rd['candidates']}
  missing = [cid for cid in cands if cid not in res]
  if missing and st.get('retries', 0) < 2 and ((st['phase'] == 'a' and 'x' not in res) or len(missing) > len(cands) // 4):
    st['retries'] = st.get('retries', 0) + 1
    log(f'  round {rd["round"]}: {len(missing)} of {len(cands)} candidates missing, running it again')
    nxt = rd
  else:
    st['retries'] = 0
    x, steps, it = np.array(st['x']), np.array(st['steps']), st['it']
    log(f'  round {rd["round"]}: {len(res)}/{len(cands)} candidates')
    nxt = None
    if st['phase'] == 'a' and 'x' not in res:
      log('  the current point failed to evaluate; stopping'); st['active'] = False
    elif st['phase'] == 'a':
      f = res['x']['f']; st['f'] = f; st['current_tab'] = res['x']['tab']
      log(f'iter {it}: current objective {f:.4f} penalty {res["x"]["pen"]:.3f} areas worse {worse_count(res["x"])}')
      best = {}
      for cid, c in res.items():
        if cid == 'x' or cid not in cands or c['f'] >= f - 1e-4:
          continue
        name = cid.split('|')[0]
        if name not in best or c['f'] < best[name][0]:
          best[name] = (c['f'], cands[cid] - x)
      order = sorted(((name, fv, d) for name, (fv, d) in best.items()), key=lambda t: t[1])
      log(f'  improving single moves: {len(order)} {[(name, round(fv, 4)) for name, fv, _ in order[:8]]}')
      for i, name in enumerate(O.NAMES):
        steps[i] *= 1.3 if name in best else 0.6
      st['steps'] = steps.tolist()
      if order:
        st['phase'] = 'b'
        nxt_c = round_b(x, order, it) + ([('x', x)] if st.get('probe_sets', 'ALL') != 'ALL' else [])
        nxt = {'round': f"{st.get('prefix', 'r')}{it:03d}b", 'mode': 'eval', 'sets': 'ALL', 'candidates': [{'id': i, 'x': list(map(float, y))} for i, y in nxt_c]}
      elif steps.max() < 0.03:
        log('converged'); st['active'] = False
    elif not any(cid in cands for cid in res):
      log('  no combination evaluated')
    else:
      if 'x' in res:  # probes ran on the smaller test set: the current point was scored again on the full set
        st['f'] = res['x']['f']; st['current_tab'] = res['x']['tab']
      cid, c = min(((cid, c) for cid, c in res.items() if cid in cands and cid != 'x'), key=lambda kv: kv[1]['f'])
      if c['f'] < st['f'] - 1e-4:
        x = cands[cid]; st['f'] = c['f']; st['x'] = x.tolist(); st['current_tab'] = c['tab']
        worst = max(c['tab'], key=lambda row: row[-1])
        log(f'  accepted {cid}: objective {c["f"]:.4f} penalty {c["pen"]:.3f} areas worse {worse_count(c)} worst {worst[:3]} {100 * (worst[-1] - 1):+.2f}%')
        json.dump({'f': c['f'], 'x': x.tolist(), 'overrides': O.overrides(x), 'pen': c['pen'], 'tab': c['tab'], 'round': rd['round']},
                  open(f'{res_dir}/conductor/best.json', 'w'), indent=1)
      else:
        log(f'  no combination beat the current point (best {cid} {c["f"]:.4f})')
    if nxt is None and st.get('active'):
      # End of an iteration: check the owner's stop rules before starting another.
      cur = st.get('current_tab')
      hist = st.setdefault('history', [])
      hist.append(st['f'])
      closest = max(row[-1] for row in cur) if cur else None
      if cur is not None:
        log(f'  closest area to StarPilot: {100 * (closest - 1):+.2f}% (target: {-100 * TARGET_MARGIN:.1f}% or better everywhere, '
            f'never worse than -2%); areas not yet 5% better: {sum(row[-1] > 0.95 for row in cur)}, not yet 2% better: {sum(row[-1] > 0.98 for row in cur)}')
      if cur is not None and closest <= 1.0 - TARGET_MARGIN:
        log(f'TARGET REACHED: at least {100 * TARGET_MARGIN:.1f}% better than StarPilot in all {len(cur)} areas (score {st["f"]:.4f}); stopping')
        st['active'] = False; st['stopped'] = 'target reached'
      elif len(hist) > STALL_ITERS and hist[-1 - STALL_ITERS] - hist[-1] < STALL_GAIN * hist[-1 - STALL_ITERS]:
        if st.get('kicks', 0) < MAX_KICKS:
          # Owner: keep tuning until the best values are found. Stuck in a local best: take bigger steps to get out.
          st['kicks'] = st.get('kicks', 0) + 1
          st['steps'] = [min(max(3.0 * s, 0.6), 1.5) for s in st['steps']]
          st['history'] = [st['f']]
          log(f'no longer improving: {STALL_ITERS} iterations gained {100 * (1 - hist[-1] / hist[-1 - STALL_ITERS]):.2f} %; '
              f'taking bigger steps to break out (kick {st["kicks"]} of {MAX_KICKS})')
        else:
          log(f'no longer improving after {MAX_KICKS} kicks; stopping')
          st['active'] = False; st['stopped'] = 'no longer improving'
    if nxt is None and st.get('active'):
      it += 1; st['it'] = it; st['phase'] = 'a'
      steps = np.array(st['steps'])
      if it > st.get('max_it', 200):
        log('reached the iteration limit'); st['active'] = False
      else:
        nxt_c = round_a(x, steps, tuple(st.get('probe_mults', (1.0, 0.5))))
        nxt = {'round': f"{st.get('prefix', 'r')}{it:03d}a", 'mode': 'eval', 'sets': st.get('probe_sets', 'ALL'), 'candidates': [{'id': i, 'x': list(map(float, y))} for i, y in nxt_c]}
  if nxt is not None:
    nxt['base_file'] = st.get('base_file', 'base16.json')  # the StarPilot results this series is scored against
    st['pending'] = nxt['round']
    json.dump(nxt, open(next_path, 'w'))
  st['updated'] = time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime())
  json.dump(st, open(st_path + '.tmp', 'w'), indent=1); os.replace(st_path + '.tmp', st_path)
  with open(f'{res_dir}/conductor/log.txt', 'a') as fh:
    for line in log_lines:
      fh.write(line + '\n')
  return 0 if nxt is not None else 3


if __name__ == '__main__':
  sys.exit(main(*sys.argv[1:4]))
