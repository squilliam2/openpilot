import sys, json, glob
rd = json.load(open(sys.argv[1]))
parts = [json.load(open(p)) for p in sorted(glob.glob(sys.argv[2] + '/*.json'))]
out = {'round': rd['round'], 'mode': rd['mode'], 'chunks': len(parts), 'seconds': [p['seconds'] for p in parts], 'cpus': [p['cpus'] for p in parts]}
if rd['mode'] == 'base':
  base = {}
  for p in parts:
    for t, i, m in p['base']:
      base.setdefault(t, {})[str(i)] = m
  out['base'] = base
elif rd['mode'] == 'validate':
  out['units'] = [u for p in parts for u in p['units']]
else:
  out['candidates'] = [c for p in parts for c in p['candidates']]
json.dump(out, open(sys.argv[3], 'w'))
print('gathered', len(parts), 'chunks')
