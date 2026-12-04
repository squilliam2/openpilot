#!/bin/bash
# One step of the Sonata tuning search on the owner's computer (each call must finish within 3 minutes):
# evaluate the next part of the current round, or, when the round is complete, gather it and choose the next round.
cd $HOME
PY=$HOME/simenv/bin/python; S=$HOME/claude/sim5
[ -f round.json ] || { echo "idle: no round"; exit 0; }
eval "$($PY - <<'P'
import json
rd = json.load(open('round.json'))
n = len(rd['candidates']) if rd['mode'] == 'eval' else rd.get('chunks', 2)
print(f"rnd={rd['round']} mode={rd['mode']} n={n} base_out={rd.get('base_out', '')}")
P
)"
mkdir -p chunks/$rnd
for i in $(seq 0 $((n-1))); do
  if [ ! -f chunks/$rnd/$i.json ]; then
    timeout 170 $PY $S/gh_eval.py round.json $i $n chunks/$rnd/$i.tmp >/dev/null 2>chunks/err.txt && mv chunks/$rnd/$i.tmp chunks/$rnd/$i.json
    if [ -f chunks/$rnd/$i.json ]; then
      echo "$rnd: part $((i+1)) of $n $($PY -c "import json;d=json.load(open('chunks/$rnd/$i.json'));print(' '.join(f\"{x['id']} {x['f']:.4f} worse-areas {sum(r[-1]>1 for r in x['tab'])}\" for x in d.get('candidates', [])), round(d['seconds']), 's')")"
    else
      echo "$rnd: part $((i+1)) failed: $(tail -2 chunks/err.txt)"
    fi
    exit 0
  fi
done
mkdir -p res/results
$PY simlab/gh_gather.py round.json chunks/$rnd res/results/$rnd.json >/dev/null
if [ "$mode" = base ]; then
  $PY -c "import json;json.dump(json.load(open('res/results/$rnd.json'))['base'], open('$S/$base_out','w'))" && echo "$rnd: StarPilot results saved as $base_out"
fi
pending=$($PY -c "import json;print(json.load(open('res/conductor/state.json')).get('pending'))")
if [ "$pending" = "$rnd" ]; then
  $PY $S/gh_conduct.py round.json res next.json | tail -8; code=${PIPESTATUS[0]}
  [ -f next.json ] && mv next.json round.json && echo "next round: $($PY -c "import json;d=json.load(open('round.json'));print(d['round'], len(d['candidates']), 'candidates')")" && exit 0
  echo "search stopped"; mv round.json done_$rnd.json; exit 0
fi
mv round.json done_$rnd.json
q=$(ls queue/*.json 2>/dev/null | head -1)
if [ -n "$q" ]; then mv "$q" round.json; echo "$rnd finished; next queued round: $(basename $q)"; else echo "$rnd finished; nothing queued"; fi
