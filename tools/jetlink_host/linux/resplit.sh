#!/usr/bin/env bash
# Prepares the laptop's TensorRT engines again as split plans: the vision
# trunk and the policy as two engines, so the trunk starts the moment the
# comma's early warp has sent the frame, before the rest of the request
# arrives. Jetlink measured 47 ms to 37 ms a frame on a Jetson with it.
#
#   sudo tools/jetlink_host/linux/resplit.sh            every engine not split yet
#   sudo tools/jetlink_host/linux/resplit.sh SHA256...  these models only
#   sudo tools/jetlink_host/linux/resplit.sh --whole    back to one plan each
#
# Offroad only: it stops jetlink-server while it builds (a few minutes a
# model) and always starts it again. Prepared engines that are already the
# shape asked for are left alone. A model whose build fails keeps its old
# engine.
#
# `models prepare` builds only an engine that is not there, so each model's
# engines (every engines/<sha16>.*, what `models rm --artifacts` deletes)
# are first moved aside in the cache, and deleted once the new engine is
# built and loads. If the build fails (TensorRT out of memory, a download
# that does not finish) or is stopped, what it left is deleted and the old
# engines go back. `models prepare` also makes its model the server's pick,
# which the comma takes at its next hello, and the one it preloads, so
# pick.json and last-loaded.json are put back as they were.
set -euo pipefail

[ "$(id -u)" = 0 ] || exec sudo -- "$0" "$@"

ENV_FILE=${JETLINK_ENV_FILE:-/etc/jetlink/server.env}
SERVER=${JETLINK_SERVER_BIN:-/opt/jetlink/current/bin/jetlink-server}
UNIT=jetlink-server

split=1
shas=()
for arg in "$@"; do
  case "$arg" in
    --whole) split=0 ;;
    -h | --help) sed -n '2,23p' "$0"; exit 0 ;;
    *) shas+=("$arg") ;;
  esac
done

[ -r "$ENV_FILE" ] || { echo "Jetlink is not installed here ($ENV_FILE is missing)." >&2; exit 1; }
set -a
# shellcheck disable=SC1090
. "$ENV_FILE"
set +a
: "${JETLINK_BACKEND:=trt}"
if [ "$JETLINK_BACKEND" != trt ]; then
  echo "Split plans are TensorRT's; this server runs $JETLINK_BACKEND. Nothing to do."
  exit 0
fi
read -ra trt_args <<<"${JETLINK_TENSORRT:-}"
CACHE=$JETLINK_CACHE_DIR
ENGINES="$CACHE/engines"

# Moves the files that start with $1 (a directory and a name's start) into
# directory $2; false if one stays.
move_all() {
  local f
  for f in "$1"*; do
    if [ -e "$f" ]; then mv -- "$f" "$2/" || return 1; fi
  done
}

# One at a time: another would take this one's engines for leftovers.
exec 9>>"$CACHE/.resplit.lock"
flock -n 9 || { echo "Another resplit.sh is running." >&2; exit 1; }

# A resplit that was killed (a power cut) left engines aside. Each file
# goes back unless engines/ has one of its name now (an engine built since,
# which stays); then it is deleted. File by file, so a sidecar moved aside
# without its plan goes back to it.
for dir in "$CACHE"/.resplit.*/; do
  [ -d "$dir" ] || continue
  ok=1
  for d in "$dir"*/; do
    [ -d "$d" ] && [ "$(basename "$d")" != kept ] || continue
    back=0
    for f in "$d"*; do
      [ -e "$f" ] && [ ! -e "$ENGINES/${f##*/}" ] || continue
      if mv -- "$f" "$ENGINES/"; then back=1; else ok=0; fi
    done
    if [ "$back" = 1 ]; then echo "Put back the engine of $(basename "$d") that an earlier resplit left aside."; fi
  done
  if [ "$ok" = 1 ]; then rm -rf -- "$dir"; else echo "Left $dir as it is." >&2; fi
done

inventory=$("$SERVER" models inventory --cache "$CACHE" --json)

# The models to build again: those named, or every TensorRT engine whose
# sidecar says it is not the shape asked for. The one loaded last goes last.
mapfile -t todo < <(INVENTORY="$inventory" WANT_SPLIT="$split" python3 - "${shas[@]}" <<'EOF'
import json, os, sys
inv = json.loads(os.environ['INVENTORY'])
want = os.environ['WANT_SPLIT'] == '1'
named = sys.argv[1:]
last = inv.get('last_loaded') or inv.get('loaded')
picked = []
for a in inv.get('artifacts', []):
  if a.get('backend') != 'trt':
    continue
  sha = a['sha256']
  if named and sha not in named:
    continue
  base = os.path.splitext(a['path'])[0]
  try:
    with open(base + '.json') as f:
      is_split = bool(json.load(f).get('split'))
  except (OSError, ValueError):
    is_split = False
  if (named or is_split != want) and sha not in picked:
    picked.append(sha)
for sha in named:
  if sha not in picked:
    picked.append(sha)
picked.sort(key=lambda s: s == last)
print('\n'.join(picked))
EOF
)

if [ "${#todo[@]}" -eq 0 ] || [ -z "${todo[0]}" ]; then
  echo "Every prepared TensorRT engine is already $([ "$split" = 1 ] && echo split || echo whole)."
  exit 0
fi

aside=''
kept=0
keep_aside=0
# What is under way for which model, for finish: "aside:SHA" while its
# engines move aside or back, "build:SHA" while it is prepared.
state=''
child=''
was_active=0

# Model $1's engines back as they were. If they cannot all go back, they
# stay aside, where the next resplit puts them back.
move_back() {
  local dir="$aside/${1:0:16}"
  if move_all "$dir/" "$ENGINES"; then
    rm -rf -- "$dir"
  else
    keep_aside=1
    echo "Could not put the old engine of ${1:0:12} back; it is in $dir." >&2
    return 1
  fi
}

# What a failed or stopped prepare of model $1 left: its files, and the
# staging directories made since this started.
drop_new() {
  local f
  for f in "$ENGINES/${1:0:16}".*; do
    if [ -e "$f" ]; then rm -rf -- "$f"; fi
  done
  find "$ENGINES" -maxdepth 1 -type d -name 'tmp*' -newer "$aside/started" -exec rm -rf {} + 2>/dev/null || true
}

# Whatever happened: a build still running is stopped, the model it was for
# keeps its old engine, the pick and the preload are as they were, and the
# server starts again.
finish() {
  local rc=$? f
  set +e
  trap '' INT TERM HUP
  if [ -n "$child" ]; then
    kill "$child" 2>/dev/null
    wait "$child" 2>/dev/null
  fi
  case "$state" in
    build:*)
      drop_new "${state#*:}"
      move_back "${state#*:}" && echo "Stopped while preparing ${state:6:12}: its old engine is back." >&2
      ;;
    aside:*) move_back "${state#*:}" ;;
  esac
  if [ "$kept" = 1 ]; then
    for f in pick.json last-loaded.json; do
      if [ -e "$aside/kept/$f" ]; then cp -p -- "$aside/kept/$f" "$CACHE/$f"; else rm -f -- "$CACHE/$f"; fi
    done
  fi
  if [ -n "$aside" ] && [ "$keep_aside" = 0 ]; then rm -rf -- "$aside"; fi
  if [ "$was_active" = 1 ]; then
    if systemctl start "$UNIT"; then
      echo "Started $UNIT again."
    else
      echo "Could not start $UNIT again: see systemctl status $UNIT." >&2
      [ "$rc" != 0 ] || rc=1
    fi
  fi
  exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

# In the background, so INT or TERM stops the build at once (finish kills
# it) rather than after it.
run() {
  local rc=0
  "$@" &
  child=$!
  wait "$child" || rc=$?
  child=''
  return "$rc"
}

if systemctl is-active --quiet "$UNIT"; then
  was_active=1
  echo "Stopping $UNIT while the engines build..."
  systemctl stop "$UNIT"
fi

aside=$(mktemp -d "$CACHE/.resplit.XXXXXX")
touch "$aside/started"
mkdir "$aside/kept"
for f in pick.json last-loaded.json; do
  if [ -e "$CACHE/$f" ]; then cp -p -- "$CACHE/$f" "$aside/kept/"; fi
done
kept=1

export JETLINK_TRT_SPLIT=$split
failed=()
for sha in "${todo[@]}"; do
  echo "== ${sha:0:12}: preparing as $([ "$split" = 1 ] && echo 'a split plan' || echo 'one plan')"
  # its engines aside: a rename, in the same cache
  state="aside:$sha"
  mkdir -p "$aside/${sha:0:16}"
  move_all "$ENGINES/${sha:0:16}." "$aside/${sha:0:16}"
  state="build:$sha"
  if run "$SERVER" models prepare "$sha" --cache "$CACHE" --backend trt "${trt_args[@]}"; then
    state=''
    rm -rf -- "${aside:?}/${sha:0:16}"
  else
    failed+=("${sha:0:12}")
    drop_new "$sha"
    state="aside:$sha"
    if move_back "$sha"; then echo "== ${sha:0:12}: could not prepare it; its old engine is back." >&2; fi
    state=''
  fi
done
if [ "${#failed[@]}" -gt 0 ]; then
  echo "Not prepared again: ${failed[*]}. They keep the engines they had." >&2
  exit 1
fi
echo "Done. bench.sh's report says 'vision trunk runs ahead' for a split plan."
