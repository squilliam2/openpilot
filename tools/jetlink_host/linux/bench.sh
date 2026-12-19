#!/usr/bin/env bash
# Times the prepared big model on this laptop with no comma attached, so the
# settings can be compared on your hardware with your own numbers:
#
#   1. idle laptop, normal scheduling   (Jetlink with nothing else running)
#   2. busy laptop, normal scheduling   (what route 38 saw with other apps open)
#   3. busy laptop, real-time scheduling (what jetlink-host-perf gives it while it serves)
#
# "Busy" is one spinning process per CPU at normal priority, a stand-in for a
# browser, a build or an assistant. Compare p99 and max: a frame has 50 ms,
# and Jetlink holds one that is not back within 46 ms of the camera.
#
#   sudo tools/jetlink_host/linux/bench.sh [SECONDS]   (default 60 each)
#
# Offroad only: it stops jetlink-server while it runs and starts it again.
set -euo pipefail

[ "$(id -u)" = 0 ] || exec sudo -- "$0" "$@"

SECONDS_EACH=${1:-60}
ENV_FILE=${JETLINK_ENV_FILE:-/etc/jetlink/server.env}
SERVER=${JETLINK_SERVER_BIN:-/opt/jetlink/current/bin/jetlink-server}
UNIT=jetlink-server

[ -r "$ENV_FILE" ] || { echo "Jetlink is not installed here ($ENV_FILE is missing)." >&2; exit 1; }
set -a
# shellcheck disable=SC1090
. "$ENV_FILE"
set +a
: "${JETLINK_BACKEND:=trt}"
read -ra lib_args <<<"${JETLINK_TENSORRT:-} ${JETLINK_LITERT:-}"

load_pids=()
stop_load() {
  if [ "${#load_pids[@]}" -gt 0 ]; then
    kill "${load_pids[@]}" 2>/dev/null || true
    wait "${load_pids[@]}" 2>/dev/null || true
  fi
  load_pids=()
}
start_load() {
  local i
  for i in $(seq "$(nproc)"); do
    (while :; do :; done) &
    load_pids+=($!)
  done
}

was_active=0
finish() {
  stop_load
  if [ "$was_active" = 1 ]; then
    systemctl start "$UNIT" && echo "Started $UNIT again."
  fi
}
trap finish EXIT
if systemctl is-active --quiet "$UNIT"; then
  was_active=1
  echo "Stopping $UNIT for the bench..."
  systemctl stop "$UNIT"
fi

bench() {
  "$@" "$SERVER" bench --seconds "$SECONDS_EACH" --cache "$JETLINK_CACHE_DIR" --backend "$JETLINK_BACKEND" "${lib_args[@]}"
}

echo "== 1/3 idle laptop, normal scheduling"
bench nice -n 0
echo
echo "== 2/3 busy laptop ($(nproc) spinning processes), normal scheduling"
start_load
bench nice -n 0
echo
echo "== 3/3 busy laptop, real-time round robin 20 (as the service serves frames)"
bench chrt --rr 20
stop_load
