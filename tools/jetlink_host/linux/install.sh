#!/usr/bin/env bash
# Sets up a Linux laptop that serves Jetlink to the comma for StarPilot:
#
#   * keep-awake: the laptop does not sleep, lid closed included, while the
#     comma is plugged in, and for 15 minutes after it leaves
#     (jetlink-keepawake.service);
#   * real-time scheduling for jetlink-server's threads while it serves, so
#     other apps can't delay a frame, and normal scheduling while it builds
#     an engine (jetlink-host-perf.service, with a drop-in for the server
#     that is kept across Jetlink updates);
#   * split TensorRT plans for every model prepared from now on;
#   * the CPU kept quick to wake while the server runs, and put back when it
#     stops (jetlink-host-perf.service).
#
#   sudo tools/jetlink_host/linux/install.sh              install or update
#   sudo tools/jetlink_host/linux/install.sh --resplit    and prepare existing engines again as split plans
#   sudo tools/jetlink_host/linux/install.sh --uninstall  remove all of it
#
# Settings live in /etc/jetlink/starpilot-host.env, which this writes once and
# never overwrites. Run it offroad: it restarts jetlink-server.
set -euo pipefail

[ "$(id -u)" = 0 ] || exec sudo -- "$0" "$@"

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=${JETLINK_HOST_ROOT:-}
LIBEXEC="$ROOT/usr/local/libexec/starpilot-jetlink"
UNIT_DIR="$ROOT/etc/systemd/system"
DROPIN_DIR="$UNIT_DIR/jetlink-server.service.d"
SETTINGS="$ROOT/etc/jetlink/starpilot-host.env"
SYSTEMCTL=${JETLINK_SYSTEMCTL:-systemctl}

uninstall=0
resplit=0
for arg in "$@"; do
  case "$arg" in
    --uninstall) uninstall=1 ;;
    --resplit) resplit=1 ;;
    -h | --help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done

in_wsl() { grep -qi microsoft /proc/sys/kernel/osrelease 2>/dev/null; }

if [ "$uninstall" = 1 ]; then
  "$SYSTEMCTL" disable --now jetlink-keepawake.service jetlink-host-perf.service 2>/dev/null || true
  rm -f "$UNIT_DIR/jetlink-keepawake.service" "$UNIT_DIR/jetlink-host-perf.service" "$DROPIN_DIR/60-starpilot-host.conf"
  rmdir "$DROPIN_DIR" 2>/dev/null || true
  rm -rf "$LIBEXEC"
  "$SYSTEMCTL" daemon-reload
  "$SYSTEMCTL" try-restart jetlink-server.service 2>/dev/null || true
  echo "Removed. $SETTINGS is kept; delete it by hand if you like."
  exit 0
fi

install -d -m 755 "$LIBEXEC" "$UNIT_DIR" "$DROPIN_DIR" "$(dirname "$SETTINGS")"
install -m 755 "$HERE/jetlink-keepawake" "$HERE/jetlink-host-perf" "$LIBEXEC/"
install -m 644 "$HERE/jetlink-keepawake.service" "$HERE/jetlink-host-perf.service" "$UNIT_DIR/"
install -m 644 "$HERE/60-starpilot-host.conf" "$DROPIN_DIR/"

if [ ! -e "$SETTINGS" ]; then
  cat >"$SETTINGS" <<'EOF'
# StarPilot's Jetlink host settings (tools/jetlink_host). Edit, then:
#   sudo systemctl restart jetlink-keepawake jetlink-server
#
# Seconds to keep the laptop awake after the comma leaves the bus.
JETLINK_AWAKE_GRACE_S=900
# Raise the laptop's power limits while serving (performance, balanced, ...;
# see /sys/firmware/acpi/platform_profile_choices). Unset keeps your limit.
#JETLINK_PERF_PLATFORM_PROFILE=performance
# Lock the NVIDIA GPU's clocks while serving, MIN,MAX in MHz.
#JETLINK_PERF_GPU_CLOCKS=1200,2100
# Keep the CPUs out of idle states slower than this many microseconds to leave.
#JETLINK_PERF_MAX_CSTATE_US=100
EOF
  chmod 644 "$SETTINGS"
fi

"$SYSTEMCTL" daemon-reload
"$SYSTEMCTL" enable jetlink-host-perf.service
if in_wsl; then
  # Windows decides when this laptop sleeps, not logind in the WSL VM.
  "$SYSTEMCTL" disable --now jetlink-keepawake.service 2>/dev/null || true
  echo "WSL2: keep the laptop awake from Windows with tools/jetlink_host/windows/jetlink-keepawake.ps1."
else
  command -v systemd-inhibit >/dev/null || { echo "systemd-inhibit is missing; keep-awake needs systemd's logind." >&2; exit 1; }
  "$SYSTEMCTL" enable --now jetlink-keepawake.service
  "$SYSTEMCTL" restart jetlink-keepawake.service
fi

if "$SYSTEMCTL" is-enabled --quiet jetlink-server.service 2>/dev/null || "$SYSTEMCTL" is-active --quiet jetlink-server.service 2>/dev/null; then
  "$SYSTEMCTL" restart jetlink-server.service
  echo "Restarted jetlink-server with real-time scheduling and split plans for new builds."
else
  echo "jetlink-server is not installed or enabled yet; these apply once it is."
fi

if [ "$resplit" = 1 ]; then
  "$HERE/resplit.sh"
else
  echo "Prepared engines keep their shape: run $HERE/resplit.sh to split them now."
fi
echo "Check: systemd-inhibit --list shows 'Jetlink (StarPilot)' while the comma is plugged in."
