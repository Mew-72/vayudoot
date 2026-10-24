#!/usr/bin/env bash
# Three ArduCopter SITL instances for a 3-drone GCS rehearsal (run inside WSL / Linux).
#
#   tools/sitl_fleet.sh [--wipe] [LAT0 LON0 ALT0]
#
# Instance i (0, 1, 2) runs with sysid i+1 (scout=1, deliveryA=2, deliveryB=3), homes 1.2 m apart east-west
# on one shared pad, and its own working directory ~/rsw_sitl/inst{i}: SITL stores parameters in eeprom.bin
# in the working directory, so instances sharing a directory would overwrite each other's params.
# --wipe: pass -w (reset parameters to defaults) - use on the first run only.
# Build once beforehand (cd ~/ardupilot && ./waf configure --board sitl && ./waf copter): the instances start
# with --no-rebuild so three parallel launches never run concurrent waf builds in the same tree.
#
# SITL instance i serves MAVLink on tcp 5760+10*i (SERIAL0), 5762+10*i (SERIAL1) and 5763+10*i (SERIAL2).
# The GCS (on Windows) connects to SERIAL1 of each: python -m gcs --config gcs_config.sitl.json
# (tcp:127.0.0.1:5762 / 5772 / 5782; WSL2 forwards localhost TCP ports to Windows).
#
# "-A --serial0 tcp:0" makes SERIAL0 not wait for a client, so no MAVProxy is needed.
# Fallback if your SITL build still blocks on SERIAL0: keep a throwaway reader attached to 5760+10*i, e.g.
#   python3 -c "import socket,time; s=socket.create_connection(('127.0.0.1', 5760)); time.sleep(1e9)" &
set -euo pipefail

WIPE=""
if [[ "${1:-}" == "--wipe" ]]; then
  WIPE="-w"
  shift
fi
LAT0="${1:--35.363261}"
LON0="${2:-149.165230}"
ALT0="${3:-584}"

command -v sim_vehicle.py >/dev/null || { echo "sim_vehicle.py not on PATH (ardupilot/Tools/autotest)"; exit 1; }

pids=()
dirs=()
cleanup() {
  trap - EXIT INT TERM
  # SIGINT lets sim_vehicle.py run its own cleanup (it kills the arducopter it started)
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  sleep 2
  # fallback: any arducopter still running from one of our instance directories
  for p in $(pgrep -f "build/sitl/bin/arducopter" || true); do
    cwd=$(readlink "/proc/$p/cwd" 2>/dev/null || true)
    for d in "${dirs[@]}"; do
      if [[ "$cwd" == "$d" ]]; then kill "$p" 2>/dev/null || true; fi
    done
  done
  echo "SITL instances stopped"
}
trap cleanup EXIT INT TERM

for i in 0 1 2; do
  LON_I=$(python3 -c "import math; print('%.8f' % ($LON0 + $i*1.2/(111320*math.cos(math.radians($LAT0)))))")
  DIR="$HOME/rsw_sitl/inst$i"
  mkdir -p "$DIR"
  dirs+=("$DIR")
  echo "instance $i: sysid $((i+1)) home $LAT0,$LON_I,$ALT0 dir $DIR tcp $((5760+10*i))/$((5762+10*i))"
  # DISPLAY unset: run the simulator in the background with a log file instead of an xterm window
  env -u DISPLAY sim_vehicle.py -v ArduCopter -I"$i" --sysid "$((i+1))" --no-mavproxy --no-rebuild $WIPE \
    -A "--serial0 tcp:0" --custom-location="$LAT0,$LON_I,$ALT0,0" --use-dir="$DIR" \
    > "$DIR/sim_vehicle.log" 2>&1 &
  pids+=($!)
done

echo "3 SITL instances running; logs in ~/rsw_sitl/inst*/. Ctrl+C stops them."
wait
