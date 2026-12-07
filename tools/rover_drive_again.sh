#!/usr/bin/env bash
# Drive the rover-drive square again in a stack that is still up: starts the rover_drive node once more in every agent container and waits until
# every rover has disarmed. The square starts where each rover is when it arms (rover_drive.py), so the rovers need not be back at their spawn points.
#   tools/rover_drive_again.sh <log dir> [run number]
# <log dir> is the run's directory (OUT of tests/containers_rover.sh, the demo's logs/container_demo_*). The node's settings come from that run's
# compose/experiment_run.yaml (scenario.rover_drive), as for the first drive. Outputs per agent: <agent>_flight_run<N>.log and rover/rover_<agent>_run<N>.csv,
# so the first drive's files (the ones tools/analyze_rover.py checks) are kept. Run number default: one more than the drives found in the log dir.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:?usage: tools/rover_drive_again.sh <log dir> [run number]}"; OUT="$(cd "$OUT" && pwd)"
CFG="$OUT/compose/experiment_run.yaml"; COMPOSE="$OUT/compose/docker-compose.yml"
[ -f "$CFG" ] && [ -f "$COMPOSE" ] || { echo "no compose project in $OUT (is that a run's log directory?)"; exit 2; }
LAST="$(ls "$OUT"/*_flight_run*.log 2>/dev/null | sed 's/.*_run\([0-9]*\)\.log$/\1/' | sort -n | tail -1)"
RUN="${2:-$(( ${LAST:-1} + 1 ))}"
read -r SIDE SPEED ACC < <(python3 - "$CFG" <<'E'
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1]))
s = {"side_m": 6.0, "speed_mps": 1.0, "acceptance_radius_m": 0.5, **(((cfg.get("scenario") or {}).get("rover_drive")) or {})}
print(float(s["side_m"]), float(s["speed_mps"]), float(s["acceptance_radius_m"]))
E
)
mapfile -t AGENTS < <(python3 -c "import yaml,sys; [print(a['name'], a['px4_instance']) for a in yaml.safe_load(open(sys.argv[1]))['agents']]" "$CFG")
echo "drive $RUN: side $SIDE m, speed $SPEED m/s, ${#AGENTS[@]} rover(s)"
pids=()
for line in "${AGENTS[@]}"; do
  read -r name inst <<< "$line"
  docker compose -f "$COMPOSE" exec -T "$name" bash -c "
    set +u; source /opt/ros/jazzy/setup.bash; source /opt/cosim_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=0
    exec timeout 300 ros2 run px4_offboard_control rover_drive --ros-args -p px4_instance:=$inst -p side:=$SIDE -p speed:=$SPEED \
      -p acceptance_radius:=$ACC -p log_csv:=/logs/rover/rover_${name}_run$RUN.csv" > "$OUT/${name}_flight_run$RUN.log" 2>&1 &
  pids+=($!)
done
rc=0; for p in "${pids[@]}"; do wait "$p" || rc=1; done
for line in "${AGENTS[@]}"; do
  read -r name _ <<< "$line"
  if grep -q "Route complete and disarmed" "$OUT/${name}_flight_run$RUN.log"; then echo "PASS  $name drive $RUN complete and disarmed"
  else echo "FAIL  $name drive $RUN did not complete (see $OUT/${name}_flight_run$RUN.log)"; rc=1; fi
done
exit $rc
