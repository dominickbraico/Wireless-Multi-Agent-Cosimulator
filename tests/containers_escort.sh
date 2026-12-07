#!/usr/bin/env bash
# Rover escort test in Docker Compose: a simulator container, an ns-3 container and one container per agent (PX4 SITL + ROS 2).
# Every rover drives a straight leg; the drone escorting it follows its position received over the emulated radio and lands when the rover
# stops broadcasting. tools/analyze_escort.py checks both against the simulator's ground truth.
#   tests/containers_escort.sh [--config YAML]     (images first: orchestrator/cosim.py build; default config: isaac_rivermark_escort.yaml)
# Env: OUT (log directory), PX4_WORLD (worlds/<name>.sdf, default from the YAML), WAIT_FOR_GUI=1 (hold the drive until $OUT/go exists;
#      demo/run_container_demo.sh)
# Needs only the Docker daemon (and, for Isaac Sim, the GPU runtime and COSIM_ACCEPT_ISAAC_EULA=Y). See docs/EXPERIMENTS.md, "Rover escort".
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CFG="${CFG:-$ROOT/config/experiments/isaac_rivermark_escort.yaml}"
. "$ROOT/tests/_config_flag.sh"          # sets CFG from --config <yaml>
OUT="${OUT:-$(mktemp -d)}"; mkdir -p "$OUT"
cosim() { python3 "$ROOT/orchestrator/cosim.py" "$@"; }
dc() { docker compose -f "$OUT/compose/docker-compose.yml" "$@"; }   # $ROOT may contain spaces
trap 'cosim down --out "$OUT" >/dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
AGENTS=$(python3 -c "import yaml,sys; print(' '.join(a['name'] for a in yaml.safe_load(open(sys.argv[1]))['agents']))" "$CFG")
N=$(echo $AGENTS | wc -w)
echo "logs=$OUT agents=$N world=${PX4_WORLD:-from YAML}"

cosim up --config "$CFG" --out "$OUT" --mode flight ${PX4_WORLD:+--world "$PX4_WORLD"} --timeout "$((150 + 30 * N))" > "$OUT/up.log" 2>&1 \
  || { tail -40 "$OUT/up.log"; echo "FAIL  stack not healthy (see $OUT/up.log)"; exit 1; }
echo "stack up: simulator, ns3 and $N agent containers healthy"
sleep 8                                   # EKF settle + first poses reach ns-3
if [ "${WAIT_FOR_GUI:-0}" = 1 ]; then
  echo "=== All vehicles are up and waiting on the ground. Start the escort with:   touch \"$OUT/go\"      (auto-starts after 300 s)"
  for i in $(seq 1 300); do [ -e "$OUT/go" ] && break; sleep 1; done
fi
touch "$OUT/go"                           # every agent supervisor waits for this file

for i in $(seq 1 600); do
  left=0; for a in $AGENTS; do [ -e "$OUT/$a.done" ] || left=1; done
  [ $left = 0 ] && break; sleep 1
done
[ $left = 0 ] || echo "WARN  not every agent finished within 600 s"
sleep 2
dc stop ns3 >/dev/null 2>&1               # SIGTERM: ns-3 writes its summary
dc stop simulator >/dev/null 2>&1
dc logs --no-color > "$OUT/containers.log" 2>&1
python3 "$ROOT/tools/analyze_escort.py" "$OUT" "$OUT/compose/experiment_run.yaml"; rc=$?
python3 "$ROOT/tools/plot_comm_map.py" "$OUT" --snapshots 4 > "$OUT/comm_map.log" 2>&1 \
  && echo "signal map (4 snapshots): $OUT/comm_map.png" || echo "note  no signal map (see $OUT/comm_map.log)"
echo "logs: $OUT"; exit $rc
