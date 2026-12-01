#!/usr/bin/env bash
# Link calibration run (docs/LINK_CALIBRATION.md; pass criteria in docs/EXPERIMENTS.md, "Link calibration"), in Docker Compose,
# network only (no simulator, no PX4). The surveyed walk is replayed into the ns-3 pose port while agent1 (the cart) pings
# agent2 (node B) over batman-adv; the run is converted to a simulated survey and compared with the measured half.
#   1. read calibration.survey_dir from the YAML; copy tools/replay_pose_feed.py and the survey's track.csv into OUT (/logs)
#   2. cosim up --mode net; window from survey.json: calib = 0 .. duration/2, valid = duration/2 .. duration
#   3. replay in the ns3 service: 30 s hold at the window start, then the window in real time
#   4. during the hold, ping agent1 -> agent2 once a second until one answers (at most 25 s): batman-adv has a route
#   5. when the hold ends, `ping -D -O -i 0.2 -s 56 -w <window + 2>` from agent1 for the whole window
#   6. cosim down (ns-3 flushes its logs, OUT/ns3/), tools/link_sim_survey.py -> OUT/sim_survey, tools/compare_link.py
# Exit code: compare_link.py's (0 only if every check passed); with --no-compare, 0 if the run and conversion worked.
#   tests/containers_link_calibration.sh [--config YAML] [--half calib|valid] [--window-s S] [--no-compare]
# Default config fmrb_floor3_link.yaml, default half calib. --window-s shortens the window (B = A + S) for smoke runs only;
# a shortened run is not a calibration result. Never tune on --half valid. The host needs the batman_adv module;
# images first: python3 orchestrator/cosim.py build.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CFG="$ROOT/config/experiments/fmrb_floor3_link.yaml"
HALF=calib; WINDOW=""; COMPARE=1; REST=()
while [ $# -gt 0 ]; do
  case "$1" in
    --half)       [ $# -ge 2 ] || { echo "--half needs calib or valid"; exit 2; }; HALF="$2"; shift 2;;
    --half=*)     HALF="${1#--half=}"; shift;;
    --window-s)   [ $# -ge 2 ] || { echo "--window-s needs seconds"; exit 2; }; WINDOW="$2"; shift 2;;
    --window-s=*) WINDOW="${1#--window-s=}"; shift;;
    --no-compare) COMPARE=0; shift;;
    *) REST+=("$1"); shift;;
  esac
done
case "$HALF" in calib|valid) ;; *) echo "--half must be calib or valid, got: $HALF"; exit 2;; esac
set -- "${REST[@]+"${REST[@]}"}"
. "$ROOT/tests/_config_flag.sh"
OUT="${OUT:-$ROOT/logs/link_calibration_${HALF}_$(date +%Y%m%d_%H%M%S)}"; mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"
cosim() { python3 "$ROOT/orchestrator/cosim.py" "$@"; }
HOLD=30

# ---- survey, window, addresses (relative survey_dir is relative to the repository, as in compare_link.py)
VALS="$(cd "$ROOT/orchestrator" && python3 - "$CFG" "$ROOT" <<'PY'
import os, sys, yaml, containers
c = yaml.safe_load(open(sys.argv[1])); cal = c.get("calibration") or {}
sd = cal.get("survey_dir") or "-"
if sd != "-" and not os.path.isabs(sd):
    sd = os.path.join(sys.argv[2], sd)
ip2 = next(a["radio_ip"] for a in c["agents"] if a["name"] == "agent2")
print("\t".join(map(str, (sd, cal.get("antenna_height_m", 1.0), c["network"]["pose"]["port"], containers.plan(c)["mgmt"]["ns3_ip"], ip2))))
PY
)" || { echo "FAIL  cannot read the configuration $CFG"; exit 2; }
IFS=$'\t' read -r SDIR HEIGHT PORT NS3_IP A2_IP <<< "$VALS"
if [ "$SDIR" = - ] || [ ! -f "$SDIR/survey.json" ] || [ ! -f "$SDIR/track.csv" ]; then
  echo "FAIL  no extracted survey at calibration.survey_dir (${SDIR}); extract it from the bag first (docs/LINK_CALIBRATION.md):"
  echo "      source /opt/ros/jazzy/setup.bash && python3 tools/extract_link_survey.py <bags>/floor3-one-node-3-trimmed --node B --out logs/link_survey/floor3-one-node-3-trimmed"
  exit 2
fi
read -r FROM TO <<< "$(python3 - "$SDIR/survey.json" "$HALF" "$WINDOW" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))["duration_s"]
a, b = (0.0, d / 2) if sys.argv[2] == "calib" else (d / 2, d)
if sys.argv[3]:
    b = min(b, a + float(sys.argv[3]))
print(f"{a:.3f} {b:.3f}")
PY
)"
PING_W=$(python3 -c "import sys, math; print(math.ceil(float(sys.argv[2]) - float(sys.argv[1])) + 2)" "$FROM" "$TO")
echo "config $CFG, half $HALF, track window $FROM .. $TO s (hold $HOLD s), ping deadline $PING_W s, logs $OUT"

cp "$CFG" "$OUT/experiment.yaml"
cp "$ROOT/tools/replay_pose_feed.py" "$OUT/replay_pose_feed.py"
cp "$SDIR/track.csv" "$OUT/track.csv"
rm -f "$OUT/replay_log.csv" "$OUT/ping.txt"

trap 'cosim down --out "$OUT" >/dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
cosim up --config "$CFG" --out "$OUT" --mode net --timeout 180 > "$OUT/up.log" 2>&1 || { tail -20 "$OUT/up.log"; echo "FAIL  stack not healthy"; exit 1; }
dc() { docker compose -f "$OUT/compose/docker-compose.yml" "$@"; }

# ---- replay (background) and route check during the hold
dc exec -T ns3 python3 /logs/replay_pose_feed.py --track /logs/track.csv --addr "$NS3_IP" --port "$PORT" \
  --from "$FROM" --to "$TO" --hold "$HOLD" --height "$HEIGHT" --log /logs/replay_log.csv > "$OUT/replay.log" 2>&1 & REPLAY=$!
t0=$(date +%s); route=""
while [ $(( $(date +%s) - t0 )) -lt 25 ]; do
  if dc exec -T agent1 ping -c 1 -W 1 "$A2_IP" >/dev/null 2>&1; then route=$(( $(date +%s) - t0 )); break; fi
  sleep 1
done
if [ -z "$route" ]; then echo "FAIL  no route before the window (agent1 -> agent2 $A2_IP unanswered for 25 s)"; kill $REPLAY 2>/dev/null; exit 1; fi
echo "PASS  route agent1 -> agent2 within ${route} s of the replay start"

# ---- wait for the first row past the hold, then ping for the whole window
playing() { [ -f "$OUT/replay_log.csv" ] && awk -F, -v a="$FROM" 'NR > 1 && $2 + 0 > a + 0 { f = 1; exit } END { exit !f }' "$OUT/replay_log.csv"; }
until playing; do
  kill -0 $REPLAY 2>/dev/null || { echo "FAIL  replay ended before the window ($(tail -3 "$OUT/replay.log"))"; exit 1; }
  sleep 0.1
done
dc exec -T agent1 sh -c "ping -D -O -i 0.2 -s 56 -w $PING_W $A2_IP > /logs/ping.txt 2>&1" & PING=$!
wait $REPLAY; rrc=$?
wait $PING
[ $rrc = 0 ] || { echo "FAIL  replay exited $rrc ($(tail -3 "$OUT/replay.log"))"; exit 1; }
echo "ping: $(grep -E 'packets transmitted' "$OUT/ping.txt" || echo 'no summary')"

# ---- stop the stack (ns-3 writes its logs to OUT/ns3/ and they are handed back to this user), convert, compare
dc logs --no-color > "$OUT/containers.log" 2>&1
cosim down --out "$OUT" >/dev/null 2>&1
python3 "$ROOT/tools/link_sim_survey.py" "$OUT" --ns3-log "$OUT/ns3" --rx-node 0 --out "$OUT/sim_survey" \
  || { echo "FAIL  converting the run (tools/link_sim_survey.py)"; exit 1; }
if [ $COMPARE = 0 ]; then echo "logs: $OUT (comparison skipped)"; exit 0; fi
python3 "$ROOT/tools/compare_link.py" --config "$OUT/experiment.yaml" --half "$HALF" --sim "$OUT/sim_survey" --out "$OUT"; rc=$?
echo "logs: $OUT"; exit $rc
