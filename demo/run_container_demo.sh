#!/usr/bin/env bash
# The containerized flight (the YAML's scenario: leader-follower, or the mesh-dropout demonstration) with the Gazebo GUI and a LIVE 2D map of every agent pair's signal strength.
# The simulation runs in Docker (one container per agent, ns-3, simulator); the Gazebo GUI and the map window run on the host.
#
#   demo/run_container_demo.sh [--config YAML] [--world NAME] [--no-gui] [--no-map] [--no-markers] [--show-plan] [--halos] [--no-prompt] [--wireshark AGENT]
#
#   --config Y   experiment YAML (default: config/experiments/five_agent_wifi.yaml). Its `scenario.type` picks the flight: leader_follower (default), mesh_dropout
#                rover_drive (e.g. config/experiments/isaac_rover_two_agent.yaml) or rover_escort (config/experiments/isaac_rivermark_escort.yaml),
#                e.g. --config config/experiments/four_agent_mesh_dropout_baylands.yaml (docs/MESH_DROPOUT.md)
#   --world N    Gazebo world (default: from the YAML; Fuel models, e.g. baylands, are downloaded once into a host cache, see docs/CONTAINERS.md)
#   --no-gui     do not open the Gazebo GUI           --no-map  do not open the live map
#   --no-markers do not draw the coloured trail behind each vehicle in the Gazebo GUI (demo/path_markers.py); --show-plan also draws the planned paths, --halos a yellow halo on each vehicle
#   --no-prompt  start the flight after a 5 s countdown instead of waiting for Enter
#   --camera M   Isaac Sim only: the viewport camera follows the vehicles. M = an agent name (chase it), all (every vehicle in view), top (overhead)
#                or free (default: you move it). Switch while running: echo <M> > <log dir>/camera (adapters/isaac_sim/follow_cam.py)
#   --wireshark A  batman-adv configs (network.mesh): Wireshark on the host shows agent A's mesh0 live (what enters the emulated radio), filtered to
#                relayed pings. With batman-adv a terminal window also shows agent1's current route to agent3 (tools/batman_watch.py).
#                e.g. demo/run_container_demo.sh --config config/experiments/batman_transition.yaml --wireshark agent2   (docs/CONTAINERS.md)
# Needs: Docker with the images built (python3 orchestrator/cosim.py build), a desktop session, Gazebo Harmonic on the host
# (for the GUI) and python3 with matplotlib + Tk (for the map). No sudo.
# Env: SIDE (square side, default 14 m), ALT (default 6 m), SPEED (default 1.5 m/s)   (leader-follower only; the mesh-dropout plan comes from the YAML)
# Isaac Sim (a YAML with simulator.type isaac, experimental; e.g. config/experiments/isaac_four_agent_mesh_dropout.yaml): instead of the Gazebo GUI, Isaac Sim opens its own window
# on this X11 display from inside the simulator container (COSIM_ISAAC_GUI, orchestrator/simulators.py). Needs COSIM_ACCEPT_ISAAC_EULA=Y, an X11 session and xauth; --world and the
# trail markers do not apply. Rendering the window slows the simulation, so such a run is a demonstration, not a valid measurement (docs/EXPERIMENTS.md).
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
GUI=1; MAP=1; MARKERS=1; SHOWPLAN=""; HALOS=""; PROMPT=1; WORLD=""; WSAGENT=""; CFG="$ROOT/config/experiments/five_agent_wifi.yaml"
while [ $# -gt 0 ]; do case "$1" in
  --no-gui) GUI=0;; --no-map) MAP=0;; --no-markers) MARKERS=0;; --show-plan) SHOWPLAN=1;; --halos) HALOS=1;; --no-prompt) PROMPT=0;;
  --world) shift; WORLD="${1:?--world needs a name}";;
  --camera) shift; export COSIM_ISAAC_CAMERA="${1:?--camera needs a mode: an agent name, all, top or free}";;
  --wireshark) shift; WSAGENT="${1:?--wireshark needs an agent name, e.g. agent2}";;
  --config) shift; CFG="${1:?--config needs a path}";; --config=*) CFG="${1#--config=}";;
  *) echo "unknown option $1"; exit 2;; esac; shift; done
[ -f "$CFG" ] || { echo "config not found: $CFG"; exit 2; }
CFG="$(cd "$(dirname "$CFG")" && pwd)/$(basename "$CFG")"
OUT="$ROOT/logs/container_demo_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
SIDE="${SIDE:-14.0}"; ALT="${ALT:-6.0}"; SPEED="${SPEED:-1.5}"
SCEN="$(python3 -c "import yaml,sys; print((yaml.safe_load(open(sys.argv[1])).get('scenario') or {}).get('type', 'leader_follower'))" "$CFG")"
SIMTYPE="$(python3 -c "import yaml,sys; print(yaml.safe_load(open(sys.argv[1]))['simulator']['type'])" "$CFG")"
MESH="$(python3 -c "import yaml,sys; print(((yaml.safe_load(open(sys.argv[1])).get('network') or {}).get('mesh') or {}).get('routing', ''))" "$CFG")"
case "$SCEN" in
  leader_follower) TESTSCRIPT="$ROOT/tests/containers_leader_follower.sh";;
  mesh_dropout)    TESTSCRIPT="$ROOT/tests/containers_mesh_dropout.sh"
                   [ "$MESH" = batman_adv ] && TESTSCRIPT="$ROOT/tests/containers_batman_transition.sh";;
  rover_drive)     TESTSCRIPT="$ROOT/tests/containers_rover.sh";;
  rover_escort)    TESTSCRIPT="$ROOT/tests/containers_escort.sh";;
  *) echo "unknown scenario.type '$SCEN' in $CFG"; exit 2;;
esac
TESTPID=""; GUIPID=""; MAPPID=""; MARKPID=""; WSPID=""
say() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
on_exit() {
  trap - INT TERM EXIT
  [ -n "$MAPPID" ] && kill "$MAPPID" 2>/dev/null
  [ -n "$MARKPID" ] && kill "$MARKPID" 2>/dev/null
  [ -n "$GUIPID" ] && kill "$GUIPID" 2>/dev/null
  [ -n "$WSPID" ] && kill "$WSPID" 2>/dev/null
  if [ -n "$TESTPID" ] && kill -0 "$TESTPID" 2>/dev/null; then
    echo "stopping the simulation..."; kill -TERM "$TESTPID" 2>/dev/null
    for _ in $(seq 1 60); do kill -0 "$TESTPID" 2>/dev/null || break; sleep 1; done
  fi
}
trap 'exit 130' INT TERM
trap on_exit EXIT

say "Preflight"
docker image inspect cosim-agent cosim-ns3 "cosim-sim-$SIMTYPE" >/dev/null 2>&1 || { echo "Images missing. Build them:  python3 $ROOT/orchestrator/cosim.py build --config $CFG"; exit 1; }
[ -n "${DISPLAY:-}" ] || { echo "No DISPLAY: the GUI and the map need a desktop session (use --no-gui --no-map for a headless run)."; GUI=0; MAP=0; }
if [ "$SIMTYPE" = isaac ]; then
  [ "${COSIM_ACCEPT_ISAAC_EULA:-}" = Y ] || { echo "Isaac Sim needs you to accept NVIDIA's licence: set COSIM_ACCEPT_ISAAC_EULA=Y (docs/CONTAINERS.md, \"Isaac Sim\")."; exit 1; }
  if [ $GUI = 1 ]; then
    # Isaac Sim's window comes from the simulator container over the X11 socket. Its hostname differs from the host's, so it gets a copy of this display's cookie
    # with the wildcard family (ffff) instead of opening the X server with xhost.
    command -v xauth >/dev/null || { echo "The Isaac Sim window needs xauth (sudo apt install xauth). Use --no-gui to run headless."; exit 1; }
    : > "$OUT/isaac.xauth"
    xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$OUT/isaac.xauth" nmerge - 2>/dev/null
    [ -s "$OUT/isaac.xauth" ] || { echo "Could not copy the X11 cookie of display $DISPLAY (is this an X11 session?). Use --no-gui to run headless."; exit 1; }
    export COSIM_ISAAC_GUI=1 COSIM_ISAAC_XAUTH="$OUT/isaac.xauth"
  fi
elif [ $GUI = 1 ]; then
  [ -x /usr/bin/gz ] || { echo "The Gazebo GUI needs Gazebo Harmonic on the host (/usr/bin/gz). Use --no-gui, or install it (docs/SETUP.md)."; exit 1; }
  [ -d "$HOME/.simulation-gazebo/models/x500" ] || { echo "PX4's Gazebo models are missing on the host: run px4/fetch_gazebo_models.sh"; exit 1; }
fi
if [ -n "$WSAGENT" ]; then
  [ "$MESH" = batman_adv ] || { echo "--wireshark needs a batman-adv config (network.mesh.routing: batman_adv), e.g. config/experiments/batman_transition.yaml"; exit 2; }
  python3 -c "import yaml,sys; sys.exit(0 if sys.argv[2] in [a['name'] for a in yaml.safe_load(open(sys.argv[1]))['agents']] else 1)" "$CFG" "$WSAGENT" \
    || { echo "--wireshark: no agent named $WSAGENT in $CFG"; exit 2; }
  command -v wireshark >/dev/null || { echo "--wireshark needs Wireshark on the host (sudo apt install wireshark)"; exit 1; }
  [ -n "${DISPLAY:-}" ] || { echo "--wireshark needs a desktop session"; exit 1; }
fi
if [ $MAP = 1 ]; then python3 -c "import matplotlib, tkinter" 2>/dev/null || { echo "The live map needs matplotlib and Tk (sudo apt install python3-tk). Use --no-map to skip."; exit 1; }; fi
# host-side address on the management network: the Docker bridge's gateway (see orchestrator/containers.py)
GWIP="$(python3 "$ROOT/orchestrator/containers.py" "$CFG" | python3 -c "import json,sys; print(json.load(sys.stdin)['mgmt']['gateway'])")"
GZPART="$(python3 -c "import yaml,sys; print(yaml.safe_load(open(sys.argv[1]))['simulator'].get('gz_partition', ''))" "$CFG")"     # empty for Isaac Sim
echo "logs: $OUT   (host reaches the simulator from $GWIP, gz partition $GZPART)"

say "Starting the containers: simulator, ns-3 and one per agent (about 1 to 3 min)"
# PX4_WORLD empty means the YAML's world (the test script only passes --world when it is non-empty)
REPEAT=$([ "$SCEN" = rover_drive ] && [ $PROMPT = 1 ] && echo 1 || echo 0) WAIT_FOR_GUI=1 OUT="$OUT" SIDE="$SIDE" ALT="$ALT" SPEED="$SPEED" PX4_WORLD="$WORLD" \
  "$TESTSCRIPT" --config "$CFG" > "$OUT/test.out" 2>&1 &
TESTPID=$!
for i in $(seq 1 400); do grep -q "waiting on the ground" "$OUT/test.out" 2>/dev/null && break
  kill -0 $TESTPID 2>/dev/null || { echo "stack failed to start:"; tail -20 "$OUT/test.out"; exit 1; }; sleep 1; done
grep -q "waiting on the ground" "$OUT/test.out" || { echo "timed out starting the stack:"; tail -15 "$OUT/test.out"; exit 1; }
echo "all vehicles are up on the ground."

if [ -n "$WSAGENT" ]; then
  # Live capture of the agent's mesh0 (Ethernet frames entering the emulated radio) piped into Wireshark on the host. The display filter
  # shows batman-adv unicast frames that carry ICMP: on the relay each ping appears twice, arriving from one neighbour and leaving to the
  # other with a batman TTL one lower (columns: Ethernet source and destination). Clear the filter to see originator messages too.
  docker compose -f "$OUT/compose/docker-compose.yml" exec -T "$WSAGENT" tcpdump -i mesh0 -U -w - 2>/dev/null \
    | wireshark -k -i - -Y "batadv.unicast && icmp" > "$OUT/wireshark.log" 2>&1 &
  WSPID=$!; echo "Wireshark opened on $WSAGENT's mesh0 (filter: batadv.unicast && icmp)"
fi
if [ "$MESH" = batman_adv ] && [ -n "${DISPLAY:-}" ] && command -v gnome-terminal >/dev/null; then
  gnome-terminal --title "batman-adv route agent1 -> agent3" -- python3 "$ROOT/tools/batman_watch.py" "$OUT" > /dev/null 2>&1 \
    && echo "route window opened (agent1's next hop toward agent3, once per second)"
fi

# The map is opened only now: it competes for CPU, and PX4's start-up is the real-time-sensitive part of a run.
if [ $MAP = 1 ]; then
  python3 "$ROOT/tools/plot_comm_map.py" "$OUT" --live > "$OUT/map.log" 2>&1 &
  MAPPID=$!; echo "live map window opened"
fi

if [ $GUI = 1 ] && [ "$SIMTYPE" = isaac ]; then
  echo "The Isaac Sim window was opened by the simulator container (drag in it to move the camera)."
  echo "Camera: ${COSIM_ISAAC_CAMERA:-free}. Switch at any time with one of:"
  echo "  $(python3 -c "import yaml,sys; print(' | '.join(['echo ' + a['name'] for a in yaml.safe_load(open(sys.argv[1]))['agents']] + ['echo all', 'echo top', 'echo free']))" "$CFG") > \"$OUT/camera\""
elif [ $GUI = 1 ]; then
  say "Opening the Gazebo GUI (on the host, attached to the simulator container)"
  # clean environment so ROS 2's gz stub / libraries cannot interfere
  GZENV=(env -i HOME="$HOME" DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}"
         WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" PATH=/usr/bin:/bin GZ_CONFIG_PATH=/usr/share/gz GZ_PARTITION="$GZPART" GZ_IP="$GWIP"
         GZ_SIM_RESOURCE_PATH="$HOME/.simulation-gazebo/models:$HOME/.simulation-gazebo/worlds")
  "${GZENV[@]}" /usr/bin/gz sim -g > "$OUT/gui.log" 2>&1 &
  GUIPID=$!
  up=0
  for i in $(seq 1 60); do
    "${GZENV[@]}" timeout 4 /usr/bin/gz service -l 2>/dev/null | grep -q "^/gui/move_to/pose" && { up=1; break; }
    kill -0 $GUIPID 2>/dev/null || break; sleep 1; done
  if [ $up = 0 ]; then
    echo "The GUI did not connect to the simulator within 60 s. See $OUT/gui.log"; tail -5 "$OUT/gui.log"
    echo "Check that the host can reach the simulator:  ping -c1 $(python3 "$ROOT/orchestrator/containers.py" "$CFG" | python3 -c "import json,sys; print(json.load(sys.stdin)['mgmt']['sim_ip'])")"
  else
    echo "GUI connected."
    read -r CX CY CZ QX QY QZ QW < <(python3 "$ROOT/demo/overview_camera.py" "$CFG" "$SIDE")
    "${GZENV[@]}" /usr/bin/gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req 'data: ""' >/dev/null 2>&1
    "${GZENV[@]}" /usr/bin/gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 2000 \
        --req "pose: {position: {x: $CX, y: $CY, z: $CZ} orientation: {x: $QX, y: $QY, z: $QZ, w: $QW}}" >/dev/null 2>&1 \
        && echo "overview camera set (drag in the GUI to adjust)" || echo "could not set the camera automatically; adjust it by hand"
    # (GUI-side markers only; demo/path_markers.py)
    if [ $MARKERS = 1 ]; then
      # a trail that grows behind each vehicle, in the agent's map colour (stopped when the demo exits); --show-plan adds the planned paths
      "${GZENV[@]}" /usr/bin/python3 "$ROOT/demo/path_markers.py" "$CFG" --trace "$OUT" ${SHOWPLAN:+--plan} ${HALOS:+--halos} > "$OUT/markers.log" 2>&1 &
      MARKPID=$!; echo "drawing a coloured trail behind each vehicle in the GUI"
    fi
  fi
fi

if [ $PROMPT = 1 ]; then
  say "Ready. Arrange the simulator and map windows side by side (start your screen recorder), then press Enter to fly."
  read -r _
else
  say "Starting the flight in 5 s"; sleep 5
fi
touch "$OUT/go"
if [ "$SCEN" = mesh_dropout ]; then
  MMODE="$(python3 -c "import yaml,sys; print(((yaml.safe_load(open(sys.argv[1])).get('scenario') or {}).get('mesh_dropout') or {}).get('mode', 'roam'))" "$CFG")"
  if [ "$MESH" = batman_adv ]; then
    say "Flying: agent3 flies east past agent2, out of agent1's range, holds 15 s and returns; batman-adv relays agent1 <-> agent3 through agent2 meanwhile (about 1 min)"
  elif [ "$MMODE" = roam ]; then
    say "Flying: take-off, then every agent flies its own seeded random path (links drop out and recover as they move apart and together) and returns to its spawn point (about 2 min)"
  else
    say "Flying: take-off, the wanderer flies its seeded random path and an excursion that drops links, then returns to its spawn point (about 2 to 3 min)"
  fi
elif [ "$SCEN" = rover_drive ]; then
  say "Driving: every rover arms, drives a square from its spawn point (scenario.rover_drive) and disarms (about 40 s)"
  if [ $PROMPT = 1 ]; then                               # the stack stays up between drives (tests/containers_rover.sh REPEAT=1)
    seen=0
    while kill -0 $TESTPID 2>/dev/null; do
      c=$(grep -c "^=== Drive [0-9]* finished" "$OUT/test.out" 2>/dev/null); c=${c:-0}
      if [ "$c" -gt "$seen" ]; then
        seen=$c; [ "$c" -gt 1 ] && grep -E "^(PASS|FAIL)  .* drive $c " "$OUT/test.out"
        printf '\nDrive %s finished. Press Enter to drive the square again from where the rovers are, or type q and Enter to finish: ' "$c"
        read -r ans
        if [ "$ans" = q ]; then touch "$OUT/stop"; break; fi
        say "Driving again"; touch "$OUT/again"
      fi
      sleep 1
    done
  fi
elif [ "$SCEN" = rover_escort ]; then
  say "Escort: the drones take off, then each rover drives its leg and its drone follows it over the emulated link; the drones land when their rover stops (about 2 min)"
else
  say "Flying: take-off, the leader flies a ${SIDE} m square, the followers track it over the emulated link (about 90 s)"
fi
wait $TESTPID; RC=$?
TESTPID=""
[ -n "$MARKPID" ] && { kill "$MARKPID" 2>/dev/null; MARKPID=""; }     # the drawn trace stays in the GUI
say "Finished. Checks:"
grep -E "^(PASS|FAIL|RESULT)|^plan:|formation error|swarm link|^heartbeats:|^modelled drop" "$OUT/test.out" | cut -c1-260
grep -h "^note  RTF" "$OUT/test.out" | cut -c1-230
if grep -q "^note  RTF" "$OUT/test.out"; then
  echo "(Attaching the Gazebo GUI makes the simulator pause for a moment while it sends the scene. That happens on the ground before take-off, so the check"
  echo " measures the real-time factor from take-off on; the whole-run figure above is reported for transparency. Real-time factor = simulated time / wall time.)"
fi
if grep -q "^FAIL  Gazebo RTF" "$OUT/test.out"; then
  echo "The real-time factor fell under the threshold DURING the flight (not the GUI attach). Dips under 0.5 at sim times: $(awk -F, 'NR>1 && $3<0.5 {printf "%d ", $2}' "$OUT/bridge/rtf.csv")"
fi
if [ "$MESH" = batman_adv ]; then
  echo; echo "Route log: $OUT/mesh_routes/   captures: $OUT/capture/ (open the *_mesh0.pcap files in Wireshark)   report: $OUT/batman_report.json"
elif [ "$SCEN" = rover_escort ]; then
  echo; echo "Report: $OUT/escort_report.json     final map: $OUT/comm_map.png     all logs: $OUT"
elif [ "$SCEN" = rover_drive ]; then
  echo; echo "Report: $OUT/rover_report.json     PX4 positions: $OUT/rover/     all logs: $OUT"
elif [ "$SCEN" = mesh_dropout ]; then
  echo; echo "Maps before / during / after the dropout: $OUT/comm_map_dropout.png     timeline: $OUT/mesh_dropout.png     all logs: $OUT"
else
  echo; echo "Final map: $OUT/comm_map.png     plots: $OUT/formation.png     all logs: $OUT"
fi
if [ $PROMPT = 1 ] && { [ -n "$GUIPID" ] || [ -n "$MAPPID" ]; }; then
  echo "The Gazebo and map windows stay open. Press Enter to close them."; read -r _
fi
exit $RC
