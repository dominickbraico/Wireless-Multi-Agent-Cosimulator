#!/usr/bin/env bash
# Self-check of the correlated-shadowing loss model (ns3/scenarios/wifi_adhoc_tap/correlated-shadowing-loss-model.*).
# Builds the check program in the ns-3 tree and runs it; no network, no sudo. Exit code = the check program's.
set -u
NS3_DIR="${NS3_DIR:-$HOME/dev/ns-3-build/ns-allinone-3.48/ns-3.48}"
(cd "$NS3_DIR" && ./ns3 build scratch/wifi_adhoc_tap/link_shadowing_check) || { echo "FAIL  build"; exit 1; }
BIN="$NS3_DIR/build/scratch/wifi_adhoc_tap/ns3.48-link_shadowing_check-optimized"
[ -x "$BIN" ] || { echo "FAIL  binary not found: $BIN"; exit 1; }
"$BIN"
