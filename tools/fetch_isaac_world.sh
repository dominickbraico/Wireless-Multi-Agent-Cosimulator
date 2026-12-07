#!/usr/bin/env bash
# Download an Isaac Sim environment from NVIDIA's public asset bucket, with everything it references, into the local mirror the simulator
# container mounts (it has no internet at run time). Runs tools/fetch_isaac_world.py in the Isaac Sim image, which has the USD libraries.
#   tools/fetch_isaac_world.sh <https://omniverse-content-production.s3-us-west-2.amazonaws.com/.../world.usd>
# Mirror: $COSIM_ISAAC_WORLDS (default ~/.cache/cosim/isaac_worlds). Use the printed local path (relative to the mirror) as simulator.isaac_world.
# NVIDIA's assets are under NVIDIA's license terms; they are downloaded to this machine and never added to the repository.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
URL="${1:?usage: tools/fetch_isaac_world.sh <url of a .usd on the NVIDIA asset bucket>}"
MIRROR="${COSIM_ISAAC_WORLDS:-$HOME/.cache/cosim/isaac_worlds}"
IMAGE="${COSIM_ISAAC_IMAGE:-nvcr.io/nvidia/isaac-sim:6.2.0}"
mkdir -p "$MIRROR"
# As root: the image's files are not readable by other users. The mirror is handed back to the caller's user at the end.
docker run --rm --user 0 --entrypoint bash \
  -v "$MIRROR:/mirror" -v "$ROOT/tools/fetch_isaac_world.py:/fetch.py:ro" "$IMAGE" -c '
    E=$(ls -d /isaac-sim/extscache/omni.usd.libs-*)
    PYTHONPATH=$E LD_LIBRARY_PATH=$E/bin:${LD_LIBRARY_PATH:-} HOME=/tmp /isaac-sim/kit/python/bin/python3 /fetch.py "$0" /mirror; rc=$?
    chown -R "$1" /mirror; exit $rc' "$URL" "$(id -u):$(id -g)"
