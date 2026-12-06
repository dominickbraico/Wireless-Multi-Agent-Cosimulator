# syntax=docker/dockerfile:1
#
# The physics-simulator container for Isaac Sim (spike, experimental): Isaac Sim 6.2.0 headless with Pegasus Simulator v5.1.0 (multirotors only), patched for Isaac Sim 6.2.
# Build from the repository root (the base image comes from NVIDIA's registry; `docker login nvcr.io` with an NGC API key, or pull it first):
#   docker build -f docker/sim-isaac.Dockerfile -t cosim-sim-isaac .
# Running it needs the NVIDIA Container Toolkit and COSIM_ACCEPT_ISAAC_EULA=Y (orchestrator/simulators.py; docs/CONTAINERS.md, "Isaac Sim").

# Pegasus at a pinned commit (the v5.1.0 tag) with adapters/isaac_sim/patches/pegasus-isaac-6.2.patch applied. Pegasus has no release for Isaac Sim 6.x
# (checked 2026-12-06); the patch replaces omni.isaac.dynamic_control, which 6.x removed (adapters/isaac_sim/patches/README.md). The Isaac Sim image has
# no `patch` tool, so this stage applies it; a failed hunk fails the build.
FROM alpine:3.20 AS pegasus
RUN apk add --no-cache patch
ADD --keep-git-dir=false https://github.com/PegasusSimulator/PegasusSimulator.git#644da37e9d5268e5f9a34e78bdcfd57a8bab82b4 /opt/pegasus
COPY adapters/isaac_sim/patches/pegasus-isaac-6.2.patch /tmp/pegasus-isaac-6.2.patch
RUN cd /opt/pegasus && patch -p1 --forward --no-backup-if-mismatch < /tmp/pegasus-isaac-6.2.patch

FROM nvcr.io/nvidia/isaac-sim:6.2.0

# Root, because the base image's user (isaac-sim, uid 1234) cannot write the bind-mounted /logs, and /isaac-sim is readable by that user only.
USER root

# Pegasus is used from PYTHONPATH without `pip install -e`: its setup.py edits Isaac Sim's kit app files. The container network is internal at run time,
# so everything is fetched here. pymavlink is its only dependency that Isaac Sim's Python lacks (checked on 2026-11-03 for 5.1.0, 2026-12-06 for 6.2.0).
COPY --from=pegasus /opt/pegasus /opt/pegasus
RUN /isaac-sim/python.sh -m pip install --no-cache-dir --target /opt/pylib pymavlink

COPY adapters/ /opt/cosim/adapters/
COPY orchestrator/ /opt/cosim/orchestrator/
COPY docker/entrypoints/isaac-entrypoint.sh /opt/cosim/entrypoint.sh
ENTRYPOINT ["/opt/cosim/entrypoint.sh"]
