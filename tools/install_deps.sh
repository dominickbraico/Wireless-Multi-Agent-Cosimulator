#!/usr/bin/env bash
# tools/install_deps.sh — take a bare Ubuntu 24.04 machine to native-ready.
# Safe to re-run: skips anything already set up. Run as your normal user (uses sudo).
set -eo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SUDO=""; [[ $EUID -ne 0 ]] && SUDO="sudo"
warn() { echo "WARNING: $*" >&2; }
step() { echo; echo "==> $*"; }

# --- 0. OS check ------------------------------------------------------------
. /etc/os-release
if [[ "$VERSION_ID" != "24.04" ]]; then
  echo "This project targets Ubuntu 24.04; found $PRETTY_NAME. Aborting." >&2
  exit 1
fi

# --- 1. Base packages -------------------------------------------------------
step "Base packages"
$SUDO apt-get update
$SUDO apt-get install -y software-properties-common curl gnupg lsb-release git \
  build-essential cmake ninja-build iproute2 nftables tcpdump libyaml-cpp-dev \
  python3 python3-pip python3-matplotlib python3-yaml
$SUDO add-apt-repository -y universe

# --- 2. Apt sources: ROS 2 and Gazebo (OSRF) --------------------------------
step "ROS 2 apt source"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ROS_APT_SOURCE_VERSION=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${VERSION_CODENAME}_all.deb"
  $SUDO dpkg -i /tmp/ros2-apt-source.deb
else
  echo "already present"
fi

step "Gazebo (OSRF) apt source"
if [[ ! -f /etc/apt/sources.list.d/gazebo-stable.list ]]; then
  $SUDO curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable ${VERSION_CODENAME} main" \
    | $SUDO tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
else
  echo "already present"
fi

# --- 3. ROS 2 Jazzy + Gazebo Harmonic --------------------------------------
step "ROS 2 Jazzy, Cyclone DDS, Gazebo Harmonic"
$SUDO apt-get update
$SUDO apt-get install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-rmw-cyclonedds-cpp gz-harmonic

# --- 4. Docker --------------------------------------------------------------
step "Docker"
if command -v docker >/dev/null 2>&1; then
  echo "already installed: $(docker --version)"   # don't mix docker.io with an existing Docker CE install
else
  $SUDO apt-get install -y docker.io docker-compose-v2 docker-buildx
fi
if ! id -nG "$USER" | grep -qw docker; then
  warn "$USER is not in the 'docker' group. Either use sudo for docker, or run:"
  warn "  sudo usermod -aG docker $USER   (root-equivalent access; ask the machine admin on shared PCs)"
fi

# --- 5. batman-adv kernel module -------------------------------------------
step "batman-adv"
$SUDO apt-get install -y batctl "linux-modules-extra-$(uname -r)" \
  || warn "could not install linux-modules-extra for kernel $(uname -r); mesh routing may be unavailable"
$SUDO modprobe batman-adv || warn "could not load batman-adv"

# --- 6. rosdep for ros2_ws --------------------------------------------------
step "rosdep"
[[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || $SUDO rosdep init
rosdep update
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths "$REPO_ROOT/ros2_ws/src" --ignore-src -y --rosdistro jazzy \
  || warn "rosdep could not resolve every key; check the output above"

# --- 7. Shell setup ---------------------------------------------------------
grep -qxF "source /opt/ros/jazzy/setup.bash" ~/.bashrc \
  || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc

# --- 8. Summary -------------------------------------------------------------
step "Summary"
echo "cmake:   $(cmake --version | head -1)"
echo "ROS:     ${ROS_DISTRO:-not sourced}"
echo "gz:      $(/usr/bin/gz sim --version 2>/dev/null | head -1 || echo missing)"
echo "docker:  $(docker --version 2>/dev/null || echo missing)"
echo "python:  matplotlib $(python3 -c 'import matplotlib; print(matplotlib.__version__)' 2>/dev/null || echo missing)"
lsmod | grep -q batman_adv && echo "batman:  loaded" || echo "batman:  not loaded"
if [[ "$(sysctl -n kernel.apparmor_restrict_unprivileged_userns 2>/dev/null)" == "1" ]]; then
  warn "kernel.apparmor_restrict_unprivileged_userns=1: tests/run_rootless.sh may fail; use sudo or see SETUP.md"
fi
echo; echo "Done. Open a new terminal (or 'source ~/.bashrc'), then run: ns3/build_ns3.sh"
