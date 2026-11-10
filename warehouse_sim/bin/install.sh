#!/usr/bin/env bash
# One-time setup for jarvis on Ubuntu. Safe to re-run.
#
# Usage: install.sh [--docker] [--no-deps]
#   --docker   Also install Docker and build the Clearpath Ridgeback image
#   --no-deps  Only install the jarvis command; skip Gazebo/ROS installation
#
# Ubuntu 24.04 gets ROS 2 Jazzy + Gazebo Harmonic from apt. Other Ubuntu
# versions get Gazebo Harmonic in a micromamba env (gz-harmonic).
set -eo pipefail

SIM_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
BIN_DIR="$HOME/.local/bin"
MAMBA_ENV=gz-harmonic
export MAMBA_ROOT_PREFIX="${MAMBA_ROOT_PREFIX:-$HOME/micromamba}"

WITH_DOCKER=0
WITH_DEPS=1
for arg in "$@"; do
    case "$arg" in
        --docker) WITH_DOCKER=1 ;;
        --no-deps) WITH_DEPS=0 ;;
        -h|--help) sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "install.sh: unknown option '$arg'" >&2; exit 1 ;;
    esac
done

step() { echo; echo "==> $*"; }

# shellcheck disable=SC1091
. /etc/os-release
CODENAME="${UBUNTU_CODENAME:-$VERSION_CODENAME}"
[[ "${ID:-} ${ID_LIKE:-}" == *ubuntu* ]] \
    || echo "Warning: this script targets Ubuntu; detected '${PRETTY_NAME:-unknown}'."

micromamba_exe() {
    local exe
    for exe in "${MAMBA_EXE:-}" "$(command -v micromamba 2>/dev/null || true)" "$BIN_DIR/micromamba"; do
        [ -n "$exe" ] && [ -x "$exe" ] && { echo "$exe"; return 0; }
    done
    return 1
}

mamba_env_exists() {
    local exe
    exe="$(micromamba_exe)" || return 1
    "$exe" env list 2>/dev/null | awk '{print $1}' | grep -qx "$MAMBA_ENV"
}

install_ros_apt() {
    step "Installing ROS 2 Jazzy + Gazebo Harmonic from apt (sudo required)"
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl
    sudo add-apt-repository -y universe
    if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
        local version
        version="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
            | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
        [ -n "$version" ] || { echo "Could not determine ros-apt-source version." >&2; exit 1; }
        curl -fsSL -o /tmp/ros2-apt-source.deb \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.${CODENAME}_all.deb"
        sudo dpkg -i /tmp/ros2-apt-source.deb
        rm -f /tmp/ros2-apt-source.deb
    fi
    sudo apt-get update
    sudo apt-get install -y ros-jazzy-desktop ros-jazzy-ros-gz
}

install_mamba_env() {
    local exe
    if ! exe="$(micromamba_exe)"; then
        step "Installing micromamba into $BIN_DIR"
        mkdir -p "$BIN_DIR"
        curl -fsSL https://micro.mamba.pm/api/micromamba/linux-64/latest \
            | tar -xj -C "$BIN_DIR" --strip-components=1 bin/micromamba
        exe="$BIN_DIR/micromamba"
    fi
    step "Creating micromamba env '$MAMBA_ENV' with Gazebo Harmonic (gz-sim8)"
    "$exe" create -y -n "$MAMBA_ENV" -c conda-forge gz-sim8
}

if [ "$WITH_DEPS" = 1 ]; then
    if [ -f /opt/ros/jazzy/setup.bash ]; then
        step "ROS 2 Jazzy already installed in /opt/ros/jazzy"
    elif mamba_env_exists; then
        step "micromamba env '$MAMBA_ENV' already exists"
    elif [ "$CODENAME" = noble ]; then
        install_ros_apt
    else
        echo "Ubuntu '$CODENAME' has no ROS 2 Jazzy apt packages (Jazzy needs 24.04 noble)."
        echo "Installing Gazebo Harmonic through micromamba instead."
        install_mamba_env
    fi
fi

if [ "$WITH_DOCKER" = 1 ]; then
    if ! command -v docker >/dev/null 2>&1; then
        step "Installing Docker (sudo required)"
        sudo apt-get update
        sudo apt-get install -y docker.io
    fi
    if ! id -nG "$USER" | tr ' ' '\n' | grep -qx docker; then
        step "Adding $USER to the docker group (log out and back in to apply)"
        sudo usermod -aG docker "$USER"
    fi
    if docker image inspect warehouse-ridgeback >/dev/null 2>&1; then
        step "Docker image warehouse-ridgeback already built"
    else
        step "Building Docker image warehouse-ridgeback"
        if docker info >/dev/null 2>&1; then
            docker build -t warehouse-ridgeback "$SIM_DIR/docker"
        else
            sudo docker build -t warehouse-ridgeback "$SIM_DIR/docker"
        fi
    fi
fi

step "Installing the jarvis command into $BIN_DIR"
mkdir -p "$BIN_DIR"
chmod +x "$SIM_DIR/bin/jarvis" "$SIM_DIR/docker/run_ridgeback.sh"
ln -sfn "$SIM_DIR/bin/jarvis" "$BIN_DIR/jarvis"
echo "$BIN_DIR/jarvis -> $SIM_DIR/bin/jarvis"

# shellcheck disable=SC2016
PATH_LINE='case ":$PATH:" in *":$HOME/.local/bin:"*) ;; *) export PATH="$HOME/.local/bin:$PATH" ;; esac'
if grep -qF '.local/bin' "$HOME/.bashrc" 2>/dev/null; then
    echo "$BIN_DIR is already on PATH in ~/.bashrc"
else
    printf '\n# jarvis (warehouse_sim)\n%s\n' "$PATH_LINE" >> "$HOME/.bashrc"
    echo "Added $BIN_DIR to PATH in ~/.bashrc"
fi

echo
echo "Done. Open a new terminal, or run:"
echo "  source ~/.bashrc && jarvis"
