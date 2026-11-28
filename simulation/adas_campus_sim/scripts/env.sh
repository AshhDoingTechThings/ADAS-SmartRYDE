#!/usr/bin/env bash
# Source this file (bash or zsh) before building or running anything:
#     source scripts/env.sh
# It activates the isolated RoboStack conda environment, sources the colcon
# install space (if built) and sets the macOS-specific DDS / Gazebo settings.
_ADAS_WS="$(cd "$(dirname "${BASH_SOURCE[0]:-${(%):-%x}}")/.." && pwd)"
export ADAS_SIM_WS="$_ADAS_WS"
# Initialise conda for this (possibly non-interactive) shell.
_conda_base=""
if command -v conda >/dev/null 2>&1; then _conda_base="$(conda info --base 2>/dev/null)"; fi
for c in "$_conda_base" /opt/homebrew/Caskroom/miniforge/base /opt/homebrew/Caskroom/miniconda/base "$HOME/miniforge3" "$HOME/mambaforge" "$HOME/miniconda3"; do
  if [ -n "$c" ] && [ -f "$c/etc/profile.d/conda.sh" ]; then . "$c/etc/profile.d/conda.sh"; break; fi
done
conda activate adas_sim || { echo "conda env 'adas_sim' not found - see README 'Install'"; return 1; }
if [ -n "$ZSH_VERSION" ] && [ -f "$_ADAS_WS/install/setup.zsh" ]; then . "$_ADAS_WS/install/setup.zsh";
elif [ -f "$_ADAS_WS/install/setup.bash" ]; then . "$_ADAS_WS/install/setup.bash"; fi
# macOS: Fast-DDS shared memory fails here; use UDP with large buffers (see config/fastdds_udp_large_buffers.xml)
if [ "$(uname)" = "Darwin" ]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$_ADAS_WS/config/fastdds_udp_large_buffers.xml"; fi
export GZ_IP=127.0.0.1                       # Gazebo transport on loopback only
# NOTE: do not set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST here - with rmw_fastrtps it replaces the
# transport settings of the profile above and large camera images are dropped again (verified).
export RCUTILS_COLORIZED_OUTPUT=1
echo "[adas_sim] ROS_DISTRO=$ROS_DISTRO  workspace=$_ADAS_WS  (simulation only - no hardware outputs)"
