#!/usr/bin/env bash
# Source this file once in your shell to configure the runtime/build environment
# for legged_mujoco (removes host robotpkg/ROS library pollution, adds vendored
# libraries, sets up WSLg display defaults):
#
#   source scripts/env.sh
#   ./build/apps/run_sim 2500 view
#
# You can also append `source /path/to/legged_mujoco/scripts/env.sh` to ~/.bashrc.

_legged_mujoco_strip_path() {
  local var_name="$1"; shift
  local value="${!var_name:-}"
  [ -z "$value" ] && return 0
  local out="" entry skip pat
  local IFS=':'
  for entry in $value; do
    [ -z "$entry" ] && continue
    skip=0
    for pat in "$@"; do
      # shellcheck disable=SC2254
      case "$entry" in
        $pat) skip=1; break ;;
      esac
    done
    if [ "$skip" -eq 0 ]; then
      out="${out:+$out:}$entry"
    fi
  done
  export "${var_name}=${out}"
}

if [ -n "${BASH_SOURCE[0]:-}" ]; then
  _legged_mujoco_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
else
  _legged_mujoco_script_dir="$(pwd)/scripts"
fi
_legged_mujoco_root="$(cd "${_legged_mujoco_script_dir}/.." && pwd)"

# 1) Sanitize environment variables polluted by /opt/openrobots (robotpkg) / ROS.
#    Same-SONAME libraries in /opt/openrobots would otherwise shadow our workspace builds.
_legged_mujoco_strip_path LD_LIBRARY_PATH "/opt/openrobots*" "/opt/ros/*/lib*"
_legged_mujoco_strip_path CMAKE_PREFIX_PATH "/opt/openrobots*" "/opt/ros*"
_legged_mujoco_strip_path PKG_CONFIG_PATH "/opt/openrobots*"
_legged_mujoco_strip_path PYTHONPATH "/opt/openrobots*" "/opt/ros*"

# 2) Prefer the workspace-local build of the project and its vendored third-party prefix.
export LEGGED_MUJOCO_ROOT="${_legged_mujoco_root}"
export LEGGED_MUJOCO_VENDOR_PREFIX="${_legged_mujoco_root}/third_party/install"
export PATH="${_legged_mujoco_root}/build/apps:${_legged_mujoco_root}/scripts:${PATH}"
export LD_LIBRARY_PATH="${LEGGED_MUJOCO_VENDOR_PREFIX}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export CMAKE_PREFIX_PATH="${LEGGED_MUJOCO_VENDOR_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"

# 3) WSL2 / WSLg display defaults (generated at import time by Microsoft WSLg).
#    On WSLg the default D3D12/GL path is slow and can crash at GL teardown, so we
#    default to Mesa software rendering (llvmpipe) unless the user overrides it.
if [ -n "${WSL_DISTRO_NAME:-}" ] || grep -qi microsoft /proc/version 2>/dev/null; then
  export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}"
  if [ -z "${DISPLAY:-}" ] && [ -d /mnt/wslg ]; then
    export DISPLAY=":0"
  fi
  if [ -z "${WAYLAND_DISPLAY:-}" ] && [ -e /mnt/wslg/wayland-0 ]; then
    export WAYLAND_DISPLAY="wayland-0"
  fi
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
fi

unset _legged_mujoco_strip_path _legged_mujoco_script_dir _legged_mujoco_root

echo "[legged_mujoco env] LEGGED_MUJOCO_ROOT=${LEGGED_MUJOCO_ROOT}"
echo "[legged_mujoco env] run: run_sim <steps> [gait] [vx] [vy] [wz] [gt] [view]"
