#!/usr/bin/env bash
# Clones everything the robot needs next to hound_core, or updates it. hound_core is the only repo you clone yourself:
#   git clone -b dora https://github.com/prl-mushr/hound_core.git && bash hound_core/scripts/clone_hound_stack.sh
# Then, in the container: bash hound_core/scripts/build_hound_stack.sh. docs/context.md has the whole setup.
#
# Run it again to update: it only fast-forwards. A repo with other commits or changes in the way stays as it is and is named at the end.
# Optional argument: the folder for the clones (default: the one that holds hound_core).
set -uo pipefail

CORE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="${1:-$(dirname "${CORE}")}"
mkdir -p "${SRC}" && cd "${SRC}" || exit 1
# git refuses folders of another user (container and host): allow it for this process only.
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0='*'

# name | url | branch, or the commit that the robot runs | patch, from composite_sensing/patches
REPOS=(
  "hound_core|https://github.com/prl-mushr/hound_core.git|dora"
  "composite_sensing|https://github.com/sidtalia/composite_sensing.git|dora"   # sensors, localisation, flight control
  "hound_mapping|https://github.com/sidtalia/hound_mapping.git|dora"
  "perception_models|https://github.com/sidtalia/perception_models.git|dora"
  "hound_nav|https://github.com/sidtalia/hound_nav.git|dora"

  "Inertial_nav_shim|https://github.com/sidtalia/Inertial_nav_shim.git|main"   # the EKF, submodule nav_filter (private)
  "inertial_nav_ros2|https://github.com/sidtalia/inertial_nav_ros2.git|main"   # its frame conversions (private)
  "vesc_ros2|https://github.com/sidtalia/vesc_ros2.git|ros2_implementation"
  "mavros|https://github.com/prl-mushr/mavros.git|ros2"                        # libmavconn
  "transport_drivers|https://github.com/ros-drivers/transport_drivers.git|0af598879560099b1069f9ad03d99f10684279ea"  # serial_driver
  "Livox-SDK2|https://github.com/sidtalia/Livox-SDK2.git|master"
  "FAST_LIO|https://github.com/hku-mars/FAST_LIO.git|7cc4175de6f8ba2edf34bab02a42195b141027e9|ikd_tree_snapshot.patch"
  "fast_gicp|https://github.com/koide3/fast_gicp.git|0e7ec1441c99f7be453db2ea216d5de029387417|fast_gicp_cuda13.patch"

  "mppi|https://github.com/sidtalia/MPPI.git|main"
  "IGHAStar|https://github.com/personalrobotics/IGHAStar.git|main"
  "simplified_nav_models|https://github.com/sidtalia/Navigation_dynamics_models_cuda.git|main"

  "mushr|https://github.com/prl-mushr/mushr.git|jazzy"                         # starts the container
  "hound_rviz_plugins|https://github.com/sidtalia/hound_rviz_plugins.git|main" # RViz display of the map (private)
  # Only for the old ROS launch:
  "hound_interface|https://github.com/sidtalia/hound_interface.git|main"       # operator page (private)
  "hound_viz|https://github.com/sidtalia/hound_viz.git|main"
  "aruco_registration|https://github.com/sidtalia/aruco_registration.git|main"
  "dense_aruco|https://github.com/sidtalia/dense_aruco.git|main"
)
# colcon must not build these.
IGNORE=(Livox-SDK2 FAST_LIO IGHAStar Inertial_nav_shim simplified_nav_models dense_aruco)

same_repo() {  # https and ssh addresses of one repo are the same
  [[ "$(sed -E 's#^(https://|git@|ssh://git@)##; s#:#/#; s#\.git$##' <<<"${1,,}")" == "$(sed -E 's#^https://##; s#\.git$##' <<<"${2,,}")" ]]
}

get() {
  local name="$1" url="$2" ref="$3" patch="$4"
  if [[ "${ref}" =~ ^[0-9a-f]{40}$ ]]; then  # one fixed version: nothing to update
    [[ -d "${name}" ]] && return 0
    # Into .new first: a clone that stops half-way must not look finished in the next run.
    rm -rf "${name}.new"
    git clone -q "${url}" "${name}.new" && git -C "${name}.new" checkout -q "${ref}" &&
      git -C "${name}.new" submodule update -q --init --recursive || return 1
    if [[ -n "${patch}" ]]; then
      patch -s -p1 -d "${name}.new" <"composite_sensing/patches/${patch}" || return 1
    fi
    mv "${name}.new" "${name}"
  elif [[ ! -d "${name}" ]]; then
    git clone -q --recurse-submodules -b "${ref}" "${url}" "${name}"
  else
    local origin
    origin="$(git -C "${name}" remote get-url origin)" || return 1
    same_repo "${origin}" "${url}" || { echo "  its origin is ${origin}, not ${url}"; return 1; }
    git -C "${name}" fetch -q origin "+refs/heads/${ref}:refs/remotes/origin/${ref}" || return 1
    if git -C "${name}" show-ref -q --verify "refs/heads/${ref}"; then
      git -C "${name}" checkout -q "${ref}" -- || return 1
    else
      git -C "${name}" checkout -q -b "${ref}" "refs/remotes/origin/${ref}" || return 1
    fi
    git -C "${name}" merge -q --ff-only "refs/remotes/origin/${ref}" && git -C "${name}" submodule update -q --init --recursive
  fi
}

failed=()
for entry in "${REPOS[@]}"; do
  IFS='|' read -r name url ref patch <<<"${entry}"
  if get "${name}" "${url}" "${ref}" "${patch}"; then
    printf '%-24s %s\n' "${name}" "$(git -C "${name}" log -1 --format='%h %cs %s' | cut -c1-90)"
  else
    printf '%-24s FAILED\n' "${name}"
    failed+=("${name}")
  fi
done
for name in "${IGNORE[@]}"; do
  [[ -d "${name}" ]] && touch "${name}/COLCON_IGNORE"
done

if ((${#failed[@]})); then
  echo -e "\nNot cloned or not updated: ${failed[*]}. The messages above say why. A private repo needs a GitHub login that may read it."
  exit 1
fi
echo -e "\nNext, in the container: bash /root/colcon_ws/src/hound_core/scripts/build_hound_stack.sh"
