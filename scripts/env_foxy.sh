#!/usr/bin/env bash
# Source ROS 2 Foxy + CycloneDDS + unitree + pfe_ws without the interactive fishros prompt.
# Shell options stay inside the function. This file is sourced from ~/.bashrc on the
# Go2; if errexit leaked into the interactive shell, bash would exit on Tab completion
# or any failed command and the SSH session would drop.

_pfe_env_foxy() {
  local -
  # nounset breaks /opt/ros/foxy/setup.bash (AMENT_TRACE_SETUP_FILES).
  set +u
  set -o pipefail

  source /opt/ros/foxy/setup.bash || return 1
  source "${HOME}/cyclonedds_ws/install/setup.bash" || return 1
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="${HOME}/cyclonedds_ws/cyclonedds.xml"
  # cyclonedds.xml uses the 0.10 <Interfaces> syntax. /usr/local/lib ships a
  # different libddsc that makes rclpy abort, so it must not come first.
  if [[ -d "${HOME}/cyclonedds_ws/install/cyclonedds/lib" ]]; then
    export LD_LIBRARY_PATH="${HOME}/cyclonedds_ws/install/cyclonedds/lib:${LD_LIBRARY_PATH:-}"
  fi

  if [[ -f "${HOME}/unitree_ros2/install/setup.bash" ]]; then
    source "${HOME}/unitree_ros2/install/setup.bash" || return 1
  fi
  if [[ -f "${HOME}/pfe_ws/install/setup.bash" ]]; then
    source "${HOME}/pfe_ws/install/setup.bash" || return 1
  fi

  echo "env ready: ROS_DISTRO=${ROS_DISTRO} RMW=${RMW_IMPLEMENTATION}"
}

# Left of `||`: a failed source returns from the function instead of exiting bash.
_pfe_env_foxy || echo "env_foxy: setup failed" >&2
unset -f _pfe_env_foxy
