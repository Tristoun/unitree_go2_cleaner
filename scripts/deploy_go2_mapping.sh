#!/usr/bin/env bash
# Deploy go2_mapping from this PC to the Go2 and build it.
# Requires working SSH to the robot (key or agent). Example:
#   ROBOT=unitree@192.168.23.251 ./scripts/deploy_go2_mapping.sh
set -euo pipefail

ROBOT="${ROBOT:-unitree@192.168.23.251}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

echo ">> sync go2_mapping -> ${ROBOT}:~/pfe_ws/src/go2_mapping"
rsync -az --delete \
  "${ROOT}/src/go2_mapping/" \
  "${ROBOT}:~/pfe_ws/src/go2_mapping/"

echo ">> sync scripts"
rsync -az \
  --exclude 'deploy_go2_mapping.sh' \
  "${ROOT}/scripts/" \
  "${ROBOT}:~/pfe_ws/scripts/"

echo ">> colcon build go2_mapping"
ssh "$ROBOT" 'bash -s' << 'EOF'
set -e
source /opt/ros/foxy/setup.bash
source ~/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=~/cyclonedds_ws/cyclonedds.xml
cd ~/pfe_ws
chmod +x scripts/env_foxy.sh
colcon build --packages-select go2_mapping --symlink-install
source install/setup.bash
ros2 pkg prefix go2_mapping
echo "OK — launch with:"
echo "  source ~/pfe_ws/scripts/env_foxy.sh"
echo "  ros2 launch go2_mapping slam_toolbox.launch.py"
EOF
