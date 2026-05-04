#!/usr/bin/env bash
# Source this file:
#   source scripts/use_sim_env.sh
#
# It standardizes ROS 2 middleware/network settings so all terminals
# join the same ROS graph for this simulation workspace.

# set -euo pipefail

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=0

echo "[sim env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
echo "[sim env] ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
echo "[sim env] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
