#!/bin/bash
# Use a separate loopback-only ROS domain, including for all Nav2 subprocesses.
set -e
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${KE_NAV2_DOMAIN:-87}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec python3 -u "$(dirname "$0")/run.py" "$@"
