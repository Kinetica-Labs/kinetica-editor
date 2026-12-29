#!/bin/bash
# Plan only on localhost, separate from the editor and hardware.
set -e
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${KE_YARD_DOMAIN:-97}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 -B -u "$(dirname "$0")/plan.py" "$@"
