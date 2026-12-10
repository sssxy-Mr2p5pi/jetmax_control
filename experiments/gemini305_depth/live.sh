#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
if [[ "${1:-camera}" == stream ]]; then
    exec /usr/bin/python3 -B "$here/relay.py" stream
fi
if [[ -n "${GEMINI_SDK_PATH:-}" ]]; then
    export PYTHONPATH="$GEMINI_SDK_PATH:$PYTHONPATH"
fi
exec "${GEMINI_PYTHON:-/usr/bin/python3}" -B "$here/camera.py" "$@"
