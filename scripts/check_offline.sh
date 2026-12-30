#!/usr/bin/env bash
# Run the device suites without a sourced ROS installation or any hardware.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$root"
: "${EX_ROOT:?Set EX_ROOT to a compatible AstrBotEX checkout}"
if [[ ! -d "$EX_ROOT/astrbot_ex" ]]; then
    echo "Missing astrbot_ex under EX_ROOT" >&2
    exit 2
fi
export PYTHONPATH="$root:$EX_ROOT:$root/ros2_ws/src/jetmax_joint_nodes${PYTHONPATH:+:$PYTHONPATH}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
exec python3 -B -m pytest -p no:cacheprovider -q --tb=short \
    tests --ignore=tests/test_jetmax_ros_integration.py \
    plugins/perception/worldstate/tests plugins/decision/jetmax_verifier/test_verifier.py \
    ros2_ws/src/jetmax_joint_nodes/test/test_{deadlines,session,idle_read}.py
