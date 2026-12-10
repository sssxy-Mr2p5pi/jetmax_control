#!/usr/bin/env bash
# Run from an extracted candidate, using the local Humble installation.
set -eo pipefail
kit=$(cd "$(dirname "$0")/.." && pwd)
cd "$kit"
sha256sum --check --quiet candidate.sha256
source /opt/ros/humble/setup.bash
export PATH="/opt/ros/humble/bin:/usr/bin:/bin:$PATH"
cd "$kit/ros2_ws"
colcon build --packages-up-to jetmax_joint_nodes --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 interface show jetmax_joint_interfaces/msg/JointState
/usr/bin/python3 - <<'PY2'
from jetmax_joint_interfaces.msg import JointState
from jetmax_joint_nodes import backends
from smbus2 import SMBus
keys = JointState.get_fields_and_field_types()
required = {'session_id', 'tolerance_raw', 'write_started_ns', 'write_finished_ns'}
if missing := required - keys.keys():
    raise SystemExit('Missing JointState fields: ' + str(sorted(missing)))
print('Humble interfaces and I2C Python dependency available.')
PY2
