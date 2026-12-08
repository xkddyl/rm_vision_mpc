#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if pgrep -u "$(id -u)" -x rm_serial_drive >/dev/null; then
  echo "Stop the existing bringup before starting a second serial driver." >&2
  exit 2
fi
set +u
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
set -u
cd "$root"
python3 - <<'PY_CHECK'
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
config = Path(get_package_share_directory('rm_vision_bringup')) / 'config/node_params.yaml'
port = yaml.safe_load(config.read_text())['/serial_driver']['ros__parameters']['device_name']
if not Path(port).exists():
    raise SystemExit(f"Cloud gimbal USB device missing: {port}. Keep S; reconnect the C-board USB to this vision computer before retrying.")
PY_CHECK
exec ros2 launch rm_vision_bringup yolo26_cpu_bringup.launch.py \
  aim_reference_mode:=line_of_sight mpc_frame_diagnostics:=true "$@"
