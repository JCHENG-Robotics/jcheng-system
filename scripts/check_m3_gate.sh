#!/usr/bin/env bash
# Frozen M3 gate: the Mock packages must stay pure Python and hardware-free.
# M4 read-only code lives outside this package set and is checked by check_m4_readonly.sh.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

fail=0

m3_packages=(
  jcheng_system_core
  jcheng_bringup
  jcheng_hardware
)
m3_paths=()
for pkg in "${m3_packages[@]}"; do
  m3_paths+=("ros2_ws/src/${pkg}")
done

for p in "${m3_paths[@]}"; do
  # grep on a missing path finds nothing and would pass.
  [[ -e "$p" ]] || { echo "MISSING: $p" >&2; exit 1; }
done

if grep -RIl --include='*.py' -E '\brclpy\b|\brclcpp\b' "${m3_paths[@]}" >/dev/null 2>&1; then
  echo "ERROR: ROS transport is not allowed in the M3 package set." >&2
  fail=1
fi

if grep -RIl --include='*.py' --exclude='readonly.launch.py' --exclude='motion_vendor.launch.py' --exclude='gateway_vendor.launch.py' -E '/dev/(tty|rrc)|serial\.Serial|import serial|pyserial|ttyUSB|ttyACM|ros_robot_controller|servo_controller_msgs|/cmd_vel|/move_action' "${m3_paths[@]}" >/dev/null 2>&1; then
  echo "ERROR: real hardware access or vendor command path found in M3 code." >&2
  fail=1
fi

if [[ "$fail" -ne 0 ]]; then
  echo "M3 gate FAILED" >&2
  exit 1
fi
echo "M3 gate OK: 3 Mock packages, no ROS transport, no hardware access"
