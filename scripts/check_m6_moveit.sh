#!/usr/bin/env bash
# M6 S17 gate: MoveIt goals are plan-only and contain no execution path.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

fail=0
if ! grep -q '"plan_only": True' ros2_ws/src/jcheng_moveit/jcheng_moveit/plan_only.py; then
  echo "ERROR: plan-only goal builder must set plan_only True." >&2
  fail=1
fi

if grep -RInE \
  --include='*.py' \
  'servo_controller_msgs|ros_robot_controller_msgs|/servo_controller|bus_servo/set_position|SetBusServoState|/move_action|/cmd_vel|/grasp|pyserial|import serial|/dev/tty|ttyUSB|ttyACM' \
  ros2_ws/src/jcheng_moveit >/dev/null 2>&1; then
  echo "ERROR: MoveIt package contains a hardware or execution path." >&2
  fail=1
fi

if [[ "$fail" -ne 0 ]]; then
  echo "M6 MoveIt gate FAILED" >&2
  exit 1
fi
echo "M6 MoveIt gate OK: plan-only goals, no execution or hardware path"
