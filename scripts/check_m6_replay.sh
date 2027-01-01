#!/usr/bin/env bash
# M6 offline gate: S13 replay is decision-only and never touches hardware.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

fail=0
if grep -RInE \
  --include='*.py' \
  'servo_controller_msgs|ros_robot_controller_msgs|/servo_controller|bus_servo/set_position|SetBusServoState|/cmd_vel|/move_action|/grasp|pyserial|import serial|/dev/tty|ttyUSB|ttyACM' \
  tools/replay_g8.py >/dev/null 2>&1; then
  echo "ERROR: replay tool contains a hardware command path." >&2
  fail=1
fi

if ! grep -q 'SafetySupervisor' tools/replay_g8.py; then
  echo "ERROR: replay must use the new validator." >&2
  fail=1
fi

if [[ "$fail" -ne 0 ]]; then
  echo "M6 replay gate FAILED" >&2
  exit 1
fi
echo "M6 replay gate OK: decision-only replay, no hardware command path"
