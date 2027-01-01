#!/usr/bin/env bash
# Run the PiPER HTTP gateway on the Orin host.
#
# The gateway is motion-capable: it refuses to start without a token, starts
# DISARMED and needs an explicit arm + lease before any frame. Start it only in
# an operator-authorized session; the installer never enables it at boot. It
# binds 127.0.0.1, so the operator console reaches it through an SSH tunnel.
#
# Build first (the gateway runs from source, see below):
#   source /opt/ros/jazzy/setup.bash
#   (cd ~/jcheng-interfaces && colcon build --base-paths ros2_ws/src --packages-select jcheng_interfaces)
#   cd ~/jcheng-system
#   source ~/jcheng-interfaces/install/setup.bash
#   colcon build --base-paths ros2_ws/src --packages-select jcheng_rt_executor_msgs jcheng_system_core jcheng_runtime
#
# jcheng_vendor is deliberately run from source: its colcon metadata depends on
# jcheng_hardware (ArmPi vendor msgs), which the PiPER gateway never imports.
# The source tree only needs the interfaces/runtime/system_core installs.
set -euo pipefail

: "${JCHENG_PIPER_GATEWAY_TOKEN:?JCHENG_PIPER_GATEWAY_TOKEN must be set (see /etc/jcheng-piper/gateway.env)}"
# No default: a site can have several arms, and a guess would move the wrong one.
: "${JCHENG_PIPER_CAN_INTERFACE:?JCHENG_PIPER_CAN_INTERFACE must name the one arm to move (see /etc/jcheng-piper/gateway.env)}"

WS="${JCHENG_WS:-/home/ckw/jcheng-system}"
ROOT="${JCHENG_ROOT:-${WS}}"
INTERFACES_WS="${JCHENG_INTERFACES_WS:-/home/ckw/jcheng-interfaces/install}"
PORT="${JCHENG_PIPER_PORT:-8768}"
EVIDENCE="${JCHENG_EVIDENCE:-/home/ckw/jcheng-piper-gateway.jsonl}"
DOMAIN="${JCHENG_DOMAIN_ID:-41}"

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "${INTERFACES_WS}/setup.bash" ]]; then
    source "${INTERFACES_WS}/setup.bash"
fi
if [[ -f "${WS}/install/setup.bash" ]]; then
    source "${WS}/install/setup.bash"
fi
set -u

export ROS_DOMAIN_ID="${DOMAIN}"
export JCHENG_ROOT="${ROOT}"
export PYTHONPATH="${ROOT}/ros2_ws/src/jcheng_vendor:${PYTHONPATH:-}"
exec python3 -m jcheng_vendor.piper_gateway_node --ros-args \
    -p root:="${ROOT}" \
    -p host:=127.0.0.1 \
    -p port:="${PORT}" \
    -p enable_motion:=true \
    -p can_interface:="${JCHENG_PIPER_CAN_INTERFACE}" \
    -p evidence_path:="${EVIDENCE}"
