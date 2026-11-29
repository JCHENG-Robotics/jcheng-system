#!/usr/bin/env bash
# Run the PiPER HTTP gateway on the Orin host.
#
# The gateway is motion-capable: it refuses to start without a token, starts
# DISARMED and needs an explicit arm + lease before any frame. Start it only in
# an operator-authorized session; the installer never enables it at boot. It
# binds 127.0.0.1, so the operator console reaches it through an SSH tunnel.
#
# Build the workspace first:
#   source /opt/ros/jazzy/setup.bash
#   colcon build --base-paths ros2_ws/src --packages-select jcheng_vendor jcheng_runtime
set -euo pipefail

: "${JCHENG_PIPER_GATEWAY_TOKEN:?JCHENG_PIPER_GATEWAY_TOKEN must be set (see /etc/jcheng-piper/gateway.env)}"

WS="${JCHENG_WS:-/home/ckw/jcheng-system}"
ROOT="${JCHENG_ROOT:-${WS}}"
PORT="${JCHENG_PIPER_PORT:-8768}"
EVIDENCE="${JCHENG_EVIDENCE:-/home/ckw/jcheng-piper-gateway.jsonl}"
DOMAIN="${JCHENG_DOMAIN_ID:-41}"

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "${WS}/install/setup.bash" ]]; then
    source "${WS}/install/setup.bash"
fi
set -u

export ROS_DOMAIN_ID="${DOMAIN}"
export JCHENG_ROOT="${ROOT}"
exec ros2 run jcheng_vendor jcheng_piper_gateway --ros-args \
    -p root:="${ROOT}" \
    -p host:=127.0.0.1 \
    -p port:="${PORT}" \
    -p enable_motion:=true \
    -p evidence_path:="${EVIDENCE}"
