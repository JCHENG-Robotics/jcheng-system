#!/usr/bin/env bash
# Install the PiPER HTTP gateway on the Orin host.
#
# Run as root (or through sudo). The installer writes a root-only environment
# file, installs the run script and the systemd unit, and reloads systemd. It
# does not build the workspace, does not start the unit unless --start is
# given, and never enables it at boot.
#
#   export JCHENG_PIPER_CAN_INTERFACE=can_arm1   # required: the one arm to move
#   ./install-piper-gateway.sh           # install only (default)
#   ./install-piper-gateway.sh --start   # install + start (operator-authorized)
#
# Starting this unit opens the motion-capable HTTP path. The stack starts
# DISARMED and needs an arm + lease before any execution; the operator remains
# responsible for per-session authorization. It is not an e-stop.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENV_DIR=/etc/jcheng-piper
ENV_FILE="${ENV_DIR}/gateway.env"
LIB_DIR=/usr/local/lib/jcheng-system
UNIT=jcheng-piper-gateway.service
START=0

for arg in "$@"; do
    case "$arg" in
        --start) START=1 ;;
        --no-start) START=0 ;;
        -h|--help)
            sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *) echo "unknown argument: $arg" >&2; exit 2 ;;
    esac
done

if [[ "${EUID}" -ne 0 ]]; then
    exec sudo --preserve-env=PATH,JCHENG_WS,JCHENG_ROOT,JCHENG_INTERFACES_WS,JCHENG_PIPER_PORT,JCHENG_PIPER_CAN_INTERFACE,JCHENG_EVIDENCE,JCHENG_DOMAIN_ID,JCHENG_PIPER_GATEWAY_TOKEN \
        bash "$0" "$@"
fi

WS="${JCHENG_WS:-/home/ckw/jcheng-system}"
ROOT="${JCHENG_ROOT:-${WS}}"
INTERFACES_WS="${JCHENG_INTERFACES_WS:-/home/ckw/jcheng-interfaces/install}"
PORT="${JCHENG_PIPER_PORT:-8768}"
EVIDENCE="${JCHENG_EVIDENCE:-/home/ckw/jcheng-piper-gateway.jsonl}"
DOMAIN="${JCHENG_DOMAIN_ID:-41}"

CAN="${JCHENG_PIPER_CAN_INTERFACE:-}"

echo "== preflight"
# Same rule as follower_channel() in piper_bridge.py.
if [[ ! "${CAN}" =~ ^can[A-Za-z0-9_]{1,12}$ || "${CAN}" == can_leader* ]]; then
    echo "ERROR: set JCHENG_PIPER_CAN_INTERFACE to the CAN interface of the one arm to move (got '${CAN}')." >&2
    echo "       There is no default; a can_leader* teach input is refused." >&2
    exit 2
fi
if systemctl is-active --quiet "${UNIT}"; then
    echo "ERROR: ${UNIT} is already active; stop it before reinstalling." >&2
    exit 1
fi
if ! ip link show "${CAN}" >/dev/null 2>&1; then
    echo "ERROR: ${CAN} is missing; check the udev rule and the CAN bring-up unit." >&2
    exit 1
fi
if ! ip -brief link show "${CAN}" 2>/dev/null | grep -q "UP"; then
    echo "ERROR: ${CAN} is not UP; start the CAN bring-up unit first." >&2
    exit 1
fi
if ss -ltn 2>/dev/null | grep -q ":${PORT} "; then
    echo "ERROR: port ${PORT} is already in use." >&2
    exit 1
fi
if [[ ! -f "${INTERFACES_WS}/setup.bash" ]]; then
    echo "ERROR: ${INTERFACES_WS}/setup.bash is missing." >&2
    echo "       Build jcheng-interfaces first:" >&2
    echo "         source /opt/ros/jazzy/setup.bash" >&2
    echo "         (cd ~/jcheng-interfaces && colcon build --base-paths ros2_ws/src --packages-select jcheng_interfaces)" >&2
    exit 1
fi
if [[ ! -f "${WS}/install/setup.bash" ]]; then
    echo "ERROR: ${WS}/install/setup.bash is missing." >&2
    echo "       Build the runtime packages first:" >&2
    echo "         source /opt/ros/jazzy/setup.bash" >&2
    echo "         source ${INTERFACES_WS}/setup.bash" >&2
    echo "         (cd ${WS} && colcon build --base-paths ros2_ws/src --packages-select jcheng_rt_executor_msgs jcheng_system_core jcheng_runtime)" >&2
    echo "       jcheng_vendor is run from source; do not build it (its" >&2
    echo "       colcon metadata pulls the ArmPi-only jcheng_hardware package)." >&2
    exit 1
fi

echo "== token env"
install -d -m 0750 "${ENV_DIR}"
TOKEN="${JCHENG_PIPER_GATEWAY_TOKEN:-}"
if [[ -z "${TOKEN}" && -r "${ENV_FILE}" ]]; then
    TOKEN="$(sed -n 's/^JCHENG_PIPER_GATEWAY_TOKEN=//p' "${ENV_FILE}" | head -1)"
fi
if [[ -z "${TOKEN}" ]]; then
    TOKEN="$(openssl rand -hex 24)"
fi
umask 077
cat > "${ENV_FILE}" <<EOF
JCHENG_PIPER_GATEWAY_TOKEN=${TOKEN}
JCHENG_WS=${WS}
JCHENG_ROOT=${ROOT}
JCHENG_INTERFACES_WS=${INTERFACES_WS}
JCHENG_PIPER_PORT=${PORT}
JCHENG_PIPER_CAN_INTERFACE=${CAN}
JCHENG_EVIDENCE=${EVIDENCE}
JCHENG_DOMAIN_ID=${DOMAIN}
EOF

echo "== install"
install -d -m 0755 "${LIB_DIR}"
install -m 0755 "${HERE}/piper-gateway-run.sh" "${LIB_DIR}/piper-gateway-run.sh"
install -m 0644 "${HERE}/piper-gateway.service" "/etc/systemd/system/${UNIT}"
systemctl daemon-reload

if [[ "${START}" -eq 1 ]]; then
    echo "== start (operator-authorized session)"
    systemctl start "${UNIT}"
    systemctl --no-pager --lines=10 status "${UNIT}" || true
else
    echo "installed; NOT started and NOT enabled at boot."
    echo "start only in an authorized session:"
    echo "  sudo systemctl start ${UNIT}"
fi
echo "arm: ${CAN}; no other program may write to this interface while the gateway runs"
echo "token: ${ENV_FILE} (root-only); loopback: http://127.0.0.1:${PORT}"
