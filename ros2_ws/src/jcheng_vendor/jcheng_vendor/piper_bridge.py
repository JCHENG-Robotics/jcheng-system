"""Follower-only bridge from ``PiperControlBus`` to the trajectory executor.

The bridge is the object the PiPER executor and a future vendor stack hold. It
refuses any channel whose pinned role is not ``follower``, so the leader channel
cannot reach a write path even if it is passed by mistake.

It owns no policy: the authority gates every frame, the executor decides the
trajectory, and the bus enforces the CAN-ID allowlist. This class only adapts
the bus to the executor's bridge protocol and caches the last feedback state
for status reads.
"""

from __future__ import annotations

import re
import threading

from .piper_control import PiperControlBus
from .piper_executor import PiperBridge
from .piper_readonly import PiperChannel, PiperChannelState

CAN_INTERFACE_ENV = "JCHENG_PIPER_CAN_INTERFACE"

# Linux interface names are at most 15 characters.
_CAN_INTERFACE = re.compile(r"can[A-Za-z0-9_]{1,12}")


def follower_channel(interface: str) -> PiperChannel:
    """Return the motion channel the deployment selected, or refuse.

    There is no default: a site can have several arms, and a guessed interface
    moves the wrong one. The name comes from process configuration only, never
    from a motion request. ``can_leader*`` stays refused because a teach arm
    never receives a command frame.
    """
    if not interface:
        raise ValueError(
            "no CAN interface selected; set the can_interface parameter or "
            f"{CAN_INTERFACE_ENV} to the one arm this process may move"
        )
    if not _CAN_INTERFACE.fullmatch(interface):
        raise ValueError(f"not a CAN interface name: {interface!r}")
    if interface.startswith("can_leader"):
        raise ValueError(f"{interface} is a teach input; it never receives commands")
    # The site's udev rule binds the name to an adapter serial; this process
    # does not check the serial itself.
    return PiperChannel(
        interface=interface, role="follower", serial="site-udev", usb_path=""
    )


class PiperCanBridge(PiperBridge):
    def __init__(
        self,
        channel: PiperChannel,
        bus: PiperControlBus | None = None,
    ) -> None:
        if channel.role != "follower":
            raise ValueError(
                f"{channel.interface} is {channel.role!r}; the PiPER bridge is follower-only"
            )
        if not channel.interface.startswith("can"):
            raise ValueError(f"interface must be a can name, got {channel.interface!r}")
        self.channel = channel
        self._bus = bus or PiperControlBus(channel.interface)
        self._send_lock = threading.Lock()
        # ``PiperControlBus`` keeps one decoded cache and consumes every frame
        # it reads, so two readers on the same socket can steal frames from
        # each other and report an incomplete state. The gateway poll and the
        # servo tick both read; serialize them at the bridge boundary.
        self._read_lock = threading.Lock()
        self._last_state: PiperChannelState | None = None
        self._closed = False

    # -- lifecycle ---------------------------------------------------------

    def close(self) -> None:
        if not self._closed:
            self._bus.close()
            self._closed = True

    def __enter__(self) -> "PiperCanBridge":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # -- bridge protocol ---------------------------------------------------

    def enable_joints(self) -> int:
        with self._send_lock:
            return self._bus.enable_joints()

    def enter_can_mode(self, speed_pct: int) -> int:
        with self._send_lock:
            return self._bus.enter_can_mode(int(speed_pct))

    def send_joint_targets(self, joints_mdeg: tuple[int, ...]) -> int:
        with self._send_lock:
            return self._bus.send_joint_targets(tuple(int(v) for v in joints_mdeg))

    def send_gripper(
        self,
        angle_001mm: int,
        effort_001nm: int,
        status_code: int = 0x01,
        set_zero: int = 0x00,
    ) -> int:
        with self._send_lock:
            return self._bus.send_gripper(
                int(angle_001mm), int(effort_001nm), int(status_code), int(set_zero)
            )

    def read_state(self, timeout_s: float = 0.2) -> PiperChannelState:
        with self._read_lock:
            state = self._bus.read_state(timeout_s).snapshot()
            self._last_state = state
            return state

    def hold(self) -> int:
        with self._send_lock:
            return self._bus.hold()

    def hold_pose(self, joints_mdeg: tuple[int, ...]) -> int:
        with self._send_lock:
            return self._bus.send_joint_targets(
                tuple(int(value) for value in joints_mdeg)
            )

    def quick_stop(self) -> int:
        with self._send_lock:
            return self._bus.quick_stop()

    # -- status ------------------------------------------------------------

    @property
    def can_health(self) -> dict:
        """Snapshot of the bus health (state, TX gate, counts)."""
        return self._bus.health.snapshot()

    def state(self) -> PiperChannelState | None:
        """Last complete feedback state, or None before the first read."""
        return self._last_state
