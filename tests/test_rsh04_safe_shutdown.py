"""RSH-04 — safe shutdown and stop lifecycle.

Invariants:
  RSH-INV-004  Shutdown must revoke motion authority.
  RSH-INV-012  A stop failure must never be reported as a safe stop.

Offline only: MockStack / in-process gateway. No ROS, no device.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from jcheng_system_core.gateway import GatewayApp, GatewayServer
from jcheng_system_core.stack import MockStack
from jcheng_system_core.timebase import ManualClock


def _armed(root: Path) -> MockStack:
    stack = MockStack.build(root, clock=ManualClock())
    stack.arm()
    return stack


def test_shutdown_revokes_the_old_lease_generation(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    generation = stack.safety.current_state().safety_generation

    with GatewayServer(GatewayApp(stack, "token")):
        pass  # exits immediately; stop() runs the shutdown path

    state = stack.safety.current_state()
    assert state.state == "DISARMED"
    assert state.safety_generation > generation
    assert not stack.authority.check(lease.lease_id, "arm", holder="operator").ok


def test_shutdown_aborts_an_in_flight_motion(root: Path) -> None:
    stack = _armed(root)
    lease = stack.lease()
    command = stack.command(lease_id=lease.lease_id)

    assert stack.arbiter.start(command) is None
    report = stack.arbiter.shutdown()

    assert report["stop_requested"] is True
    assert report["stop_accepted"] is True
    assert report["confirmation"] == "backend_confirmed"
    # Software only: physical stop is never claimed offline.
    assert report["physical_stop"] == "unverified"
    assert stack.safety.current_state().stop_latched is True


def test_idle_shutdown_still_revokes_authority(root: Path) -> None:
    stack = _armed(root)
    report = stack.arbiter.shutdown()
    assert report["stop_requested"] is False
    assert report["confirmation"] == "not_required"
    assert report["authority_revoked"] is True
    assert report["physical_stop"] == "unverified"


def test_server_stop_is_idempotent(root: Path) -> None:
    stack = _armed(root)
    server = GatewayServer(GatewayApp(stack, "token"))
    server.start()
    server.stop()
    first = dict(server.last_shutdown)
    server.stop()  # must not raise or re-issue a stop
    assert server.last_shutdown == first


def test_shutdown_failure_is_reported_as_failed_not_safe() -> None:
    class BrokenApp:
        def shutdown(self) -> dict[str, Any]:
            raise RuntimeError("stop path unavailable")

    server = GatewayServer(BrokenApp())  # type: ignore[arg-type]
    server.start()
    server.stop()

    report = server.last_shutdown
    assert report["confirmation"] == "FAILED"
    assert report["authority_revoked"] is False
    assert report["physical_stop"] == "unverified"
    assert "stop path unavailable" in report["error"]
