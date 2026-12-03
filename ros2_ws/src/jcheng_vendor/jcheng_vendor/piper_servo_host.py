"""In-process 20 Hz streaming servo host (P5).

The operator still arms and leases through the HTTP surface; while a lease
named by ``holder`` owns the arm scope, this host drives the
``servo_stream.ServoStream`` loop from the target JSON file and the
executor's bus-verified measured positions. It never arms, never acquires a
lease and never bypasses the executor, so the gateway keeps admission,
safety, the deadman and the stop latch.

The target file is the existing operator seam (``servo_target.v1`` JSON,
written by ``jcheng-perception/scripts/live_fused_target.py``). The file's
mtime is the target stamp; a target older than the stream's age budget only
holds. A missing lease, a latched safety or a failed setpoint ends the session
with a latched stop (fail closed).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import time

import numpy as np

from jcheng_system_core.kinematics import (
    ArmChain,
    Workspace,
    limits_from_profile,
)
from jcheng_system_core.servo import (
    ServoConfig,
    compute_step,
    target_tcp_from_cell,
)
from jcheng_system_core.servo_stream import (
    ServoStream,
    ServoStreamConfig,
    StreamOutcome,
    StreamTarget,
)
from jcheng_system_core.transport import CellRegistry

from .piper_servo_stream import PiperServoStreamSink

TOOL_NAME = "tcp_left"


class PiperServoStreamHost:
    """One gateway-process 20 Hz servo stream, started by an operator lease."""

    def __init__(
        self,
        stack,
        executor,
        *,
        target_path,
        cell_path=None,
        holder: str = "operator",
        kinematics_path=None,
        standoff_m: float = 0.05,
        tick_s: float = 0.05,
        max_command_delta_rad: float = 0.018,
        target_max_age_s: float = 0.5,
        max_missed_ticks: int = 10,
        hold_ticks_before_stop: int = 10,
        table_clearance_m: float = 0.005,
        chain=None,
        registry=None,
        compute=None,
        log_path=None,
    ) -> None:
        self.stack = stack
        self.executor = executor
        self.target_path = Path(target_path).expanduser()
        self.log_path = (Path(log_path).expanduser() if log_path else None)
        self._log_file = None
        self.holder = str(holder)
        self.tick_s = float(tick_s)
        self._limits = None
        if compute is None and registry is None:
            if not cell_path:
                raise ValueError("cell_path is required without a registry")
            registry = CellRegistry.from_file(Path(cell_path).expanduser())
        if registry is not None:
            self.tool = registry.tool(TOOL_NAME).matrix
            self.cell_from_base = registry.transform(
                registry.root_frame, registry.base_frame)
            self.workspace = Workspace(
                lower=(0.0, -0.35, -0.02),
                upper=(0.70, 0.35, 0.40),
                table_normal=tuple(float(v)
                                   for v in self.cell_from_base[2, :3]),
                table_offset_m=float(self.cell_from_base[2, 3]),
                table_clearance_m=float(table_clearance_m),
                frame=registry.base_frame,
            )
        else:
            self.tool = None
            self.cell_from_base = np.eye(4)
            self.workspace = None
        if compute is None:
            if chain is None:
                if not kinematics_path:
                    raise ValueError(
                        "kinematics_path is required without a chain")
                chain = ArmChain.from_file(
                    Path(kinematics_path).expanduser())
            if registry is None:
                raise ValueError("a registry is required for the control law")
            self._limits = limits_from_profile(stack.profile)
        self.chain = chain
        self._compute_impl = compute
        self.servo_config = ServoConfig(
            duration_s=self.tick_s,
            max_cartesian_step_m=0.02,
            max_rotation_step_rad=math.radians(3.0),
            max_joint_step_rad=math.radians(2.0),
            position_tolerance_m=0.002,
            rotation_tolerance_rad=math.radians(1.0),
            standoff_m=float(standoff_m),
        )
        # The executor's own per-setpoint step limit at 0.05 s is
        # min(0.05, 0.5 rad/s * 0.05 s) = 0.025 rad and it is compared
        # against the last MEASURED state, which lags the last command; the
        # 0.018 rad clamp keeps ~0.007 rad of that lag as margin. The missed
        # tick / hold budgets are wide enough for Python timer jitter on the
        # Orin (10 x 50 ms) and still stop a real freeze.
        self.stream_config = ServoStreamConfig(
            tick_s=self.tick_s,
            target_max_age_s=float(target_max_age_s),
            max_command_delta_rad=float(max_command_delta_rad),
            max_missed_ticks=int(max_missed_ticks),
            hold_ticks_before_stop=int(hold_ticks_before_stop),
        )
        self._stream = None
        self._sink = None
        self._last_command = None
        self._target_cache = (None, None)
        self.sessions = 0
        self.stops = 0
        self.last_outcome = None
        self.last_detail: dict = {}

    # -- one gateway tick ------------------------------------------------

    def tick(self, wall_now: float | None = None):
        """Advance the stream; called at ``tick_s`` from a gateway timer."""

        wall_now = time.time() if wall_now is None else float(wall_now)
        lease = self.stack.authority.owner("arm")
        if lease is None or lease.holder != self.holder:
            if self._stream is not None:
                self._end("lease lost")
            return None
        safety = self.stack.safety.current_state()
        if safety.stop_latched:
            if self._stream is not None:
                self._end("safety latched")
            return None
        if self._stream is None:
            self._start(lease)
        outcome, detail = self._stream.tick(wall_now)
        self.last_outcome = outcome
        self.last_detail = detail
        self._log(wall_now, outcome, detail)
        if outcome in (StreamOutcome.REJECTED, StreamOutcome.STOPPED):
            reason = detail.get("stop_reason") or str(outcome.value)
            result = getattr(self._sink, "last_result", None) if self._sink else None
            if result is not None and "refused" in reason:
                reason = "{} [{} {}]".format(
                    reason, getattr(result, "outcome", "?"),
                    getattr(result, "reason_code", "?"))
            self._end(reason)
        return outcome

    # -- evidence -------------------------------------------------------

    def _log(self, wall_now: float, outcome, detail: dict) -> None:
        if self.log_path is None:
            return
        try:
            if self._log_file is None:
                self._log_file = open(self.log_path, "a", encoding="utf-8")
            self._log_file.write(json.dumps({
                "at": wall_now,
                "outcome": outcome.value,
                "detail": detail,
                "sessions": self.sessions,
                "stops": self.stops,
            }) + "\n")
            self._log_file.flush()
        except OSError:
            self.log_path = None

    # -- session lifecycle ----------------------------------------------

    def close(self, reason: str = "node shutdown") -> None:
        """Stop an active session (latching) and leave the host idle."""

        if self._stream is not None:
            self._end(reason)
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None

    def _start(self, lease) -> None:
        self._sink = PiperServoStreamSink(
            self.executor,
            self.stack.profile,
            self.stack.version,
            lease_id=lease.lease_id,
            holder=self.holder,
        )
        # Seed the clamp with the measured pose on the first session: the
        # executor's per-setpoint STEP_LIMIT also applies to the first
        # command, so an unclamped first step (the control law's 2 deg) is
        # rejected at 0.05 s / 0.5 rad/s (0.025 rad).
        seed = (self._last_command if self._last_command is not None
                else self._state())
        self._stream = ServoStream(
            self.stream_config,
            self._compute,
            self._target,
            self._state,
            self._sink,
            last_target=seed,
        )
        self.sessions += 1

    def _end(self, reason: str) -> None:
        last = self._stream.last_target if self._stream is not None else None
        try:
            self.executor.stop(
                operator_id=self.holder,
                reason=("servo stream: " + str(reason))[:160],
            )
        finally:
            self._last_command = last
            self._stream = None
            self._sink = None
            self.stops += 1

    # -- sources --------------------------------------------------------

    def _target(self):
        """Latest target from the operator JSON seam, or None."""

        try:
            mtime = self.target_path.stat().st_mtime
        except OSError:
            return None
        if self._target_cache[0] == mtime:
            return self._target_cache[1]
        try:
            payload = json.loads(self.target_path.read_text(encoding="utf-8"))
            position = [float(v) for v in payload["position"]]
            yaw = math.radians(float(payload["yaw_deg"]))
        except (OSError, ValueError, TypeError, KeyError):
            return self._target_cache[1]
        if len(position) != 3:
            return self._target_cache[1]
        tcp = target_tcp_from_cell(
            position, yaw, self.cell_from_base, self.servo_config.standoff_m)
        target = StreamTarget(tcp=tcp, stamp_s=mtime)
        self._target_cache = (mtime, target)
        return target

    def _state(self) -> np.ndarray:
        """Bus-verified measured positions from the previous setpoint."""

        result = self._sink.last_result if self._sink is not None else None
        if result is not None and getattr(result, "bus_verified", False):
            measured = getattr(result, "measured_positions", None)
            if measured:
                return np.asarray(measured, dtype=np.float64)
        return np.asarray(self.stack.hardware.state().positions, dtype=np.float64)

    def _compute(self, current, target_tcp):
        if self._compute_impl is not None:
            return self._compute_impl(current, target_tcp)
        return compute_step(
            current,
            target_tcp,
            self.chain,
            self.tool,
            self._limits,
            self.workspace,
            self.servo_config,
        )
