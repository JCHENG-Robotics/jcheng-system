"""In-process adapter: ``ServoStream`` setpoints -> ``PiperServoExecutor``.

P5 wiring (``docs/SERVO-STREAMING.md``): the gateway process hosts the 20 Hz
control loop; this sink turns one clamped ``ServoStream`` setpoint into a
``SERVO`` ``MotionCommand`` and hands it to the executor, which keeps the
lease, the safety supervisor, the step/duration limits and the stop latch.
The setpoint never leaves the process and no HTTP request is issued.
"""

from __future__ import annotations

import uuid

from jcheng_system_core.models import MotionCommand

from .piper_executor import SERVO_KIND
from .piper_servo import SERVO_PROFILE


class PiperServoStreamSink:
    """``servo_stream.SetpointSink`` over the in-process executor."""

    def __init__(
        self,
        executor,
        profile,
        contract,
        *,
        lease_id: str,
        holder: str,
        source: str = "servo_stream",
    ) -> None:
        self.executor = executor
        self.profile = profile
        self.contract = contract
        self.lease_id = str(lease_id)
        self.holder = str(holder)
        self.source = str(source)
        self._run_id = uuid.uuid4().hex[:10]
        self._seq = 0
        self.sent = 0
        self.refused = 0
        self.last_result = None
        self.last_hold: str | None = None

    def send(self, target_positions, duration_s) -> bool:
        self._seq += 1
        key = f"servo-stream-{self._run_id}-{self._seq:06d}"
        command = MotionCommand(
            intent_id=key,
            idempotency_key=key,
            lease_id=self.lease_id,
            source=self.source,
            kind=SERVO_KIND,
            profile=SERVO_PROFILE,
            contract=self.contract,
            joint_names=list(self.profile.joint_names),
            target_positions=[float(value) for value in target_positions],
            duration_s=float(duration_s),
            verify_bus=True,
            require_measured_state=True,
            holder=self.holder,
        )
        result = self.executor.execute(command)
        self.last_result = result
        if result.outcome != "COMPLETED":
            self.refused += 1
            return False
        self.sent += 1
        return True

    def hold(self, reason: str) -> None:
        """Record a stream-level pause; the session stop is the caller's job.

        A hold does not latch the safety: ``ServoStream`` stops the stream
        after its hold budget and the caller then calls ``executor.stop``.
        """
        self.last_hold = str(reason)
