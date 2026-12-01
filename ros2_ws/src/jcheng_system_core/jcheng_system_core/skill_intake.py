"""Skill-intent intake for the mock system.

This is the system-side boundary that consumes a bounded ``SkillIntent``
proposal from a policy capability and turns it into the same lease-gated,
measured-state, bounded ``JOINT_STEP`` path as teleoperation. It does not add a
second motion origin: every step goes through the ``MotionArbiter`` lease,
safety, guard and evidence path.

The policy holds **no lease** (``capability-manifest.v1`` ``intent_source``).
The intake resolves the active lease for the arm scope held by an authorized
client; with no such lease it rejects the intent with ``NO_LEASE``.

The proposal carries a 50-step absolute-joint chunk at the policy's step
interval. The intake samples that chunk at its own step period, clamps every
target to ``max_velocity * step_period`` away from the measured state and
issues one multi-joint ``JOINT_STEP`` per tick. The gripper positions are
validated but not executed in this slice: the system gripper command path is a
separate ``GRIPPER`` motion and needs its own review.

The message contract is ``jcheng_interfaces`` v0.6.0; this core module is
ROS-free and is exercised by ``tests/test_skill_intake.py``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import uuid

from .errors import ErrorCode, MotionRejected
from .models import ContractVersion, MotionCommand, MotionResult, StopResult
from .stack import MockStack


@dataclass(frozen=True)
class SkillIntentSample:
    """One ``SkillIntent`` message mapped to plain Python values.

    ``observation_stamp_s`` is the learning host's observation time; it is
    provenance, not a liveness input. Liveness uses the intake receipt time
    and ``deadman_s``.
    """

    seq: int
    source: str
    contract: ContractVersion
    model_sha256: str
    profile_id: str
    profile_version: str
    profile_hash: str
    observation_stamp_s: float
    observation_age_max_ms: int
    chain_id: str
    joint_names: tuple[str, ...]
    steps: int
    positions: tuple[float, ...]
    gripper_positions: tuple[float, ...]
    gripper_unit: str
    step_interval_s: float
    max_velocity_rad_s: float
    duration_s: float
    require_measured_state: bool


@dataclass
class SkillIntake:
    stack: MockStack
    deadman_s: float = 0.5
    step_period_s: float = 0.1
    max_velocity_rad_s: float = 0.5
    max_acceleration_rad_s2: float = 0.5
    max_observation_age_ms: int = 500
    allowed_models: frozenset[str] = frozenset()
    active: bool = False
    last_seq: int | None = None
    last_received_s: float | None = None
    last_tick_s: float | None = None
    latest: SkillIntentSample | None = None
    chunk_start_s: float | None = None
    lease_id: str = ""
    holder: str = ""
    stop_reason: str = ""
    _counter: int = 0

    def _reject(self, code: ErrorCode | str, message: str) -> None:
        raise MotionRejected(code, message)

    # ---- intent admission ---------------------------------------------

    def on_intent(
        self, sample: SkillIntentSample, now: float | None = None
    ) -> None:
        now = self.stack.clock.now() if now is None else float(now)
        mismatch = sample.contract.mismatch(self.stack.version)
        if mismatch:
            self._reject(mismatch[0], mismatch[1])
        if str(sample.source) != "jcheng-learning":
            self._reject(
                ErrorCode.SOURCE_NOT_REGISTERED,
                f"unsupported skill source {sample.source!r}",
            )
        if sample.model_sha256 not in self.allowed_models:
            self._reject(
                ErrorCode.CAPABILITY_MISMATCH,
                "model artifact is not in the admitted policy-card set",
            )
        if sample.profile_hash != self.stack.profile.profile_hash:
            self._reject(
                ErrorCode.PROFILE_HASH_MISMATCH,
                "skill intent profile hash does not match the deployed profile",
            )
        if self.last_seq is not None and sample.seq <= self.last_seq:
            self._reject(ErrorCode.INVALID_COMMAND, "skill seq must strictly increase")
        if sample.require_measured_state is not True:
            self._reject(
                ErrorCode.INVALID_COMMAND,
                "skill intents must be generated from measured state",
            )
        if sample.chain_id:
            self._reject(
                ErrorCode.INVALID_COMMAND,
                "skill intents with a chain_id are not supported in this slice",
            )
        if tuple(sample.joint_names) != tuple(self.stack.profile.joint_names):
            self._reject(
                ErrorCode.INVALID_COMMAND,
                "skill joint names/order do not match the deployed profile",
            )
        if not 1 <= int(sample.steps) <= 1000:
            self._reject(ErrorCode.INVALID_COMMAND, "skill steps must be 1..1000")
        dims = len(self.stack.profile.joint_names)
        if len(sample.positions) != int(sample.steps) * dims:
            self._reject(
                ErrorCode.INVALID_COMMAND,
                "skill positions width does not match steps x joints",
            )
        if len(sample.gripper_positions) != int(sample.steps):
            self._reject(
                ErrorCode.INVALID_COMMAND,
                "skill gripper_positions width does not match steps",
            )
        if not all(math.isfinite(float(value)) for value in sample.positions):
            self._reject(ErrorCode.INVALID_COMMAND, "non-finite skill position")
        if not all(
            math.isfinite(float(value)) for value in sample.gripper_positions
        ):
            self._reject(ErrorCode.INVALID_COMMAND, "non-finite gripper position")
        if sample.gripper_unit not in ("m", "rad"):
            self._reject(
                ErrorCode.INVALID_COMMAND,
                f"unsupported gripper unit {sample.gripper_unit!r}",
            )
        if not math.isfinite(sample.step_interval_s) or not (
            0.0 < sample.step_interval_s <= 1.0
        ):
            self._reject(ErrorCode.INVALID_COMMAND, "invalid step interval")
        if not math.isfinite(sample.max_velocity_rad_s) or (
            sample.max_velocity_rad_s <= 0
        ):
            self._reject(ErrorCode.INVALID_COMMAND, "invalid max velocity")
        if not math.isfinite(sample.duration_s) or sample.duration_s <= 0:
            self._reject(ErrorCode.INVALID_COMMAND, "invalid duration")
        if not (
            isinstance(sample.observation_age_max_ms, int)
            and 1 <= sample.observation_age_max_ms <= self.max_observation_age_ms
        ):
            self._reject(
                ErrorCode.INVALID_COMMAND,
                f"observation_age_max_ms must be 1..{self.max_observation_age_ms}",
            )
        if not math.isfinite(sample.observation_stamp_s) or (
            sample.observation_stamp_s < 0
        ):
            self._reject(ErrorCode.INVALID_COMMAND, "invalid observation stamp")

        lease = self.stack.authority.owner("arm", now)
        if lease is None:
            self._reject(ErrorCode.NO_LEASE, "no active arm lease")
        self.lease_id = lease.lease_id
        self.holder = lease.holder
        self.last_seq = int(sample.seq)
        self.last_received_s = now
        self.latest = sample
        self.chunk_start_s = now
        self.active = True
        self.stop_reason = ""

    # ---- chunk sampling ------------------------------------------------

    def tick(self, now: float | None = None) -> MotionResult | None:
        now = self.stack.clock.now() if now is None else float(now)
        if not self.active or self.latest is None:
            return None
        if self.last_received_s is None or now - self.last_received_s > self.deadman_s:
            self.abort("skill_input_stale")
            return None
        if self.last_tick_s is not None and now - self.last_tick_s < self.step_period_s:
            return None
        self.last_tick_s = now
        try:
            command = self._step_command(now)
        except MotionRejected as exc:
            self.active = False
            self.stop_reason = exc.code
            return None
        result = self.stack.arbiter.execute(command, now)
        if result.outcome != "COMPLETED":
            self.active = False
            self.stop_reason = result.reason_code
        return result

    def _step_command(self, now: float) -> MotionCommand:
        state = self.stack.hardware.state(now)
        if not state.fresh or state.truth != "measured":
            self._reject(ErrorCode.STATE_STALE, "measured state is unavailable")
        lease = self.stack.authority.check(
            self.lease_id, "arm", now, holder=self.holder
        )
        if not lease.ok:
            self._reject(lease.code, lease.message or "skill lease is not valid")

        sample = self.latest
        assert sample is not None and self.chunk_start_s is not None
        elapsed = max(0.0, now - self.chunk_start_s)
        cursor = min(
            int(elapsed / sample.step_interval_s), int(sample.steps) - 1
        )
        dims = len(self.stack.profile.joint_names)
        start = cursor * dims
        row = sample.positions[start : start + dims]
        limit = min(
            float(self.max_velocity_rad_s),
            float(sample.max_velocity_rad_s),
        )
        max_step = limit * self.step_period_s
        targets: list[float] = []
        for index, name in enumerate(self.stack.profile.joint_names):
            profile_limit = self.stack.profile.joints[name].max_velocity_rad_s
            step_limit = min(limit, float(profile_limit)) * self.step_period_s
            measured = float(state.positions[index])
            delta = float(row[index]) - measured
            delta = max(-step_limit, min(step_limit, delta))
            targets.append(measured + delta)
        self._counter += 1
        return MotionCommand(
            intent_id=f"skill-{self._counter:08d}",
            idempotency_key=f"skill-{uuid.uuid4().hex}",
            lease_id=self.lease_id,
            holder=self.holder,
            source="jcheng-learning",
            kind="JOINT_STEP",
            profile="pose",
            contract=self.stack.version,
            joint_names=list(self.stack.profile.joint_names),
            target_positions=targets,
            max_velocity_rad_s=limit,
            max_acceleration_rad_s2=self.max_acceleration_rad_s2,
            duration_s=self.step_period_s,
            verify_bus=True,
            require_measured_state=True,
            expected_profile_hash=self.stack.profile.profile_hash,
        )

    # ---- lifecycle -----------------------------------------------------

    def abort(self, reason: str) -> None:
        """Stop sampling and drop the chunk; the next intent re-arms."""
        self.active = False
        self.latest = None
        self.chunk_start_s = None
        self.last_received_s = None
        self.stop_reason = reason

    def stop(self, reason: str, now: float | None = None) -> StopResult:
        self.active = False
        self.latest = None
        self.chunk_start_s = None
        self.last_received_s = None
        self.stop_reason = reason
        return self.stack.arbiter.stop("jcheng-learning", reason, now)

    def state(self) -> dict[str, object]:
        return {
            "active": self.active,
            "last_seq": self.last_seq,
            "last_received_s": self.last_received_s,
            "lease_id": self.lease_id,
            "latest": None
            if self.latest is None
            else {
                "seq": self.latest.seq,
                "source": self.latest.source,
                "model_sha256": self.latest.model_sha256,
                "steps": self.latest.steps,
                "step_interval_s": self.latest.step_interval_s,
            },
            "stop_reason": self.stop_reason,
        }


__all__ = ["SkillIntake", "SkillIntentSample"]
