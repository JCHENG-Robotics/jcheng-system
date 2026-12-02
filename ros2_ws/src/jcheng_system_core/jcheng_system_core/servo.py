"""ROS-free bounded Cartesian servo step for the PiPER cell.

The servo is a client-side loop: it converts one fused cell/base target into a
small Cartesian step, solves IK at the current measured joints, and emits one
joint setpoint for the system `SERVO` kind. The system layer still owns the
lease, measured-start check, step/velocity limits and stop latch.

The existing PiPER HTTP executor is a blocking, measured-start step executor
with a 5 commands/s source limit; this module is the control law and is tested
offline. A non-blocking streaming executor is the Phase 2 path for a higher
hardware rate.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np

from .kinematics import (
    ArmChain,
    Workspace,
    inverse,
    make_transform,
    rotation_vector,
    tcp_pose,
)

JAW_AXIS_X = np.array([0.0, -1.0, 0.0])
TOOL_DOWN = np.array([0.0, 0.0, -1.0])


class ServoRejected(ValueError):
    """The servo step is not safe or cannot be solved."""


@dataclasses.dataclass(frozen=True)
class ServoConfig:
    """Per-tick bounds and tolerances for the dry-run servo loop."""

    duration_s: float = 0.1
    max_cartesian_step_m: float = 0.02
    max_rotation_step_rad: float = 0.05
    max_joint_step_rad: float = 0.05
    position_tolerance_m: float = 0.002
    rotation_tolerance_rad: float = 0.02
    standoff_m: float = 0.10
    ik_position_tolerance_m: float = 5e-4
    ik_rotation_tolerance_rad: float = 8.7e-3
    max_iterations: int = 120


@dataclasses.dataclass(frozen=True)
class ServoStep:
    """One bounded setpoint for the system ``SERVO`` kind."""

    joint_names: tuple[str, ...]
    target_positions: tuple[float, ...]
    duration_s: float
    tcp_position: tuple[float, float, float]
    target_position: tuple[float, float, float]
    remaining_position_error_m: float
    remaining_rotation_error_rad: float
    yaw_error_rad: float
    joint_step_rad: float
    converged: bool
    ik_position_error_m: float
    ik_rotation_error_rad: float
    iterations: int

    def to_dict(self) -> dict:
        """Return a JSON-friendly step record."""
        return {
            "joint_names": list(self.joint_names),
            "target_positions": [float(v) for v in self.target_positions],
            "duration_s": float(self.duration_s),
            "tcp_position": [float(v) for v in self.tcp_position],
            "target_position": [float(v) for v in self.target_position],
            "remaining_position_error_m": float(self.remaining_position_error_m),
            "remaining_rotation_error_rad": float(
                self.remaining_rotation_error_rad),
            "yaw_error_rad": float(self.yaw_error_rad),
            "joint_step_rad": float(self.joint_step_rad),
            "converged": bool(self.converged),
            "ik_position_error_m": float(self.ik_position_error_m),
            "ik_rotation_error_rad": float(self.ik_rotation_error_rad),
            "iterations": int(self.iterations),
        }


def tool_rotation_cell(yaw_rad: float, cell_from_base=None) -> np.ndarray:
    """Top-down tool orientation with the jaw axis along cell -y at yaw 0.

    This mirrors ``deploy/piper-cell/grasp_mve._rotation_cell_tcp`` so the
    servo and the pick/place MVE use the same tool convention.
    """
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    yaw = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    base = np.column_stack(
        [JAW_AXIS_X, np.cross(TOOL_DOWN, JAW_AXIS_X), TOOL_DOWN])
    rotation = yaw @ base
    if cell_from_base is not None:
        base_from_cell = np.linalg.inv(
            np.asarray(cell_from_base, dtype=np.float64))
        rotation = base_from_cell[:3, :3] @ rotation
    return rotation


def target_tcp_from_cell(cell_xyz, yaw_rad: float, cell_from_base=None,
                         standoff_m: float = 0.10) -> np.ndarray:
    """Build ``T_base_tcp`` for a cell target plus a table-normal standoff.

    The fused target is a point on the tray/table; the servo goal is a hover
    pose above it. The standoff is along the cell +z (table normal), not along
    the camera ray.
    """
    cell_xyz = np.asarray(cell_xyz, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(cell_xyz)):
        raise ServoRejected('target position is not finite')
    if cell_from_base is None:
        base_from_cell = np.eye(4)
    else:
        base_from_cell = np.linalg.inv(
            np.asarray(cell_from_base, dtype=np.float64).reshape(4, 4))
    position = (base_from_cell @ np.r_[cell_xyz, 1.0])[:3]
    normal = base_from_cell[:3, 2]
    position = position + normal * float(standoff_m)
    rotation = tool_rotation_cell(float(yaw_rad), cell_from_base)
    return make_transform(rotation, position)


def _matrices(value, name: str) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ServoRejected('{} must be a finite 4x4 matrix'.format(name))
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise ServoRejected('{} is not a rigid transform'.format(name))
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6):
        raise ServoRejected('{} rotation is not orthonormal'.format(name))
    return matrix


def _yaw_error(target: np.ndarray, current: np.ndarray) -> float:
    target_yaw = math.atan2(target[1, 0], target[0, 0])
    current_yaw = math.atan2(current[1, 0], current[0, 0])
    error = target_yaw - current_yaw
    return (error + math.pi) % (2.0 * math.pi) - math.pi


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return (np.eye(3) + math.sin(angle) * cross
            + (1.0 - math.cos(angle)) * (cross @ cross))


def _clamp_joints(values, chain: ArmChain, limits) -> tuple[float, ...]:
    """Clamp a joint vector into the profile limits."""
    return tuple(
        min(max(float(value), limits[name][0]), limits[name][1])
        for name, value in zip(chain.joints, values)
    )


def compute_step(current_positions, target_tcp, chain: ArmChain, tool,
                 limits, workspace: Workspace,
                 config: ServoConfig = ServoConfig()) -> ServoStep:
    """Return one bounded joint setpoint toward ``target_tcp``.

    ``current_positions`` and the target are in the same base frame; ``tool``
    is the measured ``flange_link -> tcp`` transform. The step is fail-closed:
    a target outside the workspace/table, an IK miss, or a joint step above the
    per-tick cap raises :class:`ServoRejected`. The measured pose may sit
    outside the profile envelope after a stop or sag; that is not a rejection
    reason here. The IK seed is clamped to the limits, so the returned setpoint
    stays inside the envelope the firmware accepts.
    """
    current = np.asarray(current_positions, dtype=np.float64).reshape(-1)
    if current.shape != (len(chain.joints),):
        raise ServoRejected(
            'current positions must have {} values'.format(len(chain.joints)))
    if not np.all(np.isfinite(current)):
        raise ServoRejected('current positions are not finite')
    target = _matrices(target_tcp, 'target_tcp')
    try:
        workspace.check(target[:3, 3])
    except Exception as error:  # KinematicsError
        raise ServoRejected(str(error)) from error

    current_tcp = tcp_pose(chain, current, tool)
    position_error = target[:3, 3] - current_tcp[:3, 3]
    distance = float(np.linalg.norm(position_error))
    rotation_error_matrix = target[:3, :3] @ current_tcp[:3, :3].T
    rotation_error = float(np.linalg.norm(rotation_vector(rotation_error_matrix)))
    yaw_error = _yaw_error(target[:3, :3], current_tcp[:3, :3])

    if (distance <= config.position_tolerance_m
            and rotation_error <= config.rotation_tolerance_rad):
        return ServoStep(
            joint_names=tuple(chain.joints),
            target_positions=_clamp_joints(current, chain, limits),
            duration_s=0.0,
            tcp_position=tuple(float(v) for v in current_tcp[:3, 3]),
            target_position=tuple(float(v) for v in target[:3, 3]),
            remaining_position_error_m=distance,
            remaining_rotation_error_rad=rotation_error,
            yaw_error_rad=yaw_error,
            joint_step_rad=0.0,
            converged=True,
            ik_position_error_m=0.0,
            ik_rotation_error_rad=0.0,
            iterations=0,
        )

    axis_vector = rotation_vector(rotation_error_matrix)
    rotation_norm = float(np.linalg.norm(axis_vector))
    axis = (axis_vector / rotation_norm if rotation_norm > 1e-12
            else np.array([0.0, 0.0, 1.0]))
    last_error = None
    ik = None
    next_position = None
    applied = 0.0
    joint_step = 0.0
    # A small Cartesian/rotation step can still need a large joint step near a
    # wrist singularity. Backtrack the step until the per-tick joint cap fits;
    # never send a step the system safety would reject.
    for scale in (1.0, 0.75, 0.5, 0.35, 0.25, 0.15):
        step = position_error.copy()
        max_cartesian = config.max_cartesian_step_m * scale
        if distance > max_cartesian > 0.0:
            step *= max_cartesian / distance
        candidate_position = current_tcp[:3, 3] + step
        candidate_rotation = (
            _axis_angle(axis, min(rotation_error,
                                  config.max_rotation_step_rad * scale))
            @ current_tcp[:3, :3])
        candidate_tcp = make_transform(candidate_rotation, candidate_position)
        try:
            workspace.check(candidate_position)
        except Exception as error:  # KinematicsError
            raise ServoRejected(str(error)) from error
        try:
            candidate_ik = inverse(
                chain,
                candidate_tcp,
                current,
                limits,
                tool=tool,
                position_tolerance_m=config.ik_position_tolerance_m,
                rotation_tolerance_rad=config.ik_rotation_tolerance_rad,
                max_iterations=config.max_iterations,
            )
        except Exception as error:  # KinematicsError
            last_error = 'IK failed: {}'.format(error)
            continue
        candidate_joint_step = max(
            abs(float(value) - float(previous))
            for value, previous in zip(candidate_ik.positions, current))
        if candidate_joint_step <= config.max_joint_step_rad + 1e-9:
            ik = candidate_ik
            next_position = candidate_position
            applied = min(rotation_error,
                          config.max_rotation_step_rad * scale)
            joint_step = candidate_joint_step
            break
        last_error = (
            'joint step {:.3f} rad exceeds the {:.3f} rad per-tick cap'.format(
                candidate_joint_step, config.max_joint_step_rad))
    if ik is None or next_position is None:
        raise ServoRejected(last_error or 'no bounded servo step')

    remaining_position = float(
        np.linalg.norm(target[:3, 3] - next_position))
    remaining_rotation = max(0.0, rotation_error - applied)
    converged = (
        remaining_position <= config.position_tolerance_m
        and remaining_rotation <= config.rotation_tolerance_rad)
    return ServoStep(
        joint_names=tuple(chain.joints),
        target_positions=tuple(float(v) for v in ik.positions),
        duration_s=float(config.duration_s),
        tcp_position=tuple(float(v) for v in next_position),
        target_position=tuple(float(v) for v in target[:3, 3]),
        remaining_position_error_m=remaining_position,
        remaining_rotation_error_rad=remaining_rotation,
        yaw_error_rad=yaw_error,
        joint_step_rad=joint_step,
        converged=converged,
        ik_position_error_m=float(ik.position_error_m),
        ik_rotation_error_rad=float(ik.rotation_error_rad),
        iterations=int(ik.iterations),
    )
