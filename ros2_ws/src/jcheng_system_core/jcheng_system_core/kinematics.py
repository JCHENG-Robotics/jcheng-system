"""ROS-free arm kinematics and Cartesian planning.

This module turns a measured joint pose and a target TCP pose into a
``JOINT_TRAJECTORY``-shaped plan. It never talks to ROS, DDS, CAN or a device:
the safety supervisor and the vendor executor still validate and gate every
plan, and the caller still owns the lease, intent and authorization.

The chain is loaded from ``configs/robots/piper_x/kinematics.yaml`` (derived
from the pinned PiPER URDF and verified against the 2026-11-30 cell touch
points). The profile limits are the URDF values and remain planning bounds, not
proven physical limits; the TCP is a measured per-cell tool supplied by the
caller, never a constant in this module.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Iterable, Mapping

import numpy as np
import yaml

from .models import JointTrajectory, JointTrajectoryPoint

SCHEMA = "jcheng.system.arm_kinematics.v1"


class KinematicsError(ValueError):
    """Raised when a chain, target or plan cannot be trusted."""


@dataclass(frozen=True)
class LinkOrigin:
    """One URDF joint origin: fixed translation and fixed-axis rpy."""

    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]


@dataclass(frozen=True)
class ArmChain:
    """A serial revolute chain with one joint between consecutive links."""

    chain: str
    base_link: str
    tip_link: str
    joints: tuple[str, ...]
    links: tuple[LinkOrigin, ...]
    source: Mapping[str, Any] | None = None

    @classmethod
    def from_file(cls, path: str | Path) -> "ArmChain":
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "ArmChain":
        if not isinstance(raw, dict):
            raise KinematicsError("kinematics document must be a mapping")
        if raw.get("schema") != SCHEMA:
            raise KinematicsError(
                "unsupported kinematics schema {!r}".format(raw.get("schema"))
            )
        joints = tuple(str(name) for name in raw.get("joints", ()))
        if not joints:
            raise KinematicsError("kinematics document has no joints")
        if len(set(joints)) != len(joints):
            raise KinematicsError("duplicate joint names")
        links_raw = raw.get("links")
        if not isinstance(links_raw, list) or len(links_raw) != len(joints):
            raise KinematicsError(
                "links must have one origin per joint ({} joints, {} links)".format(
                    len(joints), len(links_raw or ())
                )
            )
        links = []
        for item in links_raw:
            xyz = _vector(item.get("xyz"), 3, "link xyz")
            rpy = _vector(item.get("rpy"), 3, "link rpy")
            links.append(LinkOrigin(xyz=xyz, rpy=rpy))
        chain = cls(
            chain=str(raw.get("chain", "arm")),
            base_link=str(raw.get("base_link", "base_link")),
            tip_link=str(raw.get("tip_link", "link6")),
            joints=joints,
            links=tuple(links),
            source=raw.get("source"),
        )
        if not chain.base_link or not chain.tip_link:
            raise KinematicsError("base_link and tip_link are required")
        return chain


@dataclass(frozen=True)
class Workspace:
    """A base-frame box plus an optional table plane.

    A target must be inside the box and at or above the table clearance. This
    is the same shape the safety supervisor uses for POSE checks; keeping it
    caller-supplied means the measured cell bounds never leak into the system
    profile.
    """

    lower: tuple[float, float, float]
    upper: tuple[float, float, float]
    table_normal: tuple[float, float, float] = (0.0, 0.0, 1.0)
    table_offset_m: float = 0.0
    table_clearance_m: float = 0.0
    frame: str = "base_link"

    def __post_init__(self) -> None:
        if any(lo >= hi for lo, hi in zip(self.lower, self.upper)):
            raise KinematicsError("workspace lower must be below upper")
        normal = _vector(self.table_normal, 3, "table normal")
        if normal[2] <= 0.0:
            raise KinematicsError("table normal must point up")
        if not math.isfinite(self.table_offset_m):
            raise KinematicsError("table offset must be finite")
        if self.table_clearance_m < 0.0:
            raise KinematicsError("table clearance must be non-negative")
        object.__setattr__(self, "table_normal", normal)

    def check(self, point: Iterable[float]) -> None:
        """Raise when a TCP position is outside the box or below the table."""
        position = _vector(point, 3, "target position")
        if not (
            self.lower[0] <= position[0] <= self.upper[0]
            and self.lower[1] <= position[1] <= self.upper[1]
            and self.lower[2] <= position[2] <= self.upper[2]
        ):
            raise KinematicsError(
                "target ({:.3f}, {:.3f}, {:.3f}) is outside the workspace".format(
                    *position
                )
            )
        height = float(np.dot(self.table_normal, position) + self.table_offset_m)
        if height < self.table_clearance_m - 1e-12:
            raise KinematicsError(
                "target table clearance {:.3f} m < {:.3f} m".format(
                    height, self.table_clearance_m
                )
            )


@dataclass(frozen=True)
class JointWaypoint:
    """One solved joint waypoint and its pose error."""

    positions: tuple[float, ...]
    time_from_start: float
    position_error_m: float
    rotation_error_rad: float


@dataclass(frozen=True)
class JointPlan:
    """A deterministic JOINT_TRAJECTORY-shaped plan."""

    chain: str
    joint_names: tuple[str, ...]
    points: tuple[JointWaypoint, ...]
    max_position_error_m: float
    max_rotation_error_rad: float
    duration_s: float

    @property
    def final_positions(self) -> tuple[float, ...]:
        return self.points[-1].positions

    def to_trajectory(self) -> JointTrajectory:
        """Return the contract trajectory the caller submits through ExecuteMotion."""
        return JointTrajectory(
            joint_names=list(self.joint_names),
            points=[
                JointTrajectoryPoint(
                    positions=list(point.positions),
                    time_from_start=point.time_from_start,
                )
                for point in self.points
            ],
        )


@dataclass(frozen=True)
class IKResult:
    """One inverse-kinematics solve."""

    positions: tuple[float, ...]
    position_error_m: float
    rotation_error_rad: float
    iterations: int


def _vector(value: Any, length: int, name: str) -> tuple[float, ...]:
    try:
        array = np.asarray(value, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError) as error:
        raise KinematicsError("{} must be numeric".format(name)) from error
    if array.shape != (length,) or not np.all(np.isfinite(array)):
        raise KinematicsError("{} must be {} finite values".format(name, length))
    return tuple(float(item) for item in array)


def _matrix(value: Any, name: str) -> np.ndarray:
    try:
        array = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise KinematicsError("{} must be numeric".format(name)) from error
    if array.shape != (4, 4) or not np.all(np.isfinite(array)):
        raise KinematicsError("{} must be a finite 4x4 matrix".format(name))
    rotation = array[:3, :3]
    if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6):
        raise KinematicsError("{} rotation is not orthonormal".format(name))
    if abs(np.linalg.det(rotation) - 1.0) > 1e-6:
        raise KinematicsError("{} rotation is not a proper rotation".format(name))
    if not np.allclose(array[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise KinematicsError("{} last row must be [0, 0, 0, 1]".format(name))
    return array


def make_transform(rotation: np.ndarray, translation: Iterable[float]) -> np.ndarray:
    """Return a homogeneous transform from a rotation and a translation."""
    transform = np.eye(4)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64)
    transform[:3, 3] = np.asarray(list(translation), dtype=np.float64)
    return transform


def tool_from_offset(offset_m: float) -> np.ndarray:
    """Return a flange-to-TCP translation along the flange z axis."""
    if not math.isfinite(offset_m):
        raise KinematicsError("tool offset must be finite")
    return make_transform(np.eye(3), [0.0, 0.0, float(offset_m)])


def _rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Fixed-axis roll/pitch/yaw rotation, same convention as the URDF."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _about_z(angle: float) -> np.ndarray:
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])


def forward(chain: ArmChain, positions: Iterable[float]) -> np.ndarray:
    """Return ``T_base_tip`` for the chain."""
    values = _vector(positions, len(chain.joints), "joint positions")
    transform = np.eye(4)
    for index, link in enumerate(chain.links):
        origin = make_transform(_rotation(*link.rpy), link.xyz)
        motion = make_transform(_about_z(values[index]), (0.0, 0.0, 0.0))
        transform = transform @ origin @ motion
    return transform


def tcp_pose(
    chain: ArmChain, positions: Iterable[float], tool: np.ndarray | None = None
) -> np.ndarray:
    """Return ``T_base_tcp`` (the tool is a flange-to-TCP transform)."""
    transform = forward(chain, positions)
    if tool is not None:
        transform = transform @ _matrix(tool, "tool")
    return transform


def rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """Return the axis-angle vector of a rotation matrix."""
    cosine = (float(np.trace(rotation)) - 1.0) / 2.0
    angle = math.acos(max(-1.0, min(1.0, cosine)))
    if angle < 1e-9:
        return np.zeros(3)
    if angle > math.pi - 1e-6:
        symmetric = (rotation + np.eye(3)) / 2.0
        column = int(np.argmax(np.diag(symmetric)))
        axis = symmetric[:, column]
        length = float(np.linalg.norm(axis))
        if length < 1e-9:
            raise KinematicsError("cannot recover a rotation axis")
        return axis / length * angle
    axis = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    ) / (2.0 * math.sin(angle))
    return axis * angle


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def _slerp(start: np.ndarray, end: np.ndarray, fraction: float) -> np.ndarray:
    relative = end @ start.T
    vector = rotation_vector(relative)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-9:
        return start.copy()
    return _axis_angle(vector / angle, fraction * angle) @ start


def _pose_error(current: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    position = target[:3, 3] - current[:3, 3]
    rotation = rotation_vector(target[:3, :3] @ current[:3, :3].T)
    return position, rotation


def jacobian(
    chain: ArmChain,
    positions: Iterable[float],
    tool: np.ndarray | None = None,
    step: float = 1e-6,
) -> np.ndarray:
    """Return the 6xN geometric Jacobian of the TCP pose (numerical)."""
    values = np.asarray(_vector(positions, len(chain.joints), "joint positions"))
    columns = []
    for index in range(len(values)):
        plus = values.copy()
        minus = values.copy()
        plus[index] += step
        minus[index] -= step
        up = tcp_pose(chain, plus, tool)
        down = tcp_pose(chain, minus, tool)
        linear = (up[:3, 3] - down[:3, 3]) / (2.0 * step)
        angular = rotation_vector(up[:3, :3] @ down[:3, :3].T) / (2.0 * step)
        columns.append(np.r_[linear, angular])
    return np.column_stack(columns)


def limits_from_profile(profile) -> dict[str, tuple[float, float]]:
    """Return profile joint limits as ``name -> (lower, upper)``."""
    return {
        name: (profile.joint(name).lower_rad, profile.joint(name).upper_rad)
        for name in profile.joint_names
    }


def _clamp_limits(
    chain: ArmChain,
    positions: Iterable[float],
    limits: Mapping[str, tuple[float, float]],
    margin_rad: float,
    context: str,
) -> tuple[float, ...]:
    """Clamp a measured start into the profile joint limits.

    A stop or a sag can leave the measured pose just outside the profile
    envelope. The planner clamps it to the nearest accepted endpoint instead
    of rejecting the plan, so autonomous motion can start from there; the
    safety supervisor's start-state-distance check still bounds how far the
    clamped start is from the measured pose.
    """
    values = _vector(positions, len(chain.joints), context)
    if margin_rad < 0.0:
        raise KinematicsError("limit margin must be non-negative")
    clamped: list[float] = []
    for name, value in zip(chain.joints, values):
        if name not in limits:
            raise KinematicsError("no limit for joint {!r}".format(name))
        lower, upper = limits[name]
        if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
            raise KinematicsError("invalid limits for joint {!r}".format(name))
        low = lower + margin_rad
        high = upper - margin_rad
        if low > high:
            raise KinematicsError(
                "limit margin leaves no range for joint {!r}".format(name)
            )
        clamped.append(min(max(value, low), high))
    return tuple(clamped)


def inverse(
    chain: ArmChain,
    target: np.ndarray,
    seed: Iterable[float],
    limits: Mapping[str, tuple[float, float]],
    *,
    tool: np.ndarray | None = None,
    position_tolerance_m: float = 5e-4,
    rotation_tolerance_rad: float = 8.7e-3,
    max_iterations: int = 120,
    max_step_rad: float = 0.2,
    damping: float = 1e-3,
    margin_rad: float = 0.0,
) -> IKResult:
    """Solve ``T_base_tcp = target`` with damped least squares.

    The seed is clamped to the joint limits. A target that does not converge
    inside the tolerances raises :class:`KinematicsError`; a plan never falls
    back to "closest effort".
    """
    target = _matrix(target, "target")
    if position_tolerance_m <= 0.0 or rotation_tolerance_rad <= 0.0:
        raise KinematicsError("tolerances must be positive")
    if max_iterations < 1:
        raise KinematicsError("max_iterations must be positive")
    if margin_rad < 0.0:
        raise KinematicsError("limit margin must be non-negative")
    lower = np.array(
        [limits[name][0] + margin_rad for name in chain.joints], dtype=np.float64
    )
    upper = np.array(
        [limits[name][1] - margin_rad for name in chain.joints], dtype=np.float64
    )
    values = np.clip(
        np.asarray(_vector(seed, len(chain.joints), "seed"), dtype=np.float64),
        lower,
        upper,
    )
    best = None
    for iteration in range(max_iterations + 1):
        current = tcp_pose(chain, values, tool)
        position, rotation = _pose_error(current, target)
        position_error = float(np.linalg.norm(position))
        rotation_error = float(np.linalg.norm(rotation))
        if best is None or position_error + rotation_error < best[0]:
            best = (position_error + rotation_error, values.copy(), position_error,
                    rotation_error, iteration)
        if (
            position_error <= position_tolerance_m
            and rotation_error <= rotation_tolerance_rad
        ):
            return IKResult(
                positions=tuple(float(value) for value in values),
                position_error_m=position_error,
                rotation_error_rad=rotation_error,
                iterations=iteration,
            )
        if iteration == max_iterations:
            break
        matrix = jacobian(chain, values, tool)
        error = np.r_[position, rotation]
        weight = np.linalg.solve(
            matrix @ matrix.T + damping ** 2 * np.eye(6), error
        )
        delta = matrix.T @ weight
        norm = float(np.linalg.norm(delta))
        if norm > max_step_rad:
            delta *= max_step_rad / norm
        values = np.clip(values + delta, lower, upper)
    assert best is not None
    _, _, position_error, rotation_error, iterations = best
    raise KinematicsError(
        "IK did not converge after {} iterations: {:.4f} m, {:.3f} deg".format(
            iterations, position_error, math.degrees(rotation_error)
        )
    )


def _check_rigid_target(target: Any) -> np.ndarray:
    return _matrix(target, "target")


def plan_line(
    chain: ArmChain,
    start: Iterable[float],
    target: np.ndarray,
    limits: Mapping[str, tuple[float, float]],
    workspace: Workspace,
    *,
    tool: np.ndarray | None = None,
    steps: int = 8,
    max_velocity_rad_s: float = 0.25,
    min_duration_s: float = 0.5,
    max_duration_s: float = 30.0,
    position_tolerance_m: float = 5e-4,
    rotation_tolerance_rad: float = 8.7e-3,
    margin_rad: float = 0.0,
) -> JointPlan:
    """Plan a straight TCP line as sampled IK waypoints.

    The measured start is clamped into the profile limits (a stop or sag can
    leave it just outside), and the first waypoint is that clamped start, so
    the safety supervisor's start-state distance check bounds the clamp
    offset. Segment times follow the cumulative joint path length, which
    bounds every joint's velocity by
    ``max_velocity_rad_s``. Any workspace violation, IK miss or duration over
    the limit rejects the whole plan.
    """
    if steps < 1:
        raise KinematicsError("steps must be positive")
    if max_velocity_rad_s <= 0.0:
        raise KinematicsError("max_velocity_rad_s must be positive")
    if min_duration_s <= 0.0 or max_duration_s <= 0.0:
        raise KinematicsError("durations must be positive")
    if min_duration_s > max_duration_s:
        raise KinematicsError("min_duration_s exceeds max_duration_s")
    start = _clamp_limits(chain, start, limits, margin_rad, "start")
    target = _check_rigid_target(target)
    workspace.check(target[:3, 3])
    start_pose = tcp_pose(chain, start, tool)
    seed = start
    waypoints = [
        JointWaypoint(
            positions=tuple(start),
            time_from_start=0.0,
            position_error_m=0.0,
            rotation_error_rad=0.0,
        )
    ]
    path = [np.zeros(len(start))]
    maximum_position = 0.0
    maximum_rotation = 0.0
    for index in range(1, steps + 1):
        fraction = index / steps
        goal = np.eye(4)
        goal[:3, :3] = _slerp(
            start_pose[:3, :3], target[:3, :3], fraction
        )
        goal[:3, 3] = start_pose[:3, 3] + fraction * (
            target[:3, 3] - start_pose[:3, 3]
        )
        workspace.check(goal[:3, 3])
        solved = inverse(
            chain,
            goal,
            seed,
            limits,
            tool=tool,
            position_tolerance_m=position_tolerance_m,
            rotation_tolerance_rad=rotation_tolerance_rad,
            margin_rad=margin_rad,
        )
        seed = solved.positions
        maximum_position = max(maximum_position, solved.position_error_m)
        maximum_rotation = max(maximum_rotation, solved.rotation_error_rad)
        waypoints.append(
            JointWaypoint(
                positions=solved.positions,
                time_from_start=0.0,
                position_error_m=solved.position_error_m,
                rotation_error_rad=solved.rotation_error_rad,
            )
        )
        cumulative = path[-1] + np.abs(
            np.asarray(solved.positions) - np.asarray(waypoints[-2].positions)
        )
        path.append(cumulative)
    lengths = np.array([float(np.max(item)) for item in path])
    total_length = float(lengths[-1])
    duration = max(total_length / max_velocity_rad_s, min_duration_s)
    if duration > max_duration_s:
        raise KinematicsError(
            "plan duration {:.2f} s exceeds {:.2f} s".format(
                duration, max_duration_s
            )
        )
    times = [0.0]
    for index in range(1, steps + 1):
        if total_length > 0.0:
            value = duration * lengths[index] / total_length
        else:
            value = duration * index / steps
        if value <= times[-1]:
            value = times[-1] + 1e-3
        times.append(value)
        if value > max_duration_s:
            raise KinematicsError("plan duration exceeds the limit")
    if times[-1] > max_duration_s:
        raise KinematicsError(
            "plan duration {:.2f} s exceeds {:.2f} s".format(
                times[-1], max_duration_s
            )
        )
    points = tuple(
        JointWaypoint(
            positions=waypoint.positions,
            time_from_start=times[index],
            position_error_m=waypoint.position_error_m,
            rotation_error_rad=waypoint.rotation_error_rad,
        )
        for index, waypoint in enumerate(waypoints)
    )
    return JointPlan(
        chain=chain.chain,
        joint_names=chain.joints,
        points=points,
        max_position_error_m=maximum_position,
        max_rotation_error_rad=maximum_rotation,
        duration_s=points[-1].time_from_start,
    )


def plan_pose(
    chain: ArmChain,
    start: Iterable[float],
    target: np.ndarray,
    limits: Mapping[str, tuple[float, float]],
    workspace: Workspace,
    **kwargs: Any,
) -> JointPlan:
    """Plan a single TCP pose (one IK waypoint after the start)."""
    if "steps" in kwargs:
        raise KinematicsError("plan_pose does not take steps; use plan_line")
    return plan_line(
        chain, start, target, limits, workspace, steps=1, **kwargs
    )
