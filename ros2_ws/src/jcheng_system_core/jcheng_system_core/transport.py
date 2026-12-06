"""Transport MVE client core: cell target -> base TCP -> plan -> gateway.

The operator-side transport experiment reads a planar target measured by the
top camera (``scripts/cell_target.py`` in ``jcheng-perception``), converts it to
a base-frame TCP pose with the measured cell registry, plans a bounded
``JOINT_TRAJECTORY`` with :mod:`jcheng_system_core.kinematics` and submits it to
the system gateway. It never publishes a vendor topic, never opens a device and
never adds a second motion origin: the gateway's lease, safety and executor
remain the only path to the arm.

The cell registry and the measured tool are read as data; this module does not
import another repository's code. PyYAML and urllib are standard dependencies
of the system core already.
"""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path
from typing import Any, Callable, Mapping
import urllib.error
import urllib.request
import uuid

import numpy as np
import yaml

from .config import RobotProfile
from .kinematics import (
    ArmChain,
    KinematicsError,
    JointPlan,
    Workspace,
    limits_from_profile,
    make_transform,
    plan_line,
    tcp_pose,
)
from .models import ContractVersion, MotionCommand


class TransportError(ValueError):
    """Raised when a cell target or a transport plan cannot be trusted."""


class GatewayError(RuntimeError):
    """A non-200 gateway response, with the parsed payload."""

    def __init__(self, status: int, payload: Mapping[str, Any]) -> None:
        self.status = status
        self.payload = dict(payload)
        super().__init__(
            "gateway {}: {}".format(
                status,
                payload.get("message") or payload.get("error") or payload,
            )
        )


@dataclasses.dataclass(frozen=True)
class CellTool:
    """One measured tool offset from the cell registry."""

    name: str
    parent: str
    child: str
    matrix: np.ndarray
    verification: str = ""


@dataclasses.dataclass(frozen=True)
class CellRegistry:
    """The measured cell/world frame registry (perception's cell file)."""

    cell_id: str
    root_frame: str
    base_frame: str
    edges: tuple[tuple[str, str, np.ndarray, str], ...]
    tools: Mapping[str, CellTool]

    @classmethod
    def from_file(cls, path: str | Path) -> "CellRegistry":
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "CellRegistry":
        if not isinstance(raw, dict):
            raise TransportError("cell registry must be a mapping")
        cell = raw.get("cell")
        if not isinstance(cell, dict):
            raise TransportError("cell registry has no cell block")
        cell_id = str(cell.get("id", ""))
        root_frame = str(cell.get("root_frame", ""))
        base_frame = str(cell.get("base_frame", ""))
        if not (cell_id and root_frame and base_frame):
            raise TransportError("cell id/root_frame/base_frame are required")
        edges = []
        for item in raw.get("transforms", ()):
            parent = str(item["parent"])
            child = str(item["child"])
            matrix = _rigid_matrix(item.get("matrix"), "{} -> {}".format(parent, child))
            edges.append(
                (parent, child, matrix, str(item.get("verification", "")))
            )
        if not edges:
            raise TransportError("cell registry has no measured transforms")
        tools = {}
        for item in raw.get("tools", ()):
            name = str(item.get("name", ""))
            if not name or name in tools:
                raise TransportError("tool names must be unique and non-empty")
            tools[name] = CellTool(
                name=name,
                parent=str(item["parent"]),
                child=str(item["child"]),
                matrix=_rigid_matrix(item.get("matrix"), "tool {}".format(name)),
                verification=str(item.get("verification", "")),
            )
        return cls(
            cell_id=cell_id,
            root_frame=root_frame,
            base_frame=base_frame,
            edges=tuple(edges),
            tools=tools,
        )

    def transform(self, parent: str, child: str) -> np.ndarray:
        """Compose ``T_parent_child`` through the measured edge graph."""
        if parent == child:
            return np.eye(4)
        adjacency: dict[str, list[tuple[str, np.ndarray]]] = {}
        for source, target, matrix, _ in self.edges:
            adjacency.setdefault(source, []).append((target, matrix))
            adjacency.setdefault(target, []).append((source, np.linalg.inv(matrix)))
        frontier = [(parent, np.eye(4))]
        seen = {parent}
        while frontier:
            current, transform = frontier.pop(0)
            for target, edge in adjacency.get(current, ()):
                if target in seen:
                    continue
                composed = transform @ edge
                if target == child:
                    return composed
                seen.add(target)
                frontier.append((target, composed))
        raise TransportError(
            "cell registry has no path from {!r} to {!r}".format(parent, child)
        )

    def tool(self, name: str) -> CellTool:
        """Return a named tool offset or raise."""
        if name not in self.tools:
            raise TransportError("cell registry has no tool {!r}".format(name))
        return self.tools[name]


@dataclasses.dataclass(frozen=True)
class CellTarget:
    """A planar target measured by the top camera, in the cell frame."""

    center_m: np.ndarray
    transform: np.ndarray
    frame_id: str = "target"
    stamp: str = ""
    reprojection_rms_px: float | None = None
    samples: int = 1

    @classmethod
    def from_file(cls, path: str | Path) -> "CellTarget":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "CellTarget":
        if not isinstance(raw, dict):
            raise TransportError("cell target must be a mapping")
        center = np.asarray(raw.get("center_m"), dtype=np.float64).reshape(-1)
        if center.shape != (3,) or not np.all(np.isfinite(center)):
            raise TransportError("cell target center_m must be 3 finite values")
        transform = _rigid_matrix(raw.get("transform"), "cell target transform")
        # The perception tool reports the median centre over the samples and
        # the transform of the lowest-RMS frame; they differ by the observed
        # spread (sub-millimetre for a static board). Allow a small sanity
        # bound instead of requiring bit equality.
        if np.linalg.norm(transform[:3, 3] - center) > 5e-3:
            raise TransportError(
                "cell target center_m and transform disagree by more than 5 mm"
            )
        rms = raw.get("reprojection_rms_px")
        return cls(
            center_m=center,
            transform=transform,
            frame_id=str(raw.get("frame_id", "target")),
            stamp=str(raw.get("stamp", "")),
            reprojection_rms_px=float(rms) if rms is not None else None,
            samples=int(raw.get("samples", 1)),
        )

    @property
    def normal(self) -> np.ndarray:
        """The target plane normal (its +z axis) in the cell frame."""
        return self.transform[:3, 2]


@dataclasses.dataclass(frozen=True)
class TransportResult:
    """Everything the operator needs to inspect before a move."""

    cell_id: str
    target_frame: str
    target_center_cell: np.ndarray
    start_tcp: np.ndarray
    goal_tcp: np.ndarray
    workspace: Workspace
    plan: JointPlan
    cell_verification: str = ""
    tool_verification: str = ""

    def as_dict(self) -> dict[str, Any]:
        return {
            "cell_id": self.cell_id,
            "target_frame": self.target_frame,
            "target_center_cell": self.target_center_cell.tolist(),
            "start_tcp": self.start_tcp.tolist(),
            "goal_tcp": self.goal_tcp.tolist(),
            "workspace": {
                "frame": self.workspace.frame,
                "lower": list(self.workspace.lower),
                "upper": list(self.workspace.upper),
                "table_normal": list(self.workspace.table_normal),
                "table_offset_m": self.workspace.table_offset_m,
                "table_clearance_m": self.workspace.table_clearance_m,
            },
            "plan": {
                "joint_names": list(self.plan.joint_names),
                "duration_s": self.plan.duration_s,
                "max_position_error_m": self.plan.max_position_error_m,
                "max_rotation_error_rad": self.plan.max_rotation_error_rad,
                "points": [
                    {
                        "positions": list(point.positions),
                        "time_from_start": point.time_from_start,
                    }
                    for point in self.plan.points
                ],
            },
            "verification": {
                "cell": self.cell_verification,
                "tool": self.tool_verification,
            },
        }


def _rigid_matrix(value: Any, name: str) -> np.ndarray:
    try:
        array = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise TransportError("{} must be numeric".format(name)) from error
    if array.shape != (4, 4) or not np.all(np.isfinite(array)):
        raise TransportError("{} must be a finite 4x4 matrix".format(name))
    rotation = array[:3, :3]
    if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6):
        raise TransportError("{} rotation is not orthonormal".format(name))
    if abs(np.linalg.det(rotation) - 1.0) > 1e-6:
        raise TransportError("{} rotation is not a proper rotation".format(name))
    if not np.allclose(array[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise TransportError("{} last row must be [0, 0, 0, 1]".format(name))
    return array


def workspace_from_segment(
    registry: CellRegistry,
    start_m: np.ndarray,
    goal_m: np.ndarray,
    *,
    margin_m: float = 0.15,
    table_clearance_m: float = 0.02,
) -> Workspace:
    """Return a local base-frame box plus the cell table plane.

    The box covers the start and goal plus a margin; it is a planner-side guard,
    not a cell safety envelope. The table plane is the cell z=0 plane mapped
    through the measured ``cell -> base`` transform.
    """
    if margin_m < 0.0:
        raise TransportError("workspace margin must be non-negative")
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    lower = np.minimum(start_m, goal_m) - margin_m
    upper = np.maximum(start_m, goal_m) + margin_m
    return Workspace(
        lower=tuple(float(value) for value in lower),
        upper=tuple(float(value) for value in upper),
        table_normal=tuple(float(value) for value in cell_from_base[2, :3]),
        table_offset_m=float(cell_from_base[2, 3]),
        table_clearance_m=float(table_clearance_m),
        frame=registry.base_frame,
    )


def plan_transport(
    profile: RobotProfile,
    chain: ArmChain,
    registry: CellRegistry,
    target: CellTarget,
    start_joints: Any,
    *,
    tool_name: str = "tcp_left",
    clearance_m: float = 0.05,
    velocity_rad_s: float = 0.1,
    steps: int = 8,
    margin_m: float = 0.15,
    table_clearance_m: float = 0.02,
) -> TransportResult:
    """Plan a straight line from the measured start to a hover over the target.

    The goal keeps the current TCP orientation (the v0 transport does not yet
    command the gripper yaw) and lifts by ``clearance_m`` along the target
    normal. The start must already be above the table clearance; otherwise the
    operator pre-positions the arm first.
    """
    if registry.base_frame != chain.base_link:
        raise TransportError(
            "cell base frame {!r} does not match the chain base {!r}".format(
                registry.base_frame, chain.base_link
            )
        )
    if tuple(profile.joint_names) != chain.joints:
        raise TransportError(
            "profile joint order does not match the chain: {} vs {}".format(
                profile.joint_names, chain.joints
            )
        )
    if clearance_m < 0.0:
        raise TransportError("clearance_m must be non-negative")
    tool = registry.tool(tool_name)
    if tool.parent not in (chain.tip_link, "flange_link"):
        raise TransportError(
            "tool {!r} is on {!r}, not the chain tip {!r}".format(
                tool_name, tool.parent, chain.tip_link
            )
        )
    normal = target.normal
    if normal[2] <= 0.0:
        raise TransportError("cell target normal must point up (+cell z)")
    limits = limits_from_profile(profile)
    start_tcp = tcp_pose(chain, start_joints, tool.matrix)
    cell_from_base = registry.transform(registry.root_frame, registry.base_frame)
    base_from_cell = np.linalg.inv(cell_from_base)
    hover_cell = target.center_m + clearance_m * normal
    goal_m = (base_from_cell @ np.r_[hover_cell, 1.0])[:3]
    goal_tcp = make_transform(start_tcp[:3, :3], goal_m)
    workspace = workspace_from_segment(
        registry,
        start_tcp[:3, 3],
        goal_m,
        margin_m=margin_m,
        table_clearance_m=table_clearance_m,
    )
    try:
        workspace.check(start_tcp[:3, 3])
        plan = plan_line(
            chain,
            start_joints,
            goal_tcp,
            limits,
            workspace,
            tool=tool.matrix,
            steps=steps,
            max_velocity_rad_s=velocity_rad_s,
        )
    except KinematicsError as error:
        raise TransportError(str(error)) from error
    edge_verification = ""
    for parent, child, _, verification in registry.edges:
        if parent == registry.root_frame and child == registry.base_frame:
            edge_verification = verification
    return TransportResult(
        cell_id=registry.cell_id,
        target_frame=target.frame_id,
        target_center_cell=target.center_m,
        start_tcp=start_tcp,
        goal_tcp=goal_tcp,
        workspace=workspace,
        plan=plan,
        cell_verification=edge_verification,
        tool_verification=tool.verification,
    )


def build_command(
    plan: JointPlan,
    *,
    contract: ContractVersion,
    lease_id: str,
    holder: str,
    profile_name: str = "moveit",
    max_velocity_rad_s: float = 0.1,
    max_acceleration_rad_s2: float | None = None,
    expected_profile_hash: str = "",
    source: str = "transport-mve",
    intent_id: str | None = None,
    contact_tolerant: bool = False,
) -> MotionCommand:
    """Build the contract ``JOINT_TRAJECTORY`` command for the gateway."""
    if not lease_id.strip():
        raise TransportError("lease_id is required")
    if not holder.strip():
        raise TransportError("holder is required")
    if not (math.isfinite(max_velocity_rad_s) and max_velocity_rad_s > 0.0):
        raise TransportError("max_velocity_rad_s must be positive")
    identifier = intent_id or "transport-mve-{}".format(uuid.uuid4().hex[:12])
    payload: dict[str, Any] = {
        "intent_id": identifier,
        "idempotency_key": identifier,
        "lease_id": lease_id,
        "holder": holder,
        "source": source,
        "kind": "JOINT_TRAJECTORY",
        "profile": profile_name,
        "contract": contract.to_dict(),
        "trajectory": plan.to_trajectory().to_dict(),
        "duration_s": plan.duration_s,
        "max_velocity_rad_s": float(max_velocity_rad_s),
        "verify_bus": True,
        "require_measured_state": True,
    }
    if max_acceleration_rad_s2 is not None:
        payload["max_acceleration_rad_s2"] = float(max_acceleration_rad_s2)
    if expected_profile_hash:
        payload["expected_profile_hash"] = expected_profile_hash
    if contact_tolerant:
        payload["contact_tolerant"] = True
    return MotionCommand.from_dict(payload)


def _contract_payload(contract: Any) -> dict[str, Any]:
    """Return a lease contract dict from a ContractVersion or a mapping."""
    if hasattr(contract, "to_dict"):
        return dict(contract.to_dict())
    return dict(contract)


class GatewayClient:
    """A small stdlib HTTP client for the system gateway.

    ``request`` may be injected as ``(method, path, payload, headers) ->
    (status, dict)`` for in-process tests; the default uses urllib against
    ``base_url`` (loopback in production).
    """

    def __init__(
        self,
        base_url: str,
        token: str,
        *,
        request: Callable[[str, str, Any, Mapping[str, str]], tuple[int, dict]]
        | None = None,
        timeout_s: float = 10.0,
    ) -> None:
        if not token.strip():
            raise TransportError("gateway token is required")
        self.base_url = base_url.rstrip("/")
        self.token = token
        self.timeout_s = timeout_s
        self._request = request or self._urllib

    def _headers(self, extra: Mapping[str, str] | None = None) -> dict[str, str]:
        headers = {
            "authorization": "Bearer {}".format(self.token),
            "content-type": "application/json",
        }
        if extra:
            headers.update(extra)
        return headers

    def _urllib(
        self,
        method: str,
        path: str,
        payload: Any,
        headers: Mapping[str, str],
    ) -> tuple[int, dict]:
        data = None
        if payload is not None:
            data = json.dumps(payload).encode("utf-8")
        request = urllib.request.Request(
            self.base_url + path,
            data=data,
            headers=dict(headers),
            method=method,
        )
        try:
            with urllib.request.urlopen(request, timeout=self.timeout_s) as response:
                return response.status, json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read() or b"{}")

    def _call(
        self,
        method: str,
        path: str,
        payload: Any = None,
        extra_headers: Mapping[str, str] | None = None,
    ) -> dict:
        status, data = self._request(
            method, path, payload, self._headers(extra_headers)
        )
        if status != 200:
            raise GatewayError(status, data)
        return data

    def contract(self) -> dict:
        """Return the gateway contract/profile hash metadata."""
        return self._call("GET", "/v1/contract")

    def state(self) -> dict:
        """Return the gateway's measured robot state."""
        return self._call("GET", "/v1/state")

    def safety(self) -> dict:
        """Return the gateway safety state."""
        return self._call("GET", "/v1/safety")

    def acquire_lease(
        self,
        holder: str,
        contract: Any,
        *,
        scope: str = "arm",
        ttl_ms: int = 30_000,
        priority: int = 100,
        deadman_required: bool = True,
    ) -> dict:
        """Acquire a lease; GRIPPER commands need scope ``gripper``."""
        return self._call(
            "POST",
            "/v1/leases",
            {
                "holder": holder,
                "scope": scope,
                "mode": "exclusive",
                "priority": priority,
                "ttl_ms": ttl_ms,
                "deadman_required": deadman_required,
                "contract": _contract_payload(contract),
            },
        )

    def release_lease(self, lease_id: str, holder: str) -> dict:
        """Release a lease at the end of a session."""
        return self._call(
            "DELETE", "/v1/leases/{}".format(lease_id), {"holder": holder}
        )

    def validate(self, command: MotionCommand) -> dict:
        """Ask the gateway to validate a command without executing it."""
        return self._call("POST", "/v1/motion/validate", command.to_dict())

    def execute(self, command: MotionCommand) -> dict:
        """Execute a command; the idempotency key comes from the command."""
        key = command.idempotency_key
        if not key:
            raise TransportError("command has no idempotency key")
        return self._call(
            "POST",
            "/v1/motion/execute",
            command.to_dict(),
            {"idempotency-key": key},
        )

    def stop(self, operator_id: str, reason: str = "") -> dict:
        """Request the gateway software stop."""
        return self._call(
            "POST",
            "/v1/motion/stop",
            {"operator_id": operator_id, "reason": reason},
        )
