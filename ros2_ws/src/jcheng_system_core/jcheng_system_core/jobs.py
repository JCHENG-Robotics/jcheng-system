"""Deterministic pick-and-place job over a narrow motion port.

The operator-side `grasp_mve` proves the sequence, but it lives in a laptop
client: planning, arm moves, the close gate and the insert loop are all its
own. The Studio (L4) must not own any of that, so the same sequence is
expressed here, ROS-free, over a *port*:

* ``state()``            measured gateway state (joints, names)
* ``move(goal, yaw, ..)`` one cell-frame cartesian segment; returns an outcome
* ``gripper(rad, dur)``  open/close; returns an outcome
* ``close_travel_mm()``  gripper feedback after the close

The gateway supplies a real port (planner + arbiter); the tests supply a fake.
Nothing here touches DDS, a device or a second motion authority: every command
still goes through the system arbiter, lease, limits and stop latch.

Sequence (same as the proven `grasp_mve --stage run` minus the recover step):

  pre-position -> descend -> close -> close-travel gate -> probe -> lift
  -> place hover -> pre-insert -> soft-seat (contact-aware) -> open -> retreat
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Protocol


class JobError(RuntimeError):
    """The job cannot start or has no legal next step."""


@dataclass(frozen=True)
class PickPlaceRequest:
    tray_x: float
    tray_y: float
    tray_yaw_deg: float
    place_x: float
    place_y: float
    place_yaw_deg: float
    pre_z: float = 0.10
    grasp_z: float = 0.012
    place_z: float = 0.019
    pre_insert_z: float = 0.021
    open_rad: float = 0.0995
    close_duration_s: float = 3.5
    close_travel_min_mm: float = 54.0
    close_travel_max_mm: float = 59.5
    finger_offset_x: float = 0.010
    finger_offset_y: float = 0.007
    probe_lift_mm: float = 3.0
    insert_steps: int = 4
    insert_velocity_mps: float = 0.004
    spiral_step_mm: float = 1.0
    spiral_max_mm: float = 3.0
    max_contacts: int = 5

    @classmethod
    def from_dict(cls, value: dict[str, Any]) -> "PickPlaceRequest":
        try:
            return cls(
                tray_x=float(value["tray_x"]),
                tray_y=float(value["tray_y"]),
                tray_yaw_deg=float(value.get("tray_yaw_deg", 0.0)),
                place_x=float(value["place_x"]),
                place_y=float(value["place_y"]),
                place_yaw_deg=float(value.get("place_yaw_deg", 0.0)),
                **{key: value[key] for key in (
                    "pre_z", "grasp_z", "place_z", "pre_insert_z", "open_rad",
                    "close_duration_s", "close_travel_min_mm",
                    "close_travel_max_mm", "finger_offset_x",
                    "finger_offset_y", "probe_lift_mm", "insert_velocity_mps",
                    "spiral_step_mm", "spiral_max_mm")
                    if key in value and not isinstance(value[key], bool)},
                insert_steps=int(value.get("insert_steps", 4)),
                max_contacts=int(value.get("max_contacts", 5)),
            )
        except KeyError as exc:
            raise JobError("missing {}".format(exc)) from exc


class MotionPort(Protocol):
    def state(self) -> dict[str, Any]: ...

    def move(self, goal: tuple[float, float, float], yaw_deg: float, *,
             velocity: float, steps: int, contact_tolerant: bool = False
             ) -> tuple[str, str]: ...

    def gripper(self, position_rad: float, duration_s: float
                ) -> tuple[str, str]: ...

    def close_travel_mm(self) -> float | None: ...


@dataclass
class JobOutcome:
    status: str = "RUNNING"
    stage: str = ""
    steps: list[dict[str, Any]] = field(default_factory=list)
    message: str = ""
    close_travel_mm: float | None = None

    def record(self, stage: str, outcome: str, code: str = "", **extra):
        entry = {"stage": stage, "outcome": outcome, "code": code}
        entry.update(extra)
        self.steps.append(entry)
        self.stage = stage
        return outcome == "COMPLETED"


def _offsets(step_mm: float, max_mm: float) -> list[tuple[float, float]]:
    out = [(0.0, 0.0)]
    ring = max(0.5, float(step_mm))
    limit = max(ring, float(max_mm))
    while ring <= limit + 1e-9:
        out.extend([(ring, 0.0), (-ring, 0.0), (0.0, ring), (0.0, -ring),
                    (ring, ring), (-ring, -ring), (ring, -ring), (-ring, ring)])
        ring += max(0.5, float(step_mm))
    return out


def run_pick_place(port: MotionPort, request: PickPlaceRequest,
                   outcome: JobOutcome | None = None) -> JobOutcome:
    """Run the sequence on ``port``. Returns the terminal outcome."""
    result = outcome or JobOutcome()
    box = (request.tray_x + request.finger_offset_x,
           request.tray_y + request.finger_offset_y)
    place = (request.place_x, request.place_y)

    def move(stage, goal, yaw, *, velocity, steps, tolerant=False):
        status, code = port.move(tuple(goal), yaw, velocity=velocity,
                                 steps=steps, contact_tolerant=tolerant)
        result.record(stage, status, code)
        return status

    if move("pre-position", (box[0], box[1], request.pre_z),
            request.tray_yaw_deg, velocity=0.055, steps=12) != "COMPLETED":
        result.status = "FAILED"
        result.message = "pre-position did not complete"
        return result
    if move("descend", (box[0], box[1], request.grasp_z),
            request.tray_yaw_deg, velocity=0.04, steps=8) != "COMPLETED":
        result.status = "FAILED"
        result.message = "descend did not complete"
        return result
    status, code = port.gripper(0.0, request.close_duration_s)
    result.record("close", status, code)
    if status != "COMPLETED":
        result.status = "FAILED"
        result.message = "gripper close did not complete"
        return result
    travel = port.close_travel_mm()
    result.close_travel_mm = travel
    accepted = (travel is not None
                and request.close_travel_min_mm <= travel
                <= request.close_travel_max_mm)
    result.record("close-gate", "COMPLETED" if accepted else "REJECTED",
                  "" if accepted else "CLOSE_TRAVEL_OUT_OF_BAND",
                  travel_mm=travel)
    if not accepted:
        port.gripper(request.open_rad, 2.0)
        move("gate-retreat", (box[0], box[1], request.pre_z),
             request.tray_yaw_deg, velocity=0.05, steps=6)
        result.status = "FAILED"
        result.message = "close travel {} mm outside {}..{} mm".format(
            travel, request.close_travel_min_mm, request.close_travel_max_mm)
        return result
    # Grasp probe: a small upward follow proves the tray is held.
    probe_z = request.grasp_z + request.probe_lift_mm / 1000.0
    if move("probe", (box[0], box[1], probe_z), request.tray_yaw_deg,
            velocity=0.02, steps=3) != "COMPLETED":
        result.status = "FAILED"
        result.message = "grasp probe did not complete"
        return result
    if move("lift", (box[0], box[1], request.pre_z), request.tray_yaw_deg,
            velocity=0.05, steps=6) != "COMPLETED":
        result.status = "FAILED"
        result.message = "lift did not complete"
        return result

    if move("place-hover", (place[0], place[1], request.pre_z),
            request.place_yaw_deg, velocity=0.06, steps=10) != "COMPLETED":
        result.status = "FAILED"
        result.message = "place hover did not complete"
        return result
    if move("pre-insert", (place[0], place[1], request.pre_insert_z),
            request.place_yaw_deg, velocity=0.03, steps=6) != "COMPLETED":
        result.status = "FAILED"
        result.message = "pre-insert did not complete"
        return result

    contacts = 0
    inserted = False
    for ox, oy in _offsets(request.spiral_step_mm, request.spiral_max_mm):
        if contacts >= request.max_contacts:
            break
        x = place[0] + ox / 1000.0
        y = place[1] + oy / 1000.0
        z = request.pre_insert_z
        delta = (request.pre_insert_z - request.place_z) / max(1, request.insert_steps)
        blocked = False
        while z > request.place_z + 1e-9:
            z = max(request.place_z, z - delta)
            status = move("insert", (x, y, z), request.place_yaw_deg,
                          velocity=request.insert_velocity_mps, steps=3,
                          tolerant=True)
            if status == "BLOCKED":
                contacts += 1
                result.record("contact", "BLOCKED", "MOTION_BLOCKED",
                              offset_mm=[ox, oy], z=z, contacts=contacts)
                move("insert-retreat", (x, y, min(request.pre_insert_z,
                                                  z + 0.001)),
                     request.place_yaw_deg, velocity=0.03, steps=3,
                     tolerant=True)
                blocked = True
                break
            if status != "COMPLETED":
                result.status = "FAILED"
                result.message = "insert step failed at z={:.4f}".format(z)
                return result
        if not blocked:
            inserted = True
            break

    if not inserted:
        result.status = "INSERT_BLOCKED"
        result.message = "{} contact(s); the tray stays held".format(contacts)
        return result

    status, code = port.gripper(request.open_rad, 2.0)
    result.record("release", status, code)
    if status != "COMPLETED":
        result.status = "FAILED"
        result.message = "gripper open did not complete"
        return result
    if move("retreat", (place[0], place[1], request.pre_z),
            request.place_yaw_deg, velocity=0.05, steps=6) != "COMPLETED":
        result.status = "FAILED"
        result.message = "retreat did not complete"
        return result
    result.status = "COMPLETED"
    result.message = "pick and place completed"
    return result
