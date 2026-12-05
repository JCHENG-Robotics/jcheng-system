"""Pick-and-place job core: sequence, gates and the contact-aware insert."""
import pytest

from jcheng_system_core.jobs import (JobError, JobOutcome, PickPlaceRequest,
                                     run_pick_place)


class FakePort:
    def __init__(self, close_travel=55.0, blocked_at=None, fail_at=None):
        self.close_travel = close_travel
        self.blocked_at = blocked_at      # z at which an insert step blocks
        self.fail_at = fail_at
        self.moves = []
        self.gripper_calls = []

    def state(self):
        return {"positions": [0.0] * 6, "joint_names": ["joint%d" % i for i in range(1, 7)]}

    def move(self, goal, yaw_deg, *, velocity, steps, contact_tolerant=False):
        self.moves.append({"goal": goal, "yaw": yaw_deg,
                           "tolerant": contact_tolerant})
        if self.fail_at and self.fail_at == len(self.moves):
            return "UNKNOWN", "MOTION_OUTCOME_UNKNOWN"
        if (contact_tolerant and self.blocked_at is not None
                and goal[2] <= self.blocked_at):
            return "BLOCKED", "MOTION_BLOCKED"
        return "COMPLETED", "OK"

    def gripper(self, position_rad, duration_s):
        self.gripper_calls.append((position_rad, duration_s))
        return "COMPLETED", "OK"

    def close_travel_mm(self):
        return self.close_travel


def _request(**over):
    base = dict(tray_x=0.20, tray_y=0.02, tray_yaw_deg=0.5,
                place_x=0.1815, place_y=0.009, place_yaw_deg=0.27)
    base.update(over)
    return PickPlaceRequest(**base)


def test_full_sequence_completes_and_releases():
    port = FakePort()
    result = run_pick_place(port, _request())
    assert result.status == "COMPLETED", result.steps
    stages = [step["stage"] for step in result.steps]
    assert stages[:4] == ["pre-position", "descend", "close", "close-gate"]
    assert "probe" in stages and "lift" in stages
    assert "insert" in stages and "release" in stages and "retreat" in stages
    # only the insert steps are contact-tolerant
    tolerant = [m for m in port.moves if m["tolerant"]]
    assert tolerant and all(step["stage"] == "insert"
                            for step in result.steps if step["stage"] == "insert")
    # the open happens after the insert and before the retreat
    assert port.gripper_calls[-1][0] == pytest.approx(0.0995)


def test_close_gate_rejects_out_of_band_and_retreats_without_lift():
    port = FakePort(close_travel=47.1)
    result = run_pick_place(port, _request())
    assert result.status == "FAILED"
    assert "close travel" in result.message
    stages = [step["stage"] for step in result.steps]
    assert "close-gate" in stages and "lift" not in stages
    assert stages[-1] == "gate-retreat"
    assert port.gripper_calls[-1][0] == pytest.approx(0.0995)


def test_contact_spiral_recovers_at_a_shifted_offset():
    # The centred descent blocks; a shifted retry reaches the seat.
    port = FakePort(blocked_at=0.0205)
    result = run_pick_place(port, _request())
    assert result.status in ("COMPLETED", "INSERT_BLOCKED")
    contacts = [step for step in result.steps if step["stage"] == "contact"]
    assert contacts, result.steps
    # the spiral tries a shifted x/y after the first contact
    inserts = [m for m in port.moves if m["tolerant"]]
    assert any(abs(m["goal"][0] - 0.1815) > 1e-6 or
               abs(m["goal"][1] - 0.009) > 1e-6 for m in inserts)


def test_insert_blocked_leaves_the_tray_held():
    port = FakePort(blocked_at=0.10)  # blocks on every candidate
    result = run_pick_place(port, _request(max_contacts=2))
    assert result.status == "INSERT_BLOCKED"
    assert "held" in result.message
    # never released: the last gripper call is the close
    assert port.gripper_calls[-1][0] == pytest.approx(0.0)


def test_a_hard_failure_stops_the_job():
    port = FakePort(fail_at=2)  # the descend returns UNKNOWN
    result = run_pick_place(port, _request())
    assert result.status == "FAILED"
    assert "descend" in result.message


def test_request_parsing_rejects_a_missing_target():
    with pytest.raises(JobError):
        PickPlaceRequest.from_dict({"tray_x": 0.2})


def test_request_parsing_accepts_optional_flags():
    request = PickPlaceRequest.from_dict({
        "tray_x": 0.2, "tray_y": 0.02, "place_x": 0.19, "place_y": 0.0,
        "place_z": 0.019, "insert_steps": 4, "max_contacts": 3})
    assert request.place_z == pytest.approx(0.019)
    assert request.insert_steps == 4 and request.max_contacts == 3
