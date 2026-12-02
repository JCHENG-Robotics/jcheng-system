"""D19 execution-id and uncertain-lease recovery tests."""

from __future__ import annotations

import unittest

from jcheng_system_core.execution_identity import (
    ExecutionId,
    ExecutionIdError,
    RecoveryEvidence,
    assess_uncertain_lease_recovery,
)


class ExecutionIdTests(unittest.TestCase):
    def test_uint64_boundaries(self) -> None:
        for raw in (0, 1, 2**63, 2**63 + 1, 2**64 - 1, "9223372036854775808"):
            parsed = ExecutionId.parse(raw)
            self.assertEqual(parsed.to_text(), str(int(raw)))

    def test_overflow_and_negative_are_rejected(self) -> None:
        for raw in (-1, 2**64, "18446744073709551616", "-1", "+1", "1.5", ""):
            with self.assertRaises(ExecutionIdError):
                ExecutionId.parse(raw)

    def test_bool_is_not_an_id(self) -> None:
        with self.assertRaises(ExecutionIdError):
            ExecutionId.parse(True)

    def test_text_preserves_ids_beyond_sqlite_integer(self) -> None:
        value = ExecutionId.parse(2**63)
        self.assertEqual(value.to_text(), "9223372036854775808")
        self.assertIsInstance(value.to_text(), str)
        # The ordering stays numeric, not lexicographic.
        self.assertLess(ExecutionId.parse(2**63), ExecutionId.parse(2**63 + 1))


class RecoveryTests(unittest.TestCase):
    def evidence(self, **overrides) -> RecoveryEvidence:
        base = dict(
            record_id="40fbd1a946ad4ac98770be93c1255901",
            execution_id=ExecutionId.parse(2**63),
            lease_state="uncertain",
            terminal=True,
            measured_completion=True,
            quiet=True,
            joint_delta_rad=0.01,
            other_open_executions=0,
            evidence_sha256="sha256:" + "0" * 64,
        )
        base.update(overrides)
        return RecoveryEvidence(**base)

    def test_complete_evidence_passes(self) -> None:
        result = assess_uncertain_lease_recovery(self.evidence())
        self.assertTrue(result.ok)
        self.assertEqual(result.reasons, ())

    def test_each_gate_fails_closed(self) -> None:
        cases = [
            ("record_id", {"record_id": ""}, "RECORD_ID_MISSING"),
            ("lease", {"lease_state": "active"}, "LEASE_NOT_UNCERTAIN"),
            ("terminal", {"terminal": False}, "NOT_TERMINAL"),
            ("measured", {"measured_completion": False}, "NOT_MEASURED_COMPLETION"),
            ("quiet", {"quiet": False}, "NOT_QUIET"),
            ("delta", {"joint_delta_rad": 0.02 + 1e-6}, "JOINT_DELTA"),
            ("other", {"other_open_executions": 1}, "OTHER_OPEN_EXECUTIONS"),
            ("evidence", {"evidence_sha256": ""}, "EVIDENCE_MISSING"),
        ]
        for _, overrides, reason in cases:
            with self.subTest(reason=reason):
                result = assess_uncertain_lease_recovery(self.evidence(**overrides))
                self.assertFalse(result.ok)
                self.assertIn(reason, result.reasons)

    def test_non_finite_delta_fails(self) -> None:
        result = assess_uncertain_lease_recovery(
            self.evidence(joint_delta_rad=float("nan"))
        )
        self.assertIn("JOINT_DELTA", result.reasons)

    def test_threshold_is_inclusive(self) -> None:
        result = assess_uncertain_lease_recovery(self.evidence(joint_delta_rad=0.02))
        self.assertTrue(result.ok)


if __name__ == "__main__":
    unittest.main()
