"""F821 regression for the runtime sim bridge's publish annotation."""

from __future__ import annotations

from typing import get_type_hints

from jcheng_runtime.sim_bridge import RosSimHardwareBridge
from jcheng_system_core.models import MotionCommand


def test_publish_annotation_resolves_to_motion_command() -> None:
    hints = get_type_hints(RosSimHardwareBridge.publish)
    assert hints["command"] is MotionCommand
