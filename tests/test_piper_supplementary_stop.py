"""The host label for the non-certified external ``0x150`` stop."""

from jcheng_vendor.piper_readonly import (
    ARM_STATUS_EMERGENCY_STOP,
    ARM_STATUS_NORMAL,
    CTRL_MODE_STANDBY,
    PiperStatus,
)
from jcheng_vendor.piper_supplementary_stop import (
    CERTIFICATION_STATUS,
    is_active,
    message,
)


def _status(arm_status: int, *, err_code: int = 0x0000) -> PiperStatus:
    return PiperStatus(
        ctrl_mode=CTRL_MODE_STANDBY,
        arm_status=arm_status,
        mode_feed=0x00,
        teach_status=0x00,
        motion_status=0x00,
        trajectory_num=0x00,
        err_code=err_code,
    )


def test_only_arm_status_1_is_the_supplementary_stop() -> None:
    assert is_active(_status(ARM_STATUS_EMERGENCY_STOP)) is True
    assert is_active(_status(ARM_STATUS_NORMAL)) is False
    assert is_active(_status(0x02)) is False


def test_message_is_explicitly_non_certified_and_forbids_auto_recovery() -> None:
    text = message(_status(ARM_STATUS_EMERGENCY_STOP, err_code=0x0010))
    assert CERTIFICATION_STATUS == "non-certified"
    assert "non-certified" in text
    assert "not a safety function" in text
    assert "may sag" in text
    assert "0x150=2" in text
    assert "0x471" in text
    assert "manual recovery" in text
    assert "err_code=0x0010" in text
