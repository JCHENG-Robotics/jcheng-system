"""Static checks for the dual NERO CAN profile. No device or CAN access."""

import re
from pathlib import Path

CELL = Path(__file__).resolve().parents[1] / "deploy" / "nero-cell"


def _rules():
    text = (CELL / "70-nero-can.rules").read_text(encoding="utf-8")
    return [line for line in text.splitlines() if "ATTRS{serial}" in line]


def test_each_serial_maps_to_one_name_and_its_own_service():
    names, services = {}, {}
    for line in _rules():
        serial = re.search(r'ATTRS\{serial\}=="([0-9A-F]+)"', line).group(1)
        name = re.search(r'(?<!\{)\bNAME="([^"]+)"', line)
        service = re.search(r'SYSTEMD_WANTS\}\+="nero-can@([^"]+)\.service"', line)
        if name:
            names[serial] = name.group(1)
            assert line.startswith('ACTION=="add"'), "rename only on add"
        if service:
            services[serial] = service.group(1)
    assert sorted(names.values()) == ["can_arm1", "can_arm2"]
    assert names == services
    # IFNAMSIZ is 16 including the terminator.
    assert all(len(name) <= 15 for name in names.values())


def test_service_only_configures_the_interface():
    unit = (CELL / "nero-can@.service").read_text(encoding="utf-8")
    commands = [line for line in unit.splitlines() if line.startswith("Exec")]
    assert commands == [
        "ExecStart=/usr/sbin/ip link set %i up type can bitrate 1000000",
        "ExecStop=-/usr/sbin/ip link set %i down",
    ]
    assert "BindsTo=sys-subsystem-net-devices-%i.device" in unit


def test_readme_lists_every_adapter_in_the_rule():
    readme = (CELL / "README.md").read_text(encoding="utf-8")
    for line in _rules():
        serial = re.search(r'ATTRS\{serial\}=="([0-9A-F]+)"', line).group(1)
        assert serial in readme
