from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from jcheng_system_core.state_relay import (
    STATE_TOPIC,
    StateRelayConfig,
    load_state_relay_config,
)


def _write(tmp_path: Path, **overrides) -> Path:
    payload = {
        "source_domain_id": 0,
        "sink_domain_id": 42,
        "topic": STATE_TOPIC,
        "qos_depth": 10,
    }
    payload.update(overrides)
    path = tmp_path / "state_relay.yaml"
    path.write_text(yaml.safe_dump(payload), encoding="utf-8")
    return path


def test_shipped_config_relays_state_to_the_capability_plane(root: Path) -> None:
    config = load_state_relay_config(root / "configs" / "state_relay.yaml")
    assert config == StateRelayConfig(
        source_domain_id=0,
        sink_domain_id=42,
        topic="/jcheng/telemetry/state",
        qos_depth=10,
    )


def test_accepts_the_privileged_telemetry_source(tmp_path: Path) -> None:
    config = load_state_relay_config(_write(tmp_path, source_domain_id=41))
    assert config.source_domain_id == 41
    assert config.sink_domain_id == 42


def test_rejects_a_non_capability_sink(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="sink_domain_id"):
        load_state_relay_config(_write(tmp_path, sink_domain_id=41))
    with pytest.raises(ValueError, match="sink_domain_id"):
        load_state_relay_config(_write(tmp_path, sink_domain_id=43))


def test_rejects_a_source_outside_the_telemetry_planes(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="source_domain_id"):
        load_state_relay_config(_write(tmp_path, source_domain_id=43))
    with pytest.raises(ValueError, match="source_domain_id"):
        load_state_relay_config(_write(tmp_path, source_domain_id=91))
    with pytest.raises(ValueError, match="source_domain_id"):
        load_state_relay_config(_write(tmp_path, source_domain_id=True))


def test_rejects_bad_topic_and_depth(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="topic"):
        load_state_relay_config(_write(tmp_path, topic="jcheng/telemetry/state"))
    with pytest.raises(ValueError, match="qos_depth"):
        load_state_relay_config(_write(tmp_path, qos_depth=0))
    with pytest.raises(ValueError, match="qos_depth"):
        load_state_relay_config(_write(tmp_path, qos_depth=True))


def test_rejects_a_non_mapping(tmp_path: Path) -> None:
    path = tmp_path / "bad.yaml"
    path.write_text("- not\n- a\n- mapping\n", encoding="utf-8")
    with pytest.raises(ValueError, match="mapping"):
        load_state_relay_config(path)
