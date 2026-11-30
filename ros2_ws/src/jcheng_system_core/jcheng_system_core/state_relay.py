"""Telemetry state relay configuration (ROS-free).

The relay copies ``RobotState`` from the telemetry domain (vendor 0 in
readonly mode, privileged 41 in M5) to the capability domain 42 for capability
consumers. It never relabels ``truth``/``verification`` and never writes back.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

CAPABILITY_DOMAIN_ID = 42
TELEMETRY_SOURCE_DOMAINS = (0, 41)
STATE_TOPIC = "/jcheng/telemetry/state"


@dataclass(frozen=True)
class StateRelayConfig:
    source_domain_id: int
    sink_domain_id: int = CAPABILITY_DOMAIN_ID
    topic: str = STATE_TOPIC
    qos_depth: int = 10


def _domain(value: object, field: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{field} must be an integer")
    return int(value)


def load_state_relay_config(path: str | Path) -> StateRelayConfig:
    """Load and validate a state-relay config; raise ``ValueError``."""
    payload = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("state relay config must be a mapping")
    source = _domain(payload.get("source_domain_id", 0), "source_domain_id")
    if source not in TELEMETRY_SOURCE_DOMAINS:
        raise ValueError(
            "source_domain_id must be 0 (vendor/readonly) or 41 (privileged)"
        )
    sink = _domain(
        payload.get("sink_domain_id", CAPABILITY_DOMAIN_ID), "sink_domain_id"
    )
    if sink != CAPABILITY_DOMAIN_ID:
        raise ValueError(
            f"sink_domain_id must be {CAPABILITY_DOMAIN_ID} (the capability plane)"
        )

    topic = payload.get("topic", STATE_TOPIC)
    if not isinstance(topic, str) or not topic.startswith("/"):
        raise ValueError("topic must be an absolute topic name")

    depth = payload.get("qos_depth", 10)
    if isinstance(depth, bool) or not isinstance(depth, int) or not 1 <= depth <= 100:
        raise ValueError("qos_depth must be an integer 1..100")
    return StateRelayConfig(
        source_domain_id=source,
        sink_domain_id=sink,
        topic=topic,
        qos_depth=int(depth),
    )


__all__ = [
    "CAPABILITY_DOMAIN_ID",
    "STATE_TOPIC",
    "TELEMETRY_SOURCE_DOMAINS",
    "StateRelayConfig",
    "load_state_relay_config",
]
