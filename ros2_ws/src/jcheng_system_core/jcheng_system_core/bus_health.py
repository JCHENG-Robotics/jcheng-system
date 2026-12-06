"""Fail-closed bus-health probe used by safety reset.

RSH-01: a safety reset must be backed by a *positive* statement that the bus is
healthy. A missing attribute, an unknown value or an unproven capability is not
evidence of health and must not clear a latch.

The probe accepts, in order:

1. ``bus_health() -> "healthy" | "unhealthy" | "unknown"`` (preferred);
2. ``bus_healthy() -> bool`` (``True`` only for a confirmed-healthy bus);
3. legacy ``bus_failed -> bool`` (``False`` means not-failed, which is weaker
   than healthy; kept only for older mock adapters).

Anything else returns ``False`` so the caller fails closed.
"""

from __future__ import annotations

from typing import Any

HEALTHY = "healthy"
UNHEALTHY = "unhealthy"
UNKNOWN = "unknown"


def bus_health(bridge: Any) -> str:
    """Return a tri-state bus health string for ``bridge``."""

    if bridge is None:
        return UNKNOWN
    probe = getattr(bridge, "bus_health", None)
    if callable(probe):
        try:
            value = probe()
        except Exception:
            return UNKNOWN
        return value if value in (HEALTHY, UNHEALTHY, UNKNOWN) else UNKNOWN
    healthy = getattr(bridge, "bus_healthy", None)
    if callable(healthy):
        try:
            return HEALTHY if healthy() is True else UNHEALTHY
        except Exception:
            return UNKNOWN
    failed = getattr(bridge, "bus_failed", None)
    if failed is None:
        return UNKNOWN
    return UNHEALTHY if failed else HEALTHY


def bus_health_ok(bridge: Any) -> bool:
    """True only when the bus is positively and currently healthy."""

    return bus_health(bridge) == HEALTHY
