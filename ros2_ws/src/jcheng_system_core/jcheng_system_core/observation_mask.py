"""Observation masks: keep "observed" and "authorized to act" separate.

This is the ROS-free R5 mock of the C3 proposal. The public contract is not
changed yet; the module gives the system a testable decision surface with four
answers:

* ``available_chains`` — chains with a valid observation in this snapshot;
* ``required_chains`` — chains the task needs to be complete;
* ``authorized_action_chains`` — chains the current lease allows and that are
  also observed (a strict subset of ``available_chains``);
* ``complete`` — ``required_chains`` is a subset of ``available_chains``.

``complete`` is deliberately **not** ``authorized``: an observation can be
complete while the lease forbids acting on some of it. ``blocked_action_chains``
records lease-authorized chains that have no observation, so a caller can tell
"not allowed" from "not seen".
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

from .config import DEFAULT_CHAIN, RobotProfile

LEASE_SCOPES = {"arm", "gripper", "base", "full"}


def profile_chains(profile: RobotProfile) -> tuple[str, ...]:
    """Return the profile's chain ids in declaration order.

    A v1 profile has no ``chains`` block; its joints still carry a chain name
    (the default is ``arm``), so the unique joint chains are used instead.
    """

    if profile.chains:
        return tuple(profile.chains.keys())
    chains: list[str] = []
    for joint in profile.joints.values():
        if joint.chain not in chains:
            chains.append(joint.chain)
    return tuple(chains) or (DEFAULT_CHAIN,)


@dataclass(frozen=True)
class ObservationMask:
    """One snapshot's observation/authority split."""

    available_chains: tuple[str, ...]
    required_chains: tuple[str, ...]
    authorized_action_chains: tuple[str, ...]
    complete: bool
    missing_chains: tuple[str, ...] = ()
    unauthorized_chains: tuple[str, ...] = ()
    blocked_action_chains: tuple[str, ...] = ()

    def to_dict(self) -> dict:
        """Return a JSON-friendly view for status surfaces."""
        return {
            'available_chains': list(self.available_chains),
            'required_chains': list(self.required_chains),
            'authorized_action_chains': list(self.authorized_action_chains),
            'complete': bool(self.complete),
            'missing_chains': list(self.missing_chains),
            'unauthorized_chains': list(self.unauthorized_chains),
            'blocked_action_chains': list(self.blocked_action_chains),
        }


def _normalise(
    values: Iterable[str] | None,
    known: tuple[str, ...],
    label: str,
) -> tuple[str, ...]:
    if values is None:
        return known
    if isinstance(values, str):
        values = (values,)
    result: list[str] = []
    for value in values:
        chain = str(value)
        if not chain:
            raise ValueError(f'{label} chain must be non-empty')
        if chain not in known:
            raise ValueError(f'{label} chain {chain!r} is not in the profile')
        if chain in result:
            raise ValueError(f'{label} chain {chain!r} is duplicated')
        result.append(chain)
    return tuple(result)


def _lease_action_chains(
    scope: str | None,
    chain_id: str,
    known: tuple[str, ...],
) -> tuple[str, ...]:
    if scope is None or not str(scope).strip():
        return ()
    scope = str(scope)
    if scope not in LEASE_SCOPES:
        raise ValueError(f'unknown lease scope {scope!r}')
    if scope == 'full':
        return known
    if scope != 'arm':
        # gripper/base are separate lanes, not arm chains.
        return ()
    chain_id = str(chain_id or '')
    if not chain_id:
        return known
    if chain_id not in known:
        raise ValueError(f'lease chain {chain_id!r} is not in the profile')
    return (chain_id,)


def build_observation_mask(
    profile: RobotProfile,
    *,
    available_chains: Sequence[str] | None = None,
    required_chains: Sequence[str] | None = None,
    lease_scope: str | None = None,
    lease_chain_id: str = '',
) -> ObservationMask:
    """Build one observation mask from a profile, a snapshot and a lease.

    ``available_chains`` defaults to all profile chains (the mock assumption);
    a real adapter must pass the chains with a fresh measured state. Unknown or
    duplicated chain ids are rejected, not ignored.
    """

    known = profile_chains(profile)
    available = _normalise(available_chains, known, 'available')
    required = _normalise(required_chains, known, 'required')
    lease_chains = _lease_action_chains(lease_scope, lease_chain_id, known)

    authorized = tuple(chain for chain in lease_chains if chain in available)
    blocked = tuple(chain for chain in lease_chains if chain not in available)
    available_set = set(available)
    authorized_set = set(authorized)
    return ObservationMask(
        available_chains=available,
        required_chains=required,
        authorized_action_chains=authorized,
        complete=set(required) <= available_set,
        missing_chains=tuple(chain for chain in required if chain not in available_set),
        unauthorized_chains=tuple(
            chain for chain in available if chain not in authorized_set
        ),
        blocked_action_chains=blocked,
    )
