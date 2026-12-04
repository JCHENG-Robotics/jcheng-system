"""Servo client robustness: pacing, step clamp and state reuse."""

import io
import math
import sys
import time
import urllib.error
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
CLIENT_DIR = ROOT / 'deploy' / 'piper-cell'
if str(CLIENT_DIR) not in sys.path:
    sys.path.insert(0, str(CLIENT_DIR))
import servo_cartesian_session as session  # noqa: E402


class _Response:
    def __init__(self, payload: bytes) -> None:
        self.payload = payload

    def read(self) -> bytes:
        return self.payload

    def __enter__(self) -> '_Response':
        return self

    def __exit__(self, *args: object) -> None:
        return None


def test_rate_limiter_spaces_requests():
    limiter = session._RateLimiter(200.0)  # 5 ms interval
    start = time.monotonic()
    for _ in range(4):
        limiter.wait()
    elapsed = time.monotonic() - start
    assert elapsed >= 0.012  # three intervals after the first request


def test_rate_limiter_zero_disables_pacing():
    limiter = session._RateLimiter(0.0)
    start = time.monotonic()
    for _ in range(10):
        limiter.wait()
    assert time.monotonic() - start < 0.05


def test_request_retries_a_429(monkeypatch):
    calls = {'count': 0}

    def fake_urlopen(request, timeout=None):
        calls['count'] += 1
        if calls['count'] == 1:
            raise urllib.error.HTTPError(
                request.full_url, 429, 'rate limited', {},
                io.BytesIO(b'{"error": {"code": "RATE_LIMITED"}}'))
        return _Response(b'{"ok": true}')

    monkeypatch.setattr(session.urllib.request, 'urlopen', fake_urlopen)
    monkeypatch.setattr(session, '_RATE_LIMITER', session._RateLimiter(0.0))
    result = session._request('http://127.0.0.1:8768', 'token', 'GET',
                              '/v1/state', retries=2)
    assert result == {'ok': True}
    assert calls['count'] == 2


def test_request_does_not_retry_a_403(monkeypatch):
    calls = {'count': 0}

    def fake_urlopen(request, timeout=None):
        calls['count'] += 1
        raise urllib.error.HTTPError(
            request.full_url, 403, 'forbidden', {},
            io.BytesIO(b'{"error": {"code": "FORBIDDEN"}}'))

    monkeypatch.setattr(session.urllib.request, 'urlopen', fake_urlopen)
    monkeypatch.setattr(session, '_RATE_LIMITER', session._RateLimiter(0.0))
    with pytest.raises(session.GatewayError) as raised:
        session._request('http://127.0.0.1:8768', 'token', 'GET',
                         '/v1/state', retries=2)
    assert raised.value.status == 403
    assert calls['count'] == 1


def test_clamp_delta_limits_movement_against_the_last_command():
    last = np.zeros(6)
    target = np.full(6, math.radians(4.0))
    clamped = session._clamp_delta(target, last, math.radians(2.5))
    assert np.allclose(clamped, math.radians(2.5))


def test_clamp_delta_keeps_steps_below_the_limit():
    last = np.zeros(6)
    target = np.full(6, math.radians(1.0))
    clamped = session._clamp_delta(target, last, math.radians(2.5))
    assert np.allclose(clamped, target)


def test_clamp_delta_first_tick_is_free():
    target = np.full(6, math.radians(4.0))
    assert np.array_equal(
        session._clamp_delta(target, None, math.radians(2.5)), target)


def test_current_from_result_uses_the_bus_verified_state():
    result = {'bus_verified': True,
              'measured_positions': [0.25] * 6}
    current = session._current_from_result(result, np.zeros(6))
    assert np.allclose(current, 0.25)


def test_current_from_result_ignores_unverified_or_short_state():
    previous = np.zeros(6)
    unverified = {'bus_verified': False,
                  'measured_positions': [0.25] * 6}
    assert np.array_equal(
        session._current_from_result(unverified, previous), previous)
    short = {'bus_verified': True, 'measured_positions': [0.25] * 5}
    assert np.array_equal(
        session._current_from_result(short, previous), previous)
