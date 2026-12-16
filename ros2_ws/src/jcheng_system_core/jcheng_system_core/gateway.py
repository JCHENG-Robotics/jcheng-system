"""HTTP gateway for the M3 mock system."""

from __future__ import annotations

from collections import defaultdict, deque
import argparse
import hmac
import json
import os
from pathlib import Path
import secrets
import signal
import time
from typing import Any
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Event, Thread
from urllib.parse import parse_qs, urlparse
import uuid

from .errors import BusReadFailed, ErrorCode, MotionRejected
from .bus_health import bus_health_ok
from .models import ContractVersion, MotionCommand
from .stack import MockStack
from .ws import WS_STATE_PATH, WebSocketConnection, serve_state_stream


def _status_for(code: str) -> int:
    if code in {ErrorCode.UNAUTHORIZED.value}:
        return 401
    if code in {ErrorCode.FORBIDDEN.value, ErrorCode.NOT_LEASE_HOLDER.value}:
        return 403
    if code in {ErrorCode.NOT_FOUND.value}:
        return 404
    if code in {ErrorCode.RATE_LIMITED.value}:
        return 429
    if code in {
        ErrorCode.SAFETY_STOP_LATCHED.value,
        ErrorCode.SAFETY_HEARTBEAT_MISSING.value,
        ErrorCode.SAFETY_FAULT.value,
        ErrorCode.SYSTEM_DISARMED.value,
        ErrorCode.MOTION_BUSY.value,
        ErrorCode.CONFLICT.value,
        ErrorCode.NO_LEASE.value,
        ErrorCode.LEASE_EXPIRED.value,
        ErrorCode.LEASE_PREEMPTED.value,
        ErrorCode.LEASE_CONFLICT.value,
        ErrorCode.LEASE_REVOKED.value,
        ErrorCode.IDEMPOTENCY_CONFLICT.value,
        ErrorCode.VALIDATION_REQUIRED.value,
        ErrorCode.VALIDATION_EXPIRED.value,
        ErrorCode.VALIDATION_MISMATCH.value,
        ErrorCode.VALIDATION_REUSED.value,
        ErrorCode.MOTION_OUTCOME_UNKNOWN.value,
    }:
        return 409
    if code in {
        ErrorCode.INVALID_COMMAND.value,
        ErrorCode.UNKNOWN_KIND.value,
        ErrorCode.UNKNOWN_PROFILE.value,
        ErrorCode.JOINT_LIMIT.value,
        ErrorCode.VELOCITY_LIMIT.value,
        ErrorCode.ACCELERATION_LIMIT.value,
        ErrorCode.STEP_LIMIT.value,
        ErrorCode.START_STATE.value,
        ErrorCode.DURATION_LIMIT.value,
        ErrorCode.WORKSPACE.value,
        ErrorCode.TABLE_CLEARANCE.value,
        ErrorCode.LOW_POSE_YAW.value,
        ErrorCode.CONFIG_INVALID.value,
    }:
        return 422
    if code in {
        ErrorCode.HARDWARE_UNAVAILABLE.value,
        ErrorCode.BUS_READ_FAILED.value,
        ErrorCode.PERCEPTION_UNAVAILABLE.value,
        ErrorCode.PERCEPTION_STALE.value,
    }:
        return 503
    return 400


def _holder_from(
    payload: dict[str, Any], query: dict[str, list[str]]
) -> str:
    """Read the holder assertion from a body or query string."""

    for key in ("holder", "client_id"):
        value = payload.get(key)
        if value is not None and str(value).strip():
            return str(value)
    for key in ("holder", "client_id"):
        value = query.get(key, [""])[0]
        if value.strip():
            return value
    return ""


class GatewayApp:
    def __init__(
        self,
        stack: MockStack,
        token: str,
        max_requests_per_second: int = 20,
    ) -> None:
        if not token:
            raise ValueError("gateway token is required")
        self.stack = stack
        self.token = token
        self.max_requests_per_second = max(1, int(max_requests_per_second))
        self._rates: dict[str, deque[float]] = defaultdict(deque)

    # ---- helpers ----

    def _error(self, code: str, message: str, details: Any = None) -> dict[str, Any]:
        return {
            "error": {
                "code": code,
                "message": message,
                "details": details or {},
                "request_id": f"req-{uuid.uuid4().hex[:10]}",
            }
        }

    def _auth(self, headers: dict[str, str]) -> bool:
        value = headers.get("authorization", "")
        token = value[7:] if value.lower().startswith("bearer ") else headers.get("x-armpi-token", "")
        return bool(token) and hmac.compare_digest(token, self.token)

    def _rate(self, headers: dict[str, str]) -> None:
        key = headers.get("authorization", "") or headers.get("x-armpi-token", "")
        now = time.monotonic()
        window = self._rates[key]
        while window and now - window[0] > 1.0:
            window.popleft()
        if len(window) >= self.max_requests_per_second:
            raise MotionRejected(ErrorCode.RATE_LIMITED, "gateway request rate limit exceeded")
        window.append(now)

    def _body(self, body: bytes) -> dict[str, Any]:
        if not body:
            return {}
        if len(body) > 256 * 1024:
            raise MotionRejected(ErrorCode.INVALID_COMMAND, "request body too large")
        value = json.loads(body.decode("utf-8"))
        if not isinstance(value, dict):
            raise MotionRejected(ErrorCode.INVALID_COMMAND, "request body must be an object")
        return value

    def _contract(self, value: Any) -> ContractVersion:
        if not isinstance(value, dict):
            raise MotionRejected(ErrorCode.INVALID_COMMAND, "contract is required")
        return ContractVersion.from_dict(value)

    def _bind_holder(self, command: MotionCommand) -> MotionCommand:
        """Bind an absent HTTP holder from the lease id.

        The published v0.9 ``MotionCommand`` schema has no ``holder`` property
        and forbids additional properties. The DDS runtime node derives the
        holder from ``lease_id``; the HTTP gateway does the same before
        validation, while an explicitly supplied holder is still checked
        against the lease by ``LeaseManager`` (a mismatch stays
        ``NOT_LEASE_HOLDER``).
        """
        if not command.holder and command.lease_id:
            authority = getattr(self.stack, "authority", None)
            holder_for = getattr(authority, "holder_for", None)
            if callable(holder_for):
                command.holder = holder_for(command.lease_id) or ""
        return command

    # ---- read-only WebSocket stream ----

    def ws_hello(self) -> dict[str, Any]:
        return {
            "contract": self.stack.version.to_dict(),
            "profile_hash": self.stack.profile.profile_hash,
            "system_version": "0.1.0",
            "mode": getattr(self.stack, "mode", "mock"),
            "read_only": True,
        }

    def ws_state(self) -> dict[str, Any]:
        return self.stack.hardware.state(self.stack.clock.now()).to_dict(
            self.stack.clock
        )

    def ws_safety(self) -> dict[str, Any]:
        return self.stack.safety.current_state().to_dict(self.stack.clock)

    # ---- routes ----

    def handle(
        self,
        method: str,
        raw_path: str,
        headers: dict[str, str],
        body: bytes = b"",
    ) -> tuple[int, dict[str, Any]]:
        parsed = urlparse(raw_path)
        path = parsed.path
        query = parse_qs(parsed.query)
        if path == "/v1/health":
            return 200, {
                "status": "ok",
                "contract": self.stack.version.to_dict(),
                "safety": self.stack.safety.current_state().to_dict(self.stack.clock),
                "capabilities": list(
                    getattr(self.stack, "capabilities", ("mock",))
                ),
            }
        if not self._auth(headers):
            return 401, self._error(ErrorCode.UNAUTHORIZED.value, "missing or invalid token")
        try:
            # The stop path is always reachable: a stop is not a motion
            # request and must not be rejected by the motion rate limit, lease
            # expiry or any other ordinary motion gate.
            if not (method == "POST" and path == "/v1/motion/stop"):
                self._rate(headers)
            return self._route(method, path, query, headers, body)
        except MotionRejected as exc:
            return _status_for(exc.code), self._error(exc.code, exc.message, {"violations": exc.violations})
        except BusReadFailed as exc:
            return 503, self._error(ErrorCode.BUS_READ_FAILED.value, str(exc))
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            return 422, self._error(ErrorCode.INVALID_COMMAND.value, str(exc))
        except Exception as exc:  # noqa: BLE001 - gateway boundary
            return 500, self._error(ErrorCode.INTERNAL_ERROR.value, str(exc))

    def _route(
        self,
        method: str,
        path: str,
        query: dict[str, list[str]],
        headers: dict[str, str],
        body: bytes,
    ) -> tuple[int, dict[str, Any]]:
        stack = self.stack
        now = stack.clock.now()
        if method == "GET" and path == "/v1/contract":
            return 200, {
                "contract": stack.version.to_dict(),
                "profile_hash": stack.profile.profile_hash,
                "system_version": "0.1.0",
            }
        if method == "GET" and path == "/v1/state":
            return 200, stack.hardware.state(now).to_dict(stack.clock)
        if method == "GET" and path == "/v1/safety":
            return 200, stack.safety.current_state().to_dict(stack.clock)
        if method == "POST" and path == "/v1/safety/arm":
            payload = self._body(body)
            state = stack.safety.arm(
                operator_id=str(payload["operator_id"]),
                checklist_hash=str(payload["checklist_hash"]),
                confirm_phrase=str(payload["confirm_phrase"]),
                contract=self._contract(payload["contract"]),
                profile_hash=str(payload.get("profile_hash", "")),
                now=now,
            )
            return 200, {"armed": True, "safety": state.to_dict(stack.clock)}
        if method == "POST" and path == "/v1/safety/disarm":
            payload = self._body(body)
            state = stack.safety.disarm(str(payload["operator_id"]), str(payload.get("reason", "")))
            return 200, {"disarmed": True, "safety": state.to_dict(stack.clock)}
        if method == "POST" and path == "/v1/safety/reset":
            payload = self._body(body)
            state = stack.safety.reset(
                operator_id=str(payload["operator_id"]),
                reason=str(payload.get("reason", "")),
                # Reset no longer requires the phrase by default (owner
                # 2026-12-02); a deployment can restore the check in
                # SafetyLimits.require_reset_confirm_phrase.
                confirm_phrase=str(payload.get("confirm_phrase", "")),
                contract=self._contract(payload["contract"]),
                now=now,
                bus_ok=bus_health_ok(stack.hardware),
            )
            return 200, {"accepted": True, "safety": state.to_dict(stack.clock)}
        if method == "POST" and path == "/v1/leases":
            payload = self._body(body)
            lease = stack.authority.acquire(
                holder=str(payload["holder"]),
                scope=str(payload["scope"]),
                mode=str(payload["mode"]),
                priority=int(payload["priority"]),
                ttl_ms=int(payload["ttl_ms"]),
                # Deadman is required by default for issued leases. A client
                # can only opt out through an explicitly configured manager
                # (allow_deadman_opt_out) and an explicit false value.
                deadman_required=bool(payload.get("deadman_required", True)),
                contract=self._contract(payload["contract"]),
                now=now,
                deadman_ms=(
                    int(payload["deadman_ms"])
                    if payload.get("deadman_ms") is not None
                    else None
                ),
            )
            return 200, lease.to_dict(stack.clock)
        if path.startswith("/v1/leases/"):
            parts = path.strip("/").split("/")
            if len(parts) >= 3:
                lease_id = parts[2]
                if method == "DELETE" and len(parts) == 3:
                    payload = self._body(body) if body else {}
                    holder = _holder_from(payload, query)
                    if not holder:
                        raise MotionRejected(
                            ErrorCode.FORBIDDEN,
                            "holder or client_id is required to release a lease",
                        )
                    return 200, {
                        "released": stack.authority.release(lease_id, holder=holder)
                    }
                if method == "POST" and len(parts) == 4 and parts[3] == "renew":
                    payload = self._body(body)
                    holder = _holder_from(payload, query)
                    if not holder:
                        raise MotionRejected(
                            ErrorCode.FORBIDDEN,
                            "holder or client_id is required to renew a lease",
                        )
                    lease = stack.authority.renew(
                        lease_id,
                        int(payload["ttl_ms"]),
                        self._contract(payload["contract"]),
                        now,
                        holder=holder,
                    )
                    return 200, lease.to_dict(stack.clock)
                if method == "POST" and len(parts) == 4 and parts[3] == "revoke":
                    payload = self._body(body)
                    revoked = stack.authority.revoke(
                        lease_id,
                        str(payload["operator_id"]),
                        str(payload.get("reason", "")),
                        self._contract(payload["contract"]),
                    )
                    return 200, {"revoked": revoked}
        if method == "POST" and path == "/v1/motion/validate":
            command = self._bind_holder(MotionCommand.from_dict(self._body(body)))
            report = stack.arbiter.validate(command, now)
            validation_id = f"val-{uuid.uuid4().hex[:12]}"
            return 200, {
                "approved": report.approved,
                "reason_code": report.reason_code,
                "violations": report.violations,
                "report": report.to_dict(stack.clock),
                "validation_id": validation_id,
                "expires_at": stack.clock.iso(now + 30.0),
            }
        if method == "POST" and path == "/v1/motion/execute":
            payload = self._body(body)
            header_key = headers.get("idempotency-key", "")
            body_key = str(payload.get("idempotency_key", ""))
            if not header_key and not body_key:
                raise MotionRejected(ErrorCode.INVALID_COMMAND, "Idempotency-Key is required")
            if header_key and body_key and header_key != body_key:
                raise MotionRejected(ErrorCode.INVALID_COMMAND, "Idempotency-Key does not match body")
            payload["idempotency_key"] = header_key or body_key
            command = self._bind_holder(MotionCommand.from_dict(payload))
            result = stack.arbiter.execute(command, now)
            return 200, result.to_dict(stack.clock)
        if method == "POST" and path == "/v1/motion/stop":
            payload = self._body(body)
            result = stack.arbiter.stop(
                str(payload["operator_id"]),
                str(payload.get("reason", "")),
                now,
            )
            return 200, result.to_dict(stack.clock)
        if method == "GET" and path == "/v1/capabilities":
            return 200, {
                "capabilities": [
                    {
                        "schema_version": "1",
                        "name": "jcheng_mock_operator",
                        "version": "0.1.0",
                        "contract": stack.version.to_dict(),
                        "scopes": ["full"],
                        "hardware_access": False,
                        "publishes": [],
                        "subscribes": [],
                        "services": [],
                        "max_rate_hz": 20,
                        "deadman_ms": 300,
                    }
                ],
                "supported_contracts": [stack.version.to_dict()],
            }
        if method == "GET" and path == "/v1/events":
            after = int(query.get("after", ["0"])[0])
            limit = int(query.get("limit", ["100"])[0])
            return 200, stack.evidence.page(after=after, limit=limit)
        return 404, self._error(ErrorCode.NOT_FOUND.value, f"no route for {method} {path}")

    # ---- lifecycle ----

    def shutdown(
        self,
        operator_id: str = "jcheng-gateway",
        reason: str = "gateway shutdown",
    ) -> dict[str, Any]:
        """Stop any active motion and revoke authority before the process exits.

        RSH-04: ``GatewayServer.stop()`` used to close only the socket and tick
        thread, leaving an in-flight motion running and the old lease generation
        valid. This is the bounded software path; it is not an emergency stop and
        it cannot confirm the physical robot stopped.
        """
        return self.stack.arbiter.shutdown(operator_id=operator_id, reason=reason)


class _Handler(BaseHTTPRequestHandler):
    server_version = "JCHENG-Mock-Gateway/0.1"
    protocol_version = "HTTP/1.1"

    def _handle(self) -> None:
        if self.command == "GET" and urlparse(self.path).path == WS_STATE_PATH:
            self._handle_ws()
            return
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length > 256 * 1024:
            self._send(413, {"error": {"code": "INVALID_COMMAND", "message": "body too large"}})
            return
        body = self.rfile.read(length) if length else b""
        headers = {key.lower(): value for key, value in self.headers.items()}
        status, payload = self.server.app.handle(self.command, self.path, headers, body)  # type: ignore[attr-defined]
        self._send(status, payload)

    def _handle_ws(self) -> None:
        app = self.server.app  # type: ignore[attr-defined]
        headers = {key.lower(): value for key, value in self.headers.items()}
        if not app._auth(headers):
            self._send(401, app._error("UNAUTHORIZED", "missing or invalid token"))
            return
        connection = WebSocketConnection.accept(self)
        if connection is None:
            return
        serve_state_stream(connection, app)

    def _send(self, status: int, payload: dict[str, Any]) -> None:
        encoded = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    do_GET = _handle
    do_POST = _handle
    do_DELETE = _handle

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A003
        return


class TickThread:
    """Advance time-based state while the gateway process is running.

    The mock has no vendor heartbeat, so each tick takes a fresh mock state
    reading before calling the arbiter. Without that, the safety supervisor
    would latch a missing heartbeat after 0.5 s.
    """

    def __init__(self, stack: MockStack, period_s: float = 0.05) -> None:
        self.stack = stack
        self.period_s = max(0.01, float(period_s))
        self._stop = Event()
        self._thread: Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = Thread(target=self._run, name="jcheng-gateway-tick", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _run(self) -> None:
        while not self._stop.wait(self.period_s):
            try:
                # A stack with its own tick owns the bus read (the PiPER stack
                # skips the blocking sync_state while a servo session is
                # active). Other stacks keep the original sync + arbiter tick.
                tick = getattr(self.stack, "tick", None)
                if callable(tick):
                    tick()
                else:
                    self.stack.sync_state()
                    self.stack.arbiter.tick()
            except Exception:  # noqa: BLE001 - the HTTP path reports its own errors
                continue


class GatewayServer:
    def __init__(self, app: GatewayApp, host: str = "127.0.0.1", port: int = 0) -> None:
        self.httpd = ThreadingHTTPServer((host, port), _Handler)
        self.httpd.app = app  # type: ignore[attr-defined]
        self.app = app
        self._thread: Thread | None = None
        self._stopped = False
        self.last_shutdown: dict[str, Any] = {}

    @property
    def port(self) -> int:
        return int(self.httpd.server_address[1])

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = Thread(target=self.httpd.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        # Idempotent: a second stop must not re-issue a stop request or raise.
        if self._stopped:
            return
        self._stopped = True
        # Stop accepting requests first, then stop motion, so no new command
        # can be admitted while the shutdown stop is in flight.
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        try:
            self.last_shutdown = self.app.shutdown()
        except Exception as exc:  # noqa: BLE001 - shutdown must still complete
            # A failed stop is reported as such; it is never reported as a safe
            # stop. The process still exits.
            self.last_shutdown = {
                "stop_requested": False,
                "stop_accepted": False,
                "confirmation": "FAILED",
                "physical_stop": "unverified",
                "authority_revoked": False,
                "error": f"{type(exc).__name__}: {exc}",
            }

    def __enter__(self) -> "GatewayServer":
        self.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self.stop()


def main() -> int:
    parser = argparse.ArgumentParser(description="JCHENG M3 mock gateway")
    parser.add_argument("--root", default=None)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--token", default=os.environ.get("JCHENG_GATEWAY_TOKEN", ""))
    parser.add_argument("--evidence", default=None)
    args = parser.parse_args()
    if not args.token:
        print("ERROR: --token or JCHENG_GATEWAY_TOKEN is required", flush=True)
        return 2
    from .config import find_repo_root

    root = Path(args.root) if args.root else find_repo_root()
    stack = MockStack.build(root, evidence_path=args.evidence)
    app = GatewayApp(stack, args.token)
    server = GatewayServer(app, host=args.host, port=args.port)
    tick = TickThread(stack)
    server.start()
    tick.start()
    print(f"mock gateway listening on http://{args.host}:{server.port}", flush=True)
    # SIGTERM must take the same bounded shutdown path as Ctrl-C (RSH-04).
    def _terminate(signum: int, frame: Any) -> None:
        raise KeyboardInterrupt

    try:
        signal.signal(signal.SIGTERM, _terminate)
    except (ValueError, OSError):
        pass
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        tick.stop()
        server.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
