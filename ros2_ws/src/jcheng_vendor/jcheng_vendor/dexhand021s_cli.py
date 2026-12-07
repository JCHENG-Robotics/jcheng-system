"""Standalone JSON reader for the DexHand021 S (no ROS required).

Prints one JSON object per line at ``--rate`` Hz until interrupted. It speaks
the same SocketCAN CAN FD channel as the ROS node and makes the same two
config-only transmissions (clear error, auto feedback on).

    jcheng_dexhand021s_json --interface kcan3
    jcheng_dexhand021s_json --interface kcan3 --rate 25 --count 100 > state.jsonl
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time

from .dexhand021s import DexHand021SBus, DexHand021SState, DexHandChannel


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Read a DexHand021 S over CAN FD and print JSON lines")
    parser.add_argument("--interface", required=True, help="SocketCAN interface, e.g. kcan3")
    parser.add_argument("--sys-id", type=lambda value: int(value, 0), default=0x01)
    parser.add_argument("--rate", type=float, default=25.0, help="publication rate in Hz")
    parser.add_argument("--max-age", type=float, default=0.5, help="freshness bound in seconds")
    parser.add_argument("--rearm-after", type=float, default=1.0, help="re-send config when the stream is this old (0 disables)")
    parser.add_argument("--count", type=int, default=0, help="stop after N lines (0 = run until interrupted)")
    parser.add_argument("--no-brs", action="store_true", help="clear the CAN FD bit-rate-switch flag")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.rate <= 0:
        print("--rate must be positive", file=sys.stderr)
        return 2
    if args.max_age <= 0:
        print("--max-age must be positive", file=sys.stderr)
        return 2

    channel = DexHandChannel(interface=args.interface, sys_id=args.sys_id)
    state = DexHand021SState(sys_id=channel.sys_id)
    stop = False

    def _stop(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    printed = 0
    period = 1.0 / args.rate
    with DexHand021SBus(channel, brs=not args.no_brs) as bus:
        bus.arm_feedback()
        last_rearm = time.monotonic()
        next_at = time.monotonic()
        while not stop:
            for can_id, data in bus.receive(period * 0.5):
                try:
                    state.apply(can_id, data)
                except ValueError:
                    continue
            now = time.monotonic()
            if args.rearm_after > 0 and now - last_rearm >= args.rearm_after:
                if state.stale_fields(now=now, max_age_s=args.max_age):
                    bus.arm_feedback()
                last_rearm = now
            if now >= next_at:
                print(
                    json.dumps(
                        state.as_dict(now=now, max_age_s=args.max_age),
                        separators=(",", ":"),
                        sort_keys=True,
                    ),
                    flush=True,
                )
                printed += 1
                if args.count and printed >= args.count:
                    break
                next_at += period
    return 0


if __name__ == "__main__":  # pragma: no cover - console entry point
    raise SystemExit(main())
