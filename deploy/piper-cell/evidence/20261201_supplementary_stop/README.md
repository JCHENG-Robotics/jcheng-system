# 2026-12-01 — PiPER supplementary external stop (non-certified)

> Status: **offline implementation + tests only; current field wiring and
> stop-means inventory recorded as owner-stated and unverified.** No hardware
> run, no external-controller test and no certification. This record does not
> claim an E-stop, a safety function, PL or SIL. The existing 2026-11-29
> stop-path evidence still governs the hardware risk: `0x150=0x01` is a
> damping stop, not a hold, and the arm sagged about 34° on j4/j5.

## 1. What this change adds

| File | Change |
|---|---|
| `ros2_ws/src/jcheng_vendor/jcheng_vendor/piper_supplementary_stop.py` | New host-side label: `supplementary stop (non-certified, not a safety function)`; no CAN send path |
| `piper_readonly.py` | `ARM_STATUS_EMERGENCY_STOP = 0x01`, used by the status-name map |
| `piper_stack.py` | `sync_state()` latches `SAFETY_FAULT` with the supplementary label when `arm_status=0x01`; generic faults keep the plain message |
| `piper_executor.py` | `_read()` raises `SAFETY_FAULT` with the same label; the no-state `_unknown` path still holds at the measured pose and uses the `0x150=0x01` quick stop only as the fallback |
| `piper_control.py` | `quick_stop()` documents why `0x150=0x02` is deliberately not exposed |

The external controller owns the physical button and the repeated
`0x150=0x01` frames. The host never sends the stop and never sends
`0x150=0x02` or `0x471` automatically.

## 2. Host behaviour (offline-verified)

- `0x2A1 arm_status=0x01` is recognised as `ARM_STATUS_EMERGENCY_STOP`.
- `PiperStack.sync_state()` latches `SAFETY_FAULT` with the fixed message:
  `supplementary stop (non-certified, not a safety function): ... the arm may
  sag; no automatic 0x150=2 or 0x471; ... manual recovery`.
- A generic fault (`arm_status != 0x00/0x01`, or `err_code != 0`) still uses
  the plain `PiPER arm_status=... err_code=...` message.
- The executor aborts and latches `MOTION_OUTCOME_UNKNOWN`; when the measured
  pose is unavailable it may send the `0x150=0x01` quick stop, never `0x02`.
- There is no public `exit_quick_stop`/`reset` helper on `PiperControlBus`.
- Operator reset does not clear a still-active e-stop: the next poll sees
  `arm_status=0x01` and latches again.

## 3. Tests

```bash
python3 -m pytest -q \
  tests/test_piper_supplementary_stop.py \
  tests/test_piper_gateway_stack.py \
  tests/test_piper_executor.py \
  tests/test_piper_control.py
```

Result: **42 passed** on 2026-12-01. Coverage added:

- only `arm_status=0x01` takes the supplementary label;
- the message contains `non-certified`, `not a safety function`, `may sag`,
  `0x150=2`, `0x471` and `manual recovery`;
- `PiperStack.sync_state` latches the label, while a generic fault does not;
- the executor aborts without an automatic `0x02`/`0x471` and without a second
  enable;
- `PiperControlBus` exposes no automatic e-stop exit.

## 4. Not performed / not claimed

- No hardware test of the external controller, button or CAN wiring.
- No measurement of the sag, response time or recovery on this configuration.
- No ISO 13850 / IEC 60204-1 / GB 5226.1 compliance claim; the stop behaviour
  is not a category 0 or category 1 stop and no certification evidence is
  attached.
- No change to the vendor firmware, CAN allowlist or the safety relay/power
  path.

## 5. Hardware test checklist (pending authorization)

1. `candump` the follower bus and confirm standard `0x150` with
   `01 00 00 00 00 00 00 00` at 1 Mbps.
2. With the arm low, supported and unloaded, press the latching E-stop:
   confirm `arm_status=0x01`, record each joint's sag and the host latch.
3. Confirm the host does not send `0x02` or `0x471` after the stop.
4. Open the N.C. button circuit (wire break) and confirm the controller still
   sends `0x01`.
5. Recovery: release the button, clear the pending target, send `0x02`,
   verify `arm_status=0x00`, send `0x471`, re-arm and hold at the measured
   pose.
6. Only after 1–5 pass, repeat at low payload; do not test at height.

### 5.1 Read-only monitor

Start this before pressing the button. It polls `/v1/state` and `/v1/safety`
and never sends motion, stop, `0x02` or `0x471`:

```bash
export JCHENG_PIPER_GATEWAY_TOKEN=...
python3 supplementary_stop_monitor.py \
  --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT \
  --duration 15 \
  --candump-log /tmp/candump-follower.log \
  --output supplementary_stop_monitor.json
```

It records the joint sag, the first time the non-certified label appears and
the final latch. Inspect the candump window: no `0x150` with data byte `0x02`
should appear, and no `0x471` should follow the stop. The script is an
observer only; it does not press the button or send CAN.

## 6. Current field wiring (owner-stated, 2026-12-01)

The physical E-stop currently installed is a **self-made red mushroom button
wired in series with the 24V supply**; pressing it removes power and twisting
it restores power. There is no nameplate, model, contact rating or
power-supply label; no safety relay or contactor is installed. The wiring has
not been inspected or tested by this repository.

This is a **direct power-cut action consistent with a Category 0 stop**, not
the CAN `0x150` path and not a certified Category 0 safety function. It is
recorded here only so the existence of a physical E-stop is not lost:

- the arm and gripper lose power; the unbraked arm can drop;
- the host sees `BUS_READ_FAILED` / `STATE_STALE`, not the supplementary stop
  label;
- do not test at height or with a payload until the button contact rating and
  the 24V supply are known;
- no PL/SIL or ISO 13850 claim is made.

### 6.1 Stop-means inventory (owner-stated, 2026-12-01)

The AgileX stack has several ways to stop motion. None is an ISO 13850 E-stop
or a PL/SIL claim:

| Stop means | Behaviour | Classification |
|---|---|---|
| Host `急停/暂停` button / vendor e-stop state (`0x150=0x01` → `arm_status=0x01`) | Vendor software e-stop state; damping stop; no brakes, so the arm can sag | Vendor software stop; the host labels it `supplementary stop (non-certified)` |
| Teach button / standby-CAN-teach mode switch | Changes the control mode and stops the current command stream | Operational/mode stop; not independent and not fail-safe |
| Motor enable/disable (`0x471`) | Removes torque; the unbraked arm can drop | Torque disable; not a controlled stop |
| Self-made red mushroom in series with 24V | Cuts power; twist restores; arm and gripper lose power; the arm can drop | Physical power-cut action consistent with Category 0; unverified and non-certified |

Host handling: `arm_status=0x01` latches `SAFETY_FAULT` with the non-certified
supplementary label; a mode change to standby/CAN is allowed, an unexpected
`ctrl_mode` latches `SAFETY_FAULT`. The host does not treat a teach/mode
switch or a motor disable as an emergency stop.

These entries may be used as a stop-means inventory. An E-stop claim requires
an external safety-rated circuit (or a different arm with STO/brakes) and a
scoped risk assessment/validation; this repository does not make that claim.

## 7. Related

- [2026-11-29 stop-path failure](../20261129_stop_path_failure/README.md)
- [2026-12-01 lease-loss hold](../../../e2e/reports/20261201_piper_lease_loss_hold/README.md)
- [PiPER executor stop path](../../../docs/PIPER-EXECUTOR.md#62-supplementary-external-stop-2026-12-01-non-certified)
