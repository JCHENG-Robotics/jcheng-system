# Transport MVE supervised session checklist

> Status: **prepared 2026-11-30; no hardware session has run.** This is the
> operator checklist for the first real hover with the transport client. It
> does not authorize motion: each session still needs the operator's explicit,
> per-session approval and a cleared cell.

## 0. Preconditions

- [ ] PR #60 (transport client) merged and the dev host is on `main`.
- [ ] Gateway unit installed; interfaces built/sourced as in
      `deploy/piper-cell/README.md` §7.
- [ ] **Deployed gateway has the stop fix** (`system` main `a5140df` or later):

      ```bash
      grep -c 'def piper_hold_pose' \
        ~/jcheng-system/ros2_ws/src/jcheng_system_core/jcheng_system_core/hardware_authority.py
      ```

      It must print >= 1. The 2026-11-30 Orin deployment copy prints 0 (old
      quick-stop + re-send-target path); redeploy from `main`, rebuild, and
      restart before arming. Do not run motion on the old copy.
- [ ] Cell cleared, arm supported, nobody touching it; the operator knows the
      software stop is **not** an e-stop.
- [ ] The §7 stop-path warning: the hold-at-measured fix is offline-tested but
      not hardware-verified. Step 2 below is the gate.

## 1. Start the gateway and read the state

```bash
sudo systemctl start jcheng-piper-gateway.service
sudo sed -n 's/^JCHENG_PIPER_GATEWAY_TOKEN=//p' /etc/jcheng-piper/gateway.env \
  > ~/.config/jcheng/piper-token && chmod 600 ~/.config/jcheng/piper-token
curl -s http://127.0.0.1:8768/v1/health
curl -s -H "Authorization: Bearer $(cat ~/.config/jcheng/piper-token)" \
  http://127.0.0.1:8768/v1/state
```

Require `truth=measured`, `fresh=true`, the profile hash from
`/v1/contract`, and no `piper_web` / `piper-capture` process on the follower
CAN channel. From the dev host, tunnel the loopback port instead of copying
the token:

```bash
ssh -N -L 8768:127.0.0.1:8768 ckw@192.168.5.31
```

## 2. Stop-path check (first motion; abort on failure)

1. Arm through Studio or the gateway `/v1/safety/arm` flow.
2. Send a small, slow joint move (for example j1 +1° over 1 s) through the
   same gateway the client uses.
3. Trigger `/v1/motion/stop` mid-move and watch the arm: it must **hold at the
   measured pose**, not sag, not enter EMERGENCY_STOP/STANDBY.
4. Read the bus state after the stop and compare with the measured pre-stop
   pose. Record the result in the evidence template.

If the arm sags, jumps or the controller faults: stop, disarm, do not run the
transport, and record the failure.

## 3. Capture the target (camera only, no arm motion)

On the Orin, with `/dev/video6` free:

```bash
python3 scripts/cell_target.py --device /dev/video6 --frames 15 --json \
  > /tmp/transport_target.json
```

Copy the JSON to the machine that runs the client. Require a full 11x8
detection, reprojection RMS < 2 px, and a stable centre over the frames. The
board/object must not move between this capture and the move.

## 4. Offline plan and gateway validate (no motion)

```bash
python3 deploy/piper-cell/transport_mve.py \
  --target /tmp/transport_target.json \
  --cell ~/jcheng-perception/config/cell_piper_x.yaml \
  --gateway http://127.0.0.1:8768 --token-file ~/.config/jcheng/piper-token
```

The client fetches the measured state, plans the hover, acquires a lease,
validates and releases the lease. Inspect: start/goal TCP, workspace box,
point count, duration, IK residual, `approved=true`, and the cell/tool
verification labels (`Partially verified` / `Unverified`).

## 5. Execute (one supervised hover)

Only after steps 2–4 pass and the operator has cleared the move:

```bash
python3 deploy/piper-cell/transport_mve.py \
  --target /tmp/transport_target.json \
  --cell ~/jcheng-perception/config/cell_piper_x.yaml \
  --gateway http://127.0.0.1:8768 --token-file ~/.config/jcheng/piper-token \
  --execute --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT
```

Record the execute outcome, the bus-measured joints before/after, the TCP
error against the goal, and the observed motion. Stop immediately on any
deviation, workspace violation or unexpected motion.

## 6. Post-session

- [ ] Disarm; stop the gateway unit; leave the arm in a supported, known pose.
- [ ] Fill `deploy/piper-cell/evidence/20261130_transport_mve/README.md` and
      attach the target JSON, plan/validate/execute output and bus reads.
- [ ] State the result honestly: a single hover is not a transport or a grasp,
      and the tool jaw axis remains unmeasured.

## Abort criteria

- State not `measured`/fresh, safety not `ARMED_IDLE`, or lease/validate
  failure.
- Stop-path check abnormal (sag, fault, unexpected motion).
- Target RMS > 2 px, unstable centre, or a stale/moved target.
- Any workspace, IK or duration rejection.
- Any person or obstacle in the cell.

## Offline pre-check (2026-11-30, no motion)

The exact data path was exercised offline on the dev host with the recorded
`top_now_20261130.png` image, the real
`jcheng-perception/config/cell_piper_x.yaml`, and a synthetic lifted start
`(0.34, 0, 0.12)` m:

- target centre cell `(0.4610, -0.0039, 0.0150)` m, 0.765 px RMS;
- goal TCP base `(0.4028, -0.0027, 0.0755)` m (hover 5 cm over the board);
- 9 plan points, 2.45 s, max IK residual 0.146 mm / 0.0°;
- cell `Partially verified`, tool `Unverified`.

A live camera-only capture on the Orin (2026-11-30) then produced a 15-frame
target at cell `(0.4611, -0.0034, 0.0151)` m, 0.760 px RMS, spread p95
0.057 mm; the same offline plan gives goal base `(0.4030, -0.0023, 0.0757)` m,
9 points, 2.45 s, 0.146 mm. This also found and fixed a client integration bug:
the tool reports the **median centre** over samples but the **best-frame
transform**, so the target parser now allows a 5 mm sanity bound instead of
bit equality (`fix(transport): accept the target median centre`).

This is an offline plan, not a hardware result.

## First supervised hover (2026-12-01)

The session ran: stop-path check **PASS** (joint1 +0.339 deg, hold drift
0.0 deg, no sag), a 28 s joint-space pre-position to the top-down pose, and
the transport hover **COMPLETED** with the measured post-state TCP error
**0.35 mm**. Target and commands are in
`deploy/piper-cell/evidence/20261201_transport_mve/`. It is one hover, not a
grasp or a full transport; Eq. 12 still needs repeated transports and an
independent η.


> **Correction (2026-12-01):** the goal TCP values in this checklist and the
> "first supervised hover" record were computed with an inverted cell
> transform (`T_cell_base @ p_cell`). They are ~112 mm behind and ~21 mm above
> the intended base_link points. The 0.35 mm number is bus-FK-vs-planned-goal
> repeatability, not target accuracy. `plan_transport` is fixed and covered by
> `tests/test_transport.py`; the first end-to-end cell-mapping check is
> `deploy/piper-cell/evidence/20261201_pick_place/`.
