# 2026-11-29 — first supervised PiPER replay via the Studio (P3c)

> Status: **Partially verified**. One 8 s smoke replay completed with a
> bus-confirmed final pose, and one controlled stop test aborted an in-flight
> replay and latched the system stop. The **physical stop is unverified**, and
> after the stop the follower sagged **outside the firmware command envelope**
> (j2 -2.04 deg, j3 +1.80 deg). Do not send another CAN move until the arm is
> physically supported and repositioned inside the envelope.

## 1. Authorization

- Scope: the owner explicitly chose "实现后今天实机回放" (build, then a real
  replay today) and later confirmed the other operator session had finished.
- Per-session confirmation immediately before motion: the owner answered
  **执行** to the checklist "行程内无人无物，停止按钮和物理断电可达，已知
  PiPER 无抱闸" for the 8 s smoke plan `smoke-20261129T071705Z`.
- The stop test was included in the same authorized session.

## 2. Environment

| Item | Value |
|---|---|
| Host | AGX Orin `192.168.10.101`, CAN `can_follower1` / `can_leader1`, 1 Mbps, `ERROR-ACTIVE` |
| Gateway source | Orin `~/jcheng-system` snapshot, VERSION `0.3.0-dev0`, contract v0.3.0 `sha256:8bc92d…`; `piper_gateway_node` from the merged P3c work (#48/#49/#51/#52/#53) |
| Gateway start | 2026-11-29T07:16:39Z, manually by this session in tmux, `127.0.0.1:8768`, `enable_motion:=true`, `DISARMED` |
| Token | fresh per-session token, not recorded here |
| Studio | `jcheng-studio` `feat/piper-replay-20261129` (commit `f782a69`), backend on `127.0.0.1:8123`, `ARMPI_DEVICE=agilex.piper-x`, `ARMPI_PIPER_REPLAY=1` |
| Tunnel | `ssh -L 127.0.0.1:8768:127.0.0.1:8768` |
| Contract match | Studio pin `8bc92d…` == gateway `/v1/contract` |
| Pre-session pose | j1 +5.273, j2 0.000, j3 0.000, j4 +34.501, j5 +1.929, j6 +13.465 deg (all inside the envelope) |
| Pre-session tx | follower 56513, leader 125 |

## 3. What ran

| Time (UTC) | Action |
|---|---|
| 07:16:39 | Gateway started, DISARMED, `/v1/state` fresh, `truth=measured`, `verification=bus` |
| 07:17:05 | Smoke plan generated from the live pose: 5 points, 8 s, j1/j5/j6 +2 deg then back, 10 % speed |
| 07:17:07 | `arm` with the checklist confirm phrase |
| 07:17:29 | Lease `lease-d67754430812`, holder `jericho`, 60 s deadman, 180 s TTL |
| 07:17:12 | First preview rejected by the stale 1000 ms deadman; re-leased |
| 07:17:51–07:18:00 | **Smoke replay COMPLETED**, bus verified, final pose within 0.07 deg of start |
| 07:18:14 | Second preview approved for the stop test |
| ~07:18:15–22 | Stop-test replay started |
| 07:18:22.85 | `POST /v1/motion/stop` accepted; safety `STOP_LATCHED`; HTTP stop latency **9 ms** |
| 07:18:22.86 | In-flight replay returned **ABORTED / SAFETY_STOP_LATCHED**, message `software stop` |
| 07:19 | Gateway, tunnel and Studio backend stopped; no further frames |

The stop was sent about 7 s into the 8 s replay, not at 2 s: the background
start plus the tool round-trip consumed the intended delay. It still hit an
in-flight replay and aborted it.

## 4. Results

- Smoke: `COMPLETED`, `bus_verified=true`, `measured_positions` returned to
  the start pose. `can_follower1` tx 56513 → 57006 (+493 frames);
  `can_leader1` tx 125 → 125 (no leader write).
- Stop test: `accepted=true`, `confirmation=request_accepted`,
  `physical_stop=unverified`; execute `ABORTED`, `bus_verified=false`.
  `can_follower1` tx 57006 → 57333 (+327); `can_leader1` tx unchanged 125.
- Pose after the stop (07:18:44Z): j1 **+7.31**, j2 **-2.04**, j3 **+1.80**,
  j4 +34.45, j5 +2.77, j6 +13.42 deg. j2/j3 are outside the vendor command
  envelope (`j2 >= 0`, `j3 <= 0`); the quick stop/hold let the unbraked arm
  sag. The next CAN move would clamp j2/j3 to 0 and pull the arm; the arm must
  be physically supported and repositioned first.

## 5. Findings

1. **Post-stop pose outside the envelope.** The quick stop (`0x150`) and hold
   did not keep j2/j3 inside the firmware envelope. This is the documented
   no-brake/damping risk, now observed. Recovery is operator-side; no CAN
   reset/replay until the pose is legal.
2. **`measured_positions` is all zeros on ABORTED.** The system executor's
   abort result reports `[0,0,0,0,0,0]`; the live `/v1/state` is the truth.
   This is a reporting defect in the merged executor; an operator must not
   read the zeros as the arm pose.
3. **Gateway evidence file is empty (0 bytes).** The merged executor never
   calls `EvidenceStore.record_motion`; the Studio audit events and this
   report carry the outcome. This is an evidence-schema gap, not proof that
   nothing ran.
4. **Stop latency 9 ms is the HTTP request latency**, not a CAN/actuator
   measurement. `physical_stop=unverified`.
5. **Leader untouched.** `can_leader1` tx stayed 125 throughout; the gateway
   only opened `can_follower1`.
6. **Deadman sizing.** A 1000 ms deadman expired between lease acquisition
   and preview; the working session used 60 s. The operator CLI default should
   be raised for the UI flow.

## 6. Not verified / limits

- One 8 s smoke and one stop test only; no teach-episode replay (the exporter's
  `action` column/unit was not re-measured on a real parquet).
- No reset/arm after the stop; the system remains `STOP_LATCHED` and the arm
  is outside the envelope.
- No per-tick deviation log; completion is bus-verified, but the executor does
  not persist the tick trace.
- No gripper motion (motor 7 is never enabled).

## 7. Files

| File | Content |
|---|---|
| `preview.json` | approved validation report and Studio preview token (expired) |
| `smoke_execute.json` | COMPLETED smoke result |
| `stop_execute.json` | ABORTED stop-test result |
| `stop_response.json` | system stop response (HTTP 9 ms, latch) |
| `state_after_stop.json`, `safety_after_stop.json` | live state/safety after the stop |
| `status_after_stop.json` | Studio replay status (STOP_LATCHED) |
| `studio-events.json` | Studio audit events (`SYSTEM_STOP`, `PIPER_REPLAY_*`) |
| `gateway.log`, `studio-backend.log` | process logs (tokens not recorded) |
| `tx_counters.txt` | follower/leader tx before and after |
