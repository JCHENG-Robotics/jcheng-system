# Transport MVE session — 2026-11-30

> **Status: template, not evidence.** Fill every field during the supervised
> session and replace this banner with the actual result. A hover is not a
> transport or a grasp.

## Authorization

| Field | Value |
|---|---|
| Operator | `<name>` |
| Authorization reference | `<per-session authorization>` |
| Session start / end (ISO 8601) | `<...>` / `<...>` |
| Cell cleared and arm supported | `<yes/no + note>` |
| Supervised by | `<name/role>` |

## Environment

| Field | Value |
|---|---|
| System git commit | `<sha>` |
| Gateway unit / URL | `jcheng-piper-gateway.service` / `http://127.0.0.1:8768` |
| Contract hash / profile hash | `<from /v1/contract>` |
| State truth / fresh | `<from /v1/state>` |
| Cell registry | `cell_piper_x_20261130` (`cell -> base_link`: Partially verified) |
| Tool | `tcp_left` 150 mm (Unverified: jaw axis unmeasured) |
| Top camera | Gemini 335L, `/dev/video6`, 640x480 MJPG |
| Target JSON | `<path>` |

## Target

| Field | Value |
|---|---|
| Frame | `board` |
| Centre (cell, m) | `<x, y, z>` |
| Reprojection RMS (px) | `<...>` |
| Samples / spread | `<...>` |
| Stamp | `<...>` |

## Stop-path check (must pass before the transport)

| Field | Value |
|---|---|
| Small move command | `<...>` |
| Stop trigger | `/v1/motion/stop` at `<time>` |
| Observed behaviour | `<hold at measured / sag / fault>` |
| Bus pose before / after | `<...>` |
| Result | `<PASS / FAIL>` |

## Plan and validate

| Field | Value |
|---|---|
| Start joints (bus, rad) | `<...>` |
| Goal TCP (base, m) | `<...>` |
| Workspace box (base, m) | `<lower> .. <upper>`, table clearance `<...>` |
| Plan points / duration | `<...>` / `<...>` s |
| Max IK residual | `<...>` mm / `<...>`° |
| Validate | `approved=<true/false>`, `<reason_code>` |

## Execute

| Field | Value |
|---|---|
| Confirmation phrase | `I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT` |
| Idempotency key | `<...>` |
| Outcome | `<COMPLETED / ...>` |
| Bus joints before / after | `<...>` |
| TCP error vs goal | `<...>` mm |
| Observed motion / stop path available | `<...>` |

## Result and gaps

- Outcome: `<PASS / FAIL / INCONCLUSIVE>` with the measured numbers.
- This run is a **hover**, not a grasp; Eq. 12 requires the full transport,
  η and ε measurements over repeated trials.
- Known gaps: cell `cell -> base_link` Partially verified (design datum
  replay 10.6 mm max); tool 150 mm Unverified (jaw axis); folded-pose FK not
  cm-accurate; software stop is not an e-stop.

## Attachments

- `target.json`, plan/validate/execute stdout, bus reads, operator notes.

> **Correction (2026-12-01):** `plan_transport` applied the cell transform in
> the wrong direction; every planned goal in this evidence (and in the
> 2026-12-01 follow-ups) was displaced by `(112 mm, 0, −21.16 mm)` in
> base_link. The reported TCP-vs-goal error remains valid servo repeatability;
> the cell mapping was not validated by these hovers. Fixed in
> `jcheng_system_core/transport.py`; the first end-to-end check is
> `../20261201_pick_place/`.
