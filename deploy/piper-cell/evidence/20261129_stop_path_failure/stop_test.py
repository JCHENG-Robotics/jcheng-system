import json, os, threading, time, urllib.request, urllib.error

BASE = "http://127.0.0.1:8768"
TOKEN = os.environ["JCHENG_PIPER_GATEWAY_TOKEN"]

def call(method, path, payload=None, timeout=30):
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request(
        BASE + path, data=data, method=method,
        headers={"Authorization": f"Bearer {TOKEN}", "Content-Type": "application/json"},
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return response.status, json.load(response)
    except urllib.error.HTTPError as exc:
        try:
            body = json.loads(exc.read().decode() or "{}")
        except Exception:
            body = {}
        return exc.code, body

time.sleep(1.0)
_, health = call("GET", "/v1/health")
_, state = call("GET", "/v1/state")
contract = health["contract"]
start = state["positions"]
target = list(start)
target[1] += 0.1
arm = call("POST", "/v1/safety/arm", {
    "operator_id": "owner",
    "checklist_hash": "in-flight-stop-20261129",
    "confirm_phrase": "I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT",
    "contract": contract,
    "profile_hash": state["profile_hash"],
})
lease = call("POST", "/v1/leases", {
    "holder": "owner", "scope": "arm", "mode": "exclusive", "priority": 100,
    "ttl_ms": 120000, "deadman_required": True, "deadman_ms": 30000,
    "contract": contract,
})
lease_id = lease[1].get("lease_id", "")
command = {
    "intent_id": "piper-stop-latency-20261129",
    "idempotency_key": "piper-stop-latency-20261129",
    "lease_id": lease_id,
    "holder": "owner",
    "source": "manual_operator",
    "kind": "JOINT_TRAJECTORY",
    "profile": "moveit",
    "contract": contract,
    "trajectory": {
        "joint_names": list(state["joint_names"]),
        "points": [
            {"positions": start, "time_from_start": 0.0},
            {"positions": target, "time_from_start": 5.0},
        ],
    },
    "duration_s": 5.0,
    "max_velocity_rad_s": 1.5,
    "max_acceleration_rad_s2": 1.0,
    "verify_bus": True,
    "require_measured_state": True,
}
validation = call("POST", "/v1/motion/validate", command)
if validation[0] != 200 or not validation[1].get("approved"):
    print(json.dumps({"error": "validate", "arm": arm, "lease": lease, "validation": validation}, indent=2))
    raise SystemExit(2)

samples = []
poll_stop = threading.Event()

def poll():
    while not poll_stop.is_set():
        try:
            status, payload = call("GET", "/v1/state", timeout=3)
            if status == 200:
                samples.append((time.monotonic(), payload["positions"][1]))
        except Exception:
            pass
        time.sleep(0.06)

poller = threading.Thread(target=poll, daemon=True)
poller.start()
exec_result = {}

def execute():
    exec_result["response"] = call("POST", "/v1/motion/execute", command, timeout=30)
    exec_result["finished"] = time.monotonic()

worker = threading.Thread(target=execute)
worker.start()
time.sleep(1.0)
t_stop_request = time.monotonic()
stop_response = call("POST", "/v1/motion/stop", {
    "operator_id": "owner", "reason": "in-flight stop latency test",
}, timeout=10)
t_stop_response = time.monotonic()
worker.join(15)
poll_stop.set()
poller.join(2)

j2 = [value for _, value in samples]
last_move = None
for index in range(1, len(samples)):
    if abs(samples[index][1] - samples[index - 1][1]) > 0.0002:
        last_move = samples[index][0]
bus_stop_ms = None if last_move is None else (last_move - t_stop_request) * 1000.0
stable_ms = None
for index in range(len(samples)):
    window = samples[index:index + 5]
    if len(window) == 5 and max(v for _, v in window) - min(v for _, v in window) < 0.0002:
        if samples[index][0] >= t_stop_request:
            stable_ms = (samples[index][0] - t_stop_request) * 1000.0
            break
_, safety_after = call("GET", "/v1/safety")
reset = call("POST", "/v1/safety/reset", {
    "operator_id": "owner",
    "reason": "stop latency test complete; bus verified",
    "confirm_phrase": "I_HAVE_VERIFIED_THE_BUS_AND_CLEARED_THE_STOP",
    "contract": contract,
})
result = {
    "arm": arm,
    "lease_status": lease[0],
    "lease_id": lease_id,
    "validate": {"status": validation[0], "approved": validation[1].get("approved")},
    "start_j2": start[1],
    "target_j2": target[1],
    "stop_request_to_response_ms": (t_stop_response - t_stop_request) * 1000.0,
    "bus_last_motion_ms": bus_stop_ms,
    "bus_stable_ms": stable_ms,
    "execute": exec_result.get("response"),
    "execute_elapsed_s": (exec_result.get("finished", 0) - t_stop_request),
    "stop": stop_response,
    "safety_after_stop": safety_after.get("state"),
    "stop_latched": safety_after.get("stop_latched"),
    "reset": reset,
    "samples": len(samples),
    "j2_min": min(j2) if j2 else None,
    "j2_max": max(j2) if j2 else None,
}
with open("/tmp/piper_stop_result.json", "w", encoding="utf-8") as handle:
    json.dump(result, handle, indent=2)
print(json.dumps(result, indent=2))
