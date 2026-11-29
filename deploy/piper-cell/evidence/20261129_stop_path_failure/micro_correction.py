import contextlib, json, sys, time
sys.path.insert(0, "/opt/miniforge3/envs/lerobot/lib/python3.12/site-packages")
from piper_sdk import C_PiperInterface_V2

IFACE = "can_follower1"

def tx():
    return int(open(f"/sys/class/net/{IFACE}/statistics/tx_packets").read().strip())

def read(arm):
    js = arm.GetArmJointMsgs().joint_state
    st = arm.GetArmStatus().arm_status
    return {
        "joints_mdeg": [js.joint_1, js.joint_2, js.joint_3, js.joint_4, js.joint_5, js.joint_6],
        "arm_status": st.arm_status,
        "ctrl_mode": st.ctrl_mode,
        "err_code": st.err_code,
        "enable": arm.GetArmEnableStatus(),
    }

arm = C_PiperInterface_V2(IFACE, start_sdk_joint_limit=False, start_sdk_gripper_limit=False)
with contextlib.redirect_stdout(sys.stderr):
    arm.ConnectPort(piper_init=False, start_thread=True)
try:
    deadline = time.time() + 3.0
    while time.time() < deadline and arm.GetArmStatus().Hz <= 0:
        time.sleep(0.05)
    time.sleep(0.3)
    before = read(arm)
    tx_before = tx()
    target = list(before["joints_mdeg"])
    target[1] = 0
    target[2] = 0
    with contextlib.redirect_stdout(sys.stderr):
        arm.ModeCtrl(0x01, 0x01, 10, 0x00)
    aborted = False
    max_dev = 0.0
    for _ in range(20):
        with contextlib.redirect_stdout(sys.stderr):
            arm.JointCtrl(*target)
        time.sleep(0.05)
        state = read(arm)
        if state["arm_status"] != 0 or state["err_code"] != 0:
            with contextlib.redirect_stdout(sys.stderr):
                arm.EmergencyStop(0x01)
            aborted = True
            break
        dev = max(abs(a - b) / 1000.0 for a, b in zip(state["joints_mdeg"], target))
        max_dev = max(max_dev, dev)
        if dev > 2.0:
            with contextlib.redirect_stdout(sys.stderr):
                arm.EmergencyStop(0x01)
            aborted = True
            break
    after = read(arm)
    result = {
        "before": before,
        "target_mdeg": target,
        "after": after,
        "tx_before": tx_before,
        "tx_after": tx(),
        "max_deviation_deg": round(max_dev, 3),
        "aborted_with_emergency_stop": aborted,
    }
    print(json.dumps(result, indent=2))
    json.dump(result, open("/tmp/piper_micro_result.json", "w"))
finally:
    with contextlib.redirect_stdout(sys.stderr):
        arm.DisconnectPort()
