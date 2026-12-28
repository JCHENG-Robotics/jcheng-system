# Dual NERO CAN profile

> Status: **Partially verified** as of 2026-12-28. Fixed interface names and
> automatic bring-up were checked on the dual-NERO host by re-binding the USB
> driver; a full host reboot has not been tested. This profile configures the
> host only and sends no CAN frame.

Two AgileX NERO 7-DoF arms, each on its own candleLight USB-CAN adapter
(`1d50:606f`, in-kernel `gs_usb`). The udev rule pins each interface name to
the adapter serial, so enumeration order and USB port do not matter.

| Arm | Adapter serial | Interface | Bitrate |
|---|---|---|---|
| First | `0045003F4648571620303731` | `can_arm1` | 1 Mbps |
| Second | `003A00464648571620303731` | `can_arm2` | 1 Mbps |

## Scope

- Host interface naming and bring-up only: no enable, torque, motion command
  or parameter write.
- There is **no NERO motion backend in this repository**. NERO motion through
  `ExecuteMotion`, the authority lease and the safety gate is not implemented,
  and this profile does not authorize motion by any other path.
- Device facts and limits are declared in
  [`jcheng-devices`](https://github.com/JCHENG-Robotics/jcheng-devices).

## Files

| File | Installed to | Role |
|---|---|---|
| `70-nero-can.rules` | `/etc/udev/rules.d/` | names the interface on `add` and asks systemd to start its service |
| `nero-can@.service` | `/etc/systemd/system/` | sets 1 Mbps and brings the interface up; bound to the device, so it stops on unplug and starts again on re-plug |
| `install.sh` | — | copies both files and reloads udev and systemd |

Unlike `piper-cell`, there is no boot-time wait loop and nothing to enable:
the service is started by the device event.

## Install

```bash
sudo ./install.sh
```

The installer refuses to run while a program has a CAN socket open. It does not
change interfaces that are already up; re-plug the adapters or reboot to apply.

Verify:

```bash
ip -details link show can_arm1
ip -details link show can_arm2
systemctl status 'nero-can@*'
```

Expected: both interfaces `UP`, `bitrate 1000000`, both services `active`. A
powered arm sends feedback continuously; an interface that is up with no
received frames usually means that the arm is not powered.

If an adapter is replaced, update its serial in both lines of the rule. Read it
with `udevadm info -a -p /sys/class/net/<interface> | grep serial`.

## Verification record (2026-12-28)

| Check | Result |
|---|---|
| Driver re-bind, run twice | both interfaces returned with the correct names, services `active`, feedback frames received |
| Host reboot | **not tested** |
| Physical adapter swap between USB ports | not tested |

## Rollback

```bash
sudo rm /etc/udev/rules.d/70-nero-can.rules /etc/systemd/system/nero-can@.service
sudo udevadm control --reload
sudo systemctl daemon-reload
```

The kernel names (`can0`, `can1`) return after a re-plug or reboot. Removing
the profile does not change the state of either arm: an enabled arm stays
enabled. A disabled or unpowered NERO does not hold its pose, so support a
raised arm before disabling it or removing power.
