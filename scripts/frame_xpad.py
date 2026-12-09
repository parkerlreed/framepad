# Copyright (c) 2026 Parker Reed
# SPDX-License-Identifier: Apache-2.0
"""Bridge both Steam Frame controllers (BLE) into ONE virtual Xbox 360 gamepad via uinput.

Left + right controllers are discovered by their manufacturer-data role byte (0x05=left, 0x04=right),
connected over standard BLE, and their 0x14 input reports are merged into a single X360 pad:

  Right ctrl : A/B/X/Y, right stick, RB (bumper), RT (trigger), R3 (stick click), Start (menu)
  Left  ctrl : D-pad, left stick, LB (bumper), LT (trigger), L3 (stick click), Back (view), Guide (steam)
  (grips have no X360 equivalent -> unmapped)

Put a controller in pairing mode the first time so it advertises; it reconnects after.

Needs root: /dev/uinput and the MGMT connection-parameter socket both require it. Run it as
root, or just run it normally and it re-executes itself under sudo (prompting for your password):
    sudo python3 frame_xpad.py      # or:  python3 frame_xpad.py
"""
import os
import sys

if os.geteuid() != 0:
    print("frame_xpad needs root (/dev/uinput + LE conn-param); re-executing under sudo...", flush=True)
    # bleak/evdev are often installed in the invoking user's site-packages (~/.local), which the
    # root interpreter ignores — carry those paths across so the imports below resolve under sudo.
    import site
    paths = [site.getusersitepackages()]
    try:
        paths += site.getsitepackages()
    except Exception:
        pass
    if os.environ.get("PYTHONPATH"):
        paths.append(os.environ["PYTHONPATH"])
    pythonpath = os.pathsep.join(p for p in paths if p)
    try:
        os.execvp("sudo", ["sudo", "env", f"PYTHONPATH={pythonpath}",
                           sys.executable, os.path.abspath(__file__), *sys.argv[1:]])
    except FileNotFoundError:
        sys.exit("sudo not found; run this script as root instead.")

import asyncio
import ctypes
import errno
import socket
import struct

from bleak import BleakClient, BleakScanner
from evdev import UInput, AbsInfo, ecodes as e

FAST_INTERVAL = 6  # 6 * 1.25ms = 7.5ms (BLE minimum). hcitool is gone from modern BlueZ, so we set
                   # the interval PER DEVICE through the kernel MGMT API (see set_conn_param below).

# Give the two controllers DIFFERENT intervals so their connection-event phases drift past each other
# instead of locking: a single host adapter can't service two same-interval LE links without starving
# one (we saw 120/45 Hz). Units of 1.25 ms: 6 = 7.5 ms (~133 Hz cap), 7 = 8.75 ms (~114 Hz cap).
ROLE_INTERVAL = {"R": 6, "L": 7}

CHAR = "d3d46a35-4394-e9aa-5a43-e7921120aaed"
VALVE_CID = 1373  # 0x055D

# runtime state for the one-shot rate test (runs once both controllers are connected)
report_count = {"L": 0, "R": 0}
connected = set()

# ---- virtual Xbox 360 pad ----
I16 = AbsInfo(0, -32768, 32767, 16, 128, 0)   # value,min,max,fuzz,flat,res
TRG = AbsInfo(0, 0, 255, 0, 0, 0)
HAT = AbsInfo(0, -1, 1, 0, 0, 0)
CAPS = {
    e.EV_KEY: [e.BTN_A, e.BTN_B, e.BTN_X, e.BTN_Y, e.BTN_TL, e.BTN_TR,
               e.BTN_SELECT, e.BTN_START, e.BTN_MODE, e.BTN_THUMBL, e.BTN_THUMBR],
    e.EV_ABS: [(e.ABS_X, I16), (e.ABS_Y, I16), (e.ABS_RX, I16), (e.ABS_RY, I16),
               (e.ABS_Z, TRG), (e.ABS_RZ, TRG), (e.ABS_HAT0X, HAT), (e.ABS_HAT0Y, HAT)],
}
ui = UInput(CAPS, name="Microsoft X-Box 360 pad", vendor=0x045e, product=0x028e, version=0x110)


def s16(p, o):
    v = p[o] | p[o + 1] << 8
    return v - 0x10000 if v >= 0x8000 else v


def apply_report(role, p):
    """p = 8-byte 0x14 input-state payload. role 'L' or 'R'. Emit the mapped X360 events."""
    report_count[role] = report_count.get(role, 0) + 1
    b0, b1 = p[0], p[1]
    sx, sy = s16(p, 2), -s16(p, 4)   # negate Y for X360 (up = negative)
    trig = p[7]
    if role == "R":
        ui.write(e.EV_KEY, e.BTN_A, 1 if b0 & 0x01 else 0)
        ui.write(e.EV_KEY, e.BTN_B, 1 if b0 & 0x02 else 0)
        ui.write(e.EV_KEY, e.BTN_X, 1 if b0 & 0x04 else 0)
        ui.write(e.EV_KEY, e.BTN_Y, 1 if b0 & 0x08 else 0)
        ui.write(e.EV_KEY, e.BTN_TR, 1 if b0 & 0x20 else 0)       # bumper
        ui.write(e.EV_KEY, e.BTN_THUMBR, 1 if b0 & 0x40 else 0)   # stick click
        ui.write(e.EV_KEY, e.BTN_START, 1 if b1 & 0x02 else 0)    # menu
        ui.write(e.EV_KEY, e.BTN_MODE, 1 if b1 & 0x01 else 0)     # steam -> guide
        ui.write(e.EV_ABS, e.ABS_RX, sx)
        ui.write(e.EV_ABS, e.ABS_RY, sy)
        ui.write(e.EV_ABS, e.ABS_RZ, trig)
    else:  # Left
        hx = (-1 if b0 & 0x04 else 0) + (1 if b0 & 0x02 else 0)   # dpad L/R
        hy = (-1 if b0 & 0x08 else 0) + (1 if b0 & 0x01 else 0)   # dpad U/D
        ui.write(e.EV_ABS, e.ABS_HAT0X, hx)
        ui.write(e.EV_ABS, e.ABS_HAT0Y, hy)
        ui.write(e.EV_KEY, e.BTN_TL, 1 if b0 & 0x20 else 0)       # bumper
        ui.write(e.EV_KEY, e.BTN_THUMBL, 1 if b0 & 0x40 else 0)   # stick click
        ui.write(e.EV_KEY, e.BTN_SELECT, 1 if b1 & 0x02 else 0)   # view / back
        ui.write(e.EV_KEY, e.BTN_MODE, 1 if b1 & 0x01 else 0)     # steam / guide
        ui.write(e.EV_ABS, e.ABS_X, sx)
        ui.write(e.EV_ABS, e.ABS_Y, sy)
        ui.write(e.EV_ABS, e.ABS_Z, trig)
    ui.syn()


def make_handler(role):
    buf = bytearray()

    def on_notify(_sender, data):
        buf.extend(data)
        i = 0
        while i + 2 <= len(buf):
            t, ln = buf[i], buf[i + 1]
            if i + 2 + ln > len(buf):
                break
            if t == 0x14 and ln == 8:
                apply_report(role, bytes(buf[i + 2:i + 10]))
            i += 2 + ln
        del buf[:i]
    return on_notify


# --- per-device LE connection parameters via the BlueZ kernel MGMT API ---
# BlueZ exposes no D-Bus API for connection parameters and Bleak won't call MGMT directly, so set
# them ourselves through the management socket (the same path btmgmt uses). Keyed on the device
# address, so only the Frame controllers are retuned, not the whole adapter. See habluetooth#338.
HCI_DEV_NONE = 0xFFFF
HCI_CHANNEL_CONTROL = 3
MGMT_OP_LOAD_CONN_PARAM = 0x0035
MGMT_LE_PUBLIC, MGMT_LE_RANDOM = 1, 2

_conn_params = {}  # address -> (addr_type, bdaddr_le, interval, latency, timeout); LOAD replaces all


def _mgmt_socket():
    """Open the BlueZ management socket bound to HCI_CHANNEL_CONTROL. Bind via a raw sockaddr_hci
    with ctypes: Python's socket.bind() tuple form for AF_BLUETOOTH/HCI varies across versions and
    can't reliably select a channel (older CPython parses only the device id and defaults to RAW)."""
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_RAW, socket.BTPROTO_HCI)
    s.settimeout(2.0)
    # struct sockaddr_hci { __u16 hci_family; __u16 hci_dev; __u16 hci_channel; }
    addr = struct.pack("HHH", socket.AF_BLUETOOTH, HCI_DEV_NONE, HCI_CHANNEL_CONTROL)
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.bind(s.fileno(), addr, len(addr)) != 0:
        err = ctypes.get_errno()
        s.close()
        raise OSError(err, os.strerror(err))
    return s


def _dev_info(d):
    """(addr_type, hci_index) for a bleak BLEDevice on the BlueZ backend, with safe fallbacks."""
    at, idx = MGMT_LE_RANDOM, 0
    details = getattr(d, "details", None)
    if isinstance(details, dict):
        if details.get("props", {}).get("AddressType") == "public":
            at = MGMT_LE_PUBLIC
        path = details.get("path", "")
        if "/hci" in path:
            try:
                idx = int(path.split("/hci", 1)[1].split("/", 1)[0])
            except ValueError:
                idx = 0
    return at, idx


def set_conn_param(address, addr_type, index=0, interval=FAST_INTERVAL, latency=0, timeout=200):
    """Load this device's preferred LE connection parameters via MGMT (Load Connection Parameters,
    0x0035) so the next connection to it uses `interval` (units of 1.25 ms). Call it BEFORE connecting
    — the kernel uses the stored params for the connection. LOAD replaces the full list, so we
    remember every device and resend them all. No-op without root / CAP_NET_ADMIN."""
    bdaddr = bytes(int(x, 16) for x in reversed(address.split(":")))
    _conn_params[address] = (addr_type, bdaddr, interval, latency, timeout)
    entries = b"".join(
        ba + struct.pack("<BHHHH", at, itv, itv, lat, to)
        for at, ba, itv, lat, to in _conn_params.values()
    )
    payload = struct.pack("<H", len(_conn_params)) + entries
    pkt = struct.pack("<HHH", MGMT_OP_LOAD_CONN_PARAM, index, len(payload)) + payload
    try:
        s = _mgmt_socket()
        try:
            s.send(pkt)
            s.recv(64)  # command-complete event; ignored
        finally:
            s.close()
        print(f"[{address}] conn-param -> {interval * 1.25:.2f} ms (mgmt hci{index})")
    except OSError as ex:
        if ex.errno in (errno.EPERM, errno.EACCES):
            print(f"[{address}] conn-param: no mgmt access (need root/CAP_NET_ADMIN)")
        else:
            print(f"[{address}] conn-param: {ex}")


async def hold(dev, role):
    try:
        async with BleakClient(dev, timeout=20.0) as c:
            print(f"[{role}] connected {dev.address}")
            await c.start_notify(CHAR, make_handler(role))
            connected.add(role)
            while c.is_connected:
                await asyncio.sleep(0.5)
    except Exception as ex:
        print(f"[{role}] {dev.address} dropped: {ex}")
    finally:
        connected.discard(role)
        print(f"[{role}] disconnected {dev.address}")


async def rate_test(seconds=6):
    """Once both controllers are up, count input reports for a few seconds and print the rate."""
    print(f"[rate test] both controllers connected -- counting input reports for {seconds}s...")
    start = dict(report_count)
    await asyncio.sleep(seconds)
    total = 0
    for role in ("L", "R"):
        n = report_count.get(role, 0) - start.get(role, 0)
        total += n
        print(f"[rate test]   {role}: {n} reports -> {n / seconds:.0f} Hz")
    print(f"[rate test]   combined: {total} reports -> {total / seconds:.0f} Hz")


async def main():
    print("Frame -> Xbox 360 pad bridge. Put controllers in pairing mode (first time).")
    print("virtual pad:", ui.device.path)

    busy = {}  # address -> task
    def role_of(adv):
        m = adv.manufacturer_data.get(VALVE_CID)
        if not m:
            return None
        return "L" if m[0] == 0x05 else "R" if m[0] == 0x04 else None

    def cb(d, adv):
        name = (adv.local_name or d.name or "")
        if "frame controller" not in name.lower():
            return
        r = role_of(adv)
        if r and (d.address not in busy or busy[d.address].done()):
            at, idx = _dev_info(d)
            set_conn_param(d.address, at, index=idx, interval=ROLE_INTERVAL.get(r, FAST_INTERVAL))
            busy[d.address] = asyncio.create_task(hold(d, r))

    tested = False
    async with BleakScanner(cb):
        while True:
            await asyncio.sleep(1.0)
            if not tested and {"L", "R"} <= connected:
                tested = True
                asyncio.create_task(rate_test())


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    finally:
        ui.close()
