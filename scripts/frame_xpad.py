# Copyright (c) 2026 Parker Reed
# SPDX-License-Identifier: Apache-2.0
"""Bridge both Steam Frame controllers (BLE) into ONE virtual Xbox 360 gamepad via uinput.

Left + right controllers are discovered by their manufacturer-data role byte (0x05=left, 0x04=right),
connected over standard BLE, and their 0x14 input reports are merged into a single X360 pad:

  Right ctrl : A/B/X/Y, right stick, RB (bumper), RT (trigger), R3 (stick click), Start (menu)
  Left  ctrl : D-pad, left stick, LB (bumper), LT (trigger), L3 (stick click), Back (view), Guide (steam)
  (grips have no X360 equivalent -> unmapped)

Put a controller in pairing mode the first time so it advertises; it reconnects after.

Needs root: hcitool (the LE connection-interval update) and /dev/uinput both require it. Run it as
root, or just run it normally and it re-executes itself under sudo (prompting for your password):
    sudo python3 frame_xpad.py      # or:  python3 frame_xpad.py
"""
import os
import sys

if os.geteuid() != 0:
    print("frame_xpad needs root (hcitool + /dev/uinput); re-executing under sudo...", flush=True)
    try:
        os.execvp("sudo", ["sudo", sys.executable, os.path.abspath(__file__), *sys.argv[1:]])
    except FileNotFoundError:
        sys.exit("sudo not found; run this script as root instead.")

import asyncio
import re
import struct
import subprocess

from bleak import BleakClient, BleakScanner
from evdev import UInput, AbsInfo, ecodes as e

FAST_INTERVAL = 6  # 6 * 1.25ms = 7.5ms (BLE minimum). bleak/BlueZ has no conn-param API, so we
                   # issue the HCI LE Connection Update via hcitool after connecting (needs root).

CHAR = "d3d46a35-4394-e9aa-5a43-e7921120aaed"
VALVE_CID = 1373  # 0x055D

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


def bump_interval(address):
    """Request the 7.5ms connection interval on the live link (HCI LE Connection Update)."""
    try:
        con = subprocess.run(["hcitool", "con"], capture_output=True, text=True, timeout=3).stdout
        m = re.search(re.escape(address) + r".*handle (\d+)", con, re.I)
        if not m:
            print(f"[{address}] interval bump: handle not found"); return
        h = m.group(1)
        r = subprocess.run(["hcitool", "lecup", "--handle", h,
                            "--min", str(FAST_INTERVAL), "--max", str(FAST_INTERVAL),
                            "--latency", "0", "--timeout", "200"],
                           capture_output=True, text=True, timeout=3)
        print(f"[{address}] interval -> 7.5ms (handle {h}): "
              + ("ok" if r.returncode == 0 else (r.stderr.strip() or "failed")))
    except FileNotFoundError:
        print(f"[{address}] interval bump skipped: hcitool not installed")
    except Exception as ex:
        print(f"[{address}] interval bump error: {ex}")


async def hold(dev, role):
    try:
        async with BleakClient(dev, timeout=20.0) as c:
            print(f"[{role}] connected {dev.address}")
            await c.start_notify(CHAR, make_handler(role))
            await asyncio.sleep(0.3)
            bump_interval(dev.address)   # raise the report rate from ~26Hz to ~110Hz
            while c.is_connected:
                await asyncio.sleep(0.5)
    except Exception as ex:
        print(f"[{role}] {dev.address} dropped: {ex}")
    finally:
        print(f"[{role}] disconnected {dev.address}")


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
            busy[d.address] = asyncio.create_task(hold(d, r))

    async with BleakScanner(cb):
        while True:
            await asyncio.sleep(1.0)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    finally:
        ui.close()
