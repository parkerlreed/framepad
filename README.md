# framepad

Use both **Steam Frame controllers** as a single **USB Xbox 360 controller** (XInput), via a
cheap **nice!nano (nRF52840)** dongle. No PC-side bridge, no BlueZ, no root — plug it into any PC
(or the Frame itself) and it shows up as an Xbox 360 pad.

The dongle is a Bluetooth LE central that hosts both controllers over Nordic **LLPM** (Low-Latency
Packet Mode) at full report rate, merges the left + right controller into one pad, and presents it
to USB as a wired Xbox 360 controller (`045E:028E`). A USB serial console runs alongside for logs
and reflashing.

> Not affiliated with or endorsed by Valve. "Steam Frame", "Xbox" and related marks belong to their
> respective owners. This is an independent, reverse-engineered interoperability project.

## Flashing (prebuilt)

1. Download `framepad.uf2` from the [Releases](../../releases) page.
2. Put the nice!nano into its UF2 bootloader (double-tap the RESET button — a `NICENANO` USB drive
   appears) and **drag `framepad.uf2` onto that drive**. It reboots into framepad.

Or, if the dongle is already running framepad, `./flash.sh framepad.uf2` does the
double-tap-equivalent automatically over the serial port.

## Using it

1. Plug the dongle into a PC (or the Steam Frame).
2. Put each Frame controller into pairing mode and let them connect (the serial log shows
   `connected (L)` / `connected (R)`).
3. It enumerates as **"Microsoft X-Box 360 pad"** — Steam Input and anything that speaks XInput/`xpad`
   pick it up with no driver.

### Button mapping

| Frame controller | Xbox 360 |
|---|---|
| Right: A / B / X / Y | A / B / X / Y |
| Right stick / click | Right stick / R3 |
| Right trigger / bumper | RT / RB |
| Right Menu | Start |
| Left D-pad | D-pad |
| Left stick / click | Left stick / L3 |
| Left trigger / bumper | LT / LB |
| Left View | Back |
| Either Steam button | Guide |

### Reflashing without a host

Hold **both controllers' Steam buttons for ~2 seconds** to reboot the dongle into the UF2
bootloader. (A hardware double-tap of RESET always works too.)

## Without the dongle — direct BLE on Linux

If you just want to use the controllers from a Linux PC and don't need the dongle,
`scripts/frame_xpad.py` does the same merge in userspace: it connects to both controllers over normal
BLE (via BlueZ/bleak) and creates one virtual Xbox 360 pad through `uinput`.

```sh
pip install -r scripts/requirements.txt   # bleak, evdev
python3 scripts/frame_xpad.py             # re-execs under sudo (hcitool + /dev/uinput need root)
```

It needs root for `/dev/uinput` and for the BLE connection-interval tuning — run it normally and it
re-executes itself under `sudo` (prompting for your password), or just start it with `sudo`. For a
higher report rate it sets each controller's LE connection parameters **per device** via the BlueZ
kernel MGMT API (`Load Connection Parameters`, the path `btmgmt` uses — `hcitool` is gone from modern
BlueZ), degrading to a no-op without `CAP_NET_ADMIN`. The dongle firmware is the lower-latency,
driverless option; this is the quick no-hardware path.

## Known limitations

- **No pairing persistence yet.** The controllers reject standard BLE bonding (SMP "Pairing Not
  Supported"); they use Valve's own app-layer pairing, which isn't reverse-engineered yet. So for
  now you put them into pairing mode each session. See [docs/PROTOCOL.md](docs/PROTOCOL.md).
- Rumble/LED output from the host is accepted but not acted on.
- Generic composite (XInput + CDC), not a byte-exact 4-interface clone — great on Linux/SteamOS,
  not validated against a real Xbox console.

## Building from source

Firmware targets the **nRF Connect SDK v2.9.3** (Zephyr). The `nice_nano_v2` board files are
vendored under `firmware/boards/` (derived from ZMK) so no extra board support is needed.

```sh
# with an NCS v2.9.3 west workspace + toolchain available:
west build --no-sysbuild -s firmware -b nice_nano_v2 -d firmware/build -p always \
  -S cdc-acm-console -- \
  -DBOARD_ROOT=$PWD/firmware \
  -DCONFIG_USB_DEVICE_PID=0x028E '-DCONFIG_USB_DEVICE_PRODUCT="Controller"'
# -> firmware/build/zephyr/zephyr.uf2
```

The PID/product overrides are required because the `cdc-acm-console` snippet otherwise forces its
own PID; `xpad` needs `045E:028E` to bind as an Xbox 360 pad.

## How it works

- **BLE central, LLPM.** Uses the Nordic SoftDevice Controller with LLPM. Both controllers are
  connected **directly at a 2 ms LLPM interval** — connecting at 1 ms and later stretching to 2 ms
  makes the two links' anchor points collide and halves the combined rate. See the LLPM notes in
  [docs/PROTOCOL.md](docs/PROTOCOL.md).
- **Merge.** Each controller's latest input half is kept separately so a drop on one doesn't clear
  the other; both are combined into one 20-byte XInput report streamed at ~250 Hz.
- **USB.** A custom vendor class (interface `FF/5D/01` + the Microsoft class descriptor) is composed
  with the CDC console by the legacy Zephyr USB device stack.

## License

Apache-2.0 — see [LICENSE](LICENSE).

The prebuilt firmware image on the Releases page includes the **Nordic SoftDevice Controller**,
redistributed under Nordic Semiconductor's own license; this project's Apache-2.0 license applies to
the sources in this repository. The source tree contains none of that binary — it is pulled from the
nRF Connect SDK at build time.

## Credits

- Built on [Zephyr](https://zephyrproject.org/) / the Nordic [nRF Connect SDK](https://www.nordicsemi.com/Products/Development-software/nRF-Connect-SDK).
- The Xbox 360 USB descriptor + report format follows the writeup at
  [partsnotincluded.com](https://www.partsnotincluded.com/understanding-the-xbox-360-wired-controllers-usb-data/)
  and the in-progress upstream Zephyr Xbox 360 controller class.
