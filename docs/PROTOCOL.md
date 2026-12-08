# Steam Frame controller BLE protocol

Reverse-engineered notes on how the Steam Frame controllers talk to their host over Bluetooth LE,
as used by framepad. Everything here is factual observation (UUIDs, byte layouts) gathered by
connecting to a controller with a standard BLE central and decoding the stream — it is provided for
interoperability.

The Frame's own radio (codename "Roy") is a Zephyr / nRF Connect SDK BLE **central** using the
Nordic SoftDevice Controller with LLPM; the controllers are BLE **peripherals**. framepad
reimplements the central side.

## Advertising

A controller in pairing mode advertises connectable, undirected:

- **Name:** `Frame Controller` (GAP name over the connection reads `Roy Controller`).
- **Service UUID:** `75c276c3-8f97-20bc-a143-b354244886d4` (the Valve data service).
- **Manufacturer data:** company `0x055D` (Valve), payload `04 00 00 00 00` where the **first byte is
  the role**: `0x04` = right, `0x05` = left.

Once paired to a host it instead uses **directed advertising** to that host's address on wake (no
service UUID, no manufacturer data) — see [Pairing](#pairing).

## GATT

| | |
|---|---|
| Service | `75c276c3-8f97-20bc-a143-b354244886d4` |
| Report characteristic | `d3d46a35-4394-e9aa-5a43-e7921120aaed` `[read, write, notify]` |

Subscribe to notifications on the report characteristic (write `0x0001` to its CCCD). That single
characteristic carries the entire input/sensor stream. No encryption is required to subscribe.

> To fit the 24-byte IMU notification, raise the ATT MTU after connecting (an exchange-MTU to ~247).
> At the default 23-byte MTU only the small input reports get through and the IMU is silently
> dropped.

## Report stream

Notifications carry a stream of **`[type][len][payload]`** messages. Message boundaries do **not**
align to notification boundaries — concatenate incoming notifications and parse messages out of the
running buffer.

| type | len | meaning |
|---|---|---|
| `0x14` | 8 | input state (buttons + sticks + triggers) |
| `0x1e` | 22 | IMU (accelerometer + gyroscope + timestamp), ~220 Hz |
| `0x03` | 6 | frame header (timestamp + sequence) |
| `0x19` | 14 | second sensor (timing / mag?) |
| `0x23` / `0x24` / `0x09` | 3 / 1 / var | housekeeping / console text |

### `0x14` — input state (8 bytes)

Both controllers share one bitmap layout; the same bits mean different things on left vs right.

```
offset  size  field
0       1     buttons byte 0
1       1     buttons byte 1
2       2     stick X, int16 LE  (left = negative, right = positive)
4       2     stick Y, int16 LE  (raw; positive = up)
6       1     grip,    uint8  0..255
7       1     trigger, uint8  0..255
```

Buttons, byte 0:

| bit | right controller | left controller |
|---|---|---|
| `0x01` | A | D-pad down |
| `0x02` | B | D-pad right |
| `0x04` | X | D-pad left |
| `0x08` | Y | D-pad up |
| `0x20` | bumper (RB) | bumper (LB) |
| `0x40` | stick click (R3) | stick click (L3) |
| `0x80` | trigger click | trigger click |

Buttons, byte 1 (both): `0x01` = Steam, `0x02` = Menu (right) / View (left).

### `0x1e` — IMU (22 bytes)

```
offset  size  field
0       3     accel X, int24 LE   (~16670 counts/g)
3       3     accel Y, int24 LE
6       3     accel Z, int24 LE
9       3     gyro  X, int24 LE   (pitch)
12      3     gyro  Y, int24 LE   (roll)
15      3     gyro  Z, int24 LE   (yaw)
18      4     timestamp, uint32 LE
```

## LLPM multi-controller scheduling

To host two controllers at full rate on one radio, both connections must use the Nordic LLPM
proprietary connection interval. The important gotcha:

- The 1 ms LLPM interval only works for a **single** connection; for two, use **2 ms** each.
- **Establish both connections *directly* at 2 ms.** Connecting at 1 ms and later stretching both to
  2 ms (via the vendor HCI conn-update) leaves the two links' anchor points overlapping — they fire
  together every interval and collide, dropping the **combined** rate *below* a single controller.
  Connecting at 2 ms from the start lets the controller space the anchors ~1 ms apart.

Interval readback: the LLPM intervals report as the raw proprietary values `0x0D01` = 1 ms,
`0x0D02` = 2 ms — not standard 1.25 ms units.

## Pairing

Not yet reverse-engineered. What is known:

- The controllers **refuse standard BLE SMP pairing** (pairing fails with peer reason `0x05`,
  "Pairing Not Supported"). So there is no standard bond and no persistence via normal BLE means.
- The Frame's Roy firmware implements an **app-layer pairing handshake**
  (`wireless_control_handle_pair_response`) and keeps a **MAC table in flash NVS** (`valve_fs_nvs`).
  After this handshake the controller directed-advertises to that host and reconnects on wake.
- Because SMP is not used, there is no IRK and therefore no private/rotating addresses — the
  directed-advertising target is a fixed, in-the-clear address.

framepad does not implement this handshake yet, so controllers must be put into pairing mode each
session. Reverse-engineering the pair request/response (e.g. by sniffing the Frame pairing a
controller) is the path to persistence.
