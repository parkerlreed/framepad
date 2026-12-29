#!/bin/bash
# Flash a framepad .uf2 to the nice!nano via the 1200-baud DFU "touch" (no GND-short, no button).
#
# Usage: ./flash.sh [path-to.uf2]
#   defaults to ./framepad.uf2 (download it from the GitHub Releases page), else the local build at
#   firmware/build/zephyr/zephyr.uf2.
#
# The dongle must be running framepad (so its CDC port exists) OR already in the UF2 bootloader
# (the NICENANO drive). From the bootloader you can also just drag the .uf2 onto the drive manually.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
UF2="${1:-$HERE/framepad.uf2}"
[ -f "$UF2" ] || UF2="$HERE/firmware/build/zephyr/zephyr.uf2"
[ -f "$UF2" ] || { echo "no .uf2 found (pass one as \$1, or download framepad.uf2 from Releases)"; exit 1; }

# 1200-baud touch on the running firmware's CDC port to drop it into the bootloader.
PORT=$(python3 -c "from serial.tools import list_ports; print(next((p.device for p in list_ports.comports() if p.vid in (0x2fe3,0x045e,0x2e8a)),''))" 2>/dev/null || true)
if [ -n "$PORT" ]; then
  echo "1200-baud touch on $PORT ..."
  python3 -c "import serial; serial.Serial('$PORT',1200).close()" 2>/dev/null || true
  sleep 2
fi

# find + mount the NICENANO bootloader drive and copy.
for i in $(seq 1 12); do
  BLK=$(lsblk -o NAME,LABEL 2>/dev/null | awk '/NICENANO/{print "/dev/"$1}' | head -1)
  [ -n "$BLK" ] && break
  sleep 1
done
[ -n "$BLK" ] || { echo "no NICENANO bootloader drive appeared (double-tap RESET to force it)"; exit 1; }
udisksctl mount -b "$BLK" >/dev/null 2>&1 || true
sleep 1
DRIVE=$(ls -d /run/media/*/NICENANO 2>/dev/null | head -1)
[ -n "$DRIVE" ] || { echo "mount failed"; exit 1; }
cp "$UF2" "$DRIVE/" && sync && echo "flashed $(basename "$UF2") to $DRIVE"
