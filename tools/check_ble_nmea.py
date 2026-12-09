#!/usr/bin/env python3
"""Reads the beacon's NMEA stream over Bluetooth LE, as a navigation app does,
and checks what arrives: checksums, which sentences, how often, and whether
the fields make sense.

Needs bleak (pip install bleak). No pairing and no button press: the stream is
open to anyone in range, see README.

    python check_ble_nmea.py [seconds] [name prefix]
"""
import asyncio
import sys
import time

from bleak import BleakClient, BleakScanner

NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"      # beacon -> app


def checksum_ok(sentence):
    if not sentence.startswith("$") or "*" not in sentence:
        return False
    body, _, given = sentence[1:].partition("*")
    value = 0
    for ch in body:
        value ^= ord(ch)
    return given[:2].upper() == "%02X" % value


async def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    prefix = sys.argv[2] if len(sys.argv) > 2 else "BreezedudeBeacon-"

    print("scanning for %s* ..." % prefix)
    device = await BleakScanner.find_device_by_filter(
        lambda d, adv: bool((d.name or adv.local_name or "").startswith(prefix)), timeout=20)
    if device is None:
        sys.exit("no beacon found")
    print("found", device.name, device.address)

    lines, chunks = [], []
    pending = bytearray()

    def on_data(_, data):
        now = time.time()
        chunks.append((now, len(data)))
        pending.extend(data)
        while b"\n" in pending:
            raw, _, rest = bytes(pending).partition(b"\n")
            pending[:] = rest
            lines.append((now, raw.decode("ascii", "replace").strip()))

    async with BleakClient(device) as client:
        print("connected, MTU", client.mtu_size)
        await client.start_notify(NUS_TX, on_data)
        await asyncio.sleep(seconds)
        await client.stop_notify(NUS_TX)

    kinds, bad, times = {}, [], {}
    for stamp, line in lines:
        if not line:
            continue
        if not checksum_ok(line):
            bad.append(line)
            continue
        kind = line[1:6] if line.startswith("$P") else line[3:6]
        kind = line.split(",")[0][1:] if line.startswith("$P") else kind
        kinds.setdefault(kind, []).append(line)
        times.setdefault(kind, []).append(stamp)

    print("\n%d notifications, %d sentences in %.0f s, largest notification %d bytes"
          % (len(chunks), len(lines), seconds, max((n for _, n in chunks), default=0)))
    print("damaged or without checksum: %d" % len(bad))
    for line in bad[:5]:
        print("   ", repr(line))
    for kind in sorted(kinds):
        stamps = times[kind]
        gaps = [b - a for a, b in zip(stamps, stamps[1:])]
        rate = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0
        print("%-7s n=%3d  %.2f per second, longest gap %.2f s"
              % (kind, len(stamps), rate, max(gaps, default=0.0)))
        if len(stamps) <= 12:
            for line in kinds[kind]:
                print("   ", line)
        else:
            print("    first:", kinds[kind][0])
            print("    last: ", kinds[kind][-1])

    # The fix times a navigation app sees: whole seconds, one apart.
    stamps = []
    for line in kinds.get("GGA", []):
        field = line.split(",")[1]
        if len(field) >= 6:
            stamps.append(int(field[0:2]) * 3600 + int(field[2:4]) * 60 + float(field[4:]))
    if stamps:
        steps = sorted(set(round(b - a, 2) for a, b in zip(stamps, stamps[1:])))
        whole = all(abs(s - round(s)) < 0.005 for s in stamps)
        print("GGA fix times: on the full second %s, steps between them %s s" % (whole, steps))


if __name__ == "__main__":
    asyncio.run(main())
