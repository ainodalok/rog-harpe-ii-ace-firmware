#!/usr/bin/env python3
"""
100% READ-ONLY live sensor register, battery, and Bluetooth slot diagnostic
probe for ASUS ROG Harpe II Ace (P723).

Reads (without modifying MRAM or configuration):
  - BT slot MAC addresses (FA 04 01 <0..3>)
  - Live battery %, mV, and charger STAT pin P2.2 (FA 30 01)
  - PixArt AimPoint Pro sensor registers via diagnostic readback (FA 0C 09):
      0x00 Product_ID, 0x01 Revision_ID, 0x5F Inv_Product_ID, 0x07 SQUAL

Platform: Windows (via Win32 HID in tools/p723_hid.py).
"""

from __future__ import annotations

import pathlib
import struct
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from p723_hid import P723HidDevice  # noqa: E402


def main() -> int:
    try:
        dev = P723HidDevice()
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    with dev:
        try:
            dev.unlock_diag()
            time.sleep(0.05)

            for s in (0, 1, 2, 3):
                r = dev.xfer(bytes([0xFA, 0x04, 0x01, 0x00, s]))
                print(f"BT MAC slot {s}: {r[4:10].hex()}")

            r30 = dev.xfer(bytes([0xFA, 0x30, 0x01, 0x00]))
            batt_pct = r30[4]
            batt_mv = struct.unpack_from("<H", r30, 5)[0]
            stat_pin = r30[7]
            print(
                f"Battery/Charger (FA 30 01): {batt_pct}%, {batt_mv} mV, "
                f"P2.2(STAT)={stat_pin}  (raw={r30[:10].hex()})"
            )

            # Enable read-only sensor register probe, query registers, then restore normal polling
            dev.xfer(bytes([0xFA, 0x0C, 0x07, 0x00, 0x01]))
            time.sleep(0.05)
            try:
                for reg, name in (
                    (0x00, "Product_ID"),
                    (0x01, "Revision_ID"),
                    (0x5F, "Inv_Product_ID"),
                    (0x07, "SQUAL"),
                ):
                    rs = dev.xfer(bytes([0xFA, 0x0C, 0x09, 0x00, reg]))
                    print(
                        f"Sensor Reg 0x{reg:02X} ({name:14s}): 0x{rs[5]:02X}  "
                        f"(raw={rs[:8].hex()})"
                    )
            finally:
                dev.xfer(bytes([0xFA, 0x0C, 0x07, 0x00, 0x00]))
        finally:
            dev.lock_diag()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
