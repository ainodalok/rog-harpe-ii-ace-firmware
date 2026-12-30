#!/usr/bin/env python3
"""
Standalone Bluetooth slot wipe / stock BT bootloop rescue tool for
ASUS ROG Harpe II Ace (P723).

Sends factory diagnostic command `FA 20 00 00 02` over USB HID (VID 0x0B05,
PID 0x1C69, UsagePage 0xFF01) to erase Bluetooth pairing slots and reset
active_slot=0. NEVER touches Serial Number, sensor/battery calibration, or
2.4 GHz SpeedNova dongle pairing.

Platform: Windows (via Win32 HID in tools/p723_hid.py).
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import time
from typing import Dict, List, Optional

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from p723_hid import P723HidDevice  # noqa: E402


def snapshot(dev: P723HidDevice) -> Dict[str, bytes]:
    queries = [
        ("dev_info", bytes([0xFA, 0x04, 0x00, 0x00])),
        ("rf_cal", bytes([0xFA, 0x20, 0x02, 0x00]) + b"READ"),
        ("mac_cur", bytes([0xFA, 0x04, 0x01, 0x00, 0x00])),
        ("mac_s1", bytes([0xFA, 0x04, 0x01, 0x00, 0x01])),
        ("mac_s2", bytes([0xFA, 0x04, 0x01, 0x00, 0x02])),
        ("mac_s3", bytes([0xFA, 0x04, 0x01, 0x00, 0x03])),
        ("k1_s1", bytes([0xFA, 0x04, 0x04, 0x00, 0x01])),
        ("k1_s2", bytes([0xFA, 0x04, 0x04, 0x00, 0x02])),
        ("k1_s3", bytes([0xFA, 0x04, 0x04, 0x00, 0x03])),
        ("k2_s1", bytes([0xFA, 0x04, 0x0A, 0x00, 0x01])),
        ("k2_s2", bytes([0xFA, 0x04, 0x0A, 0x00, 0x02])),
        ("k2_s3", bytes([0xFA, 0x04, 0x0A, 0x00, 0x03])),
    ]
    res: Dict[str, bytes] = {}
    for name, pkt in queries:
        res[name] = dev.xfer(pkt)
        time.sleep(0.05)
    return res


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Wipe Bluetooth pairing slots (FA 20 00 00 02) without touching SN, cal, or 2.4 GHz pairing."
    )
    ap.add_argument(
        "--yes",
        action="store_true",
        help="Skip interactive confirmation prompt",
    )
    args = ap.parse_args(argv)

    print("ROG Harpe II Ace (P723) — Bluetooth Slot Wipe / Bootloop Rescue")
    print("This command erases all Bluetooth pairing slots (slots 1..3) and resets active_slot=0.")
    print("Factory SN, sensor/battery calibration, and 2.4 GHz dongle pairing are NOT modified.")

    if not args.yes:
        reply = input("\nType WIPE to continue: ").strip()
        if reply != "WIPE":
            print("Aborted — no changes were written to the mouse.")
            return 1

    with P723HidDevice() as dev:
        print(f"Opened mouse: {dev.path}")
        try:
            r_unlock = dev.unlock_diag()
            print(f"Unlock FA 00 D3 A5 -> {r_unlock[:16].hex()}")
            time.sleep(0.05)

            before = snapshot(dev)
            print("\n=== BEFORE WIPE ===")
            for k, v in before.items():
                print(f"  {k:10s}: {v[:24].hex()}")

            print("\n=== EXECUTING FA 20 00 00 02 (Wipe BT slots + reset active_slot=0) ===")
            r_wipe = dev.xfer(bytes([0xFA, 0x20, 0x00, 0x00, 0x02]), timeout_ms=3000)
            print(f"  FA 20 00 00 02 -> {r_wipe[:16].hex()}")
            time.sleep(0.25)

            after = snapshot(dev)
            print("\n=== AFTER WIPE ===")
            for k, v in after.items():
                print(f"  {k:10s}: {v[:24].hex()}")

            print("\n=== INTEGRITY CHECKS ===")
            print(f"  dev_info identical : {before['dev_info'] == after['dev_info']}")
            print(f"  rf_cal   identical : {before['rf_cal'] == after['rf_cal']}")
            all_wiped = all(
                after[k][4:10] == b"\x00" * 6
                for k in ("mac_cur", "mac_s1", "mac_s2", "mac_s3")
            )
            keys_wiped = all(
                after[k][4:20] == b"\x00" * 16
                for k in ("k1_s1", "k1_s2", "k1_s3", "k2_s1", "k2_s2", "k2_s3")
            )
            print(f"  all BT MACs wiped  : {all_wiped}")
            print(f"  all BT keys wiped  : {keys_wiped}")
        finally:
            r_lock = dev.lock_diag()
            print(f"\nRe-lock FA 00 00 00 -> {r_lock[:16].hex()}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
