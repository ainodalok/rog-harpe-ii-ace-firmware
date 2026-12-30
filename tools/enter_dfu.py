#!/usr/bin/env python3
"""
Reboot a wired ASUS ROG Harpe II Ace (VID 0x0B05, PID 0x1C69) cleanly into
the USB DFU bootloader (PID 0x1C6A) by sending `7B AA "ASUS" AA`.

Useful before flashing a firmware image with ASUS's official updater tool.
Platform: Windows (via Win32 HID in tools/p723_hid.py).
"""

from __future__ import annotations

import argparse
import pathlib
import sys
from typing import List, Optional

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from p723_hid import P723HidDevice  # noqa: E402

DFU_ENTER_CMD = bytes([0x7B, 0xAA]) + b"ASUS" + bytes([0xAA])


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Reboot wired ROG Harpe II Ace (0x1C69) into USB DFU bootloader (0x1C6A)."
    )
    ap.add_argument(
        "--yes",
        action="store_true",
        help="Skip interactive confirmation prompt",
    )
    args = ap.parse_args(argv)

    print("ROG Harpe II Ace (P723) — Enter USB DFU Bootloader (0x1C6A)")
    print("The mouse will temporarily disconnect from USB and re-enumerate as PID 0x1C6A.")

    if not args.yes:
        reply = input("\nType DFU to continue: ").strip()
        if reply != "DFU":
            print("Aborted — mouse remains in normal operating mode.")
            return 1

    try:
        with P723HidDevice() as dev:
            print(f"Opened mouse: {dev.path}")
            dev.write(DFU_ENTER_CMD)
            print("Sent 7B AA 'ASUS' AA — mouse is rebooting into USB DFU mode (0B05:1C6A).")
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
