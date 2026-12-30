#!/usr/bin/env python3
"""
100% READ-ONLY factory data backup & diagnostic probe for
ASUS ROG Harpe II Ace (P723).

Reads and saves to a local JSON file (NEVER writes to MRAM or flash):
  - Serial Number (FA 0E 01)
  - Hardware ID (FA 0E 04)
  - Factory Block (FA 0F 01)
  - Battery ADC Calibration (FA 03 09)
  - Sensor CPI X/Y Calibration (FA 0C 03 / FA 0C 04)
  - 2.4 GHz SpeedNova RF Pairing Block + checksum16 audit (FA 20 02 "READ")
  - Live Battery %, mV & P2.2 charger STAT pin (FA 30 01)
  - Device Info, BT MACs & SDFW Version (FA 04 00 / 01 / 0B)

Platform: Windows (via Win32 HID in tools/p723_hid.py).
"""

from __future__ import annotations

import argparse
import datetime
import json
import pathlib
import struct
import sys
import time
from typing import List, Optional

TOOLS_DIR = pathlib.Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))
from p723_hid import P723HidDevice  # noqa: E402


def checksum16_sum(data: bytes) -> int:
    return sum(data) & 0xFFFF


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Read-only backup of factory SN, calibration, and RF pairing data."
    )
    ap.add_argument(
        "--out",
        type=pathlib.Path,
        default=REPO_ROOT / "backups" / "p723_factory_backup.json",
        help="Destination JSON path (default: backups/p723_factory_backup.json)",
    )
    args = ap.parse_args(argv)

    try:
        dev = P723HidDevice()
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    out = {
        "timestamp": datetime.datetime.now().isoformat(),
        "read_only": True,
    }
    with dev:
        try:
            # Unlock RAM-only diagnostic flag (cleared in finally)
            dev.unlock_diag()
            time.sleep(0.05)

            # 1. Device info & SDFW version
            r_info = dev.xfer(bytes([0xFA, 0x04, 0x00, 0x00]))
            r_sdfw = dev.xfer(bytes([0xFA, 0x04, 0x0B, 0x00]))
            out["device_info_hex"] = r_info[4:20].hex()
            out["sdfw_version_raw_hex"] = r_sdfw[4:8].hex()

            # 2. Factory SN (FA 0E 01) & HWID (FA 0E 04) & Factory block (FA 0F 01)
            r_sn = dev.xfer(bytes([0xFA, 0x0E, 0x01, 0x00]))
            r_hwid = dev.xfer(bytes([0xFA, 0x0E, 0x04, 0x00]))
            r_fact = dev.xfer(bytes([0xFA, 0x0F, 0x01, 0x00]))
            sn_raw = r_sn[4:18]
            hwid_raw = r_hwid[4:18]
            out["sn_hex"] = sn_raw.hex()
            out["sn_ascii"] = sn_raw[:12].decode("ascii", errors="replace").rstrip("\x00\xff")
            out["hwid_hex"] = hwid_raw.hex()
            out["hwid_ascii"] = hwid_raw[:12].decode("ascii", errors="replace").rstrip("\x00\xff")
            out["factory_block_hex"] = r_fact[4:8].hex()

            # 3. Battery ADC Cal (FA 03 09) & CPI Cal X/Y (FA 0C 03 / 04)
            r_adc = dev.xfer(bytes([0xFA, 0x03, 0x09, 0x00]))
            r_cpix = dev.xfer(bytes([0xFA, 0x0C, 0x03, 0x00]))
            r_cpiy = dev.xfer(bytes([0xFA, 0x0C, 0x04, 0x00]))
            adc_cal = struct.unpack_from("<H", r_adc, 4)[0]
            cpi_x = struct.unpack_from("<H", r_cpix, 4)[0]
            cpi_y = struct.unpack_from("<H", r_cpiy, 4)[0]
            out["batt_adc_cal"] = adc_cal
            out["cpi_cal_x"] = cpi_x
            out["cpi_cal_y"] = cpi_y

            # 4. Live Battery %, mV, P2.2 charger STAT pin (FA 30 01)
            r_batt = dev.xfer(bytes([0xFA, 0x30, 0x01, 0x00]))
            batt_pct = r_batt[4]
            batt_mv = struct.unpack_from("<H", r_batt, 5)[0]
            p2_2 = r_batt[7]
            out["live_batt"] = {
                "pct": batt_pct,
                "mv": batt_mv,
                "p2_2_stat": p2_2,
                "raw_hex": r_batt[:12].hex(),
            }

            # 5. BT MACs (FA 04 01 <0..3>)
            bt_macs = {}
            for s in (0, 1, 2, 3):
                rm = dev.xfer(bytes([0xFA, 0x04, 0x01, 0x00, s]))
                bt_macs[f"slot_{s}"] = rm[4:10].hex()
            out["bt_macs"] = bt_macs

            # 6. 2.4 GHz SpeedNova RF Pairing Block (FA 20 02 "READ")
            r_rf = dev.xfer(bytes([0xFA, 0x20, 0x02, 0x00]) + b"READ")
            rf_blob = r_rf[4:52]
            calc_csum = checksum16_sum(rf_blob[:0x2C])
            stored_csum = struct.unpack_from("<H", rf_blob, 0x2C)[0]
            out["rf_pair_48b_hex"] = rf_blob.hex()
            out["rf_pair_audit"] = {
                "paired_byte": rf_blob[0],
                "ch_seed": rf_blob[1] if len(rf_blob) > 1 else None,
                "calc_checksum16": f"0x{calc_csum:04X}",
                "stored_checksum16": f"0x{stored_csum:04X}",
                "checksum_matches": (calc_csum == stored_csum),
            }

            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(out, indent=2), encoding="utf-8")

            print(f"SAVED READ-ONLY FACTORY BACKUP -> {args.out}")
            print(f"  SN            : {out['sn_ascii']} (raw={out['sn_hex']})")
            print(f"  HWID          : {out['hwid_ascii']} (raw={out['hwid_hex']})")
            print(f"  Factory 4B    : {out['factory_block_hex']}")
            print(f"  Batt ADC Cal  : {adc_cal} (0x{adc_cal:04X}, default=512)")
            print(f"  CPI Cal X / Y : {cpi_x} / {cpi_y}")
            print(f"  Live Battery  : {batt_pct}%, {batt_mv} mV, P2.2(STAT)={p2_2}")
            print(f"  SDFW Version  : {out['sdfw_version_raw_hex']}")
            print(f"  BT MACs       : {bt_macs}")
            print(
                f"  RF Pair Audit : paired={rf_blob[0]}, calc_csum=0x{calc_csum:04X}, "
                f"stored_csum=0x{stored_csum:04X}, MATCH={calc_csum == stored_csum}"
            )
            print("\n" + "=" * 76)
            print("WARNING: NEVER SHARE THIS BACKUP JSON PUBLICLY OR COMMIT IT TO GIT!")
            print("It contains your mouse's unique Serial Number, Hardware ID, Bluetooth MACs,")
            print("and 2.4 GHz SpeedNova RF pairing block. Keep it stored privately offline.")
            print("=" * 76)
        finally:
            dev.lock_diag()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
