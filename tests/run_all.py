#!/usr/bin/env python3
"""
Run the full 26-test Unicorn ARM Cortex-M33 firmware verification suite
against a compiled P723 cpurad `zephyr.elf`.
"""

from __future__ import annotations

import argparse
import pathlib
import sys
from typing import List, Optional

TESTS_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(TESTS_DIR))

from emu_harness import DEFAULT_ELF_PATH  # noqa: E402
import test_dfu_mram_safety  # noqa: E402
import test_scroll_pm_scheduler  # noqa: E402
import test_sensor_rf_ble  # noqa: E402


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Run all 26 Unicorn ARM Cortex-M33 firmware emulation tests."
    )
    ap.add_argument(
        "--elf",
        type=pathlib.Path,
        default=DEFAULT_ELF_PATH,
        help="Path to compiled cpurad zephyr.elf (default: build/custom/cpurad/zephyr/zephyr.elf)",
    )
    args = ap.parse_args(argv)
    elf_path = args.elf.resolve()
    if not elf_path.is_file():
        print(f"ERROR: ELF binary not found: {elf_path}", file=sys.stderr)
        print("Build first with: python scripts/build.py --target custom", file=sys.stderr)
        return 1

    total = 0
    total += test_dfu_mram_safety.run_tests(elf_path)
    total += test_sensor_rf_ble.run_tests(elf_path)
    total += test_scroll_pm_scheduler.run_tests(elf_path)

    print(f"\n==================================================================")
    print(f"ALL {total}/26 UNICORN ARM CORTEX-M33 EMULATION TESTS PASSED!")
    print(f"==================================================================")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
