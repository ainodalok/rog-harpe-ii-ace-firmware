#!/usr/bin/env python3
"""
Unicorn ARM Cortex-M33 Emulation Tests: Boot Failsafe, DFU Verification,
HID Bounds & MRAM Storage Safety (T1..T10).

Executes real compiled ARM Thumb-2 instructions from `zephyr.elf`:
  T1: Early HW DFU failsafe (VBUS P2.3=0 + Middle P0.6=0 + DPI P0.8=0 held 50ms)
      -> enters dfu_usb_init() WITHOUT touching fa2_user MRAM
  T2: Early HW DFU failsafe rejected on battery (P2.3=1) even when Middle+DPI held
  T3: Early HW DFU failsafe debounce rejects brief glitch (< 50ms)
  T4: Crash-loop auto-DFU (count=2 + RESET_WATCHDOG + VBUS) -> enters dfu_usb_init()
      without touching fa2_user MRAM, resets count=0
  T5: Intentional reboot (count=2 + intentional_magic + RESET_SOFTWARE + VBUS)
      -> resets count=0, does NOT enter DFU
  T6: k_sys_fatal_error_handler() -> increments crash count with valid ~count,
      clears intentional_magic, calls sys_arch_reboot(1)
  T7: dfu_verify_checksum_ex() -> rejects partial 0xFF tail, rejects blank tail
      when allow_blank=false, rejects missing CBOR 0xD8 0x6B tag, accepts blank
      tail when allow_blank=true, accepts valid CBOR + sum32le image
  T8: polling_rate_apply() -> 0 bytes overwritten at &g_hid_resp_buf[64] across
      len={0, 12, 60, 64, 200}
  T9: mram_raw_write() -> misaligned cross-boundary len=10, short intra-word
      len=3, and dirty-check skipping flash_area_write when bytes are unchanged
  T10: mram_read_ble_slot_map() / mram_write_active_slot() -> preserves
       slot_bt_id[3] in bytes [1..3], and defaults cleanly to {1,2,3} on erased MRAM
"""

from __future__ import annotations

import argparse
import pathlib
import struct
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from emu_harness import (  # noqa: E402
    CRASH_MAGIC,
    DEFAULT_ELF_PATH,
    INTENTIONAL_MAGIC,
    MRAM_NV_BASE,
    P723Emu,
    RESET_POR,
    RESET_SOFTWARE,
    RESET_WATCHDOG,
    load_elf_segments,
    load_elf_symbols,
)


def run_tests(elf_path: pathlib.Path = DEFAULT_ELF_PATH) -> int:
    syms = load_elf_symbols(elf_path)
    segs = load_elf_segments(elf_path)
    print(f"[dfu_mram_safety] Loaded {len(syms)} symbols, {len(segs)} PT_LOAD segments from {elf_path.name}")

    def hook_main_checkpoints(e: P723Emu) -> None:
        e._hook_sym("dfu_usb_init", lambda: (e.events.append("dfu_usb_init"), e._stop("ENTERED_DFU")))
        e._hook_sym("mram_open_fa2_user", lambda: (e.events.append("mram_open_fa2_user"), e._stop("ENTERED_NORMAL_BOOT")))
        e._hook_sym("dbg_uart_init", lambda: (e.events.append("dbg_uart_init"), e._ret()))

    # T1: Early HW DFU Failsafe (VBUS + Middle + DPI held 50 ms)
    e = P723Emu(syms, segs)
    e.vbus_active = True
    e.mid_held = True
    e.dpi_held = True
    e.reset_cause = RESET_POR
    hook_main_checkpoints(e)
    e.call("main")
    assert e.stop_reason == "ENTERED_DFU", f"T1 failed: {e.stop_reason}, events={e.events}"
    assert "mram_open_fa2_user" not in e.events, "T1 touched fa2_user MRAM before DFU!"
    assert e.elapsed_us >= 50_000, f"T1 did not debounce 50ms: {e.elapsed_us} us"
    print(f"[PASS] T1: Early HW DFU Failsafe (VBUS + Middle + DPI 50ms -> dfu_usb_init, elapsed={e.elapsed_us}us)")

    # T2: Early HW DFU Failsafe rejected on battery (VBUS=0)
    e = P723Emu(syms, segs)
    e.vbus_active = False
    e.mid_held = True
    e.dpi_held = True
    e.reset_cause = RESET_POR
    hook_main_checkpoints(e)
    e.call("main")
    assert e.stop_reason == "ENTERED_NORMAL_BOOT", f"T2 failed: {e.stop_reason}, events={e.events}"
    assert "dfu_usb_init" not in e.events
    print("[PASS] T2: Early HW DFU Failsafe rejected on battery (Middle+DPI ignored without VBUS)")

    # T3: Early HW DFU Failsafe debounce rejects release at 20 ms
    e = P723Emu(syms, segs)
    e.vbus_active = True
    e.mid_held = True
    e.dpi_held = True
    e.release_after_us = 20_000
    e.reset_cause = RESET_POR
    hook_main_checkpoints(e)
    e.call("main")
    assert e.stop_reason == "ENTERED_NORMAL_BOOT", f"T3 failed: {e.stop_reason}, events={e.events}"
    assert "dfu_usb_init" not in e.events
    print(f"[PASS] T3: Early HW DFU Failsafe debounce rejects 20ms glitch (elapsed={e.elapsed_us}us -> normal boot)")

    # T4: Crash-loop auto-DFU (count=2 + WDT reset + VBUS -> count=3 -> DFU, count reset to 0)
    e = P723Emu(syms, segs)
    e.vbus_active = True
    e.reset_cause = RESET_WATCHDOG
    e.write_crash_ctx(CRASH_MAGIC, 2, (~2) & 0xFFFFFFFF, 0)
    hook_main_checkpoints(e)
    e.call("main")
    assert e.stop_reason == "ENTERED_DFU", f"T4 failed: {e.stop_reason}, events={e.events}"
    assert "mram_open_fa2_user" not in e.events, "T4 touched fa2_user MRAM before crash-loop DFU!"
    m, c, ic, im = e.read_crash_ctx()
    assert m == CRASH_MAGIC and c == 0 and ic == 0xFFFFFFFF, f"T4 crash ctx not reset: {(hex(m), c, hex(ic), hex(im))}"
    print("[PASS] T4: Crash-loop auto-DFU (3rd consecutive WDT crash on VBUS -> dfu_usb_init, count reset to 0)")

    # T5: Intentional reboot clears crash counter and boots normally
    e = P723Emu(syms, segs)
    e.vbus_active = True
    e.reset_cause = RESET_SOFTWARE
    e.write_crash_ctx(CRASH_MAGIC, 2, (~2) & 0xFFFFFFFF, INTENTIONAL_MAGIC)
    hook_main_checkpoints(e)
    e.call("main")
    assert e.stop_reason == "ENTERED_NORMAL_BOOT", f"T5 failed: {e.stop_reason}, events={e.events}"
    m, c, ic, im = e.read_crash_ctx()
    assert m == CRASH_MAGIC and c == 0 and ic == 0xFFFFFFFF and im == 0, f"T5 bad ctx: {(hex(m), c, hex(ic), hex(im))}"
    print("[PASS] T5: Intentional reboot magic clears crash counter & skips auto-DFU")

    # T6: k_sys_fatal_error_handler increments crash count & calls sys_arch_reboot(1)
    e = P723Emu(syms, segs)
    e.write_crash_ctx(CRASH_MAGIC, 1, (~1) & 0xFFFFFFFF, INTENTIONAL_MAGIC)
    e.call("k_sys_fatal_error_handler", r0=0, r1=0, max_insn=5_000_000)
    assert e.stop_reason == "REBOOTED" and e.reboot_arg == 1, f"T6 failed: {e.stop_reason}, arg={e.reboot_arg}"
    m, c, ic, im = e.read_crash_ctx()
    assert m == CRASH_MAGIC and c == 2 and ic == ((~2) & 0xFFFFFFFF) and im == 0, (
        f"T6 crash ctx wrong: {(hex(m), c, hex(ic), hex(im))}"
    )
    print("[PASS] T6: k_sys_fatal_error_handler() increments crash count (1->2), clears intentional_magic, reboots cold")

    # T7: dfu_verify_checksum_ex (all 5 sub-cases on 2-page 0x2000 staging)
    e = P723Emu(syms, segs)
    page0 = bytearray(b"\xD8\x6B" + b"\x11" * 0xFFE)
    page1 = bytearray(b"\x00" * 0xFFF + b"\xFF")
    e.mram_nv[0:0x2000] = page0 + page1
    rc = e.call("dfu_verify_checksum_ex", r0=0x2000, r1=1, r2=0)
    assert rc == 1, f"T7a FAILED: accepted corrupt partial-0xFF tail! rc={rc}"

    page1_blank = bytearray(b"\x00" * 0xFF0 + b"\xFF" * 0x10)
    e.mram_nv[0:0x2000] = page0 + page1_blank
    rc = e.call("dfu_verify_checksum_ex", r0=0x2000, r1=0, r2=1)
    assert rc == 1, f"T7b FAILED: accepted blank tail with allow_blank=false! rc={rc}"

    rc = e.call("dfu_verify_checksum_ex", r0=0x2000, r1=1, r2=0)
    assert rc == 0, f"T7c FAILED: rejected blank tail with allow_blank=true! rc={rc}"

    page0_nocbor = bytearray(b"\x00\x00" + b"\x22" * 0xFFE)
    sum32 = sum(struct.unpack("<1024I", page0_nocbor)) & 0xFFFFFFFF
    page1_valid = bytearray(b"\x00" * 0xFFC) + struct.pack("<I", sum32)
    e.mram_nv[0:0x2000] = page0_nocbor + page1_valid
    rc = e.call("dfu_verify_checksum_ex", r0=0x2000, r1=0, r2=1)
    assert rc == 1, f"T7d FAILED: accepted non-CBOR image with require_cbor_tag=true! rc={rc}"

    sum32_ok = sum(struct.unpack("<1024I", page0)) & 0xFFFFFFFF
    page1_ok = bytearray(b"\x00" * 0xFFC) + struct.pack("<I", sum32_ok)
    e.mram_nv[0:0x2000] = page0 + page1_ok
    rc = e.call("dfu_verify_checksum_ex", r0=0x2000, r1=0, r2=1)
    assert rc == 0, f"T7e FAILED: rejected valid CBOR + sum32le image! rc={rc}"
    print("[PASS] T7: dfu_verify_checksum_ex() passed all 5 sub-cases (partial-FF, CBOR & blank gates)")

    # T8: polling_rate_apply() 4-byte BSS overflow eliminated
    e = P723Emu(syms, segs)
    resp_addr = syms["g_hid_resp_buf"]
    canary_addr = resp_addr + 64
    e.mu.mem_write(syms["g_conn_mode"], struct.pack("<I", 4))
    src_buf = 0x2302D000
    e.mu.mem_write(src_buf, bytes(range(64)))
    for test_len in (0, 12, 60, 64, 200):
        e.mu.mem_write(canary_addr, struct.pack("<II", 0xA5A5A5A5, 0x5A5A5A5A))
        e.call("polling_rate_apply", r0=0x12, r1=0x03, r2=0x0001, r3=src_buf, stack_args=(test_len,))
        c0, c1 = struct.unpack("<II", bytes(e.mu.mem_read(canary_addr, 8)))
        assert c0 == 0xA5A5A5A5 and c1 == 0x5A5A5A5A, (
            f"T8 FAILED: BSS overflow at len={test_len}! canary=({hex(c0)}, {hex(c1)})"
        )
    print("[PASS] T8: polling_rate_apply() 0-byte overflow across len={0,12,60,64,200} (canary intact)")

    # T9: mram_raw_write() misaligned cross-boundary + short write + dirty-check
    e = P723Emu(syms, segs)
    base_test_addr = 0x0E1A4000
    nv_off = base_test_addr - MRAM_NV_BASE
    e.mram_nv[nv_off : nv_off + 32] = bytes([0xAA] * 32)
    src_buf = 0x2302D100

    patch_a = bytes([0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19])
    e.mu.mem_write(src_buf, patch_a)
    rc = e.call("mram_raw_write", r0=base_test_addr + 12, r1=src_buf, r2=10)
    assert rc == 0, f"T9a rc={rc}"
    expected_a = bytes([0xAA] * 12) + patch_a + bytes([0xAA] * 10)
    actual_a = bytes(e.mram_nv[nv_off : nv_off + 32])
    assert actual_a == expected_a, f"T9a mismatch: exp={expected_a.hex()} got={actual_a.hex()}"

    patch_b = bytes([0xDE, 0xAD, 0xBE])
    e.mu.mem_write(src_buf, patch_b)
    rc = e.call("mram_raw_write", r0=base_test_addr + 4, r1=src_buf, r2=3)
    assert rc == 0, f"T9b rc={rc}"
    expected_b = bytes([0xAA] * 4) + patch_b + bytes([0xAA] * 5) + patch_a + bytes([0xAA] * 10)
    actual_b = bytes(e.mram_nv[nv_off : nv_off + 32])
    assert actual_b == expected_b, f"T9b mismatch: exp={expected_b.hex()} got={actual_b.hex()}"

    before_writes = e.flash_write_count
    rc = e.call("mram_raw_write", r0=base_test_addr + 4, r1=src_buf, r2=3)
    assert rc == 0 and e.flash_write_count == before_writes, (
        f"T9c dirty-check failed: writes {before_writes} -> {e.flash_write_count}"
    )
    print("[PASS] T9: mram_raw_write() passed cross-boundary len=10, short len=3, and 0-write dirty-check")

    # T10: mram_read_ble_slot_map / mram_write_active_slot preservation
    e = P723Emu(syms, segs)
    out_slot = 0x2302D200
    out_ids = 0x2302D210
    e.call("mram_read_ble_slot_map", r0=out_slot, r1=out_ids)
    slot0 = e.mu.mem_read(out_slot, 1)[0]
    ids0 = list(e.mu.mem_read(out_ids, 3))
    assert slot0 == 0 and ids0 == [1, 2, 3], f"T10a failed: slot={slot0}, ids={ids0}"

    e.mu.mem_write(out_ids, bytes([4, 2, 1]))
    assert e.call("mram_write_ble_slot_map", r0=1, r1=out_ids) == 0
    e.mu.mem_write(out_slot, bytes([2]))
    assert e.call("mram_write_active_slot", r0=out_slot) == 0
    e.mu.mem_write(out_slot, bytes([0xEE]))
    e.mu.mem_write(out_ids, bytes([0xEE, 0xEE, 0xEE]))
    e.call("mram_read_ble_slot_map", r0=out_slot, r1=out_ids)
    slot1 = e.mu.mem_read(out_slot, 1)[0]
    ids1 = list(e.mu.mem_read(out_ids, 3))
    assert slot1 == 2 and ids1 == [4, 2, 1], f"T10b failed: slot={slot1}, ids={ids1}"
    print("[PASS] T10: mram_read/write_ble_slot_map & mram_write_active_slot preserve {4,2,1} and default to {1,2,3}")

    return 10


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=pathlib.Path, default=DEFAULT_ELF_PATH)
    args = ap.parse_args()
    passed = run_tests(args.elf)
    print(f"\nALL {passed}/{passed} DFU & MRAM SAFETY TESTS PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
