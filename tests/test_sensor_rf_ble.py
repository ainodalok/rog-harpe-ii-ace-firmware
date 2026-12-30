#!/usr/bin/env python3
"""
Unicorn ARM Cortex-M33 Emulation Tests: Sensor Fixed-Point Math, Battery ADC,
Smart Auto-USB Hotplug & BLE Bond Manager (S1..S8).

Executes real compiled ARM Thumb-2 instructions from `zephyr.elf`:
  S1: sensor_set_dpi_xy() + sensor_poll_scale_xy() int64_t Q4.28 scaling
      - Precision & symmetry across DPI 50..42000 with synthetic CPI cal (30500, 30800)
      - Extreme +/-30000 flicks saturate cleanly without int32 sign-flip overflow
      - (motion & 0x80) == 0 falls through to g_sensor_idle_zero_cnt++ (sleep preserved)
  S2: sensor_accel_scale() uint32_t rewrite
      - Zero div-by-0 on hi_lvl=0/lo_lvl=0, monotonic scaling (no 16x mid-zone drop),
        exact sign symmetry for +/- deltas
  S3: batt_read_mv() integer math matches stock double formula within <= 1 mV
  S4: crc16_calc() matches stock profile checksum bit-for-bit on even lengths and
      safely handles odd lengths without OOB overread
  S5: profiles_sub_2300063c() RAM isqrt32 exact distance & INT16_MIN safety
  S6: Smart Auto-USB in main() (2.4 GHz + VBUS):
      - Host detected -> g_conn_mode=USB, no double init, no RF
      - Dumb wall charger -> g_conn_mode=RF, g_rf_on_dumb_charger=1
  S7: mode_sw_pullup_opt() seamless VBUS hotplug:
      - BLE + VBUS toggle -> live VBUS update, ZERO reboot
      - RF on dumb charger + VBUS 1->0 -> live VBUS clear, ZERO reboot
      - RF + VBUS 0->1 -> intentional reboot into Smart Auto-USB probe
      - USB (slider in RF) + VBUS 1->0 -> intentional reboot back to 2.4 GHz
  S8: ble_bond_deleted_cb() immediately clears g_bt_bonded_flags[id] and queues MAC reset
"""

from __future__ import annotations

import argparse
import pathlib
import struct
import sys
from typing import Tuple

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from emu_harness import (  # noqa: E402
    DEFAULT_ELF_PATH,
    INTENTIONAL_MAGIC,
    P723Emu,
    RESET_POR,
    load_elf_segments,
    load_elf_symbols,
)
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ  # noqa: E402


def stock_profile_checksum(slot_idx: int, data: bytes) -> int:
    total = (slot_idx + 1) & 0x0F
    for i in range(0, len(data) - (len(data) & 1), 2):
        total = (total + struct.unpack_from("<H", data, i)[0]) & 0xFFFF
    return total


def run_tests(elf_path: pathlib.Path = DEFAULT_ELF_PATH) -> int:
    syms = load_elf_symbols(elf_path)
    segs = load_elf_segments(elf_path)
    print(f"[sensor_rf_ble] Loaded {len(syms)} symbols, {len(segs)} PT_LOAD segments from {elf_path.name}")

    # S1: int64_t Q4.28 DPI scaling (precision, symmetry, extreme flick, sleep)
    e = P723Emu(syms, segs)
    cyc = [1000]

    def tick_cyc() -> None:
        cyc[0] += 10
        e._ret(cyc[0])

    e._hook_sym("sys_clock_cycle_get_32", tick_cyc)
    e._hook_sym("sensor_drain_async_burst", lambda: e._ret())
    e._hook_sym("sensor_spi_pwr_ctrl", lambda: e._ret())
    e._hook_sym("sensor_write_reg", lambda: e._ret())
    e._hook_sym("sensor_read_reg", lambda: e._ret(0x00))
    e._hook_sym("sensor_set_mode_cg", lambda: e._ret())
    e._hook_sym("sensor_set_mode_hp", lambda: e._ret())
    e._hook_sym("spim131_is_busy", lambda: e._ret(0))
    e._hook_sym("spim131_xfer_rx_active", lambda: e._ret(0))

    # Synthetic factory CPI calibration values (30500, 30800)
    e.mu.mem_write(syms["g_cpi_cal_x"], struct.pack("<I", 30500))
    e.mu.mem_write(syms["g_cpi_cal_y"], struct.pack("<I", 30800))
    e.mu.mem_write(syms["g_sensor_flags"], struct.pack("<I", 0x11))  # READY | PID53
    e.mu.mem_write(syms["g_poll_rate_idx"], struct.pack("<I", 0))    # 8 kHz
    e.mu.mem_write(syms["g_poll_rate_shift"], struct.pack("<I", 0))
    if "g_poll_step_8k" in syms:
        e.mu.mem_write(syms["g_poll_step_8k"], struct.pack("<I", 1))
    e.mu.mem_write(syms["g_sensor_spi_en"], bytes([1]))
    e.mu.mem_write(syms["g_sensor_active_cnt"], struct.pack("<I", 1))

    for dpi_idx in (1, 16, 64, 840):
        e.call("sensor_set_dpi_xy", r0=dpi_idx, r1=dpi_idx)
        sx_q28 = struct.unpack("<q", bytes(e.mu.mem_read(syms["g_dpi_scale_x_q28"], 8)))[0]
        sy_q28 = struct.unpack("<q", bytes(e.mu.mem_read(syms["g_dpi_scale_y_q28"], 8)))[0]
        assert sx_q28 > 0 and sy_q28 > 0, f"S1 bad Q28 scale at idx={dpi_idx}: {sx_q28}, {sy_q28}"

    e.call("sensor_set_dpi_xy", r0=32, r1=32)
    e.mu.mem_write(syms["g_dpi_accel_cfg"], b"\x00" * 12)
    pos_sum_x, neg_sum_x = 0, 0
    for sign in (1, -1):
        e.mu.mem_write(syms["g_dpi_resid_x_q28"], struct.pack("<q", 0))
        e.mu.mem_write(syms["g_dpi_resid_y_q28"], struct.pack("<q", 0))
        tot = 0
        for _ in range(100):
            e.mu.mem_write(syms["g_sensor_burst"], struct.pack("<BBhh", 0xA0, 0xBF, sign * 7, 0))
            e.mu.mem_write(syms["g_sensor_async_pending"], bytes([1]))
            e.mu.mem_write(syms["g_sensor_accum_dx"], struct.pack("<h", 0))
            e.mu.mem_write(syms["g_sensor_accum_dy"], struct.pack("<h", 0))
            e.call("sensor_poll_scale_xy")
            tot += struct.unpack("<h", bytes(e.mu.mem_read(syms["g_sensor_accum_dx"], 2)))[0]
        if sign > 0:
            pos_sum_x = tot
        else:
            neg_sum_x = tot
    assert pos_sum_x == -neg_sum_x and pos_sum_x > 0, f"S1 asymmetry! pos={pos_sum_x}, neg={neg_sum_x}"

    e.call("sensor_set_dpi_xy", r0=840, r1=840)
    for raw_dx, exp_sign in ((30000, 1), (-30000, -1)):
        e.mu.mem_write(syms["g_dpi_resid_x_q28"], struct.pack("<q", 0))
        e.mu.mem_write(syms["g_sensor_burst"], struct.pack("<BBhh", 0xA0, 0xBF, raw_dx, 0))
        e.mu.mem_write(syms["g_sensor_async_pending"], bytes([1]))
        e.mu.mem_write(syms["g_sensor_accum_dx"], struct.pack("<h", 0))
        e.call("sensor_poll_scale_xy")
        dx_out = struct.unpack("<h", bytes(e.mu.mem_read(syms["g_sensor_accum_dx"], 2)))[0]
        assert (dx_out > 0) if exp_sign > 0 else (dx_out < 0), (
            f"S1 sign-flip overflow on extreme flick raw={raw_dx} -> out={dx_out}!"
        )

    e.mu.mem_write(syms["g_sensor_idle_zero_cnt"], struct.pack("<I", 0))
    e.mu.mem_write(syms["g_sensor_burst"], struct.pack("<BBhh", 0x20, 0xBF, 0, 0))
    e.mu.mem_write(syms["g_sensor_async_pending"], bytes([1]))
    e.call("sensor_poll_scale_xy")
    idle_cnt = struct.unpack("<I", bytes(e.mu.mem_read(syms["g_sensor_idle_zero_cnt"], 4)))[0]
    assert idle_cnt == 1, f"S1 FAILED: motion=0 did not increment idle_zero_cnt ({idle_cnt})!"
    print(f"[PASS] S1: Q4.28 DPI scaling (sym +-{pos_sum_x}/100t, 42k extreme flick safe, idle_zero_cnt={idle_cnt})")

    # S2: sensor_accel_scale uint32_t rewrite
    e = P723Emu(syms, segs)
    r0 = struct.unpack("<i", struct.pack("<I", e.call("sensor_accel_scale", r0=100, r1=0, r2=0)))[0]
    assert r0 == 1600, f"S2 zero-level accel returned {r0}, expected 1600"
    prev = 0
    for d in (1, 5, 15, 30, 60, 120, 250, 500):
        pos = struct.unpack("<i", struct.pack("<I", e.call("sensor_accel_scale", r0=d, r1=5, r2=5)))[0]
        neg = struct.unpack("<i", struct.pack("<I", e.call("sensor_accel_scale", r0=(-d) & 0xFFFFFFFF, r1=5, r2=5)))[0]
        assert pos == -neg, f"S2 asymmetry at d={d}: pos={pos}, neg={neg}"
        assert pos >= prev, f"S2 non-monotonic drop at d={d}: {pos} < prev {prev}!"
        prev = pos
    print("[PASS] S2: sensor_accel_scale() monotonic, symmetric, zero div-by-0, no 16x mid-zone drop")

    # S3: batt_read_mv() integer math matches stock double formula within <= 1 mV
    e = P723Emu(syms, segs)
    raw_val = [0]
    e._hook_sym("battery_adc_sub_230001a0", lambda: e._ret(raw_val[0]))
    e.mu.mem_write(syms["g_batt_adc_cal"], struct.pack("<H", 512))
    max_err = 0
    for raw in (1500, 2200, 2800, 3200, 3530):
        raw_val[0] = raw
        got_mv = e.call("batt_read_mv", r0=1)
        exp_mv = int((raw * int(512 * 155.648)) >> 16)
        err = abs(got_mv - exp_mv)
        max_err = max(max_err, err)
        assert err <= 1, f"S3 raw={raw}: got={got_mv} mV, exp={exp_mv} mV"
    print(f"[PASS] S3: batt_read_mv() integer math matches stock formula (max_err={max_err} mV)")

    # S4: crc16_calc() bit-exact on even lengths + odd length safety
    e = P723Emu(syms, segs)
    buf_addr = 0x2302D300
    test_blob = bytes([(i * 37 + 11) & 0xFF for i in range(0x80)])
    e.mu.mem_write(buf_addr, test_blob)
    for slot in range(5):
        got = e.call("crc16_calc", r0=slot, r1=buf_addr, r2=0x80)
        exp = stock_profile_checksum(slot, test_blob)
        assert got == exp, f"S4 slot={slot}: got=0x{got:04X}, exp=0x{exp:04X}"
    e.mu.mem_write(buf_addr, bytes([0x12, 0x34, 0x56, 0xFF]))
    odd1 = e.call("crc16_calc", r0=0, r1=buf_addr, r2=3)
    e.mu.mem_write(buf_addr, bytes([0x12, 0x34, 0x56, 0x00]))
    odd2 = e.call("crc16_calc", r0=0, r1=buf_addr, r2=3)
    assert odd1 == odd2, f"S4 odd-tail overread! odd1=0x{odd1:04X}, odd2=0x{odd2:04X}"
    print("[PASS] S4: crc16_calc() 100% bit-exact with stock profiles & zero odd-length OOB")

    # S5: profiles_sub_2300063c() RAM isqrt32 distance + INT16_MIN safety
    e = P723Emu(syms, segs)
    stats_addr = syms["g_stats"]
    for dx, dy, exp_d in ((3, 4, 5), (-300, -400, 500), (-32768, 0, 32768)):
        e.mu.mem_write(stats_addr, struct.pack("<BBHHH", 0, 1, 0, 0, 0))
        e.call("profiles_sub_2300063c", r0=dx & 0xFFFFFFFF, r1=dy & 0xFFFFFFFF)
        dist = struct.unpack("<H", bytes(e.mu.mem_read(stats_addr + 6, 2)))[0]
        assert dist == (exp_d & 0xFFFF), f"S5 ({dx},{dy}): got={dist}, exp={exp_d & 0xFFFF}"
    print("[PASS] S5: profiles_sub_2300063c() RAM isqrt32 exact distance & INT16_MIN safe")

    # S6: Smart Auto-USB in main() (2.4 GHz + VBUS: PC Host vs Dumb Charger)
    for is_real_host in (True, False):
        e = P723Emu(syms, segs)
        e.vbus_active = True
        e.reset_cause = RESET_POR
        e._hook_sym("dbg_uart_init", lambda: e._ret())
        e._hook_sym("dfu_read_mram_check", lambda: e._ret(0))
        e._hook_sym("dfu_verify_checksum_ex", lambda: e._ret(0))
        e._hook_sym("gpiote130_wakeup_init", lambda: e._ret())

        def fake_mode_switch_poll(emu=e) -> None:
            emu.mu.mem_write(syms["g_conn_mode"], struct.pack("<I", 2))
            emu.mu.mem_write(syms["g_sys_flags"], struct.pack("<I", 1 | 2))
            emu._ret()

        e._hook_sym("mode_switch_poll", fake_mode_switch_poll)
        e._hook_sym("mram_read_misc_item", lambda: e._ret())
        e._hook_sym("batt_check_3v_cutoff", lambda: e._ret(1))
        e._hook_sym("batt_read_cutoff_flag", lambda: e._ret(0))
        e._hook_sym("batt_write_cutoff_flag", lambda: e._ret())
        e._hook_sym("enter_bootloader_magic", lambda: e._ret())
        e._hook_sym("wdt010_init_2s", lambda: e._ret())
        e._hook_sym("batt_load_pct", lambda: e._ret())
        e._hook_sym("led_engine_init", lambda: e._ret())
        e._hook_sym("wheel_gpio_init", lambda: e._ret())
        init_fn = struct.unpack("<I", bytes(e.mu.mem_read(syms["g_sensor_vtable"], 4)))[0] & ~1
        e.mu.hook_add(UC_HOOK_CODE, lambda mu, a, s, u, emu=e: emu._ret(), begin=init_fn, end=init_fn)
        e._hook_sym("zone_mode_toggle", lambda: e._ret())
        e._hook_sym("profiles_sub_23000a90", lambda: e._ret())
        e._hook_sym("temp_nrfs_monitor", lambda: e._ret())
        e._hook_sym("usb_probe_host_present", lambda emu=e, res=is_real_host: (
            emu.events.append(f"usb_probe->{res}"), emu._ret(1 if res else 0)
        ))
        e._hook_sym("usb_hid_normal_init", lambda emu=e: (emu.events.append("usb_hid_normal_init"), emu._ret()))
        e._hook_sym("usb_usbd_enable", lambda emu=e: (emu.events.append("usb_usbd_enable"), emu._ret()))
        e._hook_sym("rf_24g_esb_init", lambda emu=e: (emu.events.append("rf_24g_esb_init"), emu._ret(0)))
        e._hook_sym("app_threads_start", lambda emu=e: (emu.events.append("app_threads_start"), emu._stop("BOOT_OK")))

        e.call("main")
        assert e.stop_reason == "BOOT_OK", f"S6({is_real_host}) failed: {e.stop_reason}, events={e.events}"
        conn_mode = struct.unpack("<I", bytes(e.mu.mem_read(syms["g_conn_mode"], 4)))[0]
        dumb_chg = e.mu.mem_read(syms["g_rf_on_dumb_charger"], 1)[0]
        if is_real_host:
            assert conn_mode == 4, f"S6(PC) expected USB mode=4, got {conn_mode}"
            assert dumb_chg == 0, f"S6(PC) expected dumb_charger=0, got {dumb_chg}"
            assert "usb_hid_normal_init" not in e.events, "S6(PC) double-inited USB!"
            assert "rf_24g_esb_init" not in e.events, "S6(PC) wrongly started RF!"
        else:
            assert conn_mode == 2, f"S6(Charger) expected RF mode=2, got {conn_mode}"
            assert dumb_chg == 1, f"S6(Charger) expected dumb_charger=1, got {dumb_chg}"
            assert "rf_24g_esb_init" in e.events, "S6(Charger) did not start RF!"
    print("[PASS] S6: Smart Auto-USB in main() verified (PC -> USB no double-init; Wall Charger -> RF + dumb_charger=1)")

    # S7: mode_sw_pullup_opt() seamless VBUS hotplug vs intentional reboot
    def run_hotplug_case(
        conn_mode: int,
        init_sf: int,
        dumb_chg: int,
        p0_rf_low: bool,
        p0_ble_low: bool,
        vbus_now: bool,
    ) -> Tuple[str, int, int]:
        emu = P723Emu(syms, segs)
        cyc7 = [1000]

        def tick_cyc7() -> None:
            cyc7[0] += 500
            emu._ret(cyc7[0])

        emu._hook_sym("sys_clock_cycle_get_32", tick_cyc7)
        emu._hook_sym("dbg_uart_poll_tx", lambda: emu._ret())
        emu._hook_sym("ble_disconnect_wait", lambda: emu._ret())

        def gpio0_override(mu, access, addr, size, value, _ud) -> None:
            if addr == 0x5F93800C:
                val = 0xFFFFFFFF
                if p0_rf_low:
                    val &= ~(1 << 10)
                if p0_ble_low:
                    val &= ~(1 << 11)
                mu.mem_write(addr, struct.pack("<I", val))
            elif addr == 0x5F93840C:
                val = 0xFFFFFFFF
                if vbus_now:
                    val &= ~(1 << 3)
                mu.mem_write(addr, struct.pack("<I", val))

        emu.mu.hook_add(UC_HOOK_MEM_READ, gpio0_override, begin=0x5F938000, end=0x5F938FFF)
        emu.mu.mem_write(syms["g_conn_mode"], struct.pack("<I", conn_mode))
        emu.mu.mem_write(syms["g_sys_flags"], struct.pack("<I", init_sf))
        emu.mu.mem_write(syms["g_rf_on_dumb_charger"], bytes([dumb_chg]))
        emu.mu.mem_write(syms["g_mode_sw_debounce_cnt"], struct.pack("<I", 0))
        for _ in range(12):
            emu.call("mode_sw_pullup_opt")
            if emu.stop_reason == "REBOOTED":
                break
        sf_after = struct.unpack("<I", bytes(emu.mu.mem_read(syms["g_sys_flags"], 4)))[0]
        _, _, _, intent = emu.read_crash_ctx()
        return (emu.stop_reason or "NO_REBOOT", sf_after, intent)

    st, sf, _ = run_hotplug_case(1, 1 << 2, 0, False, True, True)
    assert st != "REBOOTED" and (sf & 1) == 1, f"S7a BLE plug failed: st={st}, sf=0x{sf:X}"
    st, sf, _ = run_hotplug_case(2, (1 << 1) | 1, 1, True, False, False)
    assert st != "REBOOTED" and (sf & 1) == 0, f"S7b RF dumb charger unplug failed: st={st}, sf=0x{sf:X}"
    st, _, intent = run_hotplug_case(2, 1 << 1, 0, True, False, True)
    assert st == "REBOOTED" and intent == INTENTIONAL_MAGIC, f"S7c RF plug failed: st={st}, intent=0x{intent:X}"
    st, _, intent = run_hotplug_case(4, (1 << 1) | 1, 0, True, False, False)
    assert st == "REBOOTED" and intent == INTENTIONAL_MAGIC, f"S7d USB unplug failed: st={st}, intent=0x{intent:X}"
    print("[PASS] S7: mode_sw_pullup_opt() verified all 4 hotplug cases (BLE/dumb-charger live; RF-plug/USB-unplug reboot)")

    # S8: ble_bond_deleted_cb() clears RAM cache & submits MAC reset on g_ble_workq
    e = P723Emu(syms, segs)
    work_submitted = [0]
    e._hook_sym("k_work_submit_to_queue", lambda: (work_submitted.__setitem__(0, work_submitted[0] + 1), e._ret(1)))
    e.mu.mem_write(syms["g_bt_bonded_flags"], bytes([0, 1, 1, 0, 0]))
    e.mu.mem_write(syms["g_bt_active_id"], bytes([2]))
    e.mu.mem_write(syms["g_ble_workq_started"], bytes([1]))
    e.call("ble_bond_deleted_cb", r0=1, r1=0)
    flags_after = list(e.mu.mem_read(syms["g_bt_bonded_flags"], 5))
    assert flags_after[1] == 0 and flags_after[2] == 1, f"S8 bonded flags wrong: {flags_after}"
    assert work_submitted[0] == 1, f"S8 did not submit cleanup work to g_ble_workq: {work_submitted[0]}"
    print("[PASS] S8: ble_bond_deleted_cb() clears g_bt_bonded_flags[1] immediately & queues MAC reset on g_ble_workq")

    return 8


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=pathlib.Path, default=DEFAULT_ELF_PATH)
    args = ap.parse_args()
    passed = run_tests(args.elf)
    print(f"\nALL {passed}/{passed} SENSOR, RF & BLE TESTS PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
