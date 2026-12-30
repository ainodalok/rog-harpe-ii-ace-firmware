#!/usr/bin/env python3
"""
Unicorn ARM Cortex-M33 Emulation Tests: Scroll FSM, Button Guards, RF Micro-Nap
Power Management & BLE Scheduler Regression Suite (U1..U8).

Executes real compiled ARM Thumb-2 instructions from `zephyr.elf`:
  U1: 3-tier HW DPI ladder (<=4000 -> 4000 [0x4F], 4050..6950 -> 6950 [0x8A],
      >=7000 -> 30000 [0x257]) + Wired USB Rest-disable bit-7 enforcement (0x40 |= 0x80)
  U2: Half-step Ben Buxton 6-state Gray-code scroll FSM (polarity, bounce rejection, resync)
  U3: Decoupled scroll-key release (4 ms pulse + 16 ms reverse guard at 8k / 1k / 400 Hz BLE)
  U4: MMB 40 ms press/release edge scroll guard (hold allowed), 6 ms post-lift mechanical slam cap,
      expiry race fix, exact step_8k debounce at 2 ms Micro-Nap & 400 Hz BLE, BLE click-flush flag
  U5: rf_24g_idle_timer_tick_ms() + ACK-gated idle keepalive tracking (g_rf_stage1_acked = 1 ONLY
      on TX_SUCCESS of idle keepalive frame; cleared on TX_FAILED or active packet; exact 10 ms pacing)
  U6: BLE live_btn_notify FFF4 gate + led_trigger_batt_gauge() HSV Red/Yellow/Green mapping
  U7: zone_mode_apply() 1 kHz keeps SM_CG + mode_switch_sub_23006478() re-applies cal/LOD on mode change
  U8: BLE deferred button/delta retry flush on idle tick (prevents stuck mouse button under ATT congestion)
"""

from __future__ import annotations

import argparse
import pathlib
import struct
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from emu_harness import (  # noqa: E402
    DEFAULT_ELF_PATH,
    P723Emu,
    load_elf_segments,
    load_elf_symbols,
)
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2  # noqa: E402


def run_tests(elf_path: pathlib.Path = DEFAULT_ELF_PATH) -> int:
    syms = load_elf_symbols(elf_path)
    segs = load_elf_segments(elf_path)
    print(f"[scroll_pm_scheduler] Loaded {len(syms)} symbols, {len(segs)} PT_LOAD segments from {elf_path.name}")

    # U1: 3-tier HW DPI ladder + Wired USB 0x40 |= 0x80 enforcement
    e = P723Emu(syms, segs)
    reg_writes: list[tuple[int, int, int]] = []
    cur_bank = [0]

    def stub_write_reg() -> None:
        r = e.mu.reg_read(UC_ARM_REG_R0) & 0xFF
        v = e.mu.reg_read(UC_ARM_REG_R1) & 0xFF
        if r == 0x7F:
            cur_bank[0] = v
        reg_writes.append((cur_bank[0], r, v))
        e._ret()

    e._hook_sym("sensor_drain_async_burst", lambda: e._ret())
    e._hook_sym("sensor_spi_pwr_ctrl", lambda: e._ret())
    e._hook_sym("sensor_write_reg", stub_write_reg)
    e._hook_sym("sensor_read_reg", lambda: e._ret(0x03))
    e._hook_sym("sensor_write_reg_table", lambda: e._ret())
    e._hook_sym("main_sub_23003f5c", lambda: e._ret())

    # Synthetic CPI calibration ratios: 30000*1000/30500 = 983, 30000*1000/30800 = 974
    e.mu.mem_write(syms["g_cpi_cal_x"], struct.pack("<I", 983))
    e.mu.mem_write(syms["g_cpi_cal_y"], struct.pack("<I", 974))
    e.mu.mem_write(syms["g_cpi_native_max"], struct.pack("<I", 6950))
    e.mu.mem_write(syms["g_cpi_cal_target"], struct.pack("<I", 30000))
    e.mu.mem_write(syms["g_sensor_flags"], struct.pack("<I", 0x11))
    e.mu.mem_write(syms["g_conn_mode"], bytes([0x04]))  # USB
    e.mu.mem_write(syms["g_sensor_mode"], bytes([0]))   # SM_CG = 0

    dpi_cases = [
        (16, 79, 0),    # 800 DPI -> Tier 1 (4000 HW DPI = 0x004F)
        (32, 79, 0),    # 1600 DPI -> Tier 1
        (80, 79, 0),    # 4000 DPI -> Tier 1
        (81, 138, 0),   # 4050 DPI -> Tier 2 (6950 HW DPI = 0x008A)
        (139, 138, 0),  # 6950 DPI -> Tier 2
        (140, 599, 1),  # 7000 DPI -> Tier 3 (30000 HW DPI = 0x0257 -> SM_CG_HI)
        (600, 599, 1),  # 30000 DPI -> Tier 3
        (840, 599, 1),  # 42000 DPI -> Tier 3
    ]
    for idx, exp_step, exp_hi in dpi_cases:
        reg_writes.clear()
        e.call("sensor_set_dpi_xy", r0=idx, r1=idx)
        got_step = struct.unpack("<H", bytes(e.mu.mem_read(syms["g_sensor_dpi_step"], 2)))[0]
        got_hi = e.mu.mem_read(syms["g_sensor_cg_hi_active"], 1)[0]
        assert got_step == exp_step, f"U1 dpi_idx={idx}: got step={got_step}, exp={exp_step}"
        assert got_hi == exp_hi, f"U1 dpi_idx={idx}: got cg_hi={got_hi}, exp={exp_hi}"
        if idx == 140:
            r40_writes = [v for (b, r, v) in reg_writes if b == 0 and r == 0x40]
            assert r40_writes and (r40_writes[-1] & 0x80) == 0x80, (
                f"U1 Wired USB failed to enforce 0x40|=0x80 on SM_CG_HI transition: writes={r40_writes}"
            )
        sx = struct.unpack("<q", bytes(e.mu.mem_read(syms["g_dpi_scale_x_q28"], 8)))[0]
        hw_dpi = (exp_step + 1) * 50
        eff_dpi = (sx / float(1 << 28)) * hw_dpi * (30500.0 / 30000.0)
        target_dpi = idx * 50.0
        err_pct = abs(eff_dpi - target_dpi) / target_dpi * 100.0
        assert err_pct < 0.15, f"U1 DPI {target_dpi} eff={eff_dpi:.2f} err={err_pct:.3f}%"

    e.mu.mem_write(syms["g_sensor_mode"], bytes([1]))
    reg_writes.clear()
    e.call("sensor_set_mode_cg")
    r40_writes = [v for (b, r, v) in reg_writes if b == 0 and r == 0x40]
    assert r40_writes and r40_writes[-1] == 0x83, f"U1 sensor_set_mode_cg USB Bank0 0x40 writes={r40_writes}"
    print("[PASS] U1: 3-tier HW DPI ladder (4000/6950/30000) + Q4.28 accuracy + Wired USB 0x40=0x83")

    # U2: Half-step Ben Buxton 6-state Gray-code scroll FSM
    e = P723Emu(syms, segs)
    wake_hits = [0]
    dim_hits = [0]
    e._hook_sym("mode_switch_sub_230063e4", lambda: (wake_hits.__setitem__(0, wake_hits[0] + 1), e._ret()))
    e._hook_sym("led_idle_dim_notify_activity", lambda: (dim_hits.__setitem__(0, dim_hits[0] + 1), e._ret()))

    def set_ab(ab: int) -> None:
        e.p0_in_override = ab & 3

    def get_wheel() -> int:
        return struct.unpack("<i", bytes(e.mu.mem_read(syms["g_wheel_delta"], 4)))[0]

    set_ab(0)
    e.call("wheel_fsm_resync")
    e.call("wheel_count_reset")

    for ab in (1, 3):
        set_ab(ab)
        e.call("wheel_quadrature_poll")
    assert get_wheel() == 1, f"U2 expected +1 after 00->01->11, got {get_wheel()}"
    for ab in (2, 0):
        set_ab(ab)
        e.call("wheel_quadrature_poll")
    assert get_wheel() == 2, f"U2 expected +2 after 11->10->00, got {get_wheel()}"

    for ab in (2, 3):
        set_ab(ab)
        e.call("wheel_quadrature_poll")
    assert get_wheel() == 1, f"U2 expected +1 after 00->10->11, got {get_wheel()}"
    for ab in (1, 0):
        set_ab(ab)
        e.call("wheel_quadrature_poll")
    assert get_wheel() == 0, f"U2 expected 0 after 11->01->00, got {get_wheel()}"

    wake_before = wake_hits[0]
    dim_before = dim_hits[0]
    for ab in (1, 0, 2, 0, 1, 2, 0, 3, 1, 3, 2, 3, 0):
        set_ab(ab)
        e.call("wheel_quadrature_poll")
    assert get_wheel() == 0, f"U2 chatter emitted phantom ticks: {get_wheel()}"
    assert wake_hits[0] == wake_before and dim_hits[0] == dim_before, (
        "U2 wiper chatter falsely woke idle sleep or LED dim!"
    )

    set_ab(3)
    e.call("wheel_fsm_resync")
    for ab in (2, 0):
        set_ab(ab)
        e.call("wheel_quadrature_step_isr")
    assert get_wheel() == 1, f"U2 ISR step after resync@11 expected +1, got {get_wheel()}"
    print("[PASS] U2: Half-step Buxton 6-state scroll FSM (exact polarity, 0 phantom chatter, resync + ISR)")

    # U3: Decoupled scroll-key release (4 ms pulse, 16 ms reverse guard)
    e = P723Emu(syms, segs)
    kbd_events: list[tuple[int, int]] = []

    def stub_kbd_send() -> None:
        ln = e.mu.reg_read(UC_ARM_REG_R0)
        ptr = e.mu.reg_read(UC_ARM_REG_R1)
        tag = e.mu.reg_read(UC_ARM_REG_R2)
        if tag == 0xD0:
            raw = bytes(e.mu.mem_read(ptr, ln))
            kbd_events.append((tag, raw[2] if len(raw) > 2 else 0))
        e._ret(0)

    e._hook_sym("buttons_wheel_sub_23005184", stub_kbd_send)
    e._hook_sym("mode_switch_sub_230062f0", lambda: e._ret(0))
    e._hook_sym("led_idle_dim_notify_activity", lambda: e._ret())
    e._hook_sym("led_reactive_trigger", lambda: e._ret())

    def stub_keymap_lookup() -> None:
        idx = e.mu.reg_read(UC_ARM_REG_R1)
        if idx == 8:
            e._ret(0x002C)  # Keyboard Space
        elif idx == 7:
            e._ret(0x01E8)  # Standard wheel UP
        else:
            e._ret(0x0000)

    e._hook_sym("keymap_lookup", stub_keymap_lookup)
    e.mu.mem_write(syms["g_conn_mode"], bytes([0x04]))

    for label, step_8k, exp_rel_ticks in (("8kHz", 1, 32), ("1kHz", 8, 4), ("400Hz-BLE", 20, 2)):
        kbd_events.clear()
        e.mu.mem_write(syms["g_poll_step_8k"], struct.pack("<I", step_8k))
        e.mu.mem_write(syms["g_wheel_dir_hold"], struct.pack("<i", 0))
        e.mu.mem_write(syms["g_wheel_rel_cnt"], struct.pack("<I", 0))
        e.mu.mem_write(syms["g_keymap_prev_state"], b"\x00" * 36)
        e.mu.mem_write(syms["g_conn_mode"], bytes([0x01 if label == "400Hz-BLE" else 0x04]))

        def prev_state(i: int) -> int:
            return struct.unpack("<I", bytes(e.mu.mem_read(syms["g_keymap_prev_state"] + i * 4, 4)))[0]

        w_buf = 0x2302A000
        e.mu.mem_write(w_buf, struct.pack("<i", -1))
        e.call("keymap_hid_dispatch", r0=0, r1=w_buf, r2=0, r3=0, stack_args=[0])
        assert prev_state(8) == 1, f"U3 {label}: Space not pressed!"
        e.mu.mem_write(w_buf, struct.pack("<i", +1))
        e.call("keymap_hid_dispatch", r0=0, r1=w_buf, r2=0, r3=0, stack_args=[0])
        assert prev_state(7) == 0, f"U3 {label}: opposite bounce leaked!"

        ticks_to_rel = 0
        for t in range(1, 60):
            e.mu.mem_write(w_buf, struct.pack("<i", 0))
            e.call("keymap_hid_dispatch", r0=0, r1=w_buf, r2=0, r3=0, stack_args=[0])
            if prev_state(8) == 0:
                ticks_to_rel = t
                break
        assert 1 <= ticks_to_rel <= exp_rel_ticks, (
            f"U3 {label}: scroll-bound key held too long ({ticks_to_rel} ticks, exp <= {exp_rel_ticks})!"
        )
    print("[PASS] U3: Decoupled scroll-key release (~4 ms pulse + 16 ms reverse bounce guard @ 8k/1k/400Hz)")

    # U4: MMB 40 ms edge guard + 6 ms post-lift mech cap + expiry race + BLE flush
    e = P723Emu(syms, segs)
    e._hook_sym("buttons_wheel_sub_23004c10", lambda: e._ret())
    e._hook_sym("profiles_sub_230008a4", lambda: e._ret(0x60))
    e._hook_sym("keymap_hid_dispatch", lambda: e._ret())
    e._hook_sym("profiles_sub_23000cf8", lambda: e._ret())
    e._hook_sym("click_counter_inc", lambda: e._ret())
    e._hook_sym("mode_switch_sub_230063e4", lambda: e._ret())
    e._hook_sym("led_idle_dim_notify_activity", lambda: e._ret())
    e._hook_sym("led_reactive_trigger", lambda: e._ret())

    ALL_RELEASED = (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8)
    e.p0_in_override = ALL_RELEASED
    e.mu.mem_write(syms["g_optical_state"], b"\x00\x00")
    e.mu.mem_write(syms["g_conn_mode"], bytes([0x01]))
    e.mu.mem_write(syms["g_poll_step_8k"], struct.pack("<I", 20))
    e.mu.mem_write(syms["g_in_sleep_thread"], bytes([0]))
    e.mu.mem_write(syms["g_sensor_lift_flag"], bytes([0]))

    e.p0_in_override = ALL_RELEASED & ~(1 << 6)
    e.mu.mem_write(syms["g_wheel_delta"], struct.pack("<i", 2))
    e.mu.mem_write(syms["g_btn_edge_ble_flush"], bytes([0]))
    e.call("buttons_scan_debounce", r0=0x60, r1=20)
    assert e.mu.mem_read(syms["g_btn_edge_ble_flush"], 1)[0] == 1, "U4a: BLE click-flush flag not set on MMB!"
    assert struct.unpack("<i", bytes(e.mu.mem_read(syms["g_wheel_delta"], 4)))[0] == 0, (
        "U4a: MMB press edge failed to suppress accidental wheel tick!"
    )
    for _ in range(17):
        e.mu.mem_write(syms["g_wheel_delta"], struct.pack("<i", 1))
        e.call("buttons_scan_debounce", r0=0x60, r1=20)
    assert struct.unpack("<i", bytes(e.mu.mem_read(syms["g_wheel_delta"], 4)))[0] == 1, (
        "U4a: MMB scroll guard blocked sustained hold past 40 ms!"
    )
    e.p0_in_override = ALL_RELEASED
    e.mu.mem_write(syms["g_wheel_delta"], struct.pack("<i", -1))
    e.call("buttons_scan_debounce", r0=0x60, r1=20)
    assert struct.unpack("<i", bytes(e.mu.mem_read(syms["g_wheel_delta"], 4)))[0] == 0, (
        "U4a: MMB release edge failed to suppress wheel bounce!"
    )

    e.mu.mem_write(syms["g_poll_step_8k"], struct.pack("<I", 16))
    e.mu.mem_write(syms["g_sensor_lift_flag"], bytes([1]))
    e.p0_in_override = ALL_RELEASED & ~(1 << 3)
    e.call("buttons_scan_debounce", r0=0x60, r1=16)
    btn3 = struct.unpack("<I", bytes(e.mu.mem_read(syms["g_btn_array"] + 12, 4)))[0]
    assert btn3 == 0, "U4b: Side Back should defer during lift!"
    e.mu.mem_write(syms["g_sensor_lift_flag"], bytes([0]))
    e.call("buttons_scan_debounce", r0=0x60, r1=16)
    e.call("buttons_scan_debounce", r0=0x60, r1=16)
    e.call("buttons_scan_debounce", r0=0x60, r1=16)
    btn3 = struct.unpack("<I", bytes(e.mu.mem_read(syms["g_btn_array"] + 12, 4)))[0]
    assert btn3 == 1, "U4b: Side Back did not commit at 6 ms after mid-countdown lift expiry!"
    print("[PASS] U4: MMB 40 ms edge guard + 6 ms post-lift mech cap + expiry race fix + 400Hz/2ms debounce + BLE flush")

    # U5: rf_24g_idle_timer_tick_ms() + ACK-gated idle keepalive tracking
    e = P723Emu(syms, segs)
    tx_pkts: list[bytes] = []

    def stub_esb_write() -> None:
        ptr = e.mu.reg_read(UC_ARM_REG_R0)
        ln = e.mu.mem_read(ptr, 1)[0]
        tx_pkts.append(bytes(e.mu.mem_read(ptr + 5, ln)))
        e._ret(0)

    e._hook_sym("esb_write_payload", stub_esb_write)
    e._hook_sym("esb_is_idle", lambda: e._ret(1))
    e._hook_sym("esb_flush_tx", lambda: e._ret(0))
    e._hook_sym("esb_set_rf_channel", lambda: e._ret(0))
    e._hook_sym("esb_set_retransmit_count", lambda: e._ret(0))
    e._hook_sym("main_sub_23003f5c", lambda: e._ret())
    e._hook_sym("mode_switch_sub_23006014", lambda: e._ret())
    e._hook_sym("sleep_request_esb_clk_release", lambda: e._ret())

    e.mu.mem_write(syms["g_rf_esb_ready"], bytes([1]))
    e.mu.mem_write(syms["g_rf_connected"], bytes([1]))
    e.mu.mem_write(syms["g_in_sleep_thread"], bytes([0]))
    e.mu.mem_write(syms["g_poll_rate_idx"], struct.pack("<I", 1))
    e.call("rf_24g_reset_idle_state")

    pkt_addr = 0x2302A100
    e.mu.mem_write(pkt_addr, b"\x00" * 16)
    for _ in range(125):
        e.call("rf_24g_idle_timer_tick_ms", r0=2)
    tx_pkts.clear()
    e.call("rf_24g_encode_tx", r0=pkt_addr, r1=0, r2=0)
    assert tx_pkts and tx_pkts[-1][0] == 0x08, f"U5: expected idle keepalive 0x08 frame at 250ms, got {tx_pkts}"
    assert e.mu.mem_read(syms["g_rf_stage1_acked"], 1)[0] == 0, "U5: idle keepalive ACK flag set before dongle ACK!"

    evt_addr = 0x2302A140
    e.mu.mem_write(evt_addr, struct.pack("<II", 1, 0))  # ESB_EVENT_TX_FAILED
    e.call("rf_24g_esb_event_cb", r0=evt_addr)
    assert e.mu.mem_read(syms["g_rf_stage1_acked"], 1)[0] == 0, "U5: idle keepalive ACK flag set after TX_FAILED!"

    tx_pkts.clear()
    for _ in range(4):
        e.call("rf_24g_idle_timer_tick_ms", r0=2)
        e.call("rf_24g_encode_tx", r0=pkt_addr, r1=0, r2=0)
    assert len(tx_pkts) == 0, f"U5: keepalive fired early at 8 ms: {tx_pkts}"
    e.call("rf_24g_idle_timer_tick_ms", r0=2)
    e.call("rf_24g_encode_tx", r0=pkt_addr, r1=0, r2=0)
    assert len(tx_pkts) == 1 and tx_pkts[0][0] == 0x08, f"U5: keepalive did not fire at 10 ms: {tx_pkts}"

    e.mu.mem_write(evt_addr, struct.pack("<II", 0, 0))  # ESB_EVENT_TX_SUCCESS
    e.call("rf_24g_esb_event_cb", r0=evt_addr)
    assert e.mu.mem_read(syms["g_rf_stage1_acked"], 1)[0] == 1, "U5: idle keepalive ACK flag NOT set after TX_SUCCESS!"

    e.mu.mem_write(pkt_addr, struct.pack("<BBhhbb", 0, 0, 5, 0, 0, 0))
    e.call("rf_24g_encode_tx", r0=pkt_addr, r1=0, r2=0)
    assert e.mu.mem_read(syms["g_rf_stage1_acked"], 1)[0] == 0, "U5: active packet did NOT clear idle ACK flag!"
    print("[PASS] U5: rf_24g_idle_timer_tick_ms() exact 10 ms idle pacing + ACK-gated g_rf_stage1_acked")

    # U6: BLE live_btn_notify FFF4 gate + led_trigger_batt_gauge() HSV Red/Yellow/Green
    e = P723Emu(syms, segs)
    vnotify_calls = [0]
    fff4_en = [0]
    e._hook_sym("vendor_notify_send", lambda: (vnotify_calls.__setitem__(0, vnotify_calls[0] + 1), e._ret()))
    e._hook_sym("ble_is_fff4_notify_en", lambda: e._ret(fff4_en[0]))

    e.mu.mem_write(syms["g_conn_mode"], bytes([0x01]))
    btn_arr_addr = 0x2302A200
    e.mu.mem_write(btn_arr_addr, struct.pack("<IIIIIIII", 1, 0, 0, 0, 0, 0, 0, 0))
    e.call("profiles_sub_23000cf8", r0=btn_arr_addr, r1=0, r2=0)
    assert vnotify_calls[0] == 0, f"U6: BLE live_btn_notify leaked when FFF4 off ({vnotify_calls[0]})!"
    fff4_en[0] = 1
    e.call("profiles_sub_23000cf8", r0=btn_arr_addr, r1=0, r2=0)
    assert vnotify_calls[0] == 1, f"U6: BLE live_btn_notify failed when FFF4 on ({vnotify_calls[0]})!"

    ev_modes: list[tuple[int, int, int, int]] = []

    def stub_led_set_ev() -> None:
        mode = e.mu.reg_read(UC_ARM_REG_R0) & 0xFF
        rgb_u32 = e.mu.reg_read(UC_ARM_REG_R1)
        ev_modes.append((mode, rgb_u32 & 0xFF, (rgb_u32 >> 8) & 0xFF, (rgb_u32 >> 16) & 0xFF))
        e._ret()

    e._hook_sym("led_set_event_mode", stub_led_set_ev)
    led_ctx_addr = 0x2302A300
    e.mu.mem_write(led_ctx_addr, b"\x00" * 128)
    e.mu.mem_write(syms["g_led_ctx"], struct.pack("<I", led_ctx_addr))
    e.mu.mem_write(syms["g_sys_flags"], struct.pack("<I", 0))

    for pct, check in (
        (0, lambda r, g, b: r > 200 and g < 30 and b < 30),
        (50, lambda r, g, b: r > 200 and g > 200 and b < 30),
        (100, lambda r, g, b: r < 30 and g > 200 and b < 30),
    ):
        ev_modes.clear()
        e.mu.mem_write(syms["g_batt_pct"], bytes([pct]))
        e.call("led_trigger_batt_gauge")
        assert ev_modes and ev_modes[0][0] == 15, f"U6: batt gauge did not set mode 15 at {pct}%: {ev_modes}"
        _, r, g, b = ev_modes[0]
        assert check(r, g, b), f"U6: bad HSV color at {pct}% -> RGB=({r},{g},{b})"
    print("[PASS] U6: BLE live_btn_notify FFF4 gate + led_trigger_batt_gauge() HSV Red/Yellow/Green")

    # U7: zone_mode_apply() 1 kHz keeps SM_CG + mode_switch_sub_23006478() Bank 0x18 re-apply
    e = P723Emu(syms, segs)
    vcalls: list[str] = []
    e._hook_sym("sensor_set_mode_cg", lambda: (
        vcalls.append("SM_CG"),
        e.mu.mem_write(syms["g_sensor_mode"], bytes([0])),
        e._ret(),
    ))
    e._hook_sym("sensor_set_mode_hp", lambda: (
        vcalls.append("SM_HP"),
        e.mu.mem_write(syms["g_sensor_mode"], bytes([1])),
        e._ret(),
    ))
    e._hook_sym("sensor_apply_surface_cal", lambda: (vcalls.append("CAL"), e._ret()))
    e._hook_sym("sensor_set_lod", lambda: (vcalls.append("LOD"), e._ret()))
    e._hook_sym("sensor_set_motion_sync", lambda: e._ret())
    e._hook_sym("sensor_set_dpi_xy", lambda: e._ret())
    e._hook_sym("sensor_set_rest_disable", lambda: e._ret())
    e._hook_sym("sensor_set_angle_snap", lambda: e._ret())
    e._hook_sym("sensor_set_angle_tune", lambda: e._ret())
    e._hook_sym("polling_timer_set_rate", lambda: e._ret())
    e._hook_sym("polling_timer_update_if_active", lambda: e._ret())
    e._hook_sym("rf_24g_send_in_cmd", lambda: e._ret(0))
    e._hook_sym("led_apply_zone_cfg", lambda: e._ret())

    vcalls.clear()
    e.mu.mem_write(syms["g_poll_rate_idx"], struct.pack("<I", 8))
    e.mu.mem_write(syms["g_sys_flags"], struct.pack("<I", 1 << 29))
    e.mu.mem_write(syms["g_sensor_mode"], bytes([1]))
    prof_addr = syms["g_profiles_ram"]
    e.mu.mem_write(prof_addr, b"\x00" * 130)
    e.call("zone_mode_apply", r0=prof_addr, r1=0x00200020)
    assert "SM_CG" in vcalls and "SM_HP" not in vcalls, (
        f"U7a: zone_mode_apply() at 1 kHz clobbered SM_CG -> SM_HP: {vcalls}"
    )

    vcalls.clear()
    e.mu.mem_write(syms["g_sensor_mode"], bytes([1]))
    e.mu.mem_write(syms["g_sys_flags"], struct.pack("<I", 0))
    e.mu.mem_write(syms["g_conn_mode"], bytes([0x02]))
    e.call("mode_switch_sub_23006478", r0=2)
    assert "SM_CG" in vcalls and "CAL" in vcalls and "LOD" in vcalls, (
        f"U7b: mode_switch_sub_23006478 failed to re-apply CAL+LOD on HP->CG: {vcalls}"
    )
    vcalls.clear()
    e.call("mode_switch_sub_23006478", r0=1)
    assert "CAL" not in vcalls and "LOD" not in vcalls, (
        f"U7b: redundant CAL+LOD re-apply when mode unchanged: {vcalls}"
    )
    print("[PASS] U7: zone_mode_apply() 1 kHz keeps SM_CG + mode_switch_sub_23006478() Bank 0x18 CAL+LOD re-apply")

    # U8: BLE deferred button/delta retry flush on idle tick (prevents stuck button)
    e = P723Emu(syms, segs)
    send_calls: list[bytes] = []

    def stub_ble_send_mouse() -> None:
        ptr = e.mu.reg_read(UC_ARM_REG_R0)
        ln = e.mu.reg_read(UC_ARM_REG_R1)
        send_calls.append(bytes(e.mu.mem_read(ptr, ln)))
        e.mu.mem_write(syms["g_ble_mouse_retry"], bytes([0]))
        e._ret(0)

    e._hook_sym("ble_hids_send_mouse_report", stub_ble_send_mouse)
    e.mu.mem_write(syms["g_ble_last_buttons"], bytes([0]))
    e.mu.mem_write(syms["g_ble_mouse_retry"], bytes([1]))
    idle_pkt = 0x2302A400
    e.mu.mem_write(idle_pkt, b"\x00" * 8)
    e.call("ble_send_hid_packet", r0=idle_pkt, r1=8)
    assert len(send_calls) == 1, "U8: ble_send_hid_packet() failed to flush g_ble_mouse_retry on idle tick!"
    assert e.mu.mem_read(syms["g_ble_mouse_retry"], 1)[0] == 0, "U8: g_ble_mouse_retry still set!"
    send_calls.clear()
    e.call("ble_send_hid_packet", r0=idle_pkt, r1=8)
    assert len(send_calls) == 0, "U8: redundant empty BLE report sent when retry==0!"
    print("[PASS] U8: BLE deferred button/delta retry flushes cleanly on idle tick (zero stuck button)")

    return 8


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=pathlib.Path, default=DEFAULT_ELF_PATH)
    args = ap.parse_args()
    passed = run_tests(args.elf)
    print(f"\nALL {passed}/{passed} SCROLL, PM & SCHEDULER TESTS PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
