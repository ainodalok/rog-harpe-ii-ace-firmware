# ROG Harpe II Ace Custom Firmware & Bluetooth Rescue Tool

Open-source custom firmware and Windows USB tools for the **ASUS ROG Harpe II Ace** (model `P723`), built on top of a byte-for-byte source reconstruction of official ASUS firmware `V08_00_17`.

Bluetooth permanently died on my 150 EUR Harpe II Ace and survived both Factory Reset and official firmware rollbacks. This repo has two things: a no-flash USB script to revive dead stock Bluetooth, and an open-source custom firmware that permanently fixes Bluetooth along with ASUS's everyday click, scroll, sensor, USB, and battery bugs.

---

## Option 1: Fix dead stock Bluetooth without flashing

If you want to stay on stock ASUS firmware and just get Bluetooth working again, you only need Windows and Python 3 (no extra packages):

1. Slide the bottom switch to the **center** (wired USB), plug the mouse into your Windows PC, and close Gear Link or Armoury Crate.
2. Download or clone this repo, open a terminal in the repo folder, and run:
   ```powershell
   python tools/wipe_bt_slots.py
   ```
3. Type `WIPE` when prompted.

This clears ASUS's stuck Bluetooth backup slots over USB without flashing firmware or touching your serial number, factory calibration, or 2.4 GHz dongle pairing. See [Why Stock Bluetooth Dies](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Why-Stock-Bluetooth-Dies) if you want to know how it breaks.

---

## Option 2: Install the custom firmware

Read the full step-by-step guide in [Flashing and Recovery](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Flashing-and-Recovery) before you start. Short version:

1. Run ASUS's official **ROG HARPE II ACE Firmware Update Tool v1.0.0.21** first (from the ASUS Support page). Even though you are about to flash custom firmware, this step is required because the Nordic chip has a separate locked system/security core (`SDFW`) that custom firmware cannot update on its own, and it needs to be at `v10.3.3` from ASUS's updater. Keeping the extracted folder also gives you `Device_FW\peripheral_fwu_pro.exe` and a clean copy of stock `P723_MOUSE_V08_00_17.bin` if you ever want to roll back.
2. *(Optional)* Plug in wired (center switch) and run `python tools/backup_factory_ro.py` to save a read-only backup (`backups/p723_factory_backup.json`) of your serial number, calibration, and 2.4 GHz pairing. Keep this file private.
3. Download `P723_CUSTOM.bin` (`643,072` bytes) from [GitHub Releases](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/releases) and verify its SHA-256 hash against the `.sha256` file so you know the download wasn't corrupted or altered before writing it to your mouse.
4. Close Gear Link and Armoury Crate, plug the mouse into a rear motherboard USB port, back up the original `Device_FW\P723_MOUSE_V08_00_17.bin`, and flash using the `peripheral_fwu_pro.exe` command in [Flashing and Recovery](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Flashing-and-Recovery).

Everything in this repo starts from [`baseline/v08_00_17/`](baseline/v08_00_17/) (`v08.00.17-zero-diff`), which compiles byte-for-byte identical to ASUS's official `V08_00_17` file (LLMs were used for the repetitive work of lifting Thumb-2 disassembly back into C, verified mechanically to a 0-byte SHA-256 match with stock GCC before any fixes were written). You can diff `baseline/` against `firmware/` or build the binary yourself.

Everything runs strictly on the mouse with no PC drivers, no macros, stock Windows USB identity, full Gear Link support, and the untouched stock 8K dongle. That said, flashing custom firmware always carries some risk and can void your warranty, and nobody can guarantee how anti-cheats like Riot Vanguard, FACEIT, or EAC might treat custom mouse firmware in the future. If you are worried about that, just stay on stock and use Option 1.

Never unplug the cable while flashing. If anything ever goes wrong, holding **Middle Click + bottom DPI** while plugging in USB boots straight into firmware recovery mode (DFU) before profiles, sensor, or Bluetooth even load, and 3 consecutive crashes on USB power enter recovery mode automatically. You can flash official `P723_MOUSE_V08_00_17.bin` back anytime; if you plan to use stock Bluetooth again afterward, hold `LMB + RMB + Middle + DPI` for 3 seconds to factory reset and run `python tools/wipe_bt_slots.py` (`WIPE`).

---

## What changed over stock V08.00.17

![Stock V08.00.17 vs. Custom Firmware](docs/images/stock_vs_custom_overview.svg)

Full explanations and diagrams live in the [Wiki](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Firmware-Features-and-Fixes). Quick summary:

- Bluetooth no longer corrupts itself or bootloops: replaces ASUS's broken 1 KB backup-slot hack with native 3-device Zephyr Bluetooth inside the existing 8 KB storage area. Switching devices or plugging in a charging cable no longer reboots the mouse, and cancelling a 3-second Pair hold restores your previous device instead of wiping it.
- Bluetooth reports sync to an exact 7.5 ms (133.3 Hz) radio interval instead of drifting at 8 ms (with automatic 15 ms fallback on macOS/iOS), internal BT sensor polling drops from 1,000 Hz to 400 Hz with instant click wake, and rapid clicks no longer stick or drop when traffic backs up.
- Leave the bottom switch on 2.4 GHz permanently: plugging into a PC switches to wired USB automatically, plugging into a wall charger or power bank keeps 2.4 GHz wireless running while charging, and unplugging never reboots the mouse.
- Post-lift anti-slam-click lockout is now a consistent 6 ms across every polling rate and every button (stock counted polling ticks instead of real time, stretching 6 ms at 8 kHz into 48 ms at 1 kHz/BT and 12 to 32 ms on side and middle buttons).
- Optical LMB/RMB post-release click cooldown drops from 12 ms to 3 ms by default (or 1 ms via Gear Link's debounce setting).
- The AimPoint Pro runs natively at 4,000 DPI for settings up to 4,000 DPI instead of stock's 6,950 DPI internal tier (avoiding >5,000 DPI smoothing and silent downshifts), wired mode no longer lags after waking Windows from sleep, polling-rate changes no longer wipe LOD or mousepad calibration, and an 8 kHz USB packet-drop bug is fixed.
- Slow software floating-point math inside the 8 kHz sensor loop (plus distance and battery voltage math) is replaced with exact 64-bit integer math carrying sub-pixel remainders so no movement counts are lost.
- A bounce-filtering wheel decoder stops phantom reverse-scroll jumps when scrolling fast, rapid scroll keybinds release cleanly without sticking, and a 40 ms guard stops accidental scroll ticks when pressing or releasing middle click.
- PC-off standby radio wakeups drop 4x (every 2 s instead of 0.5 s), 2.4 GHz adds an idle-only 2 ms micro-nap (off in Zone Mode), the scroll wheel LED dims after 25 s of stillness on battery and no longer flashes red during green breathing, battery cutoff is enforced at 3.0 V, and tapping the bottom `PAIR` button (`PAIR + DPI` in BT) flashes your battery level on the wheel LED.

---

## Repo Layout

| Path | What it is |
|---|---|
| `tools/wipe_bt_slots.py` | No-flash Windows USB script to unbrick dead stock Bluetooth |
| `tools/backup_factory_ro.py` | Read-only Windows backup of factory SN, calibration, and RF pairing (keep private) |
| `tools/probe_sensor_ro.py` | Read-only Windows live AimPoint Pro sensor and battery diagnostic readout |
| `tools/enter_dfu.py` | Windows script to reboot a wired mouse into built-in firmware recovery mode (DFU) |
| `baseline/v08_00_17/` | Frozen 0-byte-diff matching decompilation of stock `V08_00_17` |
| `firmware/` | Custom firmware C source (`cpurad` + `cpuapp`) |
| `scripts/build.py` & `suit_pack.py` | Cross-platform build script and pure-Python SUIT image packer |
| `tests/run_all.py` | 26-test Unicorn Cortex-M33 emulation test suite |

---

## Wiki & Documentation

- [Wiki Home](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki) - overview and links for mouse owners and developers
- [Flashing and Recovery](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Flashing-and-Recovery) - step-by-step install, failsafe recovery, and stock rollback
- [Why Stock Bluetooth Dies](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Why-Stock-Bluetooth-Dies) - illustrated explanation of ASUS's 1 KB backup-slot bug and bootloop
- [Firmware Features and Fixes](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Firmware-Features-and-Fixes) - plain-English guide to every fix and behavior change
- [Hardware and Memory Map](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Hardware-and-Memory-Map) - `nRF54H20` dual-core layout, 28-pin GPIO map, 2 MB MRAM map, and 4.35 V LiHV battery warning
- [Sensor, Radio, and HID Protocol](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Sensor-Radio-and-HID-Protocol) - AimPoint Pro SPI details, 4 Mbps SpeedNova protocol, and read-only diagnostics
- [Building and Testing](https://github.com/ainodalok/rog-harpe-ii-ace-firmware/wiki/Building-and-Testing) - reproducing the 0-byte-diff baseline, building from source, and running the 26 tests

---

## License & Disclaimer

Original scripts, tools, tests, patches, documentation, and firmware modifications in this repository are licensed under the MIT License ([LICENSE](LICENSE)). Zephyr RTOS (`Apache-2.0`) and Nordic Semiconductor (`LicenseRef-Nordic-5-Clause`) components keep their original licenses; see [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

This is an independent community project and is not affiliated with, sponsored by, or endorsed by ASUSTeK Computer Inc. or Nordic Semiconductor ASA. All trademarks belong to their respective owners.
