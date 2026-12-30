#!/usr/bin/env python3
"""
Portable Unicorn ARM Cortex-M33 emulation harness for ASUS ROG Harpe II Ace
(P723, nRF54H20 cpurad) compiled firmware (`zephyr.elf`).

Uses a pure-Python ELF32 `.symtab`/`.strtab` parser (no external `nm` binary
required; works identically on Windows, Linux, and macOS).
"""

from __future__ import annotations

import pathlib
import struct
from typing import Callable, Dict, List, Optional, Tuple

from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_CODE,
    UC_HOOK_MEM_READ,
    UC_HOOK_MEM_WRITE,
    UC_MODE_MCLASS,
    UC_MODE_THUMB,
    Uc,
)
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_SP,
)

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
DEFAULT_ELF_PATH = REPO_ROOT / "build" / "custom" / "cpurad" / "zephyr" / "zephyr.elf"

# nRF54H20 cpurad memory map
MRAM_CODE_BASE = 0x0E066000
MRAM_CODE_SIZE = 0x00070000
MRAM_NV_BASE   = 0x0E100000
MRAM_NV_SIZE   = 0x000E5000  # 0x0E100000..0x0E1E5000 (DFU + NVS + USER)
SRAM_BASE      = 0x23000000
SRAM_SIZE      = 0x00030000
DMA21_BASE     = 0x2F89C000
DMA21_SIZE     = 0x00004000
DMA3X_BASE     = 0x2FC13000
DMA3X_SIZE     = 0x00001000
GPIO_BASE      = 0x5F938000
GPIO_SIZE      = 0x00001000
WDT010_BASE    = 0x53013000
WDT010_SIZE    = 0x00001000

STACK_TOP      = 0x2302E000
RET_SENTINEL   = 0x0E0D5FF0

# Synthetic flash_area descriptors placed in spare SRAM
FA0_STRUCT_ADDR = 0x2302F000  # DFU  0x0E100000, size 0x9D000
FA1_STRUCT_ADDR = 0x2302F020  # NVS  0x0E19D000, size 0x02000
FA2_STRUCT_ADDR = 0x2302F040  # USER 0x0E19F000, size 0x46000

# Zephyr hwinfo reset causes
RESET_POR      = 1 << 3
RESET_WATCHDOG = 1 << 4
RESET_SOFTWARE = 1 << 1

CRASH_MAGIC       = 0x50373233
INTENTIONAL_MAGIC = 0x4F4B5242


def load_elf_symbols(elf_path: str | pathlib.Path) -> Dict[str, int]:
    """Pure-Python ELF32 .symtab/.strtab symbol table parser (no external tools)."""
    data = pathlib.Path(elf_path).read_bytes()
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError(f"Unsupported ELF format (expected 32-bit LE): {elf_path}")

    e_shoff = struct.unpack_from("<I", data, 32)[0]
    e_shentsize, e_shnum = struct.unpack_from("<HH", data, 46)
    shdrs = [
        struct.unpack_from("<IIIIIIIIII", data, e_shoff + i * e_shentsize)
        for i in range(e_shnum)
    ]

    syms: Dict[str, int] = {}
    is_global: Dict[str, bool] = {}
    for sh in shdrs:
        sh_type, sh_offset, sh_size, sh_link, sh_entsize = sh[1], sh[4], sh[5], sh[6], sh[9]
        if sh_type != 2 or sh_entsize < 16:  # SHT_SYMTAB
            continue
        str_off, str_sz = shdrs[sh_link][4], shdrs[sh_link][5]
        strtab = data[str_off : str_off + str_sz]
        for off in range(sh_offset, sh_offset + sh_size, sh_entsize):
            st_name, st_value, _st_size, st_info, _st_other, st_shndx = struct.unpack_from(
                "<IIIBBH", data, off
            )
            st_bind, st_type = st_info >> 4, st_info & 0xF
            if st_name == 0 or st_shndx == 0 or st_type in (3, 4):
                continue
            end = strtab.find(b"\x00", st_name)
            name = strtab[st_name : (end if end != -1 else None)].decode("utf-8", errors="ignore")
            if not name or name.startswith("$"):
                continue
            addr = (st_value & ~1) if st_type == 2 else st_value
            glob = st_bind in (1, 2)
            if name not in syms or (glob and not is_global.get(name, False)):
                syms[name] = addr
                is_global[name] = glob
    return syms


def load_elf_segments(elf_path: str | pathlib.Path) -> List[Tuple[int, bytes, int]]:
    """Parse PT_LOAD segments from a 32-bit little-endian ELF."""
    data = pathlib.Path(elf_path).read_bytes()
    e_phoff = struct.unpack_from("<I", data, 28)[0]
    e_phentsize = struct.unpack_from("<H", data, 42)[0]
    e_phnum = struct.unpack_from("<H", data, 44)[0]
    segs: List[Tuple[int, bytes, int]] = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, _p_paddr, p_filesz, p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<IIIIIIII", data, off)
        )
        if p_type == 1 and p_memsz > 0:  # PT_LOAD
            segs.append((p_vaddr, data[p_offset : p_offset + p_filesz], p_memsz))
    return segs


class P723Emu:
    """Unicorn ARM Cortex-M33 emulator loaded with compiled P723 cpurad ELF."""

    def __init__(self, syms: Dict[str, int], segs: List[Tuple[int, bytes, int]]) -> None:
        self.syms = syms
        self.mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)

        for base, sz in (
            (MRAM_CODE_BASE, MRAM_CODE_SIZE),
            (MRAM_NV_BASE, MRAM_NV_SIZE),
            (SRAM_BASE, SRAM_SIZE),
            (DMA21_BASE, DMA21_SIZE),
            (DMA3X_BASE, DMA3X_SIZE),
            (GPIO_BASE, GPIO_SIZE),
            (WDT010_BASE, WDT010_SIZE),
        ):
            self.mu.mem_map(base, sz)

        # Fill NV MRAM with 0xFF (erased)
        self.mram_nv = bytearray(b"\xFF" * MRAM_NV_SIZE)
        self.mu.mem_write(MRAM_NV_BASE, bytes(self.mram_nv))

        # Load ELF segments
        for vaddr, payload, memsz in segs:
            if payload:
                self.mu.mem_write(vaddr, payload)
            if memsz > len(payload):
                self.mu.mem_write(vaddr + len(payload), b"\x00" * (memsz - len(payload)))

        # Write synthetic flash_area structs (fa_id, pad, fa_off, fa_size, fa_dev)
        self.fa_map = {
            0: (FA0_STRUCT_ADDR, 0x0E100000, 0x0009D000),
            1: (FA1_STRUCT_ADDR, 0x0E19D000, 0x00002000),
            2: (FA2_STRUCT_ADDR, 0x0E19F000, 0x00046000),
        }
        self.fa_by_ptr = {ptr: (fid, base, sz) for fid, (ptr, base, sz) in self.fa_map.items()}
        for fid, (ptr, base, sz) in self.fa_map.items():
            self.mu.mem_write(ptr, struct.pack("<IIII", fid, base - 0x0E000000, sz, 0xDEADBEEF))

        # Emulation state
        self.vbus_active = False
        self.mid_held = False   # P0.6 active-low
        self.dpi_held = False   # P0.8 active-low
        self.release_after_us: Optional[int] = None
        self.elapsed_us = 0
        self.reset_cause = 0
        self.p0_pin_cnf: Dict[int, int] = {}
        self.p2_pin_cnf: Dict[int, int] = {}
        self.p0_in_override: Optional[int] = None
        self.events: List[str] = []
        self.flash_write_count = 0
        self.reboot_arg: Optional[int] = None
        self.stop_reason: Optional[str] = None

        self._install_hooks()

    def _ret(self, r0: Optional[int] = None) -> None:
        if r0 is not None:
            self.mu.reg_write(UC_ARM_REG_R0, r0 & 0xFFFFFFFF)
        lr = self.mu.reg_read(UC_ARM_REG_LR)
        self.mu.reg_write(UC_ARM_REG_PC, lr)

    def _stop(self, reason: str) -> None:
        self.stop_reason = reason
        self.mu.emu_stop()

    def _hook_sym(self, name: str, fn: Callable[[], None]) -> None:
        addr = self.syms[name] & ~1
        self.mu.hook_add(UC_HOOK_CODE, lambda mu, a, s, u: fn(), begin=addr, end=addr)

    def _install_hooks(self) -> None:
        self.mu.hook_add(
            UC_HOOK_CODE,
            lambda mu, a, s, u: self._stop("RETURNED"),
            begin=RET_SENTINEL,
            end=RET_SENTINEL,
        )

        # GPIO MMIO hooks (P0 = 0x5F938000, P2 = 0x5F938400)
        def on_gpio_wr(mu, access, addr, size, value, _ud):
            off = addr - GPIO_BASE
            port = off >> 9
            reg = off & 0x1FF
            if 0x80 <= reg < 0x100:
                pin = (reg - 0x80) // 4
                if port == 0:
                    self.p0_pin_cnf[pin] = value
                elif port == 2:
                    self.p2_pin_cnf[pin] = value

        def on_gpio_rd(mu, access, addr, size, value, _ud):
            off = addr - GPIO_BASE
            port = off >> 9
            reg = off & 0x1FF
            if reg == 0x0C:  # IN
                val = 0xFFFFFFFF
                if port == 2:
                    if self.vbus_active and (self.p2_pin_cnf.get(3, 2) & 3) == 0:
                        val &= ~(1 << 3)
                elif port == 0:
                    if self.p0_in_override is not None:
                        val = self.p0_in_override
                    else:
                        released = (
                            self.release_after_us is not None
                            and self.elapsed_us >= self.release_after_us
                        )
                        if not released:
                            if self.mid_held and (self.p0_pin_cnf.get(6, 2) & 0xF) == 0xC:
                                val &= ~(1 << 6)
                            if self.dpi_held and (self.p0_pin_cnf.get(8, 2) & 0xF) == 0xC:
                                val &= ~(1 << 8)
                mu.mem_write(addr, struct.pack("<I", val))

        self.mu.hook_add(UC_HOOK_MEM_WRITE, on_gpio_wr, begin=GPIO_BASE, end=GPIO_BASE + GPIO_SIZE - 1)
        self.mu.hook_add(UC_HOOK_MEM_READ, on_gpio_rd, begin=GPIO_BASE, end=GPIO_BASE + GPIO_SIZE - 1)

        def st_delay_us():
            us = self.mu.reg_read(UC_ARM_REG_R0)
            self.elapsed_us += us
            self._ret()

        def st_hwinfo_get():
            ptr = self.mu.reg_read(UC_ARM_REG_R0)
            self.mu.mem_write(ptr, struct.pack("<I", self.reset_cause))
            self._ret(0)

        def st_hwinfo_clr():
            self.reset_cause = 0
            self._ret(0)

        def st_reboot():
            self.reboot_arg = self.mu.reg_read(UC_ARM_REG_R0)
            self.events.append(f"sys_arch_reboot({self.reboot_arg})")
            self._stop("REBOOTED")

        def st_flash_open():
            fid = self.mu.reg_read(UC_ARM_REG_R0)
            out_pp = self.mu.reg_read(UC_ARM_REG_R1)
            if fid not in self.fa_map:
                self._ret(-2)
                return
            ptr, _, _ = self.fa_map[fid]
            self.mu.mem_write(out_pp, struct.pack("<I", ptr))
            self.events.append(f"flash_area_open({fid})")
            self._ret(0)

        def st_flash_read():
            fa_ptr = self.mu.reg_read(UC_ARM_REG_R0)
            off = self.mu.reg_read(UC_ARM_REG_R1)
            dst = self.mu.reg_read(UC_ARM_REG_R2)
            length = self.mu.reg_read(UC_ARM_REG_R3)
            if fa_ptr not in self.fa_by_ptr:
                self._ret(-22)
                return
            _fid, base, sz = self.fa_by_ptr[fa_ptr]
            if off + length > sz:
                self._ret(-22)
                return
            nv_off = (base + off) - MRAM_NV_BASE
            self.mu.mem_write(dst, bytes(self.mram_nv[nv_off : nv_off + length]))
            self._ret(0)

        def st_flash_write():
            fa_ptr = self.mu.reg_read(UC_ARM_REG_R0)
            off = self.mu.reg_read(UC_ARM_REG_R1)
            src = self.mu.reg_read(UC_ARM_REG_R2)
            length = self.mu.reg_read(UC_ARM_REG_R3)
            if fa_ptr not in self.fa_by_ptr:
                self._ret(-22)
                return
            _fid, base, sz = self.fa_by_ptr[fa_ptr]
            # Enforce hardware nRF54H20 16-byte MRAM alignment requirement
            assert (off & 15) == 0, f"Unaligned MRAM flash_area_write offset: 0x{off:X}"
            assert (length & 15) == 0, f"Unaligned MRAM flash_area_write len: 0x{length:X}"
            assert off + length <= sz, f"OOB MRAM flash_area_write: 0x{off:X}+0x{length:X} > 0x{sz:X}"
            data = bytes(self.mu.mem_read(src, length))
            nv_off = (base + off) - MRAM_NV_BASE
            self.mram_nv[nv_off : nv_off + length] = data
            self.mu.mem_write(base + off, data)
            self.flash_write_count += 1
            self._ret(0)

        def st_flash_erase():
            fa_ptr = self.mu.reg_read(UC_ARM_REG_R0)
            off = self.mu.reg_read(UC_ARM_REG_R1)
            length = self.mu.reg_read(UC_ARM_REG_R2)
            if fa_ptr not in self.fa_by_ptr:
                self._ret(-22)
                return
            _fid, base, sz = self.fa_by_ptr[fa_ptr]
            assert off + length <= sz
            nv_off = (base + off) - MRAM_NV_BASE
            self.mram_nv[nv_off : nv_off + length] = b"\xFF" * length
            self.mu.mem_write(base + off, b"\xFF" * length)
            self._ret(0)

        self._hook_sym("delay_us_busy", st_delay_us)
        self._hook_sym("z_impl_hwinfo_get_reset_cause", st_hwinfo_get)
        self._hook_sym("z_impl_hwinfo_clear_reset_cause", st_hwinfo_clr)
        self._hook_sym("z_impl_k_mutex_lock", lambda: self._ret(0))
        self._hook_sym("z_impl_k_mutex_unlock", lambda: self._ret(0))
        self._hook_sym("z_impl_k_sleep", lambda: self._ret(0))
        self._hook_sym("sys_arch_reboot", st_reboot)
        self._hook_sym("flash_area_open", st_flash_open)
        self._hook_sym("flash_area_read", st_flash_read)
        self._hook_sym("flash_area_write", st_flash_write)
        self._hook_sym("flash_area_erase", st_flash_erase)
        self._hook_sym("wdt010_feed", lambda: (self.events.append("wdt010_feed"), self._ret()))
        self._hook_sym("main_sub_23003f5c", lambda: self._ret())
        self._hook_sym("main_sub_23003ebc", lambda: self._ret())
        self._hook_sym("usb_hid0_send_vendor", lambda: self._ret(0))
        self._hook_sym("rf_24g_send_in_cmd", lambda: self._ret(0))
        self._hook_sym("ble_vendor_notify_fff2", lambda: self._ret(0))

    def call(
        self,
        fn_name: str,
        r0: int = 0,
        r1: int = 0,
        r2: int = 0,
        r3: int = 0,
        stack_args: Tuple[int, ...] | List[int] = (),
        max_insn: int = 2_000_000,
    ) -> int:
        sp = (STACK_TOP - len(stack_args) * 4) & ~7
        for i, val in enumerate(stack_args):
            self.mu.mem_write(sp + i * 4, struct.pack("<I", val & 0xFFFFFFFF))
        self.mu.reg_write(UC_ARM_REG_SP, sp)
        self.mu.reg_write(UC_ARM_REG_LR, RET_SENTINEL | 1)
        self.mu.reg_write(UC_ARM_REG_R0, r0 & 0xFFFFFFFF)
        self.mu.reg_write(UC_ARM_REG_R1, r1 & 0xFFFFFFFF)
        self.mu.reg_write(UC_ARM_REG_R2, r2 & 0xFFFFFFFF)
        self.mu.reg_write(UC_ARM_REG_R3, r3 & 0xFFFFFFFF)
        self.stop_reason = None
        entry = self.syms[fn_name] | 1
        self.mu.emu_start(entry, RET_SENTINEL, count=max_insn)
        return self.mu.reg_read(UC_ARM_REG_R0)

    def read_crash_ctx(self) -> Tuple[int, int, int, int]:
        addr = self.syms["g_p723_crash_ctx"]
        return struct.unpack("<IIII", bytes(self.mu.mem_read(addr, 16)))

    def write_crash_ctx(self, magic: int, count: int, inv_count: int, intent: int) -> None:
        addr = self.syms["g_p723_crash_ctx"]
        self.mu.mem_write(addr, struct.pack("<IIII", magic, count, inv_count, intent))
