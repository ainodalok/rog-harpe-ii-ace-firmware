#!/usr/bin/env python3
"""
Pre-link cross-boundary relocation retargeter for P723 (nRF54H20 cpurad).

Retargets ONLY Thumb-2 branch/call relocations (R_ARM_THM_CALL, R_ARM_THM_JUMP24,
R_ARM_THM_JUMP19) crossing the SRAM (.ram_text_reloc) <-> MRAM (text) boundary
in the relevant build archives so ld.bfd resolves them directly to the explicit
symbolic veneers in src/veneers_ram.S and src/veneers_mram.S instead of
synthesizing hash-bucket-ordered .stub entries.

Data/pointer relocations (R_ARM_ABS32, etc.) and same-region calls are untouched.
Idempotent across incremental rebuilds.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Set

R_ARM_THM_CALL = 10
R_ARM_THM_JUMP24 = 30
R_ARM_THM_JUMP19 = 51
BRANCH_RELOC_TYPES = (R_ARM_THM_CALL, R_ARM_THM_JUMP24, R_ARM_THM_JUMP19)

SHT_SYMTAB = 2
SHT_REL = 9
SHT_SYMTAB_SHNDX = 18
SHN_UNDEF = 0
STB_GLOBAL = 1
STT_NOTYPE = 0


def parse_ram_objs(dict_path: Path) -> Set[str]:
    ram_objs: Set[str] = set()
    for raw in dict_path.read_text(encoding="utf-8").splitlines():
        if ":" not in raw:
            continue
        loc, rest = raw.split(":", 1)
        if loc.strip() != "RAM_TEXT" or ":" not in rest:
            continue
        _, rest = rest.split(":", 1)
        file_part = rest.split(",", 1)[0]
        for f in file_part.split(";"):
            f = f.strip()
            if f:
                ram_objs.add(Path(f).name + ".obj")
    return ram_objs


def read_cstr(blob: bytes, off: int) -> str:
    end = blob.find(b"\x00", off)
    if end < 0:
        end = len(blob)
    return blob[off:end].decode("utf-8", errors="replace")


def align4(n: int) -> int:
    return (n + 3) & ~3


def patch_elf32_obj(data: bytes, remap: Dict[str, str]) -> Optional[bytes]:
    if len(data) < 52 or data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        return None
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    if e_type != 1 or e_machine != 40:  # ET_REL, EM_ARM
        return None

    e_shoff = struct.unpack_from("<I", data, 32)[0]
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", data, 46)
    if e_shoff == 0 or e_shentsize != 40:
        return None

    # Handle extended section header counts (SHN_LORESERVE)
    sh0 = struct.unpack_from("<10I", data, e_shoff)
    if e_shnum == 0:
        e_shnum = sh0[5]  # sh_size
    if e_shstrndx == 0xFFFF:
        e_shstrndx = sh0[6]  # sh_link

    shdrs: List[List[int]] = [
        list(struct.unpack_from("<10I", data, e_shoff + i * 40))
        for i in range(e_shnum)
    ]

    shstr_off, shstr_sz = shdrs[e_shstrndx][4], shdrs[e_shstrndx][5]
    shstrtab = data[shstr_off : shstr_off + shstr_sz]

    symtab_idx = -1
    symtab_shndx_idx = -1
    for i, sh in enumerate(shdrs):
        if sh[1] == SHT_SYMTAB:
            symtab_idx = i
        elif sh[1] == SHT_SYMTAB_SHNDX:
            symtab_shndx_idx = i
    if symtab_idx < 0:
        return None

    sym_sh = shdrs[symtab_idx]
    strtab_idx = sym_sh[6]  # sh_link
    first_global = sym_sh[7]  # sh_info
    str_sh = shdrs[strtab_idx]

    sym_bytes = bytearray(data[sym_sh[4] : sym_sh[4] + sym_sh[5]])
    str_bytes = bytearray(data[str_sh[4] : str_sh[4] + str_sh[5]])
    num_syms = len(sym_bytes) // 16

    # Index existing symbol names and existing global UND symbols
    sym_names: List[str] = []
    sym_shndxs: List[int] = []
    global_undef_map: Dict[str, int] = {}
    for idx in range(num_syms):
        st_name, _val, _sz, st_info, _other, st_shndx = struct.unpack_from(
            "<IIIBBH", sym_bytes, idx * 16
        )
        nm = read_cstr(str_bytes, st_name)
        sym_names.append(nm)
        sym_shndxs.append(st_shndx)
        if idx >= first_global and st_shndx == SHN_UNDEF and (st_info >> 4) == STB_GLOBAL:
            global_undef_map[nm] = idx

    buf = bytearray(data)
    added_syms = 0
    changed = 0

    def get_or_add_undef_sym(name: str) -> int:
        nonlocal added_syms
        if name in global_undef_map:
            return global_undef_map[name]
        name_off = len(str_bytes)
        str_bytes.extend(name.encode("utf-8") + b"\x00")
        new_idx = len(sym_bytes) // 16
        sym_bytes.extend(
            struct.pack(
                "<IIIBBH",
                name_off,
                0,
                0,
                (STB_GLOBAL << 4) | STT_NOTYPE,
                0,
                SHN_UNDEF,
            )
        )
        global_undef_map[name] = new_idx
        added_syms += 1
        return new_idx

    for sh in shdrs:
        if sh[1] != SHT_REL:
            continue
        tgt_idx = sh[7]  # sh_info = target section index
        if tgt_idx >= len(shdrs):
            continue
        tgt_name = read_cstr(shstrtab, shdrs[tgt_idx][0])
        if not (tgt_name == ".text" or tgt_name.startswith(".text.")):
            continue
        rel_off, rel_sz = sh[4], sh[5]
        for pos in range(rel_off, rel_off + rel_sz, 8):
            r_offset, r_info = struct.unpack_from("<II", buf, pos)
            r_type = r_info & 0xFF
            if r_type not in BRANCH_RELOC_TYPES:
                continue
            r_sym = r_info >> 8
            if r_sym >= len(sym_names) or sym_shndxs[r_sym] != SHN_UNDEF:
                continue
            orig_name = sym_names[r_sym]
            veneer_name = remap.get(orig_name)
            if veneer_name is None:
                continue
            new_sym_idx = get_or_add_undef_sym(veneer_name)
            struct.pack_into("<I", buf, pos + 4, (new_sym_idx << 8) | r_type)
            changed += 1

    if changed == 0:
        return None

    # Append updated .strtab, .symtab, (optional .symtab_shndx), and new shdr table
    if len(buf) % 4:
        buf.extend(b"\x00" * (4 - (len(buf) % 4)))
    new_str_off = len(buf)
    buf.extend(str_bytes)
    shdrs[strtab_idx][4] = new_str_off
    shdrs[strtab_idx][5] = len(str_bytes)

    if len(buf) % 4:
        buf.extend(b"\x00" * (4 - (len(buf) % 4)))
    new_sym_off = len(buf)
    buf.extend(sym_bytes)
    shdrs[symtab_idx][4] = new_sym_off
    shdrs[symtab_idx][5] = len(sym_bytes)

    if symtab_shndx_idx >= 0 and added_syms > 0:
        shx = shdrs[symtab_shndx_idx]
        shx_bytes = bytearray(data[shx[4] : shx[4] + shx[5]])
        shx_bytes.extend(b"\x00" * (4 * added_syms))
        if len(buf) % 4:
            buf.extend(b"\x00" * (4 - (len(buf) % 4)))
        shdrs[symtab_shndx_idx][4] = len(buf)
        shdrs[symtab_shndx_idx][5] = len(shx_bytes)
        buf.extend(shx_bytes)

    if len(buf) % 4:
        buf.extend(b"\x00" * (4 - (len(buf) % 4)))
    new_shoff = len(buf)
    for sh in shdrs:
        buf.extend(struct.pack("<10I", *sh))
    struct.pack_into("<I", buf, 32, new_shoff)
    return bytes(buf)


def process_archive(
    archive_path: Path,
    ar_exe: str,
    ranlib_exe: str,
    ram_objs: Set[str],
    ram_to_mram: Dict[str, str],
    mram_to_ram: Dict[str, str],
) -> int:
    if not archive_path.exists():
        return 0
    members = subprocess.check_output([ar_exe, "t", str(archive_path)], text=True).splitlines()
    members = [m.strip() for m in members if m.strip()]
    if not members:
        return 0

    tmp_dir = Path(tempfile.mkdtemp(prefix="p723_veneer_"))
    try:
        subprocess.run([ar_exe, "x", str(archive_path)], cwd=tmp_dir, check=True)
        modified: List[str] = []
        for m in members:
            base = os.path.basename(m)
            if base in ("veneers_ram.S.obj", "veneers_mram.S.obj"):
                continue
            obj_path = tmp_dir / base
            if not obj_path.exists():
                continue
            remap = ram_to_mram if base in ram_objs else mram_to_ram
            patched = patch_elf32_obj(obj_path.read_bytes(), remap)
            if patched is not None:
                obj_path.write_bytes(patched)
                modified.append(base)
        if modified:
            subprocess.run([ar_exe, "r", str(archive_path)] + modified, cwd=tmp_dir, check=True)
            subprocess.run([ranlib_exe, str(archive_path)], check=True)
        return len(modified)
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True, type=Path)
    ap.add_argument("--dict", required=True, type=Path)
    ap.add_argument("--map", required=True, type=Path)
    ap.add_argument("--ar", required=True)
    ap.add_argument("--ranlib", required=True)
    args = ap.parse_args()

    vmap = json.loads(args.map.read_text(encoding="utf-8"))
    ram_objs = parse_ram_objs(args.dict)

    archives = [
        args.build_dir / "app" / "libapp.a",
        args.build_dir / "modules" / "hal_nordic" / "nrfx" / "libmodules__hal_nordic__nrfx.a",
        args.build_dir / "zephyr" / "drivers" / "spi" / "libdrivers__spi.a",
        args.build_dir / "zephyr" / "drivers" / "timer" / "libdrivers__timer.a",
    ]
    total_mod = 0
    for ar_path in archives:
        total_mod += process_archive(
            ar_path,
            args.ar,
            args.ranlib,
            ram_objs,
            vmap["ram_to_mram"],
            vmap["mram_to_ram"],
        )
    print(f"p723_retarget_veneers: updated {total_mod} object(s) across {len(archives)} archives")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
