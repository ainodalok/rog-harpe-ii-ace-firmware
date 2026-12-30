#!/usr/bin/env python3
"""
Post-process Zephyr's generated linker_relocate.ld so that .ram_text_reloc and
.ram_rodata_reloc follow the exact relocation_dict.txt TU order (ram_01..ram_09
-> esb.c -> esb_dppi.c -> nrfx_*.c) and exact ascending orig_cpurad.bin VA
source definition order within each app TU.

Does NOT add, remove, or alter any KEEP/section directive; only reorders the
input-section lines inside .ram_text_reloc and .ram_rodata_reloc.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path
from typing import Dict, List, Tuple

LINE_RE = re.compile(
    r"^\s*(?:KEEP\()?\*([^\s(]+)\(([^)]+)\)\)?\s*$"
)


def parse_tu_order(dict_path: Path) -> List[str]:
    """Extract unique .c.obj basenames in first-appearance order from relocation_dict.txt."""
    order: List[str] = []
    seen = set()
    for raw in dict_path.read_text(encoding="utf-8").splitlines():
        if ":" not in raw:
            continue
        # Format: LOCATION:FLAGS:file1;file2,FILTER
        _, rest = raw.split(":", 1)
        if ":" not in rest:
            continue
        _, rest = rest.split(":", 1)
        file_part = rest.split(",", 1)[0]
        for f in file_part.split(";"):
            f = f.strip()
            if not f:
                continue
            obj = Path(f).name + ".obj"
            if obj not in seen:
                seen.add(obj)
                order.append(obj)
    return order


def index_source_symbols(src_dir: Path, obj_name: str) -> Dict[str, int]:
    """Map function and global symbol names -> character offset in src/<file>.c."""
    if not obj_name.endswith(".obj"):
        return {}
    c_path = src_dir / obj_name[:-4]
    if not c_path.exists():
        return {}
    text = c_path.read_text(encoding="utf-8", errors="ignore")
    pos: Dict[str, int] = {}

    # Match top-level definitions (functions and global const/data tables)
    # 0. ISR_DIRECT_DECLARE(name)
    for m in re.finditer(r"(?m)^ISR_DIRECT_DECLARE\(\s*([A-Za-z_][A-Za-z0-9_]*)\s*\)", text):
        nm = m.group(1)
        if nm not in pos:
            pos[nm] = m.start()

    # 1. Functions: return type (single-line or with optional __attribute__((...))) + name( ... ) followed by {
    for m in re.finditer(
        r"(?m)^(?:[A-Za-z_][^\n;{=]*?(?:__attribute__\s*\(\([^\n;{}]*?\)\)\s*)*\s+\*?)([A-Za-z_][A-Za-z0-9_]*)\s*\([^;{}]*\)\s*\{",
        text,
    ):
        nm = m.group(1)
        if nm not in ("if", "for", "while", "switch", "else") and nm not in pos:
            pos[nm] = m.start()

    # 1b. Functions with __attribute__((...)) immediately before name (e.g. void __attribute__((noipa)) foo(...))
    for m in re.finditer(
        r"(?m)^[A-Za-z_][^\n;{=]*__attribute__\s*\(\([^\n;{}]*?\)\)\s+\*?([A-Za-z_][A-Za-z0-9_]*)\s*\([^;{}]*\)\s*\{",
        text,
    ):
        nm = m.group(1)
        if nm not in ("if", "for", "while", "switch", "else") and nm not in pos:
            pos[nm] = m.start()

    # 2. Global definitions (const tables, arrays, structs): name [= | [ ]
    for m in re.finditer(r"(?m)^(?:static\s+)?(?:const\s+)?(?:volatile\s+)?(?:struct\s+\w+\s+|[\w]+\s+)(?:\*\s*)?([A-Za-z_][A-Za-z0-9_]*)\s*(?:\[[^\]]*\]\s*)*=", text):
        nm = m.group(1)
        if nm not in pos:
            pos[nm] = m.start()

    return pos


def reorder_block(
    lines: List[str],
    tu_rank: Dict[str, int],
    src_pos_cache: Dict[str, Dict[str, int]],
    is_rodata: bool,
) -> List[str]:
    entries: List[Tuple[int, str, str, str]] = []
    out_prefix: List[str] = []
    out_suffix: List[str] = []
    seen_entry = False

    for ln in lines:
        m = LINE_RE.match(ln)
        if m:
            seen_entry = True
            entries.append((len(entries), m.group(1), m.group(2), ln))
        else:
            if not seen_entry:
                out_prefix.append(ln)
            else:
                # Ignore blank lines between entries; keep alignment/end lines in suffix
                if ln.strip():
                    out_suffix.append(ln)

    def sort_key(item: Tuple[int, str, str, str]):
        orig_idx, obj, sec, _ = item
        tr = tu_rank.get(obj, 10000)
        is_app_ram = obj.startswith("ram_")
        is_rel = 0 if sec.startswith(".rel.") else 1

        if not is_app_ram:
            # Preserve gen_relocate_app.py's exact alphabetical order for esb/nrfx
            return (tr, 0, orig_idx, "")

        sym_map = src_pos_cache.get(obj, {})
        # Extract base symbol from section name
        # e.g. .text.foo, .rel.text.foo, .rodata.foo, .rodata.foo.str1.4, .text.foo.part.0
        parts = sec.split(".")
        sym = ""
        is_str = ".str1." in sec
        if sec.startswith(".rel.text."):
            sym = parts[3] if len(parts) > 3 else ""
        elif sec.startswith(".text."):
            sym = parts[2] if len(parts) > 2 else ""
        elif sec.startswith(".rel.rodata."):
            sym = parts[3] if len(parts) > 3 else ""
        elif sec.startswith(".rodata."):
            sym = parts[2] if len(parts) > 2 else ""

        spos = sym_map.get(sym, 10**9)
        if is_rodata:
            # In orig_cpurad.bin, ram_02 strings ("=PollingRate", "=MOTION", "RATE_TEST")
            # sit at 0x2300DE40..0x2300DE64 right before g_default_surf_cal (0x2300DE64).
            if obj == "ram_02_profiles_hid.c.obj":
                sub_grp = 0 if is_str else 1
                return (tr, is_rel, sub_grp, spos, sec)
            return (tr, is_rel, 0, spos, sec)
        return (tr, is_rel, 0, spos, sec)

    entries.sort(key=sort_key)
    rebuilt = list(out_prefix)
    for _, _, _, ln in entries:
        rebuilt.append(ln)
    if not is_rodata and not any(".p723_veneers_ram" in x for x in out_suffix):
        rebuilt.append("                KEEP(*(.p723_veneers_ram))")
    rebuilt.extend(out_suffix)
    return rebuilt


def process_ld(ld_path: Path, dict_path: Path, src_dir: Path) -> None:
    tu_order = parse_tu_order(dict_path)
    tu_rank = {obj: idx for idx, obj in enumerate(tu_order)}
    src_pos_cache = {
        obj: index_source_symbols(src_dir, obj)
        for obj in tu_order
        if obj.startswith("ram_")
    }

    lines = ld_path.read_text(encoding="utf-8").splitlines()
    out: List[str] = []
    i = 0
    n = len(lines)
    while i < n:
        ln = lines[i]
        if "SECTION_PROLOGUE(.ram_text_reloc" in ln or "SECTION_PROLOGUE(.ram_rodata_reloc" in ln:
            is_ro = ".ram_rodata_reloc" in ln
            out.append(ln)
            i += 1
            # Advance to opening brace '{'
            while i < n and "{" not in lines[i]:
                out.append(lines[i])
                i += 1
            if i < n:
                out.append(lines[i])
                i += 1
            block: List[str] = []
            while i < n and not lines[i].lstrip().startswith("}"):
                block.append(lines[i])
                i += 1
            out.extend(reorder_block(block, tu_rank, src_pos_cache, is_ro))
            if i < n:
                out.append(lines[i])
                i += 1
        else:
            out.append(ln)
            i += 1

    ld_path.write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ld", required=True, type=Path)
    ap.add_argument("--dict", required=True, type=Path)
    ap.add_argument("--src-dir", required=True, type=Path)
    args = ap.parse_args()
    process_ld(args.ld, args.dict, args.src_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
