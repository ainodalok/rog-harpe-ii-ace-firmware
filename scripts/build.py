#!/usr/bin/env python3
"""
Cross-platform dual-core build & SUIT packaging script for
ASUS ROG Harpe II Ace (P723, Nordic nRF54H20 cpurad + cpuapp).

Supports:
  --target custom    Builds firmware/{cpuapp,cpurad} -> P723_CUSTOM.bin
  --target baseline  Builds baseline/v08_00_17/{cpuapp,cpurad} and verifies
                     bit-exact 0-byte-diff SHA-256 against stock V08_00_17
"""

from __future__ import annotations

import argparse
import hashlib
import os
import pathlib
import shutil
import subprocess
import sys
from typing import Dict, List, Optional

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(SCRIPT_DIR))
import suit_pack  # noqa: E402

BASELINE_EXPECTED_SUIT_SHA256 = (
    "c9ba63e44b418e0806c2442c4cb83bcb34e77acbe14fbac30cb28dc74fbac3a8"
)
BASELINE_EXPECTED_CPURAD_SHA256 = (
    "d57c49a66590aa7403b0ad09ed46a0a962516e868df14a164b764313278cbdda"
)
BASELINE_EXPECTED_CPUAPP_SHA256 = (
    "47ad68b1a5736585e414a952fd8d5ba4e0b28bb7a2f74fff1d6283cb1ac189ba"
)

NCS_MODULE_RELPATHS = [
    "nrf",
    "nrfxlib",
    "modules/hal/nordic",
    "modules/hal/cmsis",
    "modules/lib/zcbor",
    "modules/lib/picolibc",
    "modules/debug/segger",
    "modules/hal/libmetal",
    "modules/lib/open-amp",
    "modules/lib/suit-generator",
    "modules/lib/suit-processor",
    "modules/crypto/mbedtls",
    "modules/crypto/oberon-psa-crypto",
]


def resolve_ncs_workspace(ncs_root: pathlib.Path) -> tuple[pathlib.Path, pathlib.Path]:
    """
    Accept either:
      - an NCS root containing `v3.0.0-preview1/zephyr` (and optional `toolchain/`)
      - or a direct NCS workspace containing `zephyr/` and `nrf/`
    Returns (ncs_root_for_toolchain, ncs_workspace).
    """
    if (ncs_root / "v3.0.0-preview1" / "zephyr").is_dir():
        return ncs_root, ncs_root / "v3.0.0-preview1"
    if (ncs_root / "zephyr").is_dir():
        return ncs_root.parent, ncs_root
    raise FileNotFoundError(
        f"Could not locate NCS v3.0.0-preview1 Zephyr tree under: {ncs_root}\n"
        f"Pass --ncs-root <path> or set the NCS_ROOT environment variable."
    )


def verify_mpu_patch(zephyr_base: pathlib.Path) -> None:
    """Verify patches/zephyr_nrf54h20_mpu.patch is applied to Zephyr."""
    mpu_hdr = zephyr_base / "include" / "zephyr" / "arch" / "arm" / "mpu" / "arm_mpu_v8.h"
    mpu_reg = zephyr_base / "soc" / "nordic" / "common" / "nrf54hx_nrf92x_mpu_regions.c"
    hdr_text = mpu_hdr.read_text(encoding="utf-8")
    reg_text = mpu_reg.read_text(encoding="utf-8")

    hdr_ok = "IF_ENABLED(CONFIG_XIP, (NOT_EXEC |))" not in hdr_text
    reg_ok = "RAM21_SHARED" in reg_text
    if not (hdr_ok and reg_ok):
        patch_path = REPO_ROOT / "patches" / "zephyr_nrf54h20_mpu.patch"
        raise RuntimeError(
            f"Required Zephyr MPU patch is NOT applied to {zephyr_base}!\n"
            f"Apply it once with:\n"
            f"  git -C \"{zephyr_base}\" apply \"{patch_path}\""
        )


def build_env(
    ncs_root: pathlib.Path,
    ncs_ws: pathlib.Path,
    toolchain_arg: Optional[pathlib.Path],
) -> Dict[str, str]:
    """Assemble child-process build environment without hardcoding user paths."""
    env = os.environ.copy()
    env["ZEPHYR_BASE"] = str(ncs_ws / "zephyr")
    env["ZEPHYR_TOOLCHAIN_VARIANT"] = env.get("ZEPHYR_TOOLCHAIN_VARIANT", "zephyr")

    path_entries: List[str] = []
    tc_bundle: Optional[pathlib.Path] = None

    # Resolve Zephyr SDK / bundled NCS toolchain directory
    sdk_dir: Optional[pathlib.Path] = None
    if toolchain_arg is not None:
        if (toolchain_arg / "opt" / "zephyr-sdk").is_dir():
            tc_bundle = toolchain_arg
            sdk_dir = toolchain_arg / "opt" / "zephyr-sdk"
        else:
            sdk_dir = toolchain_arg
    elif env.get("ZEPHYR_SDK_INSTALL_DIR"):
        sdk_dir = pathlib.Path(env["ZEPHYR_SDK_INSTALL_DIR"])
    elif (ncs_root / "toolchain" / "opt" / "zephyr-sdk").is_dir():
        tc_bundle = ncs_root / "toolchain"
        sdk_dir = tc_bundle / "opt" / "zephyr-sdk"

    if tc_bundle is None and (ncs_root / "toolchain").is_dir():
        tc_bundle = ncs_root / "toolchain"

    if tc_bundle is not None:
        for rel in (
            "",
            "mingw64/bin",
            "bin",
            "opt/bin",
            "opt/bin/Scripts",
            "opt/nanopb/generator-bin",
        ):
            p = tc_bundle / rel if rel else tc_bundle
            if p.is_dir():
                path_entries.append(str(p))

        # Use bundled NCS Python site-packages for CMake/Zephyr scripts when present
        py_root = tc_bundle / "opt" / "bin"
        if (py_root / "Lib" / "site-packages").is_dir():
            env["PYTHONPATH"] = os.pathsep.join(
                [
                    str(py_root),
                    str(py_root / "Lib"),
                    str(py_root / "Lib" / "site-packages"),
                ]
            )

    if sdk_dir is not None:
        env["ZEPHYR_SDK_INSTALL_DIR"] = str(sdk_dir)
        for rel in ("arm-zephyr-eabi/bin", "riscv64-zephyr-elf/bin"):
            p = sdk_dir / rel
            if p.is_dir():
                path_entries.append(str(p))

    if path_entries:
        env["PATH"] = os.pathsep.join(path_entries + [env.get("PATH", "")])

    return env


def run_step(cmd: List[str], env: Dict[str, str]) -> None:
    print(f"+ {' '.join(cmd)}")
    subprocess.run(cmd, env=env, check=True)


def build_core(
    *,
    name: str,
    src_dir: pathlib.Path,
    bld_dir: pathlib.Path,
    board: str,
    zephyr_modules: str,
    env: Dict[str, str],
    clean: bool,
) -> pathlib.Path:
    print(f"\n=== Building {name} ({board}) ===")
    if clean and bld_dir.exists():
        shutil.rmtree(bld_dir)

    cmake_exe = shutil.which("cmake", path=env.get("PATH")) or "cmake"
    ninja_exe = shutil.which("ninja", path=env.get("PATH")) or "ninja"

    if not (bld_dir / "build.ninja").is_file():
        run_step(
            [
                cmake_exe,
                "-GNinja",
                "-B",
                str(bld_dir),
                "-S",
                str(src_dir),
                f"-DBOARD={board}",
                f"-DZEPHYR_MODULES={zephyr_modules}",
            ],
            env=env,
        )

    run_step([ninja_exe, "-C", str(bld_dir)], env=env)
    out_bin = bld_dir / "zephyr" / "zephyr.bin"
    if not out_bin.is_file():
        raise FileNotFoundError(f"Expected compiled binary not found: {out_bin}")
    return out_bin


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Build dual-core nRF54H20 firmware and pack RFC 9124 SUIT image."
    )
    ap.add_argument(
        "--target",
        choices=("custom", "baseline"),
        default="custom",
        help="Build target: 'custom' (firmware/) or 'baseline' (baseline/v08_00_17/)",
    )
    ap.add_argument(
        "--ncs-root",
        type=pathlib.Path,
        default=None,
        help="Path to NCS root or NCS v3.0.0-preview1 workspace (env: NCS_ROOT, default: ./ncs)",
    )
    ap.add_argument(
        "--toolchain",
        type=pathlib.Path,
        default=None,
        help="Path to Zephyr SDK or NCS toolchain dir (env: ZEPHYR_SDK_INSTALL_DIR)",
    )
    ap.add_argument(
        "--build-dir",
        type=pathlib.Path,
        default=None,
        help="Build output root (default: build/<target>)",
    )
    ap.add_argument(
        "--out",
        type=pathlib.Path,
        default=None,
        help="Output SUIT .bin path (default: out/P723_CUSTOM.bin or out/P723_BASELINE_V08_00_17.bin)",
    )
    ap.add_argument(
        "--clean",
        action="store_true",
        help="Remove existing build directories before configuring CMake",
    )
    args = ap.parse_args(argv)

    ncs_root_raw = (
        args.ncs_root
        or (pathlib.Path(os.environ["NCS_ROOT"]) if os.environ.get("NCS_ROOT") else None)
        or (REPO_ROOT / "ncs")
    )
    ncs_root, ncs_ws = resolve_ncs_workspace(ncs_root_raw.resolve())
    verify_mpu_patch(ncs_ws / "zephyr")

    env = build_env(ncs_root, ncs_ws, args.toolchain.resolve() if args.toolchain else None)
    zephyr_modules = ";".join(str(ncs_ws / rel) for rel in NCS_MODULE_RELPATHS)

    if args.target == "custom":
        src_root = REPO_ROOT / "firmware"
        default_out = REPO_ROOT / "out" / "P723_CUSTOM.bin"
    else:
        src_root = REPO_ROOT / "baseline" / "v08_00_17"
        default_out = REPO_ROOT / "out" / "P723_BASELINE_V08_00_17.bin"

    bld_root = (args.build_dir or (REPO_ROOT / "build" / args.target)).resolve()
    out_bin = (args.out or default_out).resolve()

    app_bin = build_core(
        name="cpuapp",
        src_dir=src_root / "cpuapp",
        bld_dir=bld_root / "cpuapp",
        board="nrf54h20dk/nrf54h20/cpuapp",
        zephyr_modules=zephyr_modules,
        env=env,
        clean=args.clean,
    )
    rad_bin = build_core(
        name="cpurad",
        src_dir=src_root / "cpurad",
        bld_dir=bld_root / "cpurad",
        board="nrf54h20dk/nrf54h20/cpurad",
        zephyr_modules=zephyr_modules,
        env=env,
        clean=args.clean,
    )

    rad_bytes = rad_bin.read_bytes()
    app_bytes = app_bin.read_bytes()
    rad_sha = hashlib.sha256(rad_bytes).hexdigest()
    app_sha = hashlib.sha256(app_bytes).hexdigest()

    print("\n=== Partition & Binary Check ===")
    print(
        f"  cpurad.bin : {len(rad_bytes):6d} B / {suit_pack.CPURAD_CMEM_LIMIT} B "
        f"(free {suit_pack.CPURAD_CMEM_LIMIT - len(rad_bytes)} B)  sha256={rad_sha}"
    )
    print(
        f"  cpuapp.bin : {len(app_bytes):6d} B / {suit_pack.CPUAPP_CMEM_LIMIT} B "
        f"(free {suit_pack.CPUAPP_CMEM_LIMIT - len(app_bytes)} B)  sha256={app_sha}"
    )

    if len(rad_bytes) > suit_pack.CPURAD_CMEM_LIMIT:
        raise RuntimeError(f"cpurad.bin exceeds SUIT partition limit ({suit_pack.CPURAD_CMEM_LIMIT} B)!")
    if len(app_bytes) > suit_pack.CPUAPP_CMEM_LIMIT:
        raise RuntimeError(f"cpuapp.bin exceeds SUIT partition limit ({suit_pack.CPUAPP_CMEM_LIMIT} B)!")

    print("\n=== Packing & Verifying RFC 9124 Dual-Core SUIT Image ===")
    packed = suit_pack.pack(rad_bytes, app_bytes)
    vinfo = suit_pack.verify_suit(packed)

    out_bin.parent.mkdir(parents=True, exist_ok=True)
    out_bin.write_bytes(packed)

    print(f"  output           = {out_bin}")
    print(f"  total_size       = {vinfo['total_size']} B (0x{vinfo['total_size']:X})")
    print(f"  verified_digests = {vinfo['verified_digests']}/19 PASS")
    print(f"  sum32le          = 0x{vinfo['sum32le']:08X}")
    print(f"  file_sha256      = {vinfo['file_sha256']}")

    if args.target == "baseline":
        if rad_sha != BASELINE_EXPECTED_CPURAD_SHA256:
            raise RuntimeError(
                f"Baseline cpurad SHA-256 mismatch!\n"
                f"  expected = {BASELINE_EXPECTED_CPURAD_SHA256}\n"
                f"  actual   = {rad_sha}"
            )
        if app_sha != BASELINE_EXPECTED_CPUAPP_SHA256:
            raise RuntimeError(
                f"Baseline cpuapp SHA-256 mismatch!\n"
                f"  expected = {BASELINE_EXPECTED_CPUAPP_SHA256}\n"
                f"  actual   = {app_sha}"
            )
        if vinfo["file_sha256"] != BASELINE_EXPECTED_SUIT_SHA256:
            raise RuntimeError(
                f"Baseline SUIT SHA-256 mismatch!\n"
                f"  expected = {BASELINE_EXPECTED_SUIT_SHA256}\n"
                f"  actual   = {vinfo['file_sha256']}"
            )
        print("  baseline_verify  = 100.0000% BIT-EXACT 0-BYTE-DIFF MATCH (V08_00_17)!")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
