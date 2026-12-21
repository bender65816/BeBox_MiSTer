#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 bender
"""Compile bare-metal 32-bit Big-Endian PowerPC 603e C/ASM tests using Clang + ld.lld."""
import argparse
import pathlib
import subprocess
import sys


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("sources", nargs="+", help="Input .S / .c / .ld files")
    ap.add_argument("-o", "--out", required=True, help="Output flat binary (.bin)")
    ap.add_argument("--elf", help="Optional output ELF path")
    ap.add_argument("--text", default="0xfff00000", help="Base text address if no .ld script")
    args = ap.parse_args()

    out_bin = pathlib.Path(args.out)
    out_bin.parent.mkdir(parents=True, exist_ok=True)
    out_elf = pathlib.Path(args.elf) if args.elf else out_bin.with_suffix(".elf")

    objs = []
    ld_script = None
    for src in args.sources:
        p = pathlib.Path(src)
        if p.suffix == ".ld":
            ld_script = p
            continue
        obj = out_bin.parent / (out_bin.stem + "_" + p.stem + ".o")
        cmd = [
            "clang", "-c",
            "--target=powerpc-unknown-elf",
            "-mcpu=603e",
            "-O2",
            "-ffreestanding",
            "-fno-builtin",
            str(p),
            "-o", str(obj),
        ]
        subprocess.check_call(cmd)
        objs.append(str(obj))

    link_cmd = ["ld.lld", "-EB"]
    if ld_script:
        link_cmd += ["-T", str(ld_script)]
    else:
        link_cmd += [f"-Ttext={args.text}"]
    link_cmd += objs + ["-o", str(out_elf)]
    subprocess.check_call(link_cmd)

    subprocess.check_call(["llvm-objcopy", "-O", "binary", str(out_elf), str(out_bin)])
    return 0


if __name__ == "__main__":
    sys.exit(main())
