#!/usr/bin/env python3
"""Enable the board-proven Rock 4D UARTs inside the committed device tree blob.

The repo tracks `os/StarryOS/configs/board/rock-4d.dtb` as a vendor binary with
no in-tree DTS source, so the change is applied by decompiling, rewriting the
targeted properties, and recompiling. Every step is verified: the edit is
restricted to the listed nodes, and the recompiled blob must decompile back to
the exact same text.

Nodes stay otherwise untouched on purpose. `status` alone does not put a UART on
the 40-pin header: the vendor tree points `pinctrl-0` at the m0 groups, two of
which collide with enabled functions (uart4m0 with the Wi-Fi chip enable,
uart10m0 with the Ethernet RX). The replacement groups are the ones Radxa routes
to the header.

Usage:
    python3 scripts/dtb/rock4d_enable_uart.py             # show the planned diff
    python3 scripts/dtb/rock4d_enable_uart.py --write     # rewrite the .dtb
"""

import argparse
import hashlib
import subprocess
import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DTB = REPO_ROOT / "os/StarryOS/configs/board/rock-4d.dtb"

# node path -> (label, wanted pinctrl-0 phandle, header pins for TX/RX loopback)
TARGETS = {
    "serial@2ad60000": ("uart3", "0x4f5", "pin26/pin31 (uart3m2)"),
    "serial@2ad70000": ("uart4", "0x4fa", "pin11/pin15 (uart4m1)"),
    "serial@2ada0000": ("uart7", "0x161", "pin16/pin18 (uart7m0)"),
    "serial@2afc0000": ("uart10", "0x523", "pin12/pin40 (uart10m1)"),
}


def run(args):
    return subprocess.run(args, check=True, capture_output=True, text=True).stdout


def decompile(dtb):
    return run(["dtc", "-I", "dtb", "-O", "dts", str(dtb)])


def node_block(lines, node):
    head = f"\t{node} {{"
    start = next(i for i, line in enumerate(lines) if line == head)
    for index in range(start + 1, len(lines)):
        if lines[index] == "\t};":
            return start, index
    raise AssertionError(f"{node}: closing brace not found")


def enable_node(lines, node, want_pinctrl):
    start, end = node_block(lines, node)
    body = lines[start : end + 1]
    changed = []

    for index, line in enumerate(body):
        if 'status = "' in line:
            current = line.split('"')[1]
            indent = line[: len(line) - len(line.lstrip("\t"))]
            if current == "disabled":
                body[index] = f'{indent}status = "okay";'
                changed.append("status")
            elif current != "okay":
                raise AssertionError(f"{node}: unexpected status {current!r}")
        elif line.strip().startswith("pinctrl-0 ="):
            current = line.split("<")[1].split(">")[0]
            if current != want_pinctrl:
                indent = line[: len(line) - len(line.lstrip("\t"))]
                body[index] = f"{indent}pinctrl-0 = <{want_pinctrl}>;"
                changed.append(f"pinctrl-0 {current}->{want_pinctrl}")

    lines[start : end + 1] = body
    return changed or ["already enabled"]


def compile_dts(dts_text, out_path):
    subprocess.run(
        ["dtc", "-i", "dts", "-o", str(out_path), "-"],
        input=dts_text,
        check=True,
        capture_output=True,
        text=True,
    )


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dtb", type=Path, default=DEFAULT_DTB)
    parser.add_argument("--write", action="store_true", help="replace the .dtb in place")
    args = parser.parse_args()

    original = decompile(args.dtb)
    lines = original.splitlines()

    summary = []
    for node, (label, want_pinctrl, pins) in TARGETS.items():
        summary.append((label, enable_node(lines, node, want_pinctrl), pins))

    edited = "\n".join(lines) + "\n"
    with tempfile.TemporaryDirectory() as tmp:
        rebuilt = Path(tmp) / "rock-4d.dtb"
        compile_dts(edited, rebuilt)
        if decompile(rebuilt) != edited:
            raise AssertionError("recompile is not lossless; refusing to write")
        digest = sha256(rebuilt)
        if args.write:
            args.dtb.write_bytes(rebuilt.read_bytes())

    for label, changes, pins in summary:
        print(f"{label}: {', '.join(changes)}  [{pins}]")
    print(f"dtb sha256 {digest} ({'written' if args.write else 'dry run'})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
