#!/usr/bin/env python3
"""Compile the board ADT and run the converter's own rules on it.

dtc only checks syntax: every ADT mistake this port has hit was accepted by dtc and rejected by
unixnu when it generated the payload. Those rules are:

  * the arm-io window is 16 MiB aligned from the LOWEST exported register, so exporting a node below
    16 MiB (SPI4 at 0xa90000 is 10.6 MiB) makes the base 0 and refuses the whole tree;
  * a bus node's #address-cells/#size-cells is what the converter uses to read that node's OWN reg,
    so an override there makes it read the address as 0;
  * a child with a reg under a bus needs that bus to have ranges.

This runs the real functions from the core instead of re-implementing them.

usage: python3 tools/check-adt.py [--core scripts-dir] <dts> <soc-dts-dir>
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dts', type=Path)
    ap.add_argument('socdir', type=Path)
    ap.add_argument('--core', type=Path,
                    default=Path(__file__).resolve().parents[1] / 'src/UniXNU/scripts')
    args = ap.parse_args()

    sys.path.insert(0, str(args.core))
    from unixnu import devicetree as dt

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / 'adt.dtb'
        subprocess.run(['dtc', '-I', 'dts', '-O', 'dtb', '-o', str(out),
                        '-i', str(args.socdir), '-i', str(args.dts.parent), str(args.dts)],
                       check=True, capture_output=True)
        fdt = dt.read_fdt(out.read_bytes())
        hardware = [e for e in fdt.walk()
                    if 'unixnu,adt-name' in e.properties and e.enabled()]
        names = [e.strings('unixnu,adt-name')[0] for e in hardware]
        print(f'exported: {" ".join(names)}')
        for entry, name in zip(hardware, names):
            if 'reg' not in entry.properties:
                continue
            for address, size in dt.registers(entry):
                physical = dt.physical(entry.parent, address, size)
                if physical < (1 << 24):
                    print(f'{name}: {address:#x} -> {physical:#x} is below 16 MiB, so exporting it '
                          f'zeroes the arm-io window', file=sys.stderr)
                    return 1
        try:
            base, size = dt.arm_io_window(hardware)
        except Exception as exc:  # noqa: BLE001 - the core raises plain Error
            print(f'converter refused the tree: {exc}', file=sys.stderr)
            return 1
        print(f'arm-io base=0x{base:x} size=0x{size:x}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
