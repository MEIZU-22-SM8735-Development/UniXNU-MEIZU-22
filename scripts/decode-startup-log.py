#!/usr/bin/env python3
"""Decode the kernel's own startup trace against a linked kernel image.

Why this exists: with `startup_debug=1` the kernel logs every startup subsystem and every
startup function it is about to call:

    kernel_bootstrap: zalloc
    kernel_startup_initialize_upto[7, rank 0]: 0xfffffff00753fdf0(0x0)

A hang prints nothing after the last such line, so that line names the function the kernel
died in -- but only if the printed pointer can be resolved. This tool resolves it, and with
no log it prints the whole startup table in run order for a photo to be compared against.

The linked kernel keeps one `__startup_<subsystem>_entry_<function>_<line>` symbol per
registered initializer, so the table comes straight from the symbol table. This board boots
without a KASLR slide (panic return addresses have matched the static layout), so printed
addresses are used as-is; `--slide` is accepted for the day that stops being true.

Usage:
    decode-startup-log.py --kernel <kernel.macho> [--log <captured text>] [--slide 0x...]
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

SUBSYSTEMS = [
    'NONE', 'TUNABLES', 'TIMEOUTS', 'LOCKS', 'KPRINTF', 'PMAP_STEAL', 'KMEM', 'ZALLOC',
    'PERCPU', 'SCHED', 'EVENT', 'CODESIGNING', 'KTRACE', 'OSLOG', 'MACH_IPC', 'THREAD_CALL',
    'SYSCTL', 'EARLY_BOOT',
]
# Mach-O decorates the C name, so the symbol reads ___startup_KPRINTF_entry_PE_init_kprintf_107.
STARTUP_SYMBOL = re.compile(r'_+startup_([A-Z0-9]+)_entry_(\S+?)_\d+$')
TRACE_LINE = re.compile(r'kernel_startup_initialize_upto\[(\d+), rank (-?\d+)\]: (0x[0-9a-f]+)\((0x[0-9a-f]+)\)')
PHASE_LINE = re.compile(r'kernel_bootstrap: (\S+)')


def nm(kernel):
    out = subprocess.run(['llvm-nm', '--defined-only', '-n', str(kernel)],
                         capture_output=True, text=True)
    if out.returncode:
        sys.exit(out.stderr.strip() or 'llvm-nm failed')
    symbols = []
    for line in out.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                symbols.append((int(parts[0], 16), parts[1], parts[2]))
            except ValueError:
                continue
    return symbols


def subsystem_name(index):
    return SUBSYSTEMS[index] if 0 <= index < len(SUBSYSTEMS) else f'SUB{index}'


def startup_table(symbols):
    rows = []
    for address, _, name in symbols:
        match = STARTUP_SYMBOL.search(name)
        if not match:
            continue
        rows.append((address, match.group(1), match.group(2)))
    return rows


def resolve(symbols, address):
    """Nearest symbol at or below the address, with its offset."""
    best = None
    for candidate, kind, name in symbols:
        if kind in ('T', 't', 'D', 'd', 'S', 's') and candidate <= address:
            if best is None or candidate > best[0]:
                best = (candidate, name)
    if best is None:
        return None
    return f'{best[1]}+0x{address - best[0]:x}' if address != best[0] else best[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--kernel', required=True, type=Path, help='linked kernel.macho')
    parser.add_argument('--log', type=Path, help='captured screen/USB log to annotate')
    parser.add_argument('--slide', default='0x0', help='KASLR slide to subtract (default 0x0)')
    args = parser.parse_args()
    slide = int(args.slide, 16)
    symbols = nm(args.kernel)
    table = startup_table(symbols)

    if not args.log:
        print(f'{len(table)} startup initializers, in run order:')
        for address, subsystem, function in table:
            print(f'  0x{address:016x}  {subsystem:<12}  {function}')
        return

    text = args.log.read_text(errors='replace')
    last_phase = None
    print('startup trace:')
    for line in text.splitlines():
        phase = PHASE_LINE.search(line)
        if phase:
            last_phase = phase.group(1)
            print(f'  phase    {last_phase}')
            continue
        trace = TRACE_LINE.search(line)
        if not trace:
            continue
        subsystem = int(trace.group(1))
        rank = int(trace.group(2))
        pointer = int(trace.group(3), 16) - slide
        name = resolve(symbols, pointer)
        print(f'  subsys={subsystem_name(subsystem):<12} rank={rank:<11} '
              f'{pointer:#018x} {name or "<unresolved>"}')
    if last_phase is None and 'kernel_bootstrap' not in text:
        print('  (no startup_debug output found: the kernel died before STARTUP_SUB_TUNABLES '
              'logging, or the log predates startup_debug=1)')


if __name__ == '__main__':
    main()
