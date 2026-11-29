#!/usr/bin/env python3
"""Suggest the native function a fileset binding should name, by code identity.

Why this exists: the reviewed fixtures pair "the original kernel function a kext calls" with
"the function this kernel has". For most of them a string, a vtable or the shape matcher does
the pairing; for the rest (tiny stubs, hand-written copy loops, lock wrappers) the only usable
evidence is that both sides are the same code. This prints that evidence: a normalized
instruction signature for the original function and every native function that matches it, so
the reviewer sees the sequences rather than trusting a name.

The signature keeps mnemonics and register operands and masks immediates, branch targets and
adrp/add pairs, which is what differs between two builds of the same source. It is a suggestion
tool, not an oracle: a single match is strong evidence, several matches mean keep looking.

Usage:
    suggest-binding.py --original <kernelcache.decompressed> --native <kernel.macho> \
        --target 0xfffffe000b43f330 [--instructions 24] [--limit 10]
"""

import argparse
import re
import sys
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[1]


def find_kit():
    """Locate kits/XnuPrelink: this script may be run from the device repo or the workspace."""
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'src' / 'UniXNU' / 'kits' / 'XnuPrelink'
        if candidate.is_dir():
            return candidate
    raise SystemExit('kits/XnuPrelink not found above ' + str(Path(__file__).resolve()))


sys.path.insert(0, str(find_kit()))

import capstone  # noqa: E402
from kc_image import Image  # noqa: E402
from fileset_match import Side  # noqa: E402

IMMEDIATE = re.compile(r'#?-?0x[0-9a-f]+')


SIGNING = {'pacibsp', 'paciasp', 'autibsp', 'autiasp', 'bti'}


def signature(code, address, count):
    """Mnemonic plus register operands, with immediates and entry markers removed.

    ARM64e builds differ in whether a function opens with `bti c`, `pacibsp` or both, and in
    every immediate; neither says anything about which function this is.
    """
    disassembler = capstone.Cs(capstone.CS_ARCH_ARM64, capstone.CS_MODE_ARM)
    signature = []
    for instruction in disassembler.disasm(code, address):
        if instruction.mnemonic in SIGNING:
            continue
        operands = IMMEDIATE.sub('#', instruction.op_str.replace(' ', ''))
        signature.append(f'{instruction.mnemonic} {operands}')
        if len(signature) >= count:
            break
    return signature


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--original', required=True, type=Path)
    parser.add_argument('--native', required=True, type=Path)
    parser.add_argument('--target', required=True, help='original function start, e.g. 0xfffffe000b43f330')
    parser.add_argument('--instructions', type=int, default=20)
    parser.add_argument('--limit', type=int, default=8)
    parser.add_argument('--kernel-entry', default='com.apple.kernel')
    args = parser.parse_args()

    raw = args.original.read_bytes()
    outer = Image(raw)
    if args.kernel_entry not in outer.entries:
        sys.exit(f'{args.kernel_entry} is not a fileset entry of {args.original}')
    entry_offset = outer.entries[args.kernel_entry][1]
    original = Image(raw, entry_offset)
    original_side = Side(original, original.fixups(), original.mapped())

    target = int(args.target, 16)
    function = original_side.functions.get(target)
    if function is None:
        sys.exit(f'{target:#x} is not a function start in {args.original}')
    wanted = signature(original.read(target, function['end'] - target), target, args.instructions)
    print(f'original {target:#x} ({function["end"] - target} bytes), normalized:')
    for line in wanted:
        print(f'  {line}')

    native = Image(args.native.read_bytes())
    native_reads = [s for s in native.segments if s['size'] and s['filesize']]
    # Image.symbols() is the matcher's own view and is empty for a linked collection, so the
    # candidate set comes from the symbol table directly -- the same names llvm-nm reports.
    import subprocess
    symbols = {}
    for line in subprocess.run(['llvm-nm', '--defined-only', '-n', str(args.native)],
                               capture_output=True, text=True).stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[1] in ('T', 't', 'S', 's'):
            try:
                symbols.setdefault(int(parts[0], 16), []).append(parts[2])
            except ValueError:
                continue
    names = {address: sorted(values) for address, values in symbols.items()}
    starts = sorted(address for address in names
                    if any(s['va'] <= address < s['va'] + s['filesize'] and s['name'] in
                           ('__TEXT_EXEC', '__TEXT_BOOT_EXEC') for s in native_reads))
    print(f'\nsearching {len(starts)} named native functions')

    matches = []
    for start in starts:
        segment = next((s for s in native_reads if s['va'] <= start < s['va'] + s['filesize']), None)
        if segment is None:
            continue
        # Read past the requested count: entry markers (bti/pacibsp) are dropped from the
        # signature, so a window of exactly count instructions keeps fewer than count.
        end = min(start + (args.instructions + 4) * 4, segment['va'] + segment['filesize'])
        # Compare on the shorter of the two: an original shorter than --instructions would
        # otherwise never match, which is exactly the tiny-stub case this tool exists for.
        count = min(len(wanted), args.instructions)
        if signature(native.read(start, end - start), start, count) == wanted[:count]:
            matches.append(start)

    print(f'\n{len(matches)} native function(s) with the same {len(wanted)}-instruction signature:')
    for start in matches[:args.limit]:
        label = ', '.join(names.get(start, ())) or '<no symbol>'
        print(f'  {start:#x}  {label}')
    if len(matches) > args.limit:
        print(f'  ... and {len(matches) - args.limit} more')
    if len(matches) == 1:
        print('\nsingle match: record the instruction sequence above as the evidence, and give this '
              'symbol in the fixture after confirming the contract (arguments, return value).')


if __name__ == '__main__':
    main()
