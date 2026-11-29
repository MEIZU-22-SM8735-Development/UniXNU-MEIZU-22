#!/usr/bin/env python3
"""Match many original functions against the native kernel's named functions at once.

Why this exists: the emit report lists the kext-facing kernel functions this kernel still
redirects to the panic stub (103 unique targets after tonight's bindings). Pairing them one
`fileset_match.py` run at a time is slow, and guessing names is how a binding ends up meaning
the wrong function. This indexes every named native function by a normalized instruction
signature once, then reports which original targets have a *single* candidate -- the only case
that is safe to turn into a fixture entry without further evidence.

Usage:
    batch-suggest.py --original <kernelcache.decompressed> --native <kernel.macho> \
        --report <kernel.json from the CI artifact> [--instructions 8] [--min-bytes 16]
"""

import argparse
import json
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[1]


def find_kit():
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
DISASSEMBLER = capstone.Cs(capstone.CS_ARCH_ARM64, capstone.CS_MODE_ARM)


def signature(code, address, count):
    """Mnemonic plus registers, immediates and entry markers dropped (they differ per build)."""
    out = []
    for instruction in DISASSEMBLER.disasm(code, address):
        if instruction.mnemonic in SIGNING:
            continue
        out.append(f'{instruction.mnemonic} {IMMEDIATE.sub("#", instruction.op_str.replace(" ", ""))}')
        if len(out) >= count:
            break
    return tuple(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--original', required=True, type=Path)
    parser.add_argument('--native', required=True, type=Path)
    parser.add_argument('--report', required=True, type=Path,
                        help='kernel.json from the CI artifact (needs the "stubbed" map)')
    parser.add_argument('--instructions', type=int, default=8)
    parser.add_argument('--min-bytes', type=int, default=16,
                        help='skip original functions shorter than this (too little evidence)')
    parser.add_argument('--kernel-entry', default='com.apple.kernel')
    args = parser.parse_args()

    report = json.loads(args.report.read_text())
    targets = set()
    owners = defaultdict(set)
    for component, slots in report.get('stubbed', {}).items():
        short = component.split('.')[-1]
        for address in slots:
            original = (int(address, 16) & 0xffffffff) | 0xfffffe0000000000
            targets.add(original)
            owners[original].add(short)
    print(f'{len(targets)} unique stubbed targets in the report')

    raw = args.original.read_bytes()
    outer = Image(raw)
    entry_offset = outer.entries[args.kernel_entry][1]
    original = Image(raw, entry_offset)
    original_side = Side(original, original.fixups(), original.mapped())

    native = Image(args.native.read_bytes())
    reads = [s for s in native.segments if s['size'] and s['filesize']
             and s['name'] in ('__TEXT_EXEC', '__TEXT_BOOT_EXEC')]
    names = {}
    for line in subprocess.run(['llvm-nm', '--defined-only', '-n', str(args.native)],
                               capture_output=True, text=True).stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[1] in ('T', 't', 'S', 's'):
            try:
                names.setdefault(int(parts[0], 16), []).append(parts[2])
            except ValueError:
                continue

    def segment_of(address):
        return next((s for s in reads if s['va'] <= address < s['va'] + s['filesize']), None)

    index = defaultdict(list)
    for address in sorted(names):
        segment = segment_of(address)
        if segment is None:
            continue
        end = min(address + (args.instructions + 4) * 4, segment['va'] + segment['filesize'])
        index[signature(native.read(address, end - address), address, args.instructions)].append(address)
    print(f'indexed {sum(len(v) for v in index.values())} named native functions '
          f'into {len(index)} signatures')

    unique, ambiguous, unmatched, skipped = [], [], [], []
    for target in sorted(targets):
        function = original_side.functions.get(target)
        if function is None or function['end'] - target < args.min_bytes:
            skipped.append(target)
            continue
        wanted = signature(original.read(target, function['end'] - target), target, args.instructions)
        candidates = index.get(wanted, [])
        if len(candidates) == 1:
            unique.append((target, candidates[0], owners[target]))
        elif candidates:
            ambiguous.append((target, candidates, owners[target]))
        else:
            unmatched.append((target, owners[target]))

    print(f'\nsingle candidate ({len(unique)}):')
    for target, native_address, owners_ in unique:
        print(f'  {target:#x} -> {native_address:#x} {", ".join(names.get(native_address, []))}'
              f'   [used by {", ".join(sorted(owners_))[:60]}]')
    print(f'\nseveral candidates ({len(ambiguous)}), needs a human:')
    for target, candidates, owners_ in ambiguous:
        labels = ', '.join(names.get(c, ['?'])[0] for c in candidates[:4])
        print(f'  {target:#x} -> {len(candidates)}: {labels}')
    print(f'\nno candidate ({len(unmatched)}), implementations differ:')
    for target, owners_ in unmatched:
        print(f'  {target:#x}   [used by {", ".join(sorted(owners_))[:60]}]')
    print(f'\nskipped ({len(skipped)}): too short or not a function start in the original')


if __name__ == '__main__':
    main()
