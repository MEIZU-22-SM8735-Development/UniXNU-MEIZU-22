#!/usr/bin/env python3
"""Report how the fileset matcher pairs specific original kernel addresses.

Why this exists: when the prelink has no pairing for a kext-facing kernel function, it binds that
call to `unixnu_fileset_unmapped`, which panics at the first call with the return address of the
caller. The panic names an address in the *original* kernelcache, and the fix is a reviewed site
binding {original VA -> native symbol}. Name resolution is exactly what this tool prints.

It only reads images and never writes to them. It needs the three inputs the prelink itself uses:
the original kernelcache, the linked native kernel, and the symbol-bearing reference kernel. Those
exist in a CI build tree, not on a Linux host (the reference link needs Darwin headers), so it runs
there:

    report-fileset-pairing.py --tree <build tree> --address 0xfffffe000b3eeea8 \
        [--address ...] [--output pairing.txt]
"""

import argparse
import hashlib
import subprocess
import sys
from pathlib import Path

OBJECTS = Path('build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837')


def find(tree, pattern):
    matches = sorted(tree.glob(pattern))
    if not matches:
        sys.exit(f'no {pattern} under {tree}')
    return matches[-1]


def nm_names(kernel):
    """name -> address for the native kernel's own symbol table."""
    out = subprocess.run(['llvm-nm', '--defined-only', '-n', str(kernel)],
                         capture_output=True, text=True)
    if out.returncode:
        sys.exit(out.stderr.strip() or 'llvm-nm failed')
    names = {}
    for line in out.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[1] in ('T', 't', 'D', 'd', 'S', 's'):
            try:
                names[int(parts[0], 16)] = parts[2]
            except ValueError:
                continue
    return names


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tree', required=True, type=Path, help='resolved XNU build tree')
    parser.add_argument('--address', action='append', required=True,
                        help='original kernelcache address, e.g. 0xfffffe000b3eeea8 (repeatable)')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    tree = args.tree.resolve()
    sys.path.insert(0, str(tree / 'kits' / 'XnuPrelink'))
    from fileset_match import match_images

    kernelcache = None
    for ancestor in (tree, *tree.parents):
        matches = sorted(ancestor.glob('ipsw/*/kernelcache.decompressed'))
        if matches:
            kernelcache = matches[-1]
            break
    if kernelcache is None:
        sys.exit('no ipsw/*/kernelcache.decompressed above the tree')
    native = tree / OBJECTS / 'mach.development.bcm2837.unstripped.noctf'
    # CI links the reference flat (build/xnu/fileset-reference/mach.release...), while a local LTO
    # build keeps it under a per-input hash directory.
    reference = None
    for pattern in ('build/xnu/fileset-reference/*/mach.release.bcm2837.unstripped.noctf',
                    'build/xnu/fileset-reference/mach.release.bcm2837.unstripped.noctf',
                    'build/xnu/fileset-reference/**/mach.release*.noctf'):
        matches = sorted(tree.glob(pattern))
        if matches:
            reference = matches[-1]
            break
    if reference is None:
        sys.exit(f'no reference kernel under {tree}/build/xnu/fileset-reference')
    for path in (kernelcache, native, reference):
        if not Path(path).is_file():
            sys.exit(f'missing input: {path}')
    original_data = Path(kernelcache).read_bytes()
    native_data = Path(native).read_bytes()
    reference_data = Path(reference).read_bytes()
    print(f'kernelcache {kernelcache} ({len(original_data)} B, sha256 {hashlib.sha256(original_data).hexdigest()[:16]})')
    print(f'native      {native} ({len(native_data)} B)')
    print(f'reference   {reference} ({len(reference_data)} B)')

    payload = match_images(original_data, native_data, reference_data=reference_data)
    functions = payload['functions']
    names = nm_names(native)
    lines = []
    for text in args.address:
        want = int(text, 0)
        entry = functions.get(f'{want:#x}')
        if entry is None:
            # The panic reports the return address, i.e. four bytes after the branch. Both are
            # tried so a wild jump does not hide an otherwise exact match.
            entry = functions.get(f'{want - 4:#x}')
            if entry is not None:
                lines.append(f'{text}: stub site is {want - 4:#x}, pairing applies there')
        if entry is None:
            lines.append(f'{text}: NOT PAIRED - the prelink binds this call to the panic stub')
            continue
        native_address = int(entry['native'], 16)
        symbol = names.get(native_address, entry.get('name') or '<no native symbol>')
        lines.append(f'{text}: native {entry["native"]} {symbol} (via {entry["how"]})')
    text = '\n'.join(lines) + '\n'
    print(text, end='')
    if args.output:
        args.output.write_text(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
