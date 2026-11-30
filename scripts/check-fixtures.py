#!/usr/bin/env python3
"""Check the reviewed fixtures against the images the build actually used.

Why this exists: a fixture entry fails silently in three different ways. If the pinned
`inputs.kernelcache_sha256` does not match the kernelcache in the tree, `reviewed_records()`
skips the whole file and every reviewed binding disappears (the build still succeeds). If a
`native_symbol` does not resolve -- or resolves to more than one address -- the binding is
skipped. And a `sites` entry whose address is not a chained-fixup slot binds nothing at all.
Each of those looks exactly like "the binding is there" in the report.

So this asserts, against the real images:
  * exactly one kernelcache in the tree matches inputs.kernelcache_sha256 + entry;
  * every functions[].original is a function start in that kernelcache and its recorded
    size/sha256 match the matcher's own extent;
  * every functions[].native_symbol resolves to exactly one address in the built kernel;
  * every sites[].site is a chained-fixup slot in the original collection.

Usage:
    check-fixtures.py --tree <build tree> --kernel <kernel.macho> [--fixture <path> ...]
"""

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

KIT = Path('kits/XnuPrelink')


def load_kit(tree):
    sys.path.insert(0, str(tree / KIT))
    from kc_image import Image          # noqa: E402
    from fileset_match import Side      # noqa: E402
    return Image, Side


def kernel_cache(tree, digest, entry):
    """The kernelcache the fixture pins, found by content rather than by name order."""
    found = []
    # CI keeps the IPSW under the tree; a local build tree points at the workspace's instead.
    candidates = []
    for pattern in ('ipsw/*/kernelcache.decompressed', '../ipsw/*/kernelcache.decompressed',
                    '../../ipsw/*/kernelcache.decompressed', '../../../ipsw/*/kernelcache.decompressed',
                    '../../../../ipsw/*/kernelcache.decompressed'):
        candidates += sorted(tree.glob(pattern))
    seen = set()
    for path in candidates:
        real = path.resolve()
        if real in seen:
            continue
        seen.add(real)
        actual = hashlib.sha256(path.read_bytes()).hexdigest()
        if actual == digest:
            found.append(path)
    if len(found) != 1:
        return None, found
    return found[0], found


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tree', required=True, type=Path, help='resolved XNU build tree')
    parser.add_argument('--kernel', required=True, type=Path, help='built kernel.macho')
    parser.add_argument('--fixture', action='append', type=Path, default=None)
    parser.add_argument('--report', type=Path,
                        help='kernel.json of this build; only fixtures pinned to its inputs are '
                             'checked (the core tree also carries fixtures for other OS builds)')
    args = parser.parse_args()
    tree = args.tree.resolve()
    Image, Side = load_kit(tree)

    fixtures = args.fixture or sorted((tree / KIT / 'fixtures').glob('fileset-*-symbols.json'))
    if not fixtures:
        sys.exit('no fixture found')
    wanted = None
    if args.report is not None:
        report = json.loads(args.report.read_text())
        report_inputs = report.get('inputs') or {}
        wanted = report_inputs.get('kernelcache_sha256')
        wanted_entry = report_inputs.get('entry')
        if not wanted:
            sys.exit(f'{args.report} has no inputs.kernelcache_sha256 to match against')

    native_names = {}
    for line in subprocess.run(['llvm-nm', '--defined-only', str(args.kernel)],
                               capture_output=True, text=True).stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            try:
                native_names.setdefault(parts[2], []).append(int(parts[0], 16))
            except ValueError:
                continue

    failures = 0
    skipped = 0
    checked = 0
    for fixture in fixtures:
        record = json.loads(fixture.read_text())
        inputs = record.get('inputs') or {}
        if wanted is not None and (inputs.get('kernelcache_sha256') != wanted or
                                   (wanted_entry and inputs.get('entry') != wanted_entry)):
            # Another OS profile's fixture; it is not applied to this build at all.
            print(f'{fixture.name}: skipped (pins {str(inputs.get("kernelcache_sha256"))[:16]})')
            skipped += 1
            continue
        print(f'\n{fixture.name}: entry {inputs.get("entry")} '
              f'kernelcache {str(inputs.get("kernelcache_sha256"))[:16]}')
        path, matches = kernel_cache(tree, inputs.get('kernelcache_sha256'), inputs.get('entry'))
        if path is None:
            print(f'  FAIL {len(matches)} kernelcache(s) in the tree match that hash'
                  f'{"" if matches else " (none: every reviewed binding would be skipped)"}',
                  file=sys.stderr)
            failures += 1
            continue
        raw = path.read_bytes()
        outer = Image(raw)
        if inputs.get('entry') not in outer.entries:
            print(f'  FAIL {inputs.get("entry")} is not a fileset entry of {path}', file=sys.stderr)
            failures += 1
            continue
        original = Image(raw, outer.entries[inputs['entry']][1])
        side = Side(original, outer.fixups(), original.mapped())
        # Sites are collection addresses: the chained-fixup table belongs to the collection.
        fixups = outer.fixups()

        for entry in record.get('functions', []):
            original_va = int(entry['original'], 16)
            function = side.functions.get(original_va)
            if function is None:
                print(f'  FAIL functions {entry["original"]} is not a function start',
                      file=sys.stderr)
                failures += 1
                continue
            size = function['end'] - original_va
            if size != entry['original_size']:
                print(f'  FAIL functions {entry["original"]} extent is {size}, '
                      f'recorded {entry["original_size"]}', file=sys.stderr)
                failures += 1
            digest = hashlib.sha256(original.read(original_va, size)).hexdigest()
            if digest != entry['original_sha256']:
                print(f'  FAIL functions {entry["original"]} bytes changed', file=sys.stderr)
                failures += 1
            found = native_names.get(entry['native_symbol'], [])
            if len(found) != 1:
                print(f'  FAIL functions {entry["original"]} native {entry["native_symbol"]} '
                      f'resolves to {len(found)} address(es)', file=sys.stderr)
                failures += 1

        for entry in record.get('sites', []):
            site = int(entry['site'], 16)
            if site not in fixups:
                print(f'  FAIL sites {entry["site"]} is not a chained-fixup slot',
                      file=sys.stderr)
                failures += 1
            elif 'expected_original' in entry:
                target = fixups[site][0]
                if target != int(entry['expected_original'], 16):
                    print(f'  FAIL sites {entry["site"]} points at {target:#x}, '
                          f'recorded {entry["expected_original"]}', file=sys.stderr)
                    failures += 1
            found = native_names.get(entry['native_symbol'], [])
            if len(found) != 1:
                print(f'  FAIL sites {entry["site"]} native {entry["native_symbol"]} '
                      f'resolves to {len(found)} address(es)', file=sys.stderr)
                failures += 1

        for entry in record.get('data', []):
            found = native_names.get(entry['native_symbol'], [])
            if len(found) != 1:
                print(f'  FAIL data {entry["original"]} native {entry["native_symbol"]} '
                      f'resolves to {len(found)} address(es)', file=sys.stderr)
                failures += 1

        checked += 1
        print(f'  {len(record.get("functions", []))} functions, '
              f'{len(record.get("sites", []))} sites, {len(record.get("data", []))} data checked')

    if failures and checked == 0:
        sys.exit(f'fixtures: {failures} inconsistency(ies) before any fixture could be checked')
    if wanted is not None and checked == 0:
        # Every fixture was skipped: that is exactly the state in which every reviewed binding
        # disappears from the image while the build reports success.
        sys.exit("no fixture pins this build's kernelcache; every reviewed binding would be "
                 'skipped (check inputs.kernelcache_sha256 and entry)')
    if failures:
        sys.exit(f'fixtures: {failures} inconsistency(ies); those bindings would be skipped')
    print('\nfixtures: every recorded binding resolves against the images this build used')


if __name__ == '__main__':
    main()
