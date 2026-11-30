#!/usr/bin/env python3
"""Fail the build when the fileset emit grows new unmapped or dangling bindings.

Why this exists: the emit report's own `mapping_complete` is `not missing`, so stubbed
bindings (calls that reach `unixnu_fileset_unmapped` and panic when executed) never count
against completeness, and `missing` entries keep the *original* target address -- a dangling
pointer into an object this kernel placed elsewhere. Both are silent: the build succeeds and
the failure appears at runtime, much later, with no link back to the fixture.

So the CI compares the report against a reviewed baseline: every known entry is listed with the
components that reference it, and any entry that is not in the baseline fails the build. The
baseline is the honest inventory of what this port has not bound yet; it may only grow through
an explicit commit that also records why.

Usage:
    check-fileset-coverage.py --report <kernel.json> --baseline <baseline.json> [--update]
"""

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

# The report keys these by the collection's address space; the fixture addresses are the
# original kernelcache's. Subtracting the collection slide is exact; masking the top 32 bits only
# worked because the slide happens to be a multiple of 2^32 for this build.
MASK64 = (1 << 64) - 1


def targets(report, section):
    found = defaultdict(set)
    slide = report.get('collection_slide', 0)
    slide = int(slide, 16) if isinstance(slide, str) else int(slide)
    for component, slots in report.get(section, {}).items():
        short = component.split('.')[-1]
        for address in slots:
            original = (int(address, 16) - slide) & MASK64
            found[f'{original:#x}'].add(short)
    return found


def as_baseline(report):
    baseline = {}
    for section in ('stubbed', 'missing'):
        baseline[section] = {address: sorted(components)
                             for address, components in sorted(targets(report, section).items())}
    baseline['matcher_signature'] = report.get('matcher_signature')
    return baseline


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--report', required=True, type=Path, help='kernel.json from the build')
    parser.add_argument('--baseline', required=True, type=Path)
    parser.add_argument('--update', action='store_true',
                        help='rewrite the baseline from this report instead of checking it')
    parser.add_argument('--allow-dangling', action='store_true',
                        help='accept the known dangling data targets and label the build instead '
                             'of failing; only an explicitly experimental image may do this')
    args = parser.parse_args()

    report = json.loads(args.report.read_text())
    if args.update:
        args.baseline.write_text(json.dumps(as_baseline(report), indent=2) + '\n')
        print(f'baseline updated from {args.report}')
        return

    baseline = json.loads(args.baseline.read_text())
    failed = False
    for section in ('stubbed', 'missing'):
        known = baseline.get(section, {})
        current = targets(report, section)
        added = sorted(set(current) - set(known))
        gone = sorted(set(known) - set(current))
        slots = sum(sum(v.values()) for v in report.get(section, {}).values())
        print(f'{section}: {len(current)} targets / {slots} slots '
              f'(baseline {len(known)})')
        for address in added:
            print(f'  NEW {address} used by {", ".join(sorted(current[address]))}'
                  ' -- bind it or add it to the baseline with a reason', file=sys.stderr)
            failed = True
        for address in gone:
            print(f'  gone {address} (bind it into the baseline by re-running with --update)')
        if section == 'missing' and current:
            print(f'  {len(current)} dangling target(s) keep the original pointer; they point at '
                  'whatever object now occupies that address', file=sys.stderr)
            if not args.allow_dangling:
                print('  refusing to package an image with dangling bindings; bind them, or '
                      'produce an explicitly experimental image with --allow-dangling',
                      file=sys.stderr)
                failed = True
            else:
                # The image must say so itself: a marker inside the artifact tree travels with it.
                marker = args.report.parent / 'DANGLING-BINDINGS.txt'
                marker.write_text(
                    'This image contains %d dangling data bindings. Their fixup slots still hold\n'
                    'the original collection\'s address, so they point at whatever object now\n'
                    'occupies that address in this kernel. It is an experimental image.\n\n'
                    % len(current) +
                    ''.join(f'{address}  used by {", ".join(sorted(current[address]))}\n'
                            for address in sorted(current)))
                print(f'  wrote {marker}')
    if report.get('matcher_signature') and baseline.get('matcher_signature') \
            and report['matcher_signature'] != baseline['matcher_signature']:
        print('note: the matcher signature changed; the baseline was recorded with a different '
              'pairing build, so review the whole inventory before trusting it')
    if failed:
        sys.exit('fileset coverage: new unbound or dangling targets appeared')
    print('fileset coverage: no new unbound or dangling targets')


if __name__ == '__main__':
    main()
