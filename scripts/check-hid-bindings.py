#!/usr/bin/env python3
"""Verify M2582HidInput late bindings against the emitted fileset kernel report.

Catches silent breakages when the OS profile or link address changes:
  * kernelcache_sha256 mismatch between hid-device spec, build report, and kernel.json;
  * collection_slide drift between build-m2582-hid.py and emit_prelink.py;
  * missing or fewer than 42 IOHIDDevice native_original_branches owned by IOHIDFamily.
"""

import argparse
import json
import sys
from pathlib import Path


EXPECTED_OWNER = 'com.apple.iokit.IOHIDFamily'
EXPECTED_BRANCH_COUNT = 42
MASK64 = (1 << 64) - 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', required=True, type=Path, help='kernel.json from fileset emit')
    parser.add_argument('--spec', required=True, type=Path, help='hid-device-24A446.json')
    parser.add_argument('--build-report', type=Path, help='build/m2582-hid/build-report.json')
    args = parser.parse_args()

    report = json.loads(args.report.read_text())
    spec = json.loads(args.spec.read_text())

    report_kc = (report.get('inputs') or {}).get('kernelcache_sha256')
    spec_kc = spec.get('kernelcache_sha256')
    if report_kc != spec_kc:
        sys.exit(f'HID spec kernelcache {spec_kc} != emitted kernelcache {report_kc}')

    report_slide = int(report['collection_slide'], 16)
    expected_syms = None
    if args.build_report is not None:
        if not args.build_report.is_file():
            sys.exit(f'missing HID build report: {args.build_report}')
        brep = json.loads(args.build_report.read_text())
        if brep.get('kernelcache_sha256') != report_kc:
            sys.exit(f'HID build-report kernelcache {brep.get("kernelcache_sha256")} != emitted {report_kc}')
        build_slide = int(brep['collection_slide'], 16)
        if build_slide != report_slide:
            sys.exit(f'HID build-report collection_slide {build_slide:#x} != emitted {report_slide:#x}')
        if brep.get('bound_code_symbols') != EXPECTED_BRANCH_COUNT:
            sys.exit(f'HID build-report bound_code_symbols={brep.get("bound_code_symbols")}, '
                     f'expected {EXPECTED_BRANCH_COUNT}')
        if 'bound_code_symbol_names' in brep:
            expected_syms = set(brep['bound_code_symbol_names'])
    else:
        spec_slide = int(spec['collection_slide'], 16)
        if report_slide != spec_slide:
            sys.exit(f'HID spec collection_slide {spec_slide:#x} != emitted {report_slide:#x}')

    branches = [
        b for b in report.get('native_original_branches', [])
        if b.get('owner') == EXPECTED_OWNER
    ]
    if len(branches) != EXPECTED_BRANCH_COUNT:
        sys.exit(f'expected {EXPECTED_BRANCH_COUNT} {EXPECTED_OWNER} entries in '
                 f'native_original_branches, found {len(branches)}')

    branch_by_sym = {}
    for b in branches:
        sym = b.get('symbol', '')
        if not sym.startswith(('__ZN11IOHIDDevice', '__ZNK11IOHIDDevice')):
            sys.exit(f'unexpected {EXPECTED_OWNER} branch symbol: {sym}')
        branch_by_sym[sym] = b

    if len(branch_by_sym) != EXPECTED_BRANCH_COUNT:
        sys.exit(f'duplicate symbols in {EXPECTED_OWNER} branches: {len(branch_by_sym)} unique of {len(branches)}')

    if expected_syms is not None and set(branch_by_sym) != expected_syms:
        missing = sorted(expected_syms - set(branch_by_sym))
        extra = sorted(set(branch_by_sym) - expected_syms)
        sys.exit(f'HID branch symbol mismatch: missing={missing} extra={extra}')

    # Verify IOHIDDevice C2/D2 binding targets match original + collection_slide.
    for key in ('__ZN11IOHIDDeviceC2EPK11OSMetaClass', '__ZN11IOHIDDeviceD2Ev'):
        if key not in branch_by_sym:
            sys.exit(f'missing {key} in native_original_branches')
        expected_target = (int(spec['bindings'][key], 16) + report_slide) & MASK64
        actual_target = int(branch_by_sym[key]['target'], 16)
        if actual_target != expected_target:
            sys.exit(f'{key}: target {actual_target:#x} != expected {expected_target:#x}')

    print(f'HID bindings: PASS ({len(branches)} {EXPECTED_OWNER} branches, '
          f'slide={report_slide:#x}, kc={report_kc[:16]})')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
