#!/usr/bin/env python3
"""Compile M2582Ufs (probe-only bring-up transport) against the source-kernel ABI."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from kernel_target import IOS_VERSION, TRIPLE, check_object

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path)
    args = parser.parse_args()

    tree = args.tree.resolve()
    device = (args.device or Path(os.environ.get('UNIXNU_DEVICE', '')) or tree).resolve()
    source = device / 'drivers/M2582Ufs/M2582Ufs.cpp'
    if not source.is_file():
        raise SystemExit(f'M2582Ufs source missing: {source}')

    recipe = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
    if not recipe.is_file():
        raise SystemExit(f'XNU compile record missing: {recipe}')
    record = json.loads(recipe.read_text().strip().rstrip(','))

    out = tree / 'build/sheng-ufs'
    out.mkdir(parents=True, exist_ok=True)
    destination = out / 'NativeUfs.o'

    arguments = record['arguments']
    command = []
    index = 0
    while index < len(arguments):
        value = arguments[index]
        if value == record['file']:
            command.append(str(source))
        elif value == '-o':
            command.extend(['-o', str(destination)])
            index += 1
        elif value == '-Xclang' and index + 1 < len(arguments) and arguments[index + 1].startswith('-W'):
            index += 1
        elif not value.startswith('-W'):
            command.append(value)
        index += 1

    command.extend([
        '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
        '-Wno-overriding-option', f'-mios-version-min={IOS_VERSION}',
        '-Wno-c99-designator', '-Wno-reorder-init-list',
        '-Wno-deprecated-enum-enum-conversion', '-Wno-unnecessary-virtual-specifier',
        '-I', str(tree / '.cache/xnu-work/osfmk'),
        '-I', str(source.parent),
        '-DXNU_NATIVE_UFS_PROBE_ONLY=1',
        '-mgeneral-regs-only',
    ])

    (out / 'compile-command.json').write_text(json.dumps(command, indent=2) + '\n')
    result = subprocess.run(command, cwd=record['directory'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (out / 'compile.log').write_text(result.stdout)
    if result.returncode:
        raise SystemExit(result.stdout[-4000:])

    check_object(destination.read_bytes(), 'NativeUfs')
    archive = out / 'libShengUfs.a'
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'ar', 'rcs', str(archive), str(destination)], check=True)
    print(f'M2582Ufs: -Werror build and {TRIPLE} object audit passed ({archive})')


if __name__ == '__main__':
    main()
