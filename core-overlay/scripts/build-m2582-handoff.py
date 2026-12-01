#!/usr/bin/env python3
"""
Build libM2582Handoff.a for the Meizu 22 with the kernel's own compile record.

The module is this repository's drivers/M2582Handoff: the kernel half of the firmware -> kernel
page (battery state and touch samples). It compiles with the kernel's IOKit C++ record so the
arm64e ABI, the deployment target and the include search path are the kernel's own, rather than a
second copy that drifts.

Staging, because a defconfig may only name paths inside the build tree:

  build/m2582-handoff/libM2582Handoff.a   linked by the archives list of board.toml

The service stays dormant unless the kernel command line carries m2582-handoff=1 *and* the kernel
was built with XNU_M2582_HANDOFF (the KernelConfigTables entry that lets IOKit match it). Both are
off by default; see docs/FEATURES.md for the enable recipe.
"""
import argparse
import importlib.util
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path


def tool(*names):
    """First available name, in preference order.

    `unixnu.util.tool()` takes one name and a hint string: on macOS there is no llvm-ar (Xcode's
    `ar` is the LLVM archiver under a different name), so a recipe has to try the names itself.
    """
    for name in names:
        found = shutil.which(name)
        if found:
            return found
    sys.exit('none of ' + ', '.join(names) + ' is installed; install the Xcode command line tools '
             'on macOS, or scripts/linux/setup-toolchain.py on Linux')


ROOT = Path(__file__).resolve().parents[1]
OBJECTS = Path('build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837')
# The IOKit C++ record: this module is an IOService family, so its flags are the closest match in
# the kernel's own build.
RECORD = Path('iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path,
                        help='device repository (default: UNIXNU_DEVICE, else this tree)')
    parser.add_argument('--check-inputs', action='store_true',
                        help='only verify the sources exist and the record is present')
    args = parser.parse_args()
    tree = args.tree.resolve()
    device = args.device or (Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else tree)
    device = device.resolve()
    # The archive steps run with the build tree as cwd; this repository is not assembled into the
    # tree, so its location comes from UNIXNU_DEVICE, like the storage and USB recipes.
    module = device / 'drivers/M2582Handoff'
    source = module / 'M2582Handoff.cpp'
    header = module / 'M2582Handoff.h'
    record = tree / OBJECTS / RECORD
    for required in (source, header):
        if not required.is_file():
            parser.error(f'{required} is missing; the device repository is not the expected one')
    if args.check_inputs:
        print(f'M2582Handoff inputs - {source.name} + {header.name} - PASS')
        return
    if not record.is_file():
        parser.error(f'compile record missing: {record}; run unixnu build kernel once')

    build = helper('source_compile', tree / 'scripts/build-sheng-source-drivers.py')
    compile_record = json.loads(record.read_text().strip().rstrip(','))
    staged = tree / 'build/m2582-handoff'
    staged.mkdir(parents=True, exist_ok=True)
    output = staged / 'M2582Handoff.o'
    # The header the module includes is staged next to it by install-core-overlay.sh's copy of this
    # directory, so a checkout that skipped the overlay fails at compile time with a clear message
    # instead of silently using a stale copy.
    includes = ['-I', str(module)]
    command = build.compile_command(compile_record, source, output, includes, [])
    result = subprocess.run(command, cwd=compile_record['directory'], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.returncode:
        sys.exit(result.stdout[-6000:])

    ar = tool('llvm-ar', 'ar')
    archive = staged / 'libM2582Handoff.a'
    archive.unlink(missing_ok=True)
    subprocess.run([ar, 'rcs', str(archive), str(output)], check=True)
    print(f'M2582Handoff: archive={archive.relative_to(tree)} '
          f'bytes={archive.stat().st_size} - PASS')


if __name__ == '__main__':
    main()
