#!/usr/bin/env python3
"""
Build libM2582Gpu.a for the Meizu 22 (the Adreno 825 power-up module).

The module maps the GPUCC, GCC and GPU windows and reports the state it finds there; with
`m2582-gpu=1` it then runs phase 1 of the bring-up (GCC's GPU branches, the CX power request, PLL0,
the GMU and hub clock sources, the GPUCC branches), and stops at the first step that fails.
`m2582-gpu=0` keeps it read-only. Register offsets and their provenance are in the source; the
sequence is hakios' redwood_adreno.c, which is what the same generation uses without Linux.

Staging: build/m2582-gpu/libM2582Gpu.a. The KernelConfigTables entry that lets IOKit match it is
behind XNU_M2582_GPU, and the archive only reaches the link line through
CONFIG_XNU_EXTRA_LD_ARCHIVES: a boot with neither of those behaves exactly like one without the
module, and without the m2582-gpu argument start() returns before it touches any window.
"""
import argparse
import importlib.util
import json
import os
import subprocess
import shutil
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
RECORD = Path('iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path)
    parser.add_argument('--check-inputs', action='store_true')
    args = parser.parse_args()
    tree = args.tree.resolve()
    device = args.device or (Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else tree)
    device = device.resolve()
    source = device / 'drivers/M2582Gpu/M2582Gpu.cpp'
    if not source.is_file():
        parser.error(f'{source} is missing; the device repository is not the expected one')
    record = tree / OBJECTS / RECORD
    if args.check_inputs:
        print(f'M2582Gpu inputs - {source.name} - PASS')
        return
    if not record.is_file():
        parser.error(f'compile record missing: {record}; run unixnu build kernel once')

    build = helper('source_compile', tree / 'scripts/build-sheng-source-drivers.py')
    compile_record = json.loads(record.read_text().strip().rstrip(','))
    staged = tree / 'build/m2582-gpu'
    staged.mkdir(parents=True, exist_ok=True)
    output = staged / 'M2582Gpu.o'
    command = build.compile_command(compile_record, source, output, ['-I', str(source.parent)], [])
    if sys.platform == 'linux':
        # Linux's XNU toolchain injects its own Darwin deployment target, which collides with the OS
        # profile minimum copied from the compile record (the same clash build-m2582-source-storage.py
        # works around). XNU's own OSDefineMetaClassAndStructors expansion also trips
        # -Wmissing-designated-field-initializers, which Apple's clang does not enable; both are
        # toolchain differences rather than anything this file can fix, so only those two are excused
        # and -Werror stays on for everything else.
        command = [arg for arg in command
                   if not arg.startswith(('-mios-version-min=', '-miphoneos-version-min='))]
        command.append('-Wno-missing-designated-field-initializers')
    result = subprocess.run(command, cwd=compile_record['directory'], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.returncode:
        sys.exit(result.stdout[-6000:])

    ar = tool('llvm-ar', 'ar')
    archive = staged / 'libM2582Gpu.a'
    archive.unlink(missing_ok=True)
    subprocess.run([ar, 'rcs', str(archive), str(output)], check=True)
    print(f'M2582Gpu: archive={archive.relative_to(tree)} bytes={archive.stat().st_size} - PASS')


if __name__ == '__main__':
    main()
