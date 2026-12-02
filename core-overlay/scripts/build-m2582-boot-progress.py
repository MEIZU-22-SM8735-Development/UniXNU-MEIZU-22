#!/usr/bin/env python3
"""
Build libM2582BootProgress.a for the Meizu 22 with the kernel's own compile record.

The module is this repository's drivers/M2582BootProgress: the implementation of the
boot_progress_* interface that patches/xnu-12377/zzz-boot-progress.patch declares in
osfmk/kern/boot_progress.h. With CONFIG_XNU_BOOT_PROGRESS=y in configs/m2582_defconfig, that
patch's 61 call sites stop compiling to `((void)0)` and record the stages of a boot instead
(arm_init, bsd_init, vfs_mountroot, the SystemOS and Data mounts, exec, sleh_irq,
handle_user_abort).

It compiles with the kernel's IOKit C++ record so the arm64e ABI, the deployment target and the
include search path are the kernel's own -- including <mach/arm/thread_status.h>, which the
user-abort path needs to read the saved state.

Staging, because a defconfig may only name paths inside the build tree:

  build/m2582-boot-progress/libM2582BootProgress.a   linked by CONFIG_XNU_EXTRA_LD_ARCHIVES

The recording half is always on; the console-redirection half stays off because
boot_progress_active() returns 0 there (see the source header). Nothing here prints from the
recording path, so the module is safe from arm_init() onward.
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
# The IOKit C++ record: it carries the arm64e flags and the include path that reaches
# <mach/arm/thread_status.h>.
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
    module = device / 'drivers/M2582BootProgress'
    source = module / 'M2582BootProgress.cpp'
    record = tree / OBJECTS / RECORD
    if not source.is_file():
        parser.error(f'{source} is missing; the device repository is not the expected one')
    if args.check_inputs:
        print(f'M2582BootProgress inputs - {source.name} - PASS')
        return
    if not record.is_file():
        parser.error(f'compile record missing: {record}; run unixnu build kernel once')

    build = helper('source_compile', tree / 'scripts/build-sheng-source-drivers.py')
    compile_record = json.loads(record.read_text().strip().rstrip(','))
    staged = tree / 'build/m2582-boot-progress'
    staged.mkdir(parents=True, exist_ok=True)
    output = staged / 'M2582BootProgress.o'
    command = build.compile_command(compile_record, source, output, [], [])
    result = subprocess.run(command, cwd=compile_record['directory'], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.returncode:
        sys.exit(result.stdout[-6000:])

    ar = tool('llvm-ar', 'ar')
    archive = staged / 'libM2582BootProgress.a'
    archive.unlink(missing_ok=True)
    subprocess.run([ar, 'rcs', str(archive), str(output)], check=True)
    print(f'M2582BootProgress: archive={archive.relative_to(tree)} '
          f'bytes={archive.stat().st_size} - PASS')


if __name__ == '__main__':
    main()
