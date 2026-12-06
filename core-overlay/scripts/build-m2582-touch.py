#!/usr/bin/env python3
"""
Build libM2582Touch.a for the Meizu 22 (Synaptics TCM over the GENI SPI controller).

Two translation units, each with the kernel's own record:

  M2582Touch.cpp   IOKit C++ (the SE windows, the poll thread, the seqlock publish)
  TcmFrame.c       C (the protocol decoder, the same file the host test compiles)

The decoder is deliberately shared with drivers/M2582Touch/Test: the bytes it parses are the ones
the controller sends, so the tests and the kernel must agree on one implementation.

Staging, because a defconfig may only name paths inside the build tree:

  build/m2582-touch/libM2582Touch.a

The module is in board.toml's [kernel] archives and QcomGeniSpi is in [components] include; the
defconfig force-loads the archive and defines XNU_M2582_TOUCH, so the class matches at boot and then
does nothing without m2582-touch=1. See docs/FEATURES.md §3.2 for the arguments. Nothing here touches hardware; the
service itself returns false without m2582-touch=1.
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
CPP_RECORD = Path('iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')
C_RECORD = Path('osfmk/DEVELOPMENT/startup.o.json')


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
    module = device / 'drivers/M2582Touch'
    sources = [module / 'M2582Touch.cpp', module / 'TcmFrame.c', module / 'GpiSpi.c']
    for source in sources:
        if not source.is_file():
            parser.error(f'{source} is missing; the device repository is not the expected one')
    geni = tree / 'drivers/QcomGeniSpi'
    if not (geni / 'GeniSpi.h').is_file():
        parser.error(f'{geni}/GeniSpi.h is missing; add "QcomGeniSpi" to board.toml components '
                     '(docs/FEATURES.md §3.2)')
    cpp_record = tree / OBJECTS / CPP_RECORD
    c_record = tree / OBJECTS / C_RECORD
    for record in (cpp_record, c_record):
        if not record.is_file():
            parser.error(f'compile record missing: {record}; run unixnu build kernel once')
    if args.check_inputs:
        print(f'M2582Touch inputs - {[s.name for s in sources]} + GeniSpi.h - PASS')
        return

    build = helper('source_compile', tree / 'scripts/build-sheng-source-drivers.py')
    staged = tree / 'build/m2582-touch'
    staged.mkdir(parents=True, exist_ok=True)
    includes = ['-I', str(module), '-I', str(geni)]
    # GeniSpi.c is compiled here rather than through `component:QcomGeniSpi`: that catalog entry
    # has build = [] and outputs = [], so archive_plan() produces nothing for it and the link would
    # ask for geni_spi_init()/setup()/set_clock()/transfer() with no definition in sight. The
    # component stays in [components] include as the interface declaration it is.
    sources = [*sources, geni / 'GeniSpi.c']
    objects = []
    for source in sources:
        record_path = cpp_record if source.suffix == '.cpp' else c_record
        record = json.loads(record_path.read_text().strip().rstrip(','))
        output = staged / (source.stem + '.o')
        command = build.compile_command(record, source, output, includes, [])
        if sys.platform == 'linux':
            # Linux's XNU toolchain injects its own Darwin deployment target, which collides with the OS
            # profile minimum in the compile record; XNU's own OSDefineMetaClassAndStructors expansion also
            # trips -Wmissing-designated-field-initializers, which Apple's clang does not enable. Both are
            # toolchain differences, so only those two are excused and -Werror stays on for everything else.
            # The GPU and source-storage recipes carry the same shim for the same reason.
            command = [arg for arg in command
                       if not arg.startswith(('-mios-version-min=', '-miphoneos-version-min='))]
            command.append('-Wno-missing-designated-field-initializers')
        result = subprocess.run(command, cwd=record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if result.returncode:
            sys.exit(result.stdout[-6000:])
        objects.append(output)

    ar = tool('llvm-ar', 'ar')
    archive = staged / 'libM2582Touch.a'
    archive.unlink(missing_ok=True)
    subprocess.run([ar, 'rcs', str(archive), *[str(o) for o in objects]], check=True)
    print(f'M2582Touch: archive={archive.relative_to(tree)} bytes={archive.stat().st_size} - PASS')


if __name__ == '__main__':
    main()
