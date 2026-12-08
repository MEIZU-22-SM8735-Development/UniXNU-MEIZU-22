#!/usr/bin/env python3
"""Build libM2582Display.a for Meizu 22 on ios-27.0.1-24A446 (arm64e).

Compiles the display stand-ins taken from the Xiaomi 15 port (hakios-arm64e-dada, same XNU 12377.121.6)
against this kernel's IOKit:

  MiniIOSurface.cpp              the IOSurface stand-in (pixel buffers shared with the window server)
  MiniIOMobileFramebuffer.cpp    the IOMobileFramebuffer stand-in (the boot framebuffer as a display)
  M2582DisplayStubs.cpp          the three symbols those two expect from that port's own kernel

The archive is only the first half of using them. These files define classes whose names belong to Apple's
IOMobileGraphicsFamily and IOSurface components, so the prelink has to stop selecting those from the original
kernelcache before this archive may be linked -- see the display note in board.toml.
"""
import argparse
import importlib.util
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]

OBJECTS = 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
RECORD = Path('iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')

SOURCES = ('MiniIOSurface.cpp', 'MiniIOMobileFramebuffer.cpp', 'M2582DisplayStubs.cpp',
           'M2582DisplayStart.cpp')


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def tool(*names):
    for name in names:
        for prefix in (os.environ.get('LLVM_BIN', ''), '/usr/lib/llvm/bin', '/usr/bin', ''):
            candidate = Path(prefix) / name if prefix else None
            found = candidate if candidate and candidate.is_file() else None
            if found:
                return str(found)
            from shutil import which
            located = which(name)
            if located:
                return located
    sys.exit(f'none of {names} found')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path)
    parser.add_argument('--check-inputs', action='store_true')
    args = parser.parse_args()
    tree = args.tree.resolve()
    device = args.device or (Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else tree)
    device = device.resolve()
    staged = tree / 'build/m2582-display'
    inputs = [device / 'drivers/M2582Display' / name for name in SOURCES]
    missing = [str(p) for p in inputs if not p.is_file()]
    if missing:
        parser.error('display sources missing: ' + ', '.join(missing))
    record = tree / OBJECTS / RECORD
    if args.check_inputs:
        print(f'm2582 display inputs - {len(inputs)} sources - PASS')
        return
    if not record.is_file():
        parser.error(f'compile record missing: {record}; run unixnu build kernel once')

    build = helper('source_compile', tree / 'scripts/build-sheng-source-drivers.py')
    compile_record = json.loads(record.read_text().strip().rstrip(','))
    staged.mkdir(parents=True, exist_ok=True)
    include = str(inputs[0].parent)
    objects = []
    for source in inputs:
        output = staged / (source.stem + '.o')
        command = build.compile_command(compile_record, source, output, ['-I', include, '-I', str(staged)], [])
        if sys.platform == 'linux':
            # Same two toolchain differences every recipe here works around: Linux's XNU toolchain injects its
            # own Darwin deployment target over the profile's, and -Wmissing-designated-field-initializers
            # fires on XNU's own macro expansions under a compiler Apple's clang is not.
            command = [arg for arg in command if not arg.startswith(('-mios-version-min=', '-miphoneos-version-min='))]
            command += ['-Wno-missing-designated-field-initializers',
                        # kIODirectionInOut (IOMemoryDescriptor.h) and kIOMemoryKernelUserShared
                        # (IOBufferMemoryDescriptor.h) are separate anonymous enums; combining them is the
                        # idiom the port uses and Apple's clang does not warn about it.
                        '-Wno-deprecated-anon-enum-enum-conversion',
                        # Vendored sources carry the odd leftover (an unused local in a pixel-copy helper);
                        # it is not this board's code to clean and it cannot affect behaviour.
                        '-Wno-unused-variable']
        result = subprocess.run(command, cwd=compile_record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if result.returncode:
            sys.exit(f'{source.name}:\n' + result.stdout[-6000:])
        objects.append(str(output))

    ar = tool('llvm-ar', 'ar')
    archive = staged / 'libM2582Display.a'
    archive.unlink(missing_ok=True)
    subprocess.run([ar, 'rcs', str(archive)] + objects, check=True)
    print(f'M2582Display: archive={archive.relative_to(tree)} bytes={archive.stat().st_size} - PASS')

    # The kernel script's own gate for CONFIG_XNU_NATIVE_MOBILE_DISPLAY force_loads a fixed path and checks
    # an archive_sha256 next to it (build-xnu-4k-baseline.sh: "test -f $ROOT/build/gop-framebuffer/
    # libGopFramebuffer.late.a" plus build-report.json). That name belongs to the GopFramebuffer component,
    # which this board no longer builds, so the same archive is placed there to satisfy the gate instead of
    # adding a second force_load of our own -- force_loading the same objects twice would duplicate them.
    published = tree / 'build/gop-framebuffer'
    published.mkdir(parents=True, exist_ok=True)
    late = published / 'libGopFramebuffer.late.a'
    late.write_bytes(archive.read_bytes())
    report = {'archive_sha256': hashlib.sha256(late.read_bytes()).hexdigest(),
              'built_by': 'core-overlay/scripts/build-m2582-display.py',
              'sources': [str(Path(name).name) for name in SOURCES]}
    (published / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'M2582Display: published {late.relative_to(tree)} for the kernel display gate')



if __name__ == '__main__':
    main()
