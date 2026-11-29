#!/usr/bin/env python3
"""
Build libQcomXnuUsbDebug.a for the Meizu 22 with the kernel's own compile record.

The module is an independent repository vendored at drivers/QcomXnuUsbDebug. Its
scripts/build.py already performs the build, the import/export audit and the
evidence report; this recipe only supplies the three things the kernel build knows
and the module cannot: the compile record of the selected XNU, the SoC profile of
this board, and the board's build defines.

Staging, because a defconfig may only name paths inside the build tree:

  build/qcom-xnu-usb-debug/libQcomXnuUsbDebug.a   force-loaded by XNU_EXTRA_LD_ARCHIVES
  build/qcom-xnu-usb-debug/build-report.json      the module's own evidence

The public header the six patched units include cannot be staged here: the kernel's bootstrap
pass compiles them before any archive recipe runs. scripts/install-core-overlay.sh installs it
under the tree's scripts/qcom-xnu-usb-debug/include instead, and that absence is reported as an
error here so a build that skipped the overlay fails with a clear message.

The module refuses to write outside tmp/ or .cache/, so the archive is built in
.cache/qud-module-build and copied here afterwards; nothing in the module tree is
modified.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OBJECTS = Path('build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837')
RECORD = Path('pexpert/DEVELOPMENT/pe_kprintf.o.json')
MODULE = Path('drivers/QcomXnuUsbDebug')
# The iOS 27 fileset has 256 KiB of __DATA headroom after the S4 kernel.
# Keep the early log and DMA buffers in that window and defer screenshot storage.
BOARD_DEFINES = ['DWC3_SKIP_CSFTRST', 'SOC_USB_LOG_BUFFER_BYTES=131072',
                 'QUD_SCREENSHOT_MAX_BYTES=0']


def tool(*names):
    """First available name, in preference order.

    macOS has no llvm-ar: Xcode's ar is the LLVM archiver under a different name, and the CI
    toolchain step exposes llvm-nm/llvm-objcopy but not llvm-ar. Linux has both.
    """
    for name in names:
        found = shutil.which(name)
        if found:
            return found
    sys.exit('none of ' + ', '.join(names) + ' is installed; run sudo scripts/linux/setup-toolchain.py '
             'on Linux, or install the Xcode command line tools')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path)
    parser.add_argument('--soc', default='soc/Sm8735.h',
                        help='SoC profile, relative to the module; this board uses Sm8735.h')
    parser.add_argument('--define', action='append', default=BOARD_DEFINES,
                        help='extra build define for every unit (repeatable)')
    args = parser.parse_args()
    tree = args.tree.resolve()
    # The archive steps run with the build tree as cwd; this repository is not assembled
    # into the tree, so its location comes from UNIXNU_DEVICE, like the storage recipe.
    device = args.device or (Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else tree)
    device = device.resolve()
    module = (device / MODULE) if (device / MODULE).is_dir() else (tree / MODULE)
    if not (module / 'scripts/build.py').is_file():
        parser.error(f'QcomXnuUsbDebug not found under {device} or {tree}')
    record = tree / OBJECTS / RECORD
    if not record.is_file():
        # The bootstrap pass leaves the records behind; a board build reaches here only once
        # the kernel has been compiled at least once.
        parser.error(f'compile record missing: {record}; run unixnu build kernel once')
    staged = tree / 'build/qcom-xnu-usb-debug'
    scratch = tree / '.cache/qud-module-build'
    staged.mkdir(parents=True, exist_ok=True)
    command = [sys.executable, '-B', str(module / 'scripts/build.py'),
               '--compile-record', str(record), '--soc', args.soc,
               '--ar', tool('llvm-ar', 'ar'), '--nm', tool('llvm-nm', 'nm'),
               '--output', str(scratch), '--replace']
    for define in args.define:
        command += ['--define', define]
    result = subprocess.run(command, cwd=str(module), text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if result.returncode:
        sys.exit(result.stdout[-4000:])
    report = json.loads((scratch / 'build-report.json').read_text())
    if (report.get('soc') != args.soc or report.get('defines') != list(args.define)
            or not report.get('successful_archive')):
        sys.exit(f"module report does not match this build: {report.get('soc')} {report.get('defines')}")
    shutil.copyfile(scratch / 'libQcomXnuUsbDebug.a', staged / 'libQcomXnuUsbDebug.a')
    shutil.copyfile(scratch / 'build-report.json', staged / 'build-report.json')
    # An earlier layout staged the headers here; two copies of the same header is exactly the
    # drift this recipe avoids, so a leftover copy is removed instead of being refreshed.
    stale = staged / 'include'
    if stale.exists():
        shutil.rmtree(stale)
    headers_at = tree / 'scripts/qcom-xnu-usb-debug/include'
    if not headers_at.is_dir():
        sys.exit(f'{headers_at} is missing; run scripts/install-core-overlay.sh <UniXNU checkout> '
                 'so the kernel bootstrap pass can include QcomXnuUsbDebug.h')
    headers = sorted(path.name for path in headers_at.iterdir())
    # The kernel compiles against the tree's copy, so a stale copy is a compile error much later
    # and somewhere else. Compare content, not names.
    for source in sorted((module / 'include').iterdir()):
        installed = headers_at / source.name
        if not installed.is_file():
            sys.exit(f'{installed} is missing; re-run scripts/install-core-overlay.sh and '
                     'unixnu tree')
        if installed.read_bytes() != source.read_bytes():
            sys.exit(f'{installed} is stale; the module header changed after the overlay was '
                     'installed. Re-run scripts/install-core-overlay.sh and unixnu tree.')
    print(f'QcomXnuUsbDebug: {report["soc"]} defines={report["defines"]} '
          f'archive={report["archive_sha256"][:16]} headers={headers} - PASS')


if __name__ == '__main__':
    main()
