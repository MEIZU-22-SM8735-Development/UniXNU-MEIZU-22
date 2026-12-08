#!/usr/bin/env python3
"""Fail when the prelink's dependency closure carries a graphics component this board replaces.

drivers/M2582Display provides IOMobileFramebuffer and IOSurface itself (the Xiaomi 15 arrangement), so the
three components Apple ships for that -- com.apple.iokit.IOMobileGraphicsFamily, com.apple.iokit.IOSurface and
com.apple.iokit.IOGPUFamily -- must not end up in the image. Two of them are simply left out of `roots`; the
third has to be excluded with the kit's `!bundle.id` form, because the prelink follows OSBundleLibraries and a
retained component (com.apple.driver.AppleM2ScalerCSCDriver) names com.apple.iokit.IOSurface in its
OSDynamicCast/metaclass comparisons, so it comes back through the closure otherwise.

Getting this wrong is silent at build time and fatal at boot: the stand-ins register
IOSurfaceRoot/IOSurfaceRootUserClient/IOSurfaceSendRight and IOMobileFramebuffer, and OSMetaClass aborts on a
duplicate class name. That is why this reads the recorded closure rather than the board's root list.

usage: check-display-closure.py <prelink report json>
"""

import json
import sys
from pathlib import Path

REPLACED = {
    'com.apple.iokit.IOMobileGraphicsFamily',
    'com.apple.iokit.IOSurface',
    'com.apple.iokit.IOGPUFamily',
}


def main():
    if len(sys.argv) != 2:
        raise SystemExit('usage: check-display-closure.py <prelink report json>')
    report = Path(sys.argv[1])
    if not report.is_file():
        raise SystemExit(f'show-display-closure: prelink report missing: {report}')
    record = json.loads(report.read_text())
    closure = record.get('closure')
    if closure is None:
        raise SystemExit(f'{report.name} has no dependency closure; the prelink did not select components')
    present = sorted(REPLACED & set(closure))
    if present:
        raise SystemExit('prelink closure still contains ' + ', '.join(present)
                         + f' ({len(closure)} components); drivers/M2582Display defines their classes, so the'
                           ' image would register duplicate OSMetaClasses')
    print(f'display closure: {len(closure)} components, none of the three replaced graphics families')


if __name__ == '__main__':
    main()
