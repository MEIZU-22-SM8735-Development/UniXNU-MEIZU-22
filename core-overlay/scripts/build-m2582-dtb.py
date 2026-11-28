#!/usr/bin/env python3
"""Build the firmware device tree that goes into the boot image.

`[bootimg] dtb` names build/m2582/m2582.dtb, and the boot image needs it before the image is
packed: it is the tree the ABL hands to the firmware in x0, and it must carry the splash
framebuffer node, or the ABL powers the panel off.

Runs as a `[firmware] preflight` entry, which unixnu executes with
  cwd  = the build tree        (so build/m2582/... lands where bootimg looks)
  env  = UNIXNU_DEVICE         (this repository) and UNIXNU_UEFI (the firmware checkout)

The source is dts/m2582-firmware.dts, not dts/m2582.dts: the latter is the XNU ADT source and goes
through the SoC DTSI, while this one is the firmware's own view of memory and reservations.
"""
import os
from pathlib import Path
import shutil
import subprocess
import sys

CONFIG = 'm2582'
SOURCE = 'm2582-firmware.dts'

device = Path(os.environ.get('UNIXNU_DEVICE', '.'))
dtc = shutil.which('dtc')
if dtc is None:
    sys.exit('dtc not found on PATH (brew install dtc)')

source = device / 'dts' / SOURCE
if not source.is_file():
    sys.exit(f'device tree source missing: {source}')

output = Path('build') / CONFIG / f'{CONFIG}.dtb'
output.parent.mkdir(parents=True, exist_ok=True)
result = subprocess.run([dtc, '-I', 'dts', '-O', 'dtb', '-o', str(output),
                         '-i', str(device / 'dts'), str(source)],
                        capture_output=True, text=True)
if result.returncode:
    sys.exit(f'dtc failed: {result.stderr.strip()}')
print(f'{output} ({output.stat().st_size} bytes)')
