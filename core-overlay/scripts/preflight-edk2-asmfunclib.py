#!/usr/bin/env python3
"""Make Resources/MuPatches/AsmMacroLib.patch applicable to whichever edk2 tree we got.

Why this exists: the patch rewrites the two ASM_FUNC section-name defines in
MdePkg/Include/AArch64/AsmMacroLib.h, and microsoft/mu_basecore changed exactly those lines. Its
release/202608 moved from cfb9372 (the plain defines the patch expects) to 286aab2a, which wraps them in
`#ifdef __ELF__` and adds PE-friendly `.text$<name>` variants -- i.e. it implements upstream the same
defect our patch works around.

The firmware step applies every `[firmware].patches` entry with `git apply --check` and fails the build
when one does not apply, and the edk2 checkout it patches is not always the commit this board pins (CI run
47865708632 failed after a complete kernel build for exactly that reason). This script runs as a
`firmware.preflight` hook, i.e. after the edk2 tree exists and before the patches are applied, and puts the
header back into the shape the patch was written against. The patch then applies, and its effect -- a
single `.text` section instead of `.text.<name>` -- is what this board's CLANGPDB firmware volume needs.

Run as: python3 scripts/preflight-edk2-asmfunclib.py
"""

import os
import re
import sys
from pathlib import Path

HEADER = Path('MdePkg/Include/AArch64/AsmMacroLib.h')

# The block 286aab2a introduced, byte level: a text-mode rewrite would also normalise every line ending
# in the file and the patch would still fail (that is exactly what the first version of this script did).
MODERN = re.compile(
    rb"// CLANGPDB does not merge ELF style sections.*?#endif\r?\n",
    re.S,
)

LEGACY_LF = (
    b"#define ASM_FUNC(Name)  _ASM_FUNC(ASM_PFX(Name), .text. ## Name)\n"
    b"\n"
    b"#define ASM_FUNC_ALIGN(Name, Align)  \\\n"
    b"  _ASM_FUNC_ALIGN(ASM_PFX(Name), .text. ## Name, Align)\n"
)


# The tree after the patch has been applied: `.text` instead of `.text.<name>`. A CI run left an edk2
# checkout in exactly this shape (the reverse apply in the firmware step's finally block did not run, and
# the checkout is reused), and then `git apply --check` fails because the change is already there. Undoing
# it is what makes the patch applicable again.
PATCHED_FUNC = re.compile(
    rb"#define ASM_FUNC\(Name\)  _ASM_FUNC\(ASM_PFX\(Name\), \.text\)(\r?\n)"
)
PATCHED_ALIGN = re.compile(
    rb"  _ASM_FUNC_ALIGN\(ASM_PFX\(Name\), \.text, Align\)(\r?\n)"
)


def feed_dirs(tree: Path):
    """Every edk2 checkout unixnu may have materialised for this build."""
    out = tree
    for _ in range(6):
        feeds = out / 'feeds'
        if feeds.is_dir():
            found = sorted(p for p in feeds.glob('mu_basecore-*') if (p / HEADER).is_file())
            if found:
                return found
        out = out.parent
    return []


def rewrite(path: Path) -> str:
    """Restore the pre-286aab2a defines, byte for byte, keeping the file's line endings."""
    data = path.read_bytes()
    if b'#ifdef __ELF__' in data and b'.text$' in data:
        legacy = LEGACY_LF.replace(b'\n', b'\r\n') if b'\r\n' in data else LEGACY_LF
        new_data, count = MODERN.subn(legacy, data, count=1)
        if count == 1 and new_data != data:
            path.write_bytes(new_data)
            return f'rewritten from the 286aab2a shape ({len(data) - len(new_data)} bytes removed)'
        return 'modern block found but not rewritten; leaving it alone'
    # Already patched? Undo it so the patch applies again.
    new_data, n1 = PATCHED_FUNC.subn(rb"#define ASM_FUNC(Name)  _ASM_FUNC(ASM_PFX(Name), .text. ## Name)\1", data, count=1)
    new_data, n2 = PATCHED_ALIGN.subn(rb"  _ASM_FUNC_ALIGN(ASM_PFX(Name), .text. ## Name, Align)\1", new_data, count=1)
    if n1 or n2:
        path.write_bytes(new_data)
        return f'was already patched ({n1} func, {n2} align); undone so the patch applies'
    return 'already the shape the patch expects'

    legacy = LEGACY_LF.replace(b'\n', b'\r\n') if b'\r\n' in data else LEGACY_LF
    new, count = MODERN.subn(legacy, data, count=1)
    if count != 1 or new == data:
        return 'modern block found but not rewritten; leaving it alone'
    path.write_bytes(new)
    return f'rewritten to the pre-286aab2a defines ({len(data) - len(new)} bytes removed)'


def main() -> int:
    tree = Path.cwd()
    roots = feed_dirs(tree)
    if not roots:
        print('preflight-edk2-asmfunclib: no mu_basecore feed under out/feeds; nothing to do')
        return 0
    status = 0
    for root in roots:
        header = root / HEADER
        action = rewrite(header)
        print(f'preflight-edk2-asmfunclib: {root.name}: {action}')
        if action.startswith('modern block found but not rewritten'):
            status = 1
    uefi = os.environ.get('UNIXNU_UEFI')
    if uefi:
        patch = Path(uefi) / 'Resources/MuPatches/AsmMacroLib.patch'
        print(f'preflight-edk2-asmfunclib: patch file {"present" if patch.is_file() else "MISSING"}: {patch}')
    return status


if __name__ == '__main__':
    sys.exit(main())
