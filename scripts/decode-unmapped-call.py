#!/usr/bin/env python3
"""Turn a fileset panic's return address into the binding a fixture entry needs.

Why this exists: when a kext-facing kernel function is not paired, the prelink redirects the
call to `unixnu_fileset_unmapped`, which panics with the *return address* of the call site.
Fixing that needs three more steps that were done by hand until now:

  1. translate that address from the emitted collection back to the original kernelcache
     (the layout places retained segments at their original address, so a segment-relative
     offset is enough);
  2. find the pointer slot the original code loads -- the call usually goes through a local
     trampoline (`adrp x17, page; add x17, x17, #off; ldr x16, [x17]; braa x16, x17`);
  3. read the original chained fixup's target: that address is what a reviewed fixture entry
     has to name.

Reads images only; writes nothing.

Usage:
    decode-unmapped-call.py --native <kernel.macho> --original <kernelcache.decompressed> \
        --return-address 0xfffffff00ab038e0
"""

import argparse
import re
import sys
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[1]


def find_kit():
    """Locate kits/XnuPrelink: this script may be run from the device repo or the workspace."""
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'src' / 'UniXNU' / 'kits' / 'XnuPrelink'
        if candidate.is_dir():
            return candidate
    raise SystemExit('kits/XnuPrelink not found above ' + str(Path(__file__).resolve()))


sys.path.insert(0, str(find_kit()))

import capstone  # noqa: E402
from kc_image import Image  # noqa: E402

ADRP = re.compile(r'^(x\d+),\s*#(0x[0-9a-f]+)$', re.I)
ADD = re.compile(r'^(x\d+),\s*(x\d+),\s*#(0x[0-9a-f]+)$', re.I)
LDR_OFF = re.compile(r'^(x\d+),\s*\[(x\d+),\s*#(0x[0-9a-f]+)\]$', re.I)
LDR_BASE = re.compile(r'^(x\d+),\s*\[(x\d+)\]$', re.I)
BL = re.compile(r'^#(0x[0-9a-f]+)$', re.I)


def segment_of(image, va):
    for segment in image.segments:
        if segment['size'] and segment['va'] <= va < segment['va'] + segment['size']:
            return segment
    return None


def scan(image, start, end):
    """Return (pointer slot, last direct branch) found in [start, end)."""
    at = image.offset(start, end - start)
    disassembler = capstone.Cs(capstone.CS_ARCH_ARM64, capstone.CS_MODE_ARM)
    pages, adds, slot, branch = {}, {}, None, None
    for instruction in disassembler.disasm(image.data[at:at + (end - start)], start):
        text = instruction.op_str.replace(' ', '')
        adrp = ADRP.match(text)
        if adrp:
            pages[adrp.group(1)] = int(adrp.group(2), 16)
            continue
        add = ADD.match(text)
        if add:
            if add.group(2) in pages:
                adds[add.group(1)] = pages[add.group(2)] + int(add.group(3), 16)
            elif add.group(2) in adds:
                adds[add.group(1)] = adds[add.group(2)] + int(add.group(3), 16)
            continue
        if instruction.mnemonic in ('ldr', 'ldrsw') and slot is None:
            offset = LDR_OFF.match(text)
            base = LDR_BASE.match(text)
            if offset and offset.group(2) in pages:
                slot = pages[offset.group(2)] + int(offset.group(3), 16)
            elif base and base.group(2) in adds:
                slot = adds[base.group(2)]
            elif base and base.group(2) in pages:
                slot = pages[base.group(2)]
            continue
        if instruction.mnemonic in ('bl', 'b'):
            direct = BL.match(text)
            if direct:
                branch = int(direct.group(1), 16)
    return slot, branch


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--native', required=True, type=Path, help='emitted kernel.macho')
    parser.add_argument('--original', required=True, type=Path,
                        help='original collection: kernelcache.decompressed')
    parser.add_argument('--return-address', required=True,
                        help='the address the panic reported, e.g. 0xfffffff00ab038e0')
    parser.add_argument('--kernel-entry', default='com.apple.kernel')
    args = parser.parse_args()

    native = Image(args.native.read_bytes())
    original_raw = args.original.read_bytes()
    original = Image(original_raw)
    if args.kernel_entry not in original.entries:
        sys.exit(f'{args.kernel_entry} is not a fileset entry of {args.original}')
    fixups = {site: target for site, (target, *_rest) in original.fixups().items()}

    ret = int(args.return_address, 16)
    segment = segment_of(native, ret - 8)
    if segment is None:
        sys.exit(f'{ret:#x} is not inside a mapped segment of {args.native}')
    original_segment = next((s for s in original.segments if s['name'] == segment['name']), None)
    if original_segment is None:
        sys.exit(f'{args.original} has no segment named {segment["name"]}')
    original_ret = original_segment['va'] + (ret - segment['va'])
    print(f'return address   {ret:#x} ({segment["name"]} in the emitted collection)')
    print(f'original address {original_ret:#x}')

    if not (original_segment['va'] <= original_ret <= original_segment['va'] + original_segment['size']):
        sys.exit('the translated address is outside the original segment: the layouts differ here')

    # The call is the last branch before the return address, and it normally goes to a local
    # trampoline that holds the slot; the call site's own adrp/ldr pairs are unrelated loads.
    window_start = max(original_segment['va'], original_ret - 0x40)
    call_slot, branch = scan(original, window_start, original_ret)
    slot = None
    hops = 0
    while branch is not None and hops < 3:
        hops += 1
        target_segment = segment_of(original, branch)
        if target_segment is None:
            break
        print(f'  trampoline {branch:#x}')
        slot, next_branch = scan(original, branch,
                                 min(branch + 0x30, target_segment['va'] + target_segment['size']))
        if slot is not None:
            break
        branch = None if next_branch == branch else next_branch
    if slot is None:
        slot = call_slot

    if slot is None:
        sys.exit('no pointer slot found: the call may pass the function pointer in a register, '
                 'so read the call site by hand')

    print(f'slot             {slot:#x}')
    target = fixups.get(slot)
    if target is None:
        sys.exit('that slot carries no chained fixup in the original kernelcache')
    print(f'original target  {target:#x}')
    print('\nfill the fixture entry with this target:\n'
          f'  {{"original": "{target:#x}", "original_size": <next start - target>, '
          '"original_sha256": "<sha256 of that range>", "native_symbol": "<name>", '
          '"evidence": "<how the two implementations were shown to be the same>"}}')
    print('size/hash: compute through Side() from kits/XnuPrelink, never by hand; name the native '
          'side by disassembling this target and comparing instruction sequences.')


if __name__ == '__main__':
    main()
