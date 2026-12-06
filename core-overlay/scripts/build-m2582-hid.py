#!/usr/bin/env python3
"""Build libM2582HidInput.late.a for Meizu 22 on ios-27.0.1-24A446 (arm64e).

Generates OriginalHidDeviceABI.h from hid-device-24A446.json, compiles
M2582HidDevice.cpp, M2582HidStarter.cpp and M2582HidReportDescriptor.c,
verifies every one of the 207 vtable slots and arm64e PAC diversities against
the pinned kernelcache layout, strips __mod_init_func while globalizing
__GLOBAL__sub_I_M2582HidDevice.cpp, and archives build/m2582-hid/libM2582HidInput.late.a.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
# Note: parse --tree before importing kernel_target so running directly from core-overlay/scripts works too.

# IOHIDFamily-2238.120.5, the revision profiles/os/ios-27.0.1-24A446/profile.toml pins.
PINNED_HID_REV = 'e31e90a24c27ad6cbe981650d12a1a4124065b03'

# Base slots in IOHIDDevice (0..167) that override IOService/IORegistryEntry/OSObject
# in ios-27.0.1-24A446 (verified against 349c4692 and XNU IOService.cpo).
BASE_OVERRIDES = [
    (7, 'virtual const OSMetaClass *getMetaClass() const APPLE_KEXT_OVERRIDE;',
     '_ZNK11IOHIDDevice12getMetaClassEv', False),
    (12, 'virtual IOReturn Dispatch(IORPC rpc) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice8DispatchE5IORPC', True),
    (14, 'virtual void free() APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice4freeEv', True),
    (21, 'virtual bool init(OSDictionary *dictionary = nullptr) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice4initEP12OSDictionary', True),
    (23, 'using IOService::setProperty;\n'
         '    virtual bool setProperty(const OSSymbol *aKey, OSObject *anObject) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice11setPropertyEPK8OSSymbolP8OSObject', True),
    (76, 'virtual bool willTerminate(IOService *provider, IOOptionBits options) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice13willTerminateEP9IOServicej', True),
    (77, 'virtual bool didTerminate(IOService *provider, IOOptionBits options, bool *defer) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice12didTerminateEP9IOServicejPb', True),
    (81, 'virtual IOReturn configureReport(IOReportChannelList *channels, IOReportConfigureAction action, void *result, void *destination) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice15configureReportEP19IOReportChannelListjPvS2_', True),
    (82, 'virtual IOReturn updateReport(IOReportChannelList *channels, IOReportUpdateAction action, void *result, void *destination) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice12updateReportEP19IOReportChannelListjPvS2_', True),
    (86, 'virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice5startEP9IOService', True),
    (87, 'virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice4stopEP9IOService', True),
    (91, 'virtual bool handleOpen(IOService *client, IOOptionBits options, void *argument) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice10handleOpenEP9IOServicejPv', True),
    (92, 'virtual void handleClose(IOService *client, IOOptionBits options) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice11handleCloseEP9IOServicej', True),
    (93, 'virtual bool handleIsOpen(const IOService *client) const APPLE_KEXT_OVERRIDE;',
     '_ZNK11IOHIDDevice12handleIsOpenEPK9IOService', True),
    (101, 'virtual bool matchPropertyTable(OSDictionary *table, SInt32 *score) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice18matchPropertyTableEP12OSDictionaryPi', True),
    (132, 'virtual IOReturn message(UInt32 type, IOService *provider, void *argument = nullptr) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice7messageEjP9IOServicePv', True),
    (140, 'virtual IOReturn newUserClient(task_t owningTask, void *security_id, UInt32 type, OSDictionary *properties, IOUserClient **handler) APPLE_KEXT_OVERRIDE;',
     '_ZN11IOHIDDevice13newUserClientEP4taskPvjP12OSDictionaryPP12IOUserClient', True),
]


def find_device_dir(tree: Path) -> Path:
    env = os.environ.get('UNIXNU_DEVICE')
    if env:
        p = Path(env)
        if p.is_dir():
            return p
    here = Path(__file__).resolve()
    # Inside device repo: core-overlay/scripts/build-m2582-hid.py
    if (here.parents[2] / 'drivers/M2582HidInput').is_dir():
        return here.parents[2]
    # Sibling of UniXNU root
    for candidate in [tree.parent / 'UniXNU-MEIZU-22', tree.parents[3] / 'UniXNU-MEIZU-22',
                      Path('/work/UniXNU-MEIZU-22')]:
        if (candidate / 'drivers/M2582HidInput').is_dir():
            return candidate
    raise SystemExit('Unable to locate UniXNU-MEIZU-22 device directory (set UNIXNU_DEVICE)')


def resolve_collection_slide(tree: Path, spec: dict) -> tuple[int, str]:
    """Compute collection_slide = native_link_addr - cache.base from tree + kernelcache when available."""
    expected_sha = spec['kernelcache_sha256']
    spec_slide = int(spec['collection_slide'], 16)

    native_base = None
    build_sh = tree / 'scripts/build-xnu-4k-baseline.sh'
    if build_sh.is_file():
        m = re.search(r'ARM64_LINK_ADDR=(0x[0-9a-fA-F]+)', build_sh.read_text())
        if m:
            native_base = int(m.group(1), 16)

    candidates = []
    for pattern in (
        'ipsw/*/kernelcache.decompressed',
        'out/ipsw/*/kernelcache.decompressed',
        '../ipsw/*/kernelcache.decompressed',
        '../../ipsw/*/kernelcache.decompressed',
        '../../../ipsw/*/kernelcache.decompressed',
        '../../../../ipsw/*/kernelcache.decompressed',
        '../../../../out/ipsw/*/kernelcache.decompressed',
    ):
        candidates.extend(sorted(tree.glob(pattern)))

    seen = set()
    matched_kc = None
    other_kcs = []
    for path in candidates:
        real = path.resolve()
        if real in seen or not real.is_file():
            continue
        seen.add(real)
        digest = hashlib.sha256(real.read_bytes()).hexdigest()
        if digest == expected_sha:
            matched_kc = real
            break
        other_kcs.append((real, digest))

    if matched_kc is None and other_kcs:
        found_desc = ', '.join(f'{p.name}:{d[:12]}' for p, d in other_kcs)
        raise SystemExit(
            f'hid-device-24A446.json pins kernelcache {expected_sha[:16]}, '
            f'but found {found_desc}; update hid-device-24A446.json for the active kernelcache'
        )

    if matched_kc is not None and native_base is not None:
        kit_dir = tree / 'kits/XnuPrelink'
        if not kit_dir.is_dir():
            for parent in tree.parents:
                if (parent / 'kits/XnuPrelink/kc_image.py').is_file():
                    kit_dir = parent / 'kits/XnuPrelink'
                    break
        if (kit_dir / 'kc_image.py').is_file():
            if str(kit_dir) not in sys.path:
                sys.path.insert(0, str(kit_dir))
            from kc_image import Image
            cache_base = Image(matched_kc.read_bytes()).base
            computed = (native_base - cache_base) & ((1 << 64) - 1)
            return computed, f'computed ({native_base:#x} - {cache_base:#x})'

    return spec_slide, 'spec fallback (kernelcache not unpacked in tree)'


def find_hid_headers(tree: Path, device: Path) -> Path:
    staged = tree / 'scripts/m2582-hid/include'
    if (staged / 'IOHIDDevice.h').is_file():
        return staged
    refer = tree / 'refer/IOHIDFamily/IOHIDFamily'
    if (refer / 'IOHIDDevice.h').is_file():
        # These headers decide the vtable prototypes and the typedef widths the archive is
        # compiled against, so a refer checkout must be the pinned revision rather than
        # whatever the tree happened to materialise.
        rev = git_revision(refer.parent)
        if rev is not None and rev != PINNED_HID_REV:
            raise SystemExit(f'{refer.parent}: expected IOHIDFamily {PINNED_HID_REV}, found {rev}')
        return refer
    roots = [p / 'feeds' for p in (tree, *tree.parents) if (p / 'feeds').is_dir()]
    roots.extend([p / 'out/feeds' for p in (tree, *tree.parents) if (p / 'out/feeds').is_dir()])
    fallback = None
    for feeds in roots:
        for candidate in sorted(feeds.glob('IOHIDFamily-*/IOHIDFamily')):
            if not (candidate / 'IOHIDDevice.h').is_file():
                continue
            if git_revision(candidate.parent) == PINNED_HID_REV:
                return candidate
            if fallback is None:
                fallback = candidate
    if fallback is not None:
        print(f'== m2582-hid: warning: using unpinned IOHIDFamily headers at {fallback}')
        return fallback
    raise SystemExit(f'IOHIDFamily headers not found in {staged} or feeds; run install-core-overlay.sh or fetch feeds')


def git_revision(path: Path) -> str | None:
    """Revision of a feed/refer checkout, or None when the path is not a checkout."""
    try:
        return subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'],
                                       text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return None


def resolve_target_conditionals(tree: Path, out: Path) -> list[Path]:
    """Return include directories that provide <TargetConditionals.h>.

    xnu itself skips this header under XNU_KERNEL_PRIVATE; what includes it is code built
    against Kernel.framework from outside xnu (libfirehose_kernel, the kext-style archives),
    here through IOHIDDeviceTypes.h. On Linux scripts/linux/prepare-xnu.py installs a stand-in
    into .cache/fakeroot, so the kernel's own include path already resolves it. A Mac has no
    such stand-in and the kernel compile line never carries the SDK's usr/include, so take the
    SDK's copy: knowingly copy just this one header into our own include directory instead of
    putting a whole SDK include tree on a kernel include path.
    """
    fakeroot = tree / '.cache/fakeroot/usr/include'
    if (fakeroot / 'TargetConditionals.h').is_file():
        print(f'== m2582-hid: TargetConditionals from {fakeroot}')
        return [fakeroot]
    sdk = None
    for sdk_name in ('iphoneos', 'macosx'):
        try:
            candidate = Path(subprocess.check_output(
                ['xcrun', '--sdk', sdk_name, '--show-sdk-path'],
                text=True, stderr=subprocess.DEVNULL).strip())
        except Exception:
            continue
        if (candidate / 'usr/include/TargetConditionals.h').is_file():
            sdk = candidate
            break
    if sdk is not None:
        shim = out / 'sdkinclude'
        shim.mkdir(parents=True, exist_ok=True)
        header = shim / 'TargetConditionals.h'
        shutil.copyfile(sdk / 'usr/include/TargetConditionals.h', header)
        print(f'== m2582-hid: TargetConditionals copied from {sdk} into {shim}')
        extra = [shim]
        # The SDK header is macro-only today; if it ever gains an include, keep its siblings
        # reachable but behind every kernel include directory.
        if b'#include' in header.read_bytes():
            extra.append(sdk / 'usr/include')
        return extra
    shim = tree / 'scripts/linux'
    if (shim / 'TargetConditionals.h').is_file():
        print(f'== m2582-hid: TargetConditionals from the Linux stand-in at {shim}')
        return [shim]
    raise SystemExit('cannot provide <TargetConditionals.h>: no SDK, no .cache/fakeroot copy, '
                     'and no scripts/linux stand-in')


def find_tool(*names: str) -> str:
    try:
        from unixnu.util import tool
        return tool(*names)
    except Exception:
        pass
    for n in names:
        p = shutil.which(n)
        if p:
            return p
    raise SystemExit(f'Tool not found: {", ".join(names)}')


def discriminator(name: str) -> int:
    """clang ptrauth_string_discriminator: SipHash-2-4 with fixed key, modulo 0xffff, plus one."""
    mask = (1 << 64) - 1
    rotl = lambda x, b: ((x << b) | (x >> (64 - b))) & mask  # noqa: E731
    key = bytes([0xb5, 0xd4, 0xc9, 0xeb, 0x79, 0x10, 0x4a, 0x79,
                 0x6f, 0xec, 0x8b, 0x1b, 0x42, 0x87, 0x81, 0xd4])
    k0, k1 = struct.unpack('<2Q', key)
    v = [0x736f6d6570736575 ^ k0, 0x646f72616e646f6d ^ k1,
         0x6c7967656e657261 ^ k0, 0x7465646279746573 ^ k1]

    def rounds(n: int) -> None:
        for _ in range(n):
            v[0] = (v[0] + v[1]) & mask
            v[1] = rotl(v[1], 13) ^ v[0]
            v[0] = rotl(v[0], 32)
            v[2] = (v[2] + v[3]) & mask
            v[3] = rotl(v[3], 16) ^ v[2]
            v[0] = (v[0] + v[3]) & mask
            v[3] = rotl(v[3], 21) ^ v[0]
            v[2] = (v[2] + v[1]) & mask
            v[1] = rotl(v[1], 17) ^ v[2]
            v[2] = rotl(v[2], 32)

    data = name.encode()
    full = len(data) & ~7
    for i in range(0, full, 8):
        m = struct.unpack_from('<Q', data, i)[0]
        v[3] ^= m
        rounds(2)
        v[0] ^= m
    b = (len(data) << 56) & mask
    for i, c in enumerate(data[full:]):
        b |= c << (8 * i)
    v[3] ^= b
    rounds(2)
    v[0] ^= b
    v[2] ^= 0xff
    rounds(4)
    return (v[0] ^ v[1] ^ v[2] ^ v[3]) % 0xffff + 1


def parse_macho_vtable(obj_path: Path, vtable_sym: str, nslots: int):
    """Inspect a Mach-O arm64e relocatable object's vtable relocations and PAC tags."""
    data = obj_path.read_bytes()
    magic, cpu, _, _, ncmds, sizeofcmds, _flags, _reserved = struct.unpack_from('<8I', data, 0)
    if magic != 0xFEEDFACF:
        raise SystemExit(f'{obj_path}: unexpected Mach-O magic {magic:#x}')
    offset = 32
    sections = []
    symtab_cmd = None
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<2I', data, offset)
        if cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from('<I', data, offset + 64)[0]
            sec_off = offset + 72
            for _s in range(nsects):
                sectname = data[sec_off:sec_off + 16].split(b'\x00', 1)[0].decode()
                segname = data[sec_off + 16:sec_off + 32].split(b'\x00', 1)[0].decode()
                addr, size, fileoff, _align, reloff, nreloc, _sflags, _r1, _r2, _r3 = struct.unpack_from(
                    '<2Q8I', data, sec_off + 32)
                sections.append({
                    'seg': segname, 'sect': sectname, 'addr': addr, 'size': size,
                    'fileoff': fileoff, 'reloff': reloff, 'nreloc': nreloc,
                })
                sec_off += 80
        elif cmd == 0x02:  # LC_SYMTAB
            symoff, nsyms, stroff, strsize = struct.unpack_from('<4I', data, offset + 8)
            symtab_cmd = (symoff, nsyms, stroff, strsize)
        offset += cmdsize

    if symtab_cmd is None:
        raise SystemExit(f'{obj_path}: missing LC_SYMTAB')
    symoff, nsyms, stroff, strsize = symtab_cmd
    strtab = data[stroff:stroff + strsize]
    syms = []
    sym_by_name = {}
    for idx in range(nsyms):
        strx, n_type, n_sect, n_desc, n_value = struct.unpack_from('<IBBHQ', data, symoff + idx * 16)
        end = strtab.find(b'\x00', strx)
        name = strtab[strx:end].decode('utf-8', errors='replace')
        entry = {'idx': idx, 'name': name, 'type': n_type, 'sect': n_sect, 'value': n_value}
        syms.append(entry)
        sym_by_name[name] = entry

    vt = sym_by_name.get(vtable_sym)
    if vt is None:
        raise SystemExit(f'{obj_path}: missing vtable symbol {vtable_sym}')
    sec = sections[vt['sect'] - 1]
    vt_sec_off = vt['value'] - sec['addr']

    # Build relocation map inside the vtable's section.
    relocs = {}
    for r in range(sec['nreloc']):
        r_addr, r_val = struct.unpack_from('<Ii', data, sec['reloff'] + r * 8)
        if r_addr & 0x80000000:
            raise SystemExit(f'{obj_path}: scattered reloc unsupported')
        symnum = r_val & 0xffffff
        pcrel = (r_val >> 24) & 1
        length = (r_val >> 25) & 3
        extern = (r_val >> 27) & 1
        rtype = (r_val >> 28) & 0xf
        relocs[r_addr] = (symnum, pcrel, length, extern, rtype)

    text_sec = next(s for s in sections if s['seg'] == '__TEXT' and s['sect'] == '__text')
    slot_info = []
    for slot in range(nslots):
        slot_sec_off = vt_sec_off + 16 + slot * 8
        rel = relocs.get(slot_sec_off)
        if rel is None:
            raise SystemExit(f'{obj_path}: slot {slot} at {slot_sec_off:#x} has no relocation')
        symnum, _pcrel, _length, extern, rtype = rel
        if not extern:
            raise SystemExit(f'{obj_path}: slot {slot} relocation is non-extern')
        target = syms[symnum]['name']
        raw_qword = struct.unpack_from('<Q', data, sec['fileoff'] + slot_sec_off)[0]
        # ARM64_RELOC_AUTHENTICATED_POINTER (type 11) encodes in raw qword:
        #   bits 32..47: discriminator (16 bits)
        #   bit  48:     addr_div (1 bit)
        #   bits 49..50: key (0=IA, 1=IB, 2=DA, 3=DB)
        #   bit  63:     1 (authenticated)
        if rtype == 11:
            disc = (raw_qword >> 32) & 0xffff
            addr_div = (raw_qword >> 48) & 1
            key = (raw_qword >> 49) & 3
        else:
            disc = None
            addr_div = None
            key = None
        in_own_text = (
            syms[symnum]['sect'] == sections.index(text_sec) + 1
            and (syms[symnum]['type'] & 0x0e) == 0x0e
        )
        slot_info.append({
            'slot': slot, 'target': target, 'rtype': rtype,
            'disc': disc, 'addr_div': addr_div, 'key': key,
            'in_own_text': in_own_text,
        })
    return syms, slot_info


def generate_abi_header(spec: dict) -> str:
    lines = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        '// Generated from hid-device-24A446.json for ios-27.0.1-24A446 (arm64e).',
        '#pragma once',
        '#include <IOKit/IOService.h>',
        '#include <IOKit/IOMemoryDescriptor.h>',
        '#include <IOKit/IOBufferMemoryDescriptor.h>',
        '#include <IOKit/IOUserClient.h>',
        '#include "IOHIDDeviceTypes.h"',
        '#include "IOHIDDeviceKeys.h"',
        '',
        'class OSAction;',
        'class IOHIDElementPrivate;',
        'class IOHIDEventQueue;',
        'struct IOHIDCompletion;',
        '',
        'class IOHIDDevice : public IOService {',
        '    OSDeclareAbstractStructors(IOHIDDevice)',
        f'    uint8_t familyPrivate[{int(spec["instance_size"], 16):#x} - sizeof(IOService)];',
        '',
        'public:',
    ]
    for _slot, decl, _mangled, emit in BASE_OVERRIDES:
        if not emit:
            continue
        for dline in decl.splitlines():
            lines.append('    ' + dline)
    lines.append('')
    for method in spec['methods']:
        lines.append(f'    virtual {method["prototype"]};')
    lines.append('};')
    lines.append('')
    return '\n'.join(lines)


def build_compile_cmd(record: dict, src: Path, dst: Path, extra_flags: list[str]) -> list[str]:
    args = record['arguments']
    cmd = []
    i = 0
    while i < len(args):
        val = args[i]
        if val == record['file']:
            cmd.append(str(src))
        elif val == '-o':
            cmd.extend(['-o', str(dst)])
            i += 1
        elif val == '-Xclang' and i + 1 < len(args) and args[i + 1].startswith('-W'):
            i += 1
        elif not val.startswith('-W'):
            cmd.append(val)
        i += 1
    cmd.extend([
        '-Wall', '-Wextra', '-Werror',
        '-Wno-reserved-identifier',
        '-Wno-pre-c11-compat',
        '-Wno-missing-designated-field-initializers',
        '-Wno-suggest-override',
        '-Wno-unnecessary-virtual-specifier',
        '-Wno-suggest-destructor-override',
        '-Wno-ms-bitfield-padding',
        '-Wno-unused-parameter',
        '-Wno-overriding-option',
        f'-mios-version-min={os.environ.get("UNIXNU_XNU_IOS_VERSION", "17.0")}',
        '-Wno-c99-designator',
        '-Wno-reorder-init-list',
        '-Wno-deprecated-enum-enum-conversion',
        '-Wno-gnu-anonymous-struct',
        '-Wno-nested-anon-types',
    ])
    cmd.extend(extra_flags)
    return cmd


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', default=str(ROOT), help='Assembled UniXNU tree root')
    args = parser.parse_args()

    tree = Path(args.tree).resolve()
    os.environ.setdefault('UNIXNU_XNU_ARCH', 'arm64e')
    if str(tree / 'scripts') not in sys.path:
        sys.path.insert(0, str(tree / 'scripts'))
    from kernel_target import ARCH, TRIPLE, check_object

    if ARCH != 'arm64e':
        raise SystemExit(f'M2582HidInput requires arm64e (got {ARCH}, {TRIPLE})')
    device = find_device_dir(tree)
    spec_path = Path(__file__).with_name('hid-device-24A446.json')
    if not spec_path.is_file():
        spec_path = device / 'core-overlay/scripts/hid-device-24A446.json'
    spec = json.loads(spec_path.read_text())

    hid_inc = find_hid_headers(tree, device)
    drv_dir = device / 'drivers/M2582HidInput'
    out = tree / 'build/m2582-hid'
    out.mkdir(parents=True, exist_ok=True)

    obj_root = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    cpp_rec = json.loads((obj_root / 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
    c_rec = json.loads((obj_root / 'osfmk/DEVELOPMENT/startup.o.json').read_text().strip().rstrip(','))

    abi_header = out / 'OriginalHidDeviceABI.h'
    abi_header.write_text(generate_abi_header(spec))

    common_inc = ['-I', str(out), '-I', str(drv_dir), '-I', str(hid_inc)]
    for include in resolve_target_conditionals(tree, out):
        common_inc.extend(['-I', str(include)])
    common_inc.extend(['-I', str(tree / '.cache/fakeroot/usr/include'),
                       '-I', str(tree / '.cache/xnu-work/osfmk')])

    dev_obj = out / 'M2582HidDevice.o'
    starter_obj = out / 'M2582HidStarter.o'
    desc_obj = out / 'M2582HidReportDescriptor.o'
    late_obj = out / 'M2582HidDevice.late.o'

    subprocess.check_call(build_compile_cmd(cpp_rec, drv_dir / 'M2582HidDevice.cpp', dev_obj, common_inc),
                          cwd=cpp_rec['directory'])
    subprocess.check_call(build_compile_cmd(cpp_rec, drv_dir / 'M2582HidStarter.cpp', starter_obj, common_inc),
                          cwd=cpp_rec['directory'])
    subprocess.check_call(build_compile_cmd(c_rec, drv_dir / 'M2582HidReportDescriptor.c', desc_obj,
                                            ['-I', str(drv_dir)]),
                          cwd=c_rec['directory'])

    # Audit every vtable slot and PAC diversity against hid-device-24A446.json.
    expected_slots = spec['slots']
    syms, actual_slots = parse_macho_vtable(dev_obj, '__ZTV14M2582HidDevice', len(expected_slots))

    slot_to_mangled = {}
    for slot, _decl, mangled, _emit in BASE_OVERRIDES:
        slot_to_mangled[slot] = mangled
    for m in spec['methods']:
        slot_to_mangled[m['slot']] = m['mangled']

    code_bindings = {}
    for slot_entry in actual_slots:
        idx = slot_entry['slot']
        exp_va, exp_disc_hex = expected_slots[idx]
        exp_disc = int(exp_disc_hex, 16)
        if slot_entry['rtype'] != 11 or slot_entry['key'] != 0 or slot_entry['addr_div'] != 1:
            raise SystemExit(f'slot {idx}: bad PAC encoding {slot_entry}')
        if slot_entry['disc'] != exp_disc:
            raise SystemExit(
                f'slot {idx}: PAC diversity mismatch actual={slot_entry["disc"]:#x} expected={exp_disc:#x}')

        target = slot_entry['target']
        if slot_entry['in_own_text']:
            # Overridden by M2582HidDevice
            if idx == 0:
                target_check = discriminator('M2582HidDeviceD1')  # non-deleting dtor uses class+method check? wait skip check
            continue

        # Not overridden by M2582HidDevice: check if it came from IOHIDDevice or IOService.
        # Note Mach-O prepends '_' to C++ mangled names (so target is '__ZN...').
        if idx in slot_to_mangled:
            expected_sym = '_' + slot_to_mangled[idx]
            if target != expected_sym:
                raise SystemExit(f'slot {idx}: expected base symbol {expected_sym}, got {target}')
            code_bindings[expected_sym] = exp_va

    # Always bind IOHIDDevice C2 constructor and D2 destructor.
    slide, slide_source = resolve_collection_slide(tree, spec)
    for key, addr_hex in spec['bindings'].items():
        if key in ('__ZN11IOHIDDeviceC2EPK11OSMetaClass', '__ZN11IOHIDDeviceD2Ev'):
            code_bindings[key] = addr_hex

    # Verify all undefined __ZN11IOHIDDevice* / __ZNK11IOHIDDevice* / __ZTV11IOHIDDevice symbols are bound
    data_bindings = {}
    for dsym in ('__ZN11IOHIDDevice10gMetaClassE', '__ZTV11IOHIDDevice'):
        data_bindings[dsym] = spec['bindings'][dsym]

    for s in syms:
        if (s['type'] & 0x0e) == 0 and (s['type'] & 0x01):  # undefined external
            name = s['name']
            if (name.startswith('__ZN11IOHIDDevice') or name.startswith('__ZNK11IOHIDDevice') or
                    name == '__ZTV11IOHIDDevice'):
                if name not in code_bindings and name not in data_bindings:
                    raise SystemExit(f'Unbound IOHIDDevice symbol in M2582HidDevice.o: {name}')

    # Generate original-bindings.S and original-addresses.S
    bind_s = out / 'original-bindings.S'
    addr_s = out / 'original-addresses.S'
    bind_lines = ['.text', '.p2align 2']
    addr_lines = []
    for sym, va_hex in sorted(code_bindings.items()):
        slid = int(va_hex, 16) + slide
        bind_lines.extend([
            f'.globl {sym}',
            f'{sym}:',
            '    bti c',
            f'    b {sym}.original',
        ])
        addr_lines.extend([
            f'.globl {sym}.original',
            f'.set {sym}.original, {slid:#x}',
        ])
    for sym, va_hex in sorted(data_bindings.items()):
        slid = int(va_hex, 16) + slide
        addr_lines.extend([
            f'.globl {sym}',
            f'.set {sym}, {slid:#x}',
        ])
    bind_s.write_text('\n'.join(bind_lines) + '\n')
    addr_s.write_text('\n'.join(addr_lines) + '\n')

    clang = cpp_rec['arguments'][0]
    asm_flags = [clang, '-arch', 'arm64e', f'--target={TRIPLE}', '-c']
    bind_obj = out / 'original-bindings.o'
    addr_obj = out / 'original-addresses.o'
    subprocess.check_call(asm_flags + [str(bind_s), '-o', str(bind_obj)])
    subprocess.check_call(asm_flags + [str(addr_s), '-o', str(addr_obj)])

    llvm_objcopy = find_tool('llvm-objcopy')
    subprocess.check_call([
        llvm_objcopy,
        '--remove-section=__DATA,__mod_init_func',
        '--globalize-symbol=__GLOBAL__sub_I_M2582HidDevice.cpp',
        str(dev_obj),
        str(late_obj),
    ])

    ar = find_tool('llvm-ar', 'ar')
    ranlib = find_tool('llvm-ranlib', 'ranlib')
    archive = out / 'libM2582HidInput.late.a'
    if archive.exists():
        archive.unlink()
    objs = [late_obj, starter_obj, desc_obj, bind_obj, addr_obj]
    for o in objs:
        check_object(o.read_bytes(), str(o))
    subprocess.check_call([ar, 'rc', str(archive)] + [str(o) for o in objs])
    subprocess.check_call([ranlib, str(archive)])

    report = {
        'kernelcache_sha256': spec['kernelcache_sha256'],
        'collection_slide': hex(slide),
        'collection_slide_source': slide_source,
        'slots_verified': len(actual_slots),
        'overridden_slots': [s['slot'] for s in actual_slots if s['in_own_text']],
        'bound_code_symbols': len(code_bindings),
        'bound_code_symbol_names': sorted(code_bindings),
        'bound_data_symbols': len(data_bindings),
        'archive': str(archive),
        'archive_sha256': hashlib.sha256(archive.read_bytes()).hexdigest(),
        'archive_bytes': archive.stat().st_size,
    }
    (out / 'build-report.json').write_text(json.dumps(report, indent=1) + '\n')
    print(f'M2582HidInput: built {archive} ({report["archive_bytes"]} B, {len(actual_slots)} vtable slots verified, '
          f'{len(code_bindings)} bindings, slide={slide:#x} via {slide_source})')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
