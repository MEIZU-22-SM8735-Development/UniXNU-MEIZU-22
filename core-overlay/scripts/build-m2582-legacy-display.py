#!/usr/bin/env python3
"""Build libNativeLegacyDisplay.late.a for Meizu 22 on ios-27.0.1-24A446 (arm64e).

Generates OriginalLegacyFramebufferABI.h from scripts/legacy-display-24A446.json,
compiles NativeLegacyDisplay + NativeGOPPresenter + LegacyDisplaySupport27 +
package/LegacyDisplayProbe.cpp, verifies every arm64e vtable diversity and original
binding, and writes build/native-legacy-display/{libNativeLegacyDisplay.late.a,build-report.json}.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys

from kernel_target import ARCH, TRIPLE

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/native-legacy-display'
sys.path.insert(0, str(ROOT / 'kits/XnuPrelink'))

PROTOTYPES = {
    'isMainDisplay': 'bool isMainDisplay()',
    'getDotPitch': 'IOReturn getDotPitch(uint32_t *)',
    'supportedFrameInfo': 'IOReturn supportedFrameInfo(uint32_t,uint32_t *,char *,uint32_t *)=0',
    'getDisplayDimensions': 'void getDisplayDimensions(uint32_t *,uint32_t *)',
    'startHardware': 'bool startHardware()',
    'kickSwapQueue': 'void kickSwapQueue()',
    'completeCurrentSwap': 'void completeCurrentSwap()',
    'validateSwap': 'bool validateSwap(const OriginalLegacySwapRequest *)',
    'getRefreshAttributes': 'bool getRefreshAttributes(uint64_t *,bool)',
    'collectCompletionReports': 'IOReturn collectCompletionReports(uint32_t,void *,uint32_t *,uint32_t)=0',
    'applyStateRequest': 'int applyStateRequest(OriginalLegacyStateRequest *,bool)',
    'cancelSwapsAfterTimeout': 'bool cancelSwapsAfterTimeout()',
    'create_default_fb_surface': 'void create_default_fb_surface()',
}


def run(cmd, **kw):
    return subprocess.check_output([str(x) for x in cmd], timeout=300, **kw)


def require(v, why):
    if not v:
        raise SystemExit(why)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def find_llvm_objcopy():
    try:
        from unixnu.util import tool
        return tool('llvm-objcopy')
    except Exception:
        pass
    found = shutil.which('llvm-objcopy')
    if found:
        return found
    prefix = run(['brew', '--prefix', 'llvm'], text=True).strip()
    candidate = Path(prefix) / 'bin/llvm-objcopy'
    if candidate.is_file():
        return str(candidate)
    raise SystemExit('llvm-objcopy not found')


def discriminator(name):
    """clang ptrauth_string_discriminator: SipHash-2-4 with the fixed key, modulo 0xffff, plus one."""
    mask = (1 << 64) - 1
    rotl = lambda x, b: ((x << b) | (x >> (64 - b))) & mask  # noqa: E731
    key = bytes([0xb5, 0xd4, 0xc9, 0xeb, 0x79, 0x10, 0x4a, 0x79, 0x6f, 0xec, 0x8b, 0x1b, 0x42, 0x87, 0x81, 0xd4])
    k0, k1 = struct.unpack('<2Q', key)
    v = [0x736f6d6570736575 ^ k0, 0x646f72616e646f6d ^ k1, 0x6c7967656e657261 ^ k0, 0x7465646279746573 ^ k1]

    def rounds(n):
        for _ in range(n):
            v[0] = (v[0] + v[1]) & mask; v[1] = rotl(v[1], 13) ^ v[0]; v[0] = rotl(v[0], 32)
            v[2] = (v[2] + v[3]) & mask; v[3] = rotl(v[3], 16) ^ v[2]
            v[0] = (v[0] + v[3]) & mask; v[3] = rotl(v[3], 21) ^ v[0]
            v[2] = (v[2] + v[1]) & mask; v[1] = rotl(v[1], 17) ^ v[2]; v[2] = rotl(v[2], 32)

    data = name.encode()
    full = len(data) & ~7
    for i in range(0, full, 8):
        m = struct.unpack_from('<Q', data, i)[0]
        v[3] ^= m; rounds(2); v[0] ^= m
    b = len(data) << 56 & mask
    for i, c in enumerate(data[full:]):
        b |= c << (8 * i)
    v[3] ^= b; rounds(2); v[0] ^= b; v[2] ^= 0xff; rounds(4)
    return (v[0] ^ v[1] ^ v[2] ^ v[3]) % 0xffff + 1


def macho(data):
    """Load commands, segments and sections of an arm64e relocatable object."""
    magic, cpu, _, _, count = struct.unpack_from('<5I', data)
    require(magic == 0xfeedfacf and cpu == 0x100000c, 'arm64 Mach-O object')
    commands, segments, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from('<2I', data, offset)
        commands.append((command, offset, size))
        if command == 0x19:
            nsects = struct.unpack_from('<I', data, offset + 64)[0]
            sections = []
            for i in range(nsects):
                at = offset + 72 + 80 * i
                va, length, fileoff = struct.unpack_from('<QQI', data, at + 32)
                sections.append({'name': data[at:at + 16].rstrip(b'\0').decode(), 'va': va, 'size': length,
                                 'fileoff': fileoff, 'command_offset': at})
            segments.append({'sections': sections})
        offset += size
    return {'commands': commands, 'segments': segments}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path)
    parser.add_argument('--check-inputs', action='store_true')
    args = parser.parse_args()

    tree = args.tree.resolve()
    device = args.device or (Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else tree)
    device = device.resolve()

    build_id = os.environ.get('UNIXNU_IPSW_BUILD') or '24A446'
    os_ios_version = os.environ.get('UNIXNU_IOS_VERSION', '')
    macos = os.environ.get('UNIXNU_XNU_TARGET') == 'macosx'
    if ARCH != 'arm64e' or os_ios_version.split('.')[0] != '27' or build_id != '24A446' or macos:
        raise SystemExit(
            f'm2582 legacy display builder supports arm64e iOS 27 (24A446) only '
            f'(got arch={ARCH} ios={os_ios_version!r} build={build_id!r} macos={macos}).'
        )

    abi_path = Path(__file__).resolve().with_name(f'legacy-display-{build_id}.json')
    source = device / 'package/LegacyDisplayProbe.cpp'
    if args.check_inputs:
        for p in (abi_path, source):
            if not p.is_file():
                parser.error(f'{p} is missing')
        print(f'm2582 legacy display inputs - {abi_path.name} + {source.name} - PASS')
        return

    OUT.mkdir(parents=True, exist_ok=True)
    abi = json.loads(abi_path.read_text())

    # The core vendors an old GopFramebuffer; this board carries a newer one.
    #
    # Upstream's NativeLegacyDisplay.cpp is 2315 lines against the core copy's 1244, and the difference is
    # exactly what this board is missing: its comments name the symptom we see on hardware -- "the user
    # client's wait (selector 6) answers kIOReturnBusy forever and the compositor never presents" -- which is
    # the family of selectors (29/57/74/79) that answer kIOReturnUnsupported in our boot log. Both trees
    # derive from Apple's class rather than replacing it, and their OriginalMobileFramebufferABI.h has the
    # same 94 virtuals in the same order as the core's (checked with diff), so the vtable layout the slot
    # check below verifies is unchanged and the existing fixture still applies.
    #
    # The files are copied over the tree's copies before compiling; the slot verification that follows is
    # what proves the copy is still the same ABI.
    # Fail closed. Compiling the core's older copy is the one failure mode that looks like success: the
    # slot verification passes for it too, so a missing overlay would produce a green build that silently
    # is not the backend we think we shipped.
    vendored = (device / 'core-overlay/gop-framebuffer').resolve()
    if not vendored.is_dir():
        raise SystemExit(f'm2582 legacy display: no vendored backend at {vendored}; set --device or '
                         f'UNIXNU_DEVICE, the core copy is not what this board builds')
    target = tree / 'drivers/GopFramebuffer'
    provided, copied = set(), []
    # No restore pass. `build-xnu-4k-baseline.sh:797` compares sha256(drivers/GopFramebuffer/<name>) with the
    # digests this recipe records in build-report.json right before it links ("Rebuild the owned Legacy
    # archive after changing ..."), so the vendored bytes have to stay on disk for the link to be accepted.
    # Restoring them after the build is therefore not an option -- CI run 47947523263 failed exactly there.
    # The cost is that this component's checkout carries 13 modified files after a build; `unixnu fetch`
    # will then not move it to a new pin, so a pin bump needs `git -C drivers/GopFramebuffer checkout .`
    # (and a submodule update) first. That is what building a vendored copy means here; it is not silent,
    # because the digest below is printed on every build.
    for entry in sorted(vendored.iterdir()):
        if entry.suffix not in ('.cpp', '.h'):
            continue
        destination = target / entry.name
        provided.add(entry.name)
        if destination.is_file() and destination.read_bytes() == entry.read_bytes():
            continue
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(entry, destination)
        copied.append(entry.name)
    # Deliberately no delete pass and no manifest inside the target. `{tree}/drivers/GopFramebuffer` is a
    # symbolic link to this component's feed checkout (unixnu/tree.py: `_link` resolves the module path), so
    # writing or unlinking there would modify the pinned checkout itself -- dirtying it for every other
    # profile that uses the same feed -- and the delete branch would never even run in CI, where every run
    # assembles a fresh tree and there is nothing to remember. Nothing stale can leak into the build anyway:
    # this recipe compiles by name (build-arm-driver.py NativeLegacyDisplay plus an explicit archive list).
    # The digest below is the audit trail; it is written to this recipe's own output directory.
    digest = hashlib.sha256(''.join(
        f'{name}:{hashlib.sha256((vendored / name).read_bytes()).hexdigest()}\n' for name in sorted(provided)
    ).encode()).hexdigest()
    (OUT / 'gop-overlay.sha256').write_text(
        ''.join(f'{hashlib.sha256((vendored / n).read_bytes()).hexdigest()}  {n}\n' for n in sorted(provided)))
    # Which module revision this overlay was laid over, so a build log records both halves of what was
    # compiled rather than only the overlay's digest.
    try:
        module_head = subprocess.run(['git', '-C', str(target), 'rev-parse', '--short', 'HEAD'],
                                     capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        module_head = 'unknown'
    print(f'm2582 legacy display: vendored backend {digest[:16]} ({len(provided)} file(s), '
          f'{len(copied)} copied) over GopFramebuffer {module_head}', flush=True)
    base_slots = abi.get('base_slots', 168)
    slide = int(abi['collection_slide'], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]
    d_off, r_off = abi['display'], abi['request']
    by_slot = {slot: name for name, slot in abi['methods'].items()}
    pure_target = int(abi['pure_target'], 16) if 'pure_target' in abi else slots[214][0]
    pure = {i for i, (t, _) in enumerate(slots) if t == pure_target}

    renames = []
    for base, (name, suffix) in abi['names'].items():
        mangled = f'_ZN25IOMobileFramebufferLegacy{len(name)}{name}{suffix}'
        slot = abi['methods'].get(base) or int(base[len('opaque'):])
        require(discriminator(mangled) == slots[slot][1], f'Reviewed name {name} has the diversity of slot {slot}')
        renames.append(f'#define {base} {name}\n')
    leaves = ' '.join(f'LEAF({i})' for i in abi['leaves'])

    header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated from {abi_path.name} for arm64e iOS 27 ({build_id}).
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
extern "C" OSObject *native_legacy_default_surface_create(OSObject *,uint32_t,uint32_t);
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {{uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];}};
static constexpr unsigned kLegacyVsyncClients={d_off['vsync_clients']};
static constexpr unsigned kRequestRect0={r_off['rect0']},kRequestRect1={r_off['rect1']},kRequestMasks={r_off['masks']},kRequestOptions={r_off['options']},kRequestDims={r_off['dims']},kRequestSurfaces={r_off['surfaces']},kRequestNext={r_off['next']};
#define NATIVE_LEGACY_LEAVES(LEAF) {leaves}
#define NATIVE_LEGACY_DEFAULT_SURFACE 1
#define NATIVE_LEGACY_CANCEL_SWAPS 1
static constexpr unsigned kLegacyDefaultSurface={d_off['default_surface']};
{''.join(renames)}class IOMobileFramebufferLegacy : public IOService {{
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[{abi['instance_size']}-sizeof(IOService)];
public:
 bool installDefaultSurface(uint32_t width,uint32_t height) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  OSObject *root=nullptr,*surface=nullptr;
  memcpy(&surface,self+kLegacyDefaultSurface,sizeof(surface));
  if(surface)return true;
  memcpy(&root,self+{d_off['surface_root']},sizeof(root));
  if(!root)return false;
  surface=native_legacy_default_surface_create(root,width,height);
  if(!surface)return false;
  memcpy(self+kLegacyDefaultSurface,&surface,sizeof(surface));
  return true;
 }}
 void installBootDimensions(uint32_t width,uint32_t height) {{
  memcpy(reinterpret_cast<unsigned char *>(this)+{d_off['width']},&width,4);memcpy(reinterpret_cast<unsigned char *>(this)+{d_off['height']},&height,4);
 }}
 const OriginalLegacySwapRequest *pendingSwapRequest() const {{
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+{d_off['head']},sizeof(request));return request;
 }}
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {{
  if(!request)return nullptr;
  const OriginalLegacySwapRequest *next=nullptr;
  memcpy(&next,reinterpret_cast<const unsigned char *>(request)+kRequestNext,sizeof(next));return next;
 }}
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+{d_off['current']},8);memcpy(&head,self+{d_off['head']},8);memcpy(&tail,self+{d_off['tail']},8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+{r_off['next']},8);memcpy(&previous,bytes+{r_off['prev']},8);
  if(previous!=self+{d_off['head']})return false;
  if(next) {{
   const void *link=self+{d_off['head']};
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+{r_off['prev']},&link,8);
  }} else if(tail!=bytes+{r_off['next']})return false;
  memcpy(self+{d_off['current']},&request,8);
  if(next) {{memcpy(self+{d_off['head']},&next,8);}}
  else {{const void *empty=nullptr,*emptyTail=self+{d_off['head']};memcpy(self+{d_off['head']},&empty,8);memcpy(self+{d_off['tail']},&emptyTail,8);}}
  return true;
 }}
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
    for i in range(base_slots, len(slots)):
        if i in by_slot:
            header += f' virtual {PROTOTYPES[by_slot[i]]};\n'
        elif i in pure:
            header += f' virtual __attribute__((noreturn)) void opaque{i}()=0;\n'
        else:
            header += f' virtual __attribute__((deprecated("Unclassified ABI: never call from source"))) void opaque{i}();\n'
    header += f'}};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)=={abi["instance_size"]},"Actual original instance extent");\n'
    (OUT / 'OriginalLegacyFramebufferABI.h').write_text(header)

    print(run([sys.executable, ROOT / 'scripts/build-arm-driver.py', 'NativeLegacyDisplay'], text=True), end='')

    obj = OUT / 'NativeLegacyDisplay.o'
    raw = obj.read_bytes()
    image = macho(raw)
    st = next(p for c, p, _ in image['commands'] if c == 2)
    sy, count, strings, _ = struct.unpack_from('<4I', raw, st + 8)
    symbols = []
    for i in range(count):
        ix, kind, _, _, va = struct.unpack_from('<IBBHQ', raw, sy + i * 16)
        symbols.append((raw[strings + ix:raw.index(b'\0', strings + ix)].decode(), va, kind))
    vtable = next(va for name, va, _ in symbols if name == '__ZTV19NativeLegacyDisplay')

    entries = {}
    for segment in image['segments']:
        for sec in segment['sections']:
            if sec['va'] <= vtable < sec['va'] + sec['size']:
                ro, rc = struct.unpack_from('<2I', raw, sec['command_offset'] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from('<2I', raw, ro + i * 8)
                    if bits >> 27 & 1 and bits >> 25 & 3 == 3 and bits >> 28 == 11:
                        word = struct.unpack_from('<Q', raw, sec['fileoff'] + offset)[0]
                        entries[sec['va'] + offset] = (symbols[bits & 0xffffff][0], word)
    compiled = [entries.get(vtable + 16 + i * 8) for i in range(len(slots))]
    require(all(compiled) and vtable + 16 + len(slots) * 8 not in entries, f'Exact owned {len(slots)}-entry vtable')
    for i, (name, word) in enumerate(compiled):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == slots[i][1],
                f'Slot {i} ({name}) signed with IA, address diversity and original diversity {slots[i][1]:#x}')

    family = range(*(int(x, 16) for x in abi['family_text']))
    bindings = {name: int(va, 16) + slide for name, va in abi['bindings'].items()}
    owned, native = [], []
    for i, (name, _) in enumerate(compiled):
        if name.startswith(('__ZN19NativeLegacyDisplay', '__ZNK19NativeLegacyDisplay')):
            owned.append(i)
        elif '25IOMobileFramebufferLegacy' in name:
            require(i not in pure, f'No unresolved original abstract target at slot {i}')
            require(bindings.get(name, slots[i][0] + slide) == slots[i][0] + slide, 'One original address per name')
            bindings[name] = slots[i][0] + slide
        else:
            require(i < base_slots and slots[i][0] not in family, f'Slot {i} ({name}) is inherited unchanged by original family')
            native.append(i)
    require(pure <= set(owned), 'Every original abstract slot is implemented by owned backend')
    undefined = {n for n, _, k in symbols if k == 1 and 'IOMobileFramebufferLegacy' in n}
    require(undefined <= set(bindings), 'Every original-class import is bound: ' + ', '.join(sorted(undefined - set(bindings))))

    data_syms = {'__ZN25IOMobileFramebufferLegacy10gMetaClassE', '__ZTV25IOMobileFramebufferLegacy'}
    text, addresses = '.text\n.p2align 2\n', ''
    for name, va in sorted(bindings.items()):
        if name in data_syms:
            addresses += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            addresses += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    asm = OUT / 'original-bindings.S'
    asm.write_text(text)
    (OUT / 'original-addresses.S').write_text(addresses)
    sdk = run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
    run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c', asm, '-o', OUT / 'original-bindings.o'])
    run(['xcrun', 'clang', '-target', TRIPLE, '-isysroot', sdk, '-c', OUT / 'original-addresses.S', '-o', OUT / 'original-addresses.o'])

    objcopy = find_llvm_objcopy()
    late = OUT / 'NativeLegacyDisplay.late.o'
    run([objcopy, '--remove-section=__DATA,__mod_init_func', '--globalize-symbol=__GLOBAL__sub_I_NativeLegacyDisplay.cpp', obj, late])

    rec_path = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
    r = json.loads(rec_path.read_text().strip().rstrip(','))

    def compile_cpp(src, dst):
        cmd, args_list, i = [], r['arguments'], 0
        while i < len(args_list):
            val = args_list[i]
            if val == r['file']:
                cmd.append(str(src))
            elif val == '-o':
                cmd += ['-o', str(dst)]
                i += 1
            elif val in ('-MF', '-MT', '-MJ'):
                i += 1
            elif val == '-Xclang' and args_list[i + 1].startswith('-W'):
                i += 1
            elif not val.startswith('-W'):
                cmd.append(val)
            i += 1
        cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-overriding-option',
                '-Wno-unnecessary-virtual-specifier', '-Wno-c99-designator', '-Wno-reorder-init-list',
                '-Wno-deprecated-enum-enum-conversion', '-I', str(ROOT / '.cache/xnu-work/osfmk')]
        run(cmd, cwd=r['directory'])

    compile_cpp(source, OUT / 'LegacyDisplayProbe.o')

    support = OUT / 'LegacyDisplaySupport27.cpp'
    support.write_text('''// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
extern "C" OSObject *native_legacy_surface_create(OSObject *,void *,OSDictionary *);
extern "C" IOReturn native_legacy_surface_allocate(OSObject *);
extern "C" uint64_t native_legacy_surface_width(OSObject *),native_legacy_surface_height(OSObject *);
extern "C" uint64_t native_legacy_surface_stride(OSObject *);
extern "C" uint32_t native_legacy_surface_format(OSObject *),native_legacy_surface_planes(OSObject *);
extern "C" OSObject *native_legacy_default_surface_create(OSObject *root,uint32_t width,uint32_t height) {
    if(!root || !width || !height || width>16384 || height>16384)return nullptr;
    const uint64_t stride=(uint64_t(width)*4+127)&~uint64_t(127);
    const uint64_t bytes=(stride*height+4095)&~uint64_t(4095);
    OSDictionary *properties=OSDictionary::withCapacity(6);
    if(!properties)return nullptr;
    const char *keys[]={"IOSurfaceWidth","IOSurfaceHeight","IOSurfaceBytesPerRow",
                        "IOSurfaceBytesPerElement","IOSurfacePixelFormat","IOSurfaceAllocSize"};
    const uint64_t values[]={width,height,stride,4,0x42475241,bytes};
    bool valid=true;
    for(unsigned i=0;i<6 && valid;++i) {
        OSNumber *number=OSNumber::withNumber(values[i],64);
        valid=number && properties->setObject(keys[i],number);
        if(number)number->release();
    }
    OSObject *surface=valid?native_legacy_surface_create(root,nullptr,properties):nullptr;
    properties->release();
    if(!surface){printf("m2582-fb: default surface create failed\\n");return nullptr;}
    IOReturn status=native_legacy_surface_allocate(surface);
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);
    valid=status==kIOReturnSuccess && memory && memory->getLength()>=bytes &&
          native_legacy_surface_width(surface)==width && native_legacy_surface_height(surface)==height &&
          native_legacy_surface_stride(surface)==stride && native_legacy_surface_format(surface)==0x42475241 &&
          native_legacy_surface_planes(surface)==0;
    printf("m2582-fb: default surface %p status=0x%x valid=%u %ux%u stride=%llu bytes=%llu\\n",
           surface,status,valid,width,height,stride,bytes);
    if(!valid){surface->release();return nullptr;}
    return surface;
}
extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface) {
    IOMemoryDescriptor *memory=native_legacy_surface_descriptor(surface);return memory?memory->getLength():0;
}
extern "C" {
__attribute__((weak, visibility("hidden"))) bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
__attribute__((weak, visibility("hidden"))) bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) { return false; }
/*
 * The four display-watch hooks upstream's NativeLegacyDisplay.cpp imports. It declares them
 * __attribute__((weak_import)) and guards every call with &symbol, expecting a board without an Adreno
 * driver to run the CPU-only backend. Weak imports still have to resolve in a static kernel link, and CI
 * run 47911215228 failed exactly there: the archive built, then the kernel link reported these four as
 * undefined. Defined here, they answer "no GPU", which is the truth on this board -- surface_fence returns
 * false so the display copies the frame itself and polls a 200 us timer instead of waiting on a GPU
 * interrupt. Remove them (not just override them) once an Adreno driver is linked, so upstream's real
 * implementations are the ones the display finds.
 */
struct NativeAdrenoSurfaceFenceInfo;
__attribute__((weak, visibility("hidden"))) bool native_adreno_surface_fence(
    uint64_t, uint64_t, uint64_t, NativeAdrenoSurfaceFenceInfo *) { return false; }
__attribute__((weak, visibility("hidden"))) void native_adreno_register_display_wake(void (*)(void *), void *) {}
__attribute__((weak, visibility("hidden"))) void native_adreno_arm_display_watch(uint32_t, uint32_t, uint32_t, bool) {}
__attribute__((weak, visibility("hidden"))) void native_adreno_disarm_display_watch(void) {}
__attribute__((weak, visibility("hidden"))) int native_gpu_trace_enabled(void) { return 0; }
__attribute__((weak, visibility("hidden"))) void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}
__attribute__((weak, visibility("hidden"))) uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0; }
}
''')
    compile_cpp(support, OUT / 'LegacyDisplaySupport27.o')

    print(run([sys.executable, ROOT / 'scripts/build-arm-driver.py', 'NativeGOPPresenter'], text=True), end='')
    gop = ROOT / 'build/native-gop-presenter'
    gop_late = gop / 'NativeGOPPresenter.late.o'
    run([objcopy, '--remove-section=__DATA,__mod_init_func', '--globalize-symbol=__GLOBAL__sub_I_NativeGOPPresenter.cpp',
         gop / 'NativeGOPPresenter.o', gop_late])

    archive = OUT / 'libNativeLegacyDisplay.late.a'
    archive.unlink(missing_ok=True)
    run(['xcrun', 'ar', 'rcs', archive, late, OUT / 'original-bindings.o', OUT / 'original-addresses.o',
         OUT / 'LegacyDisplayProbe.o', OUT / 'LegacyDisplaySupport27.o', gop_late])

    sources = [
        ROOT / 'drivers/GopFramebuffer/NativeLegacyDisplay.cpp',
        ROOT / 'drivers/GopFramebuffer/NativeLegacyRequest.h',
        ROOT / 'drivers/GopFramebuffer/NativeGOPPresenter.cpp',
        ROOT / 'drivers/GopFramebuffer/NativeGOPWire.h',
        ROOT / 'drivers/GopFramebuffer/NativeHalfCodes.h',
        ROOT / 'drivers/GopFramebuffer/NativeGpuTrace.h',
        source,
        ROOT / 'scripts' / abi_path.name,
        Path(__file__).resolve(),
    ]

    def source_name(path):
        try:
            return str(path.relative_to(ROOT))
        except ValueError:
            return str(path)

    (OUT / 'build-report.json').write_text(json.dumps(dict(
        source_sha256={source_name(p): sha(p) for p in sources},
        generated_abi_sha256=sha(OUT / 'OriginalLegacyFramebufferABI.h'),
        kernelcache_sha256=abi['kernelcache_sha256'],
        compiled_object_sha256=sha(obj),
        archive_sha256=sha(archive),
        bindings={n: hex(v) for n, v in bindings.items()},
        virtual_entries=len(slots),
        owned_entries=owned,
        inherited_native_entries=native,
        original_bindings='fixed-collection-addresses',
        original_instructions_modified=False,
    ), indent=2) + '\n')
    print(f'Built m2582 legacy display backend on {build_id}: {len(owned)} owned, {len(native)} native, {len(bindings)} bindings')


if __name__ == '__main__':
    main()
