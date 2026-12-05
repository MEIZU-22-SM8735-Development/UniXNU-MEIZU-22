#!/usr/bin/env python3
"""
Build the arm64e source UFS runtime and its authenticated policy handoff for the Meizu 22.

Ported verbatim from the core's build-sheng-source-storage.py, with three surgical changes:

  * the UFS transport is this device's drivers/M2582Ufs/M2582Ufs.cpp, staged as NativeUfs.cpp
    because SourceStorage.cpp names the translation unit's static initializer by file name
    (__GLOBAL__sub_I_NativeUfs.cpp) and the objcopy step globalizes it under that name;
  * the iOS 27 boot-process / watchdog / diag-export / WiFi / Bluetooth sources are not compiled:
    they belong to the G5 launchd work and pull in sheng's hardware blobs;
  * the archive is libM2582SourceStorage.a under build/m2582-source-storage, with no component
    catalog copy (this board's driver is not a catalog component).

The original IOStorageFamily and APFS stay in the kernel collection; only the public
IOBlockStorageDevice implementation is compiled here; its metaclass registers late below the
original class so the original storage driver can match the source-backed device.
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
from unixnu.util import tool
import shutil
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def weak_defaults(source, cpp=False):
    """Zero weak definitions for the weak imports of a diagnostic source.

    The kernel link cannot leave weak imports undefined, so components that are
    not built in get these defaults; a component's own definition wins. Data is
    zero, functions report absence: int returns -1, strings "", other scalars 0, pointers NULL.
    Hidden visibility keeps the static kernel link from binding them at run time.
    """
    import re
    # Declarations wrap: BootLog.c splits `extern uint64_t a, b,` / `  c __attribute__((weak_import));`
    # over several lines, and a per-line scan silently skips those, which leaves the symbol undefined
    # and fails the arm64e link on the address-of. Join each declaration first.
    text = source.read_text()
    statements, pending = [], ''
    for line in text.splitlines():
        stripped = line.strip()
        if pending:
            pending += ' ' + stripped
        elif stripped.startswith('extern ') or '__attribute__((weak_import))' in stripped:
            pending = stripped
        else:
            continue
        if pending.endswith(';'):
            statements.append(' '.join(pending.split()))
            pending = ''
    lines = []
    for line in statements:
        # C++ sources declare weak kernel entry points without `extern` (bool f(args) __attribute__…),
        # so the attribute is the signal, not the storage class.
        if not line.endswith('__attribute__((weak_import));'):
            continue
        # Normalise to extern form only; the slice below removes it exactly once.
        if not line.startswith('extern '):
            line = 'extern ' + line
        decl = line[len('extern '):-len('__attribute__((weak_import));')].replace('__attribute__((weak_import))', '').strip()
        call = re.match(r'^(.*?[\s*])([A-Za-z_]\w*)\s*\((.*)\)$', decl)
        if call and '(*' not in decl.split(call.group(2))[0]:
            ret = call.group(1).strip()
            body = ('' if ret == 'void' else ' return -1;' if ret == 'int' else
                    ' return "";' if ret.replace(' ', '') in ('constchar*', 'char*') else ' return 0;')
            lines.append(f'__attribute__((weak, visibility("hidden"))) {decl} {{{body} }}')
        else:
            lines.append(f'__attribute__((weak, visibility("hidden"))) {decl};')
    # Quoted headers are resolved next to the source, which the generated file is not.
    includes = [l.replace('#include "', f'#include "{source.parent}/') for l in source.read_text().splitlines()
                if l.startswith('#include')]
    # Element types the declarations name are defined in the source itself.
    named = set(re.findall(r'struct (\w+)', '\n'.join(lines)))
    includes += [m.group(0) for m in re.finditer(r'^struct (\w+) \{[^;{}]*(?:;[^;{}]*)*\};', source.read_text(), re.M)
                 if m.group(1) in named]
    # The defaults keep the declarations' unnamed parameters.
    # The pragmas have to precede the includes: the headers a source pulls in carry their own
    # static helpers, and a -Werror build fails on those as "unused function" in a file that only
    # exists to define weak stubs.
    pragma = ['#pragma clang diagnostic ignored "-Wc23-extensions"',
              '#pragma clang diagnostic ignored "-Wunused-function"',
              '#pragma clang diagnostic ignored "-Wunused-variable"',
              '#pragma clang diagnostic ignored "-Wunused-const-variable"']
    # A C++ source keeps its weak imports inside extern "C", so the stubs need C linkage as well:
    # a mangled name would not match the reference and the link would still ask for the symbol.
    body = (['extern "C" {'] + lines + ['}']) if cpp else lines
    return '\n'.join(pragma + includes + body) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tree', type=Path, default=ROOT)
    parser.add_argument('--device', type=Path)
    parser.add_argument('--storage-source', type=Path)
    parser.add_argument('--policy-dir', type=Path,
                        help='Directory containing OS/ and SystemOS/ signed policies and verification.json')
    parser.add_argument('--check-inputs', action='store_true', help='Validate policy and source inputs without compiling')
    args = parser.parse_args()
    tree = args.tree.resolve()
    # The archive steps run with the build tree as cwd and learn where this repository is from
    # UNIXNU_DEVICE (the same hand-off build-m2582-ufs.py uses); without it the device sources are
    # looked up inside the tree, which only holds the core.
    device = args.device or (Path(os.environ['UNIXNU_DEVICE']) if os.environ.get('UNIXNU_DEVICE') else tree)
    device = device.resolve()
    storage = (args.storage_source or tree / 'refer/IOStorageFamily').resolve()
    # The OS profile names the root images ([root]); kernel.py passes them in the environment.
    build_id = os.environ.get('UNIXNU_IPSW_BUILD')
    if not build_id:
        parser.error('UNIXNU_IPSW_BUILD is not set; run through unixnu build kernel')
    policies = (args.policy_dir or tree / f'build/verified-root-{build_id}')
    if not args.policy_dir and not policies.is_dir():
        # A clean checkout ships the signed headers in the assembled tree (scripts/policies, copied
        # from the device repository); the full block tables stay a local input of the userdata image.
        shipped = sorted(tree.glob(f'scripts/policies/*{build_id}'))
        if len(shipped) != 1:
            parser.error(f'no policy directory for {build_id}: pass --policy-dir or ship scripts/policies/*{build_id}')
        policies = shipped[0]
    policies = policies.resolve()
    # The resolved build tree links the device package as kits/sheng, while an
    # explicit device repository keeps package/ and drivers/ side by side.
    package_dirs = [device / 'package']
    if device != tree:
        package_dirs += [device / 'kits/m2582', tree / 'kits/m2582']
    else:
        package_dirs += [tree / 'kits/m2582']

    def device_source(relative, *extra):
        for directory in list(extra) + package_dirs + [device, tree]:
            candidate = directory / relative
            if candidate.is_file():
                return candidate
        parser.error(f'{relative} not found under the device or build tree')
    if os.environ.get('UNIXNU_XNU_ARCH', 'arm64e') != 'arm64e':
        parser.error('This adapter requires an arm64e OS profile')
    os.environ['UNIXNU_XNU_ARCH'] = 'arm64e'
    if int(os.environ.get('UNIXNU_IOS_VERSION', '0').split('.')[0]) < 26:
        parser.error('This adapter requires iPadOS/iOS 26 or later')
    build = helper('source_compile', ROOT / 'scripts/build-sheng-source-drivers.py')
    headers = helper('source_headers', ROOT / 'scripts/prepare-storage-headers.py')
    target = helper('source_target', ROOT / 'scripts/kernel_target.py')
    out = tree / 'build/m2582-source-storage'
    out.mkdir(parents=True, exist_ok=True)
    # The storage headers have to come from the IOStorageFamily revision the kernel build itself
    # uses, which is whatever the resolved feed holds (the OS profile, not this script, pins that).
    # Hardcoding the revision upstream happens to use breaks as soon as the profile pins another:
    # CI keeps out/feeds in a cache, and its checkout was a different commit than the local one.
    storage_revision = subprocess.check_output(['git', '-C', str(storage), 'rev-parse', 'HEAD'],
                                               text=True).strip()
    if len(storage_revision) != 40:
        parser.error(f'{storage}: not a full git commit')
    header_report = headers.prepare(storage, storage_revision, out / 'headers')
    # A bring-up image can carry one policy: the boot image must stay under the
    # 192 MiB fastboot limit, and the second table does not fit yet.
    tables_in_userdata = os.environ.get('XNU_SOURCE_STORAGE_TABLES', '') == 'userdata'
    # The App window (the application cryptex of macOS) has a policy when its policy directory ships one.
    default_policies = 'OS,SystemOS,App' if (policies / 'App').is_dir() else 'OS,SystemOS'
    selected = [name.strip() for name in (os.environ.get('UNIXNU_SOURCE_STORAGE_POLICIES') or os.environ.get('XNU_SOURCE_STORAGE_POLICIES', default_policies)).split(',')
                if name.strip() in ('OS', 'SystemOS', 'App')]
    if not selected:
        parser.error('UNIXNU_SOURCE_STORAGE_POLICIES names no policy')
    manifest_paths = [policies / name / 'manifest.bin' for name in selected]
    key = (policies / f'{selected[0]}/trusted-key.bin').read_bytes()
    if len(key) != 395 or any(key != (policies / f'{name}/trusted-key.bin').read_bytes() for name in selected):
        parser.error('All selected policies must share the same complete explicit owner anchor')
    manifests = []
    expected = {}
    for name, prefix in (('OS', 'UNIXNU_ROOT_OS'), ('SystemOS', 'UNIXNU_ROOT_SYSTEMOS'), ('App', 'UNIXNU_ROOT_APP')):
        digest, identity = os.environ.get(prefix + '_SHA256'), os.environ.get(prefix + '_UUID')
        if name in selected and not (digest and identity):
            parser.error(f'the OS profile has no [root] {name.lower()}_image_sha256 and {name.lower()}_volume_uuid')
        expected[name] = (digest, identity and identity.upper())
    for path in manifest_paths:
        verification = json.loads(path.with_name('verification.json').read_text())
        digest, identity = expected[path.parent.name]
        if (not verification['real_c_signature_and_block_verification'] or
                verification['image_sha256'] != digest or verification['volume_uuid'] != identity or
                verification['trusted_key_sha256'] != hashlib.sha256(key).hexdigest()):
            parser.error(f'{path.parent.name}: require complete verification of the actual {build_id} image')
        # With the tables in userdata only the 544-byte signed header goes into the boot image;
        # NativeUfs reads "<window>.vroot" from the root image and vr_open checks it against the header.
        # A policy directory may ship manifest.header.bin, the header without the block tables: every
        # check below still runs on it, and the full tables stay a local input of the userdata image.
        header = path.with_name('manifest.header.bin')
        if tables_in_userdata and header.is_file():
            data = header.read_bytes()
            if len(data) != 544 or data[56:88].hex() != digest:
                parser.error(f'{header}: policy header does not describe the selected image')
            manifests.append(data)
        else:
            data = path.read_bytes()
            if len(data) < 544 or data[56:88].hex() != digest:
                parser.error(f'{path}: manifest does not describe the selected image')
            manifests.append(data[:544] if tables_in_userdata else data)
    cursor = 32 + 16 * len(manifests)
    table = bytearray()
    for data in manifests:
        table += struct.pack('<QQ', cursor, len(data))
        cursor += len(data)
    bundle = struct.pack('<8sQQQ', b'VROOTB01', 1, len(manifests), cursor) + table + b''.join(manifests)
    (out / 'root-policies.bin').write_bytes(bundle)
    # Only the independent trust anchor is linked into the kernel. The large
    # signed hash tables are a separate firmware handoff, authenticated in XNU.
    boot_log_defaults = out / 'BootLogDefaults.c'
    boot_log_defaults.write_text(weak_defaults(device_source('BootLog.c')))
    # The RAM block declares kernel entry points that only the macOS profiles patch in (for example
    # ml_static_mfree_prepare from payload-addon-release.patch); it guards each with weak_import, so
    # the same generator gives a false-returning stub and the guarded path stays off. Compiled as
    # C++, because these are C++ declarations and the stub has to carry the mangled name.
    ram_block_source = ROOT / 'drivers/RamBlock/NativeRamBlock.cpp'
    ram_block_defaults = out / 'NativeRamBlockDefaults.cpp'
    # The RAM block's weak imports sit inside its extern "C" block, so the stubs must carry C
    # linkage too: without the wrapper the mangle does not match the reference and the link still
    # asks for _ml_static_mfree_prepare.
    ram_block_defaults.write_text(weak_defaults(ram_block_source, cpp=True))
    anchor = out / 'RootAnchor.c'
    anchor.write_text('#include <stdint.h>\nconst uint8_t verified_root_key[395] = {' +
                      ','.join(str(b) for b in key) + '};\n')
    base = out / 'IOBlockStorageDevice.cpp'
    original = (storage / 'IOBlockStorageDevice.cpp').read_text()
    macro = 'OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)'
    if original.count(macro) != 1:
        parser.error('Pinned IOBlockStorageDevice registration macro changed')
    base.write_text(original.replace(macro, '''
extern "C" const OSMetaClass *native_source_storage_parent(void);
OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )
IOBlockStorageDevice::MetaClass::MetaClass()
    : OSMetaClass("UniXNUBlockStorageDevice", native_source_storage_parent(), sizeof(IOBlockStorageDevice)) {}
OSDefineAbstractStructors(IOBlockStorageDevice, IOService)
OSDefineOperatorMethods(IOBlockStorageDevice)
'''))
    obj = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    cpp = json.loads((obj / 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json').read_text().strip().rstrip(','))
    c = json.loads((obj / 'osfmk/DEVELOPMENT/startup.o.json').read_text().strip().rstrip(','))
    # BSD sources (sys/proc.h, the system calls) take kern_exec's flags.
    bsd = json.loads((obj / 'bsd/DEVELOPMENT/kern_exec.o.json').read_text().strip().rstrip(','))
    bsd_sources = {'BootWatchdogPolicy.c', 'BootDiagExport.c', 'WifiFirmware.c', 'BluetoothFirmware.c'}
    # Staging the UFS transport into out/ breaks its sibling includes, so the driver's own
    # directory is on the search path. VerifiedBlockPolicy.h is vendored in this repository's
    # package/: the core keeps it inside the VirtioMmioBlock submodule as an untracked file, so a
    # clean checkout (which is what CI builds) does not have it.
    includes = ['-I', str(out / 'headers/include'), '-I', str(ROOT / 'kits/VerifiedRoot/include'),
                '-I', str(device / 'drivers/M2582Ufs'), '-I', str(device / 'package'),
                '-I', str(ROOT / 'drivers/VirtioMmioBlock'), '-I', str(tree / '.cache/xnu-work/osfmk')]
    flags = ['-DNATIVE_UFS_SOURCE_API=1', '-DNATIVE_VERIFIED_BLOCK=1',
             '-DNATIVE_VERIFIED_BLOCK_MULTI_POLICY=1', '-DNATIVE_VERIFIED_POLICY_HANDOFF=1']
    if os.environ.get('UNIXNU_XNU_TARGET') == 'macosx':
        # The kernel keeps the iOS target triple, so TargetConditionals gives TARGET_OS_OSX 0. The macOS
        # IOStorageFamily has the TARGET_OS_OSX members (doLockUnlockMedia, reportLockability,
        # reportPollRequirements and the IOStorage.h fields); without them every later IOBlockStorageDevice
        # vtable slot sits 3 slots early and the original IOBlockStorageDriver fails PAC on its calls.
        osx = out / 'macos-target.h'
        osx.write_text('/* Generated: the macOS IOStorageFamily ABI on the iOS-triple kernel. */\n'
                       '#include <TargetConditionals.h>\n#undef TARGET_OS_OSX\n#define TARGET_OS_OSX 1\n')
        flags += ['-include', str(osx)]
    # SourceStorage.cpp names the UFS translation unit's static initializer by file name, and the
    # objcopy step below globalizes it under that name, so the device's transport is staged as
    # NativeUfs.cpp rather than compiled from M2582Ufs.cpp.
    staged_ufs = out / 'NativeUfs.cpp'
    shutil.copyfile(device / 'drivers/M2582Ufs/M2582Ufs.cpp', staged_ufs)
    # The RAM disk carries the Data seed; like NativeUfs its class registers with the source storage classes.
    sources = [base, staged_ufs, ROOT / 'drivers/RamBlock/NativeRamBlock.cpp',
               device_source('SourceStorage.cpp'), device_source('KeyStoreProbe.cpp'),
               device_source('BootWatchdogPolicy.c'),
               device_source('SourceRootPolicies.cpp'),
               device_source('SourceRootBinding.cpp'), device_source('BootLog.c'), boot_log_defaults,
               ram_block_defaults, device_source('BootReset.c'),
               ROOT / 'kits/VerifiedRoot/src/verified_root.c',
               ROOT / 'kits/VerifiedRoot/adapters/xnu_crypto.c', anchor]
    latency = next((directory / 'BootLatencyTrace.c' for directory in package_dirs
                    if (directory / 'BootLatencyTrace.c').is_file()), None)
    if latency:
        sources.append(latency)
    if args.check_inputs:
        missing = [str(source) for source in sources if not source.is_file()]
        if missing:
            parser.error('source inputs missing: ' + ', '.join(missing))
        print(f'Source storage inputs - {len(manifests)} policies - {len(sources)} sources - PASS')
        return
    objects, inputs = [], {}
    objcopy = tool('llvm-objcopy')
    for source in sources:
        record = (bsd if source.name in bsd_sources else c) if source.suffix == '.c' else cpp
        output = out / (source.stem + '.o')
        command = build.compile_command(record, source, output, includes, flags)
        if sys.platform == 'linux':
            # Linux's XNU toolchain injects its own Darwin deployment target.
            # Drop the OS-profile minimum copied from the compile record.
            command = [arg for arg in command
                       if not arg.startswith(('-mios-version-min=', '-miphoneos-version-min='))]
        if source == base:
            command.append('-Wno-error')
        result = subprocess.run(command, cwd=record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (out / (source.stem + '.command.json')).write_text(json.dumps(command, indent=2) + '\n')
        (out / (source.stem + '.log')).write_text(result.stdout)
        if result.returncode:
            raise SystemExit(result.stdout[-6000:])
        target.check_object(output.read_bytes(), source.name)
        if source.name in ('IOBlockStorageDevice.cpp', 'NativeUfs.cpp', 'NativeRamBlock.cpp'):
            late = output.with_suffix('.late.o')
            subprocess.run([objcopy, '--remove-section=__DATA,__mod_init_func',
                            f'--globalize-symbol=__GLOBAL__sub_I_{source.name}', output, late], check=True)
            output = late
        objects.append(output)
        inputs[str(source)] = build.sha(source)
    if latency:
        for name in ('BootLatencyStore.h','BootLatencyUnwind.h','BootLatencyTrace.h','BootLatencyFiles.h'):
            inputs[str(latency.with_name(name))] = build.sha(latency.with_name(name))
    fairplay_diag = next((directory / 'FairPlayDiagExport.h' for directory in package_dirs
                          if (directory / 'FairPlayDiagExport.h').is_file()), None)
    if fairplay_diag:
        inputs[str(fairplay_diag)] = build.sha(fairplay_diag)
    archive = out / 'libM2582SourceStorage.a'
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'ar', 'rcs', archive, *objects], check=True)
    report = dict(archive=str(archive), archive_sha256=build.sha(archive), sources=inputs,
                  storage_revision=storage_revision,
                  headers=header_report, target=target.TRIPLE,
                  policy_bundle_sha256=build.sha(out / 'root-policies.bin'),
                  trusted_key_sha256=hashlib.sha256(key).hexdigest(), runtime_qualified=False)
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(archive)


if __name__ == '__main__':
    main()
