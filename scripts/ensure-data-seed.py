#!/usr/bin/env python3
"""Make sure this board has a usable installation Data seed, rebuilding it when it does not.

What "usable" means, both measured rather than assumed:

  * its APFS volume UUID equals CONFIG_XNU_OWNER_DATA_VOLUME_UUID in configs/m2582_defconfig,
    because the kernel looks the Data volume up by that UUID and nothing else;
  * it carries a /private/var skeleton. The 2026-12-04 boot showed what the empty `mkapfs`
    container costs: launchd, keybaginitd, dirs_cleaner and tzinit all fail with ENOENT (not
    EROFS), MKB_INIT reports `FATAL KEYBAG ERROR` and `REBOOTING INTO RECOVERY MODE`, and tzinit
    then exits, which panics because launchd marked it POSIX_SPAWN_PANIC_ON_EXIT. Names of the
    directories the early boot tasks expect survive inside the packed seed's nonzero extents, so
    looking for `keybags` there is a direct test of "was this seed built with content".

When the seed must be built: the APFS container is made with hdiutil/newfs_apfs, which exist only
on macOS, and every creation is a *different installation* (volume UUID and transaction metadata
change). So this script rebuilds with UniXNU's own scripts/make-data-seed.py -- which copies
/private/var from the IPSW OS volume and creates keybags, mobile/tmp, tmp, run and containers/* --
then rewrites the defconfig UUID to the UUID the new seed actually has. The committed seed stays
the stable installation once it passes; later runs take the first branch and do nothing.

Usage (from the device repository root, on a macOS runner):
    python3 scripts/ensure-data-seed.py --unixnu ../UniXNU --gib 4 --build 24A446 --skip-setup
"""
import argparse
import json
import plistlib
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import uuid as uuidlib
from pathlib import Path


def seed_extents(unixnu, seed):
    """(logical size, [(image offset, bytes)]) of a packed DBRDISK1 seed."""
    sys.path.insert(0, str(unixnu / 'drivers/DarwinBoot/Test'))
    import packed_ramdisk                 # noqa: E402
    return packed_ramdisk.regions(seed.read_bytes())


def fletcher64(data):
    lo = hi = 0
    for (word,) in struct.iter_unpack('<I', data):
        lo = (lo + word) % 0xFFFFFFFF
        hi = (hi + lo) % 0xFFFFFFFF
    c0 = 0xFFFFFFFF - ((lo + hi) % 0xFFFFFFFF)
    c1 = 0xFFFFFFFF - ((lo + c0) % 0xFFFFFFFF)
    return struct.pack('<II', c0, c1)


def seed_volume_uuid(unixnu, seed):
    """The APFS volume UUID: apfs_vol_uuid at offset 0xF0 of a checksummed 4 KiB APSB superblock."""
    _logical, extents = seed_extents(unixnu, seed)
    for start, data in extents:
        blob = bytes(data)
        base = (-start) % 4096
        for off in range(base, len(blob) - 4096 + 1, 4096):
            page = blob[off:off + 4096]
            if page[0x20:0x24] == b'APSB' and fletcher64(page[8:4096]) == page[0:8]:
                return str(uuidlib.UUID(bytes=page[0xF0:0x100])).upper()
    return None


def seed_has_skeleton(unixnu, seed):
    """Whether the seed's nonzero bytes name the directories the early boot tasks expect."""
    _logical, extents = seed_extents(unixnu, seed)
    nonzero = b''.join(bytes(data) for _start, data in extents)
    return b'keybags' in nonzero and b'mobile' in nonzero


def configured_uuid(device):
    """CONFIG_XNU_OWNER_DATA_VOLUME_UUID as the board's defconfigs spell it."""
    for config in sorted((device / 'configs').glob('*defconfig')):
        for line in config.read_text().splitlines():
            line = line.strip()
            if line.startswith('CONFIG_XNU_OWNER_DATA_VOLUME_UUID='):
                return line.split('=', 1)[1].strip().strip('"')
    return None


def write_configured_uuid(device, value):
    """Point every defconfig that names the Data volume UUID at `value`, and report what changed."""
    changed = []
    for config in sorted((device / 'configs').glob('*defconfig')):
        text = config.read_text()
        new, count = re.subn(r'(?m)^CONFIG_XNU_OWNER_DATA_VOLUME_UUID=.*$',
                             f'CONFIG_XNU_OWNER_DATA_VOLUME_UUID="{value}"', text)
        if count:
            config.write_text(new)
            changed.append(f'{config.name}:{count}')
    return changed


def seed_tool(unixnu):
    """The seed builder to run, working around an image type hdiutil may refuse.

    scripts/make-data-seed.py creates its scratch volume with `hdiutil create -type UDTO`, the
    read-only optical wrapper. Some hdiutil versions accept it for APFS and some refuse it -- and the
    files are copied into the mounted volume afterwards, so a read-only wrapper cannot work. Probe
    it here instead of discovering it minutes later: if UDTO is refused, run a patched copy of the
    script that asks for the plain read-write UDIF type.
    """
    original = unixnu / 'scripts/make-data-seed.py'
    text = original.read_text()
    if "'-type', 'UDTO'" not in text:
        print('make-data-seed.py no longer names UDTO: running it unchanged')
        return original
    probe_dir = Path(tempfile.mkdtemp(prefix='seed-probe-'))
    probe = probe_dir / 'probe.cdr'
    result = subprocess.run(['hdiutil', 'create', '-size', '8m', '-layout', 'NONE', '-fs', 'APFS',
                             '-volname', 'Probe', '-type', 'UDTO', str(probe)],
                            capture_output=True, text=True)
    if result.returncode == 0:
        print('hdiutil accepts an APFS UDTO image: running make-data-seed.py unchanged')
        return original
    print('hdiutil refused an APFS UDTO image; this is why a patched copy runs:')
    print((result.stderr or result.stdout).strip())
    patched = probe_dir / 'make-data-seed-udif.py'
    patched.write_text(text.replace("'-type', 'UDTO'", "'-type', 'UDIF'")
                           .replace('"-type", "UDTO"', '"-type", "UDIF"')
                           .replace("'seed.cdr'", "'seed.dmg'")
                           .replace('"seed.cdr"', '"seed.dmg"'))
    print(f'running the patched copy: {patched}')
    return patched


def build_seed(unixnu, device, output, gib, build, skip_setup, os_profile):
    """Copy /private/var out of the IPSW OS volume into a fresh packed APFS Data seed."""
    if not shutil.which('hdiutil'):
        raise SystemExit('this seed needs rebuilding and hdiutil is missing: the seed builder only '
                         'runs on macOS')
    sys.path.insert(0, str(unixnu / 'scripts'))
    from unixnu import cli                # noqa: E402
    from unixnu.config import Context     # noqa: E402
    from unixnu.ipsw import Ipsw          # noqa: E402

    context = Context(cli.parser().parse_args(
        ['build', 'userdata', '-D', str(device), '--os', os_profile]))
    image = Ipsw(context).disk_image('OS')
    print(f'IPSW OS disk image: {image} ({image.stat().st_size} bytes)')
    attach = plistlib.loads(subprocess.check_output(
        ['hdiutil', 'attach', '-plist', '-readonly', '-nobrowse', '-noverify', '-noautofsck', str(image)]))
    entries = attach.get('system-entities', [])
    volumes = [e['mount-point'] for e in entries if e.get('mount-point')]
    devices = [e['dev-entry'] for e in entries if e.get('dev-entry')]
    disk = next((d for d in devices if not re.search(r's\d+$', d)), devices[0] if devices else None)
    print(f'attached volumes: {volumes}')
    # make-data-seed.py refuses to overwrite an existing file, so write to a staging path first.
    candidate = output.with_name(output.name + '.new')
    candidate.unlink(missing_ok=True)
    try:
        # The root volume is the one carrying /sbin/launchd and /private/var; an IPSW container also
        # mounts the other volumes, and make-data-seed.py rejects anything else.
        root = next((Path(m) for m in volumes
                     if (Path(m) / 'sbin/launchd').is_file() and (Path(m) / 'private/var').is_dir()), None)
        if root is None:
            raise SystemExit(f'no mounted volume carries sbin/launchd and private/var: {volumes}')
        print(f'IPSW OS volume: {root}')
        held = sorted(p.name for p in (root / 'private/var').iterdir())
        print(f'private/var holds {len(held)} entries: {held}')

        tool = seed_tool(unixnu)
        command = [sys.executable, str(tool), str(root), str(candidate),
                   '--gib', str(gib), '--build', build]
        if skip_setup:
            command.append('--skip-setup')
        print('running: ' + ' '.join(command))
        subprocess.run(command, check=True)
        candidate.replace(output)
    finally:
        candidate.unlink(missing_ok=True)
        if disk:
            subprocess.run(['hdiutil', 'detach', disk], check=False)
    print(f'seed written: {output} ({output.stat().st_size} bytes)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--unixnu', type=Path, default=Path('../UniXNU'))
    parser.add_argument('--device', type=Path, default=Path('.'))
    parser.add_argument('--os-profile', default='ios-27.0.1-24A446')
    parser.add_argument('--gib', type=int, default=4)
    parser.add_argument('--build', default='24A446')
    parser.add_argument('--skip-setup', action='store_true')
    parser.add_argument('--output', type=Path, default=Path('data/data-seed.dbrdisk'))
    args = parser.parse_args()

    unixnu = args.unixnu.resolve()
    device = args.device.resolve()
    output = args.output if args.output.is_absolute() else (device / args.output).resolve()
    wanted = configured_uuid(device)

    if output.is_file():
        have = seed_volume_uuid(unixnu, output)
        skeleton = seed_has_skeleton(unixnu, output)
        print(f'committed seed {output}: volume UUID {have}, /private/var skeleton {skeleton}, '
              f'defconfig {wanted}')
        if skeleton and have and wanted and have == wanted:
            print('the committed seed is usable: no rebuild, the kernel UUID already matches')
            print(json.dumps({'seed': str(output), 'rebuilt': False, 'volume_uuid': have}))
            return
        if not skeleton:
            print('the committed seed has no /private/var content: rebuilding it')
        elif have != wanted:
            # The seed is a complete installation; only the UUID the kernel compiles in is stale.
            # Realigning the defconfig is enough, and it is the only thing a Linux host can do.
            changed = write_configured_uuid(device, have)
            if not changed:
                raise SystemExit('no defconfig names CONFIG_XNU_OWNER_DATA_VOLUME_UUID')
            print(f'the committed seed is usable: defconfig UUID realigned to {have} '
                  f'({", ".join(changed)}), no rebuild')
            print(json.dumps({'seed': str(output), 'rebuilt': False, 'volume_uuid': have}))
            return
    else:
        print(f'no committed seed at {output}: building one')

    output.parent.mkdir(parents=True, exist_ok=True)
    build_seed(unixnu, device, output, args.gib, args.build, args.skip_setup, args.os_profile)

    have = seed_volume_uuid(unixnu, output)
    skeleton = seed_has_skeleton(unixnu, output)
    print(f'new seed: volume UUID {have}, /private/var skeleton {skeleton}')
    if not skeleton:
        raise SystemExit('the new seed still carries no /private/var content: the early boot tasks '
                         'would keep failing with ENOENT')
    if not have:
        raise SystemExit('the new seed has no APSB volume superblock: not an APFS container')
    changed = write_configured_uuid(device, have)
    if not changed:
        raise SystemExit('no defconfig names CONFIG_XNU_OWNER_DATA_VOLUME_UUID, so the kernel would '
                         'look for a volume this seed does not carry')
    print(f'defconfig UUID now {have} ({", ".join(changed)})')
    print(json.dumps({'seed': str(output), 'rebuilt': True, 'volume_uuid': have}))


if __name__ == '__main__':
    main()
