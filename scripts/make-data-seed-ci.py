#!/usr/bin/env python3
"""Build this board's installation Data seed on a macOS runner.

Why this is not a local step: the seed's APFS container is created with `hdiutil`/`newfs_apfs`,
which exist only on macOS, and every invocation is a *different installation* (the volume UUID and
the transaction metadata change), so the output is committed once as `data/data-seed.dbrdisk` and
`CONFIG_XNU_OWNER_DATA_VOLUME_UUID` in `configs/m2582_defconfig` is set to the volume UUID the run
prints.

Why the seed must have content at all -- measured on the 2026-12-04 boot, not assumed: an empty
`/private/var` is not "mounted but unwritable". `mkapfs` can only create an empty container, and
the resulting volume makes every early boot task fail with ENOENT:

  * launchd cannot open /private/var/log/com.apple.xpc.launchd/launchd.log (36 times),
  * keybaginitd cannot open /private/var/keybags/systembag.kb, then reports
    `MKB_INIT: FATAL KEYBAG ERROR` and `REBOOTING INTO RECOVERY MODE`,
  * dirs_cleaner cannot reset /tmp, /var/run, /var/boot,
  * tzinit exits 2 ("Unable to locate data"), and because launchd marked it
    POSIX_SPAWN_PANIC_ON_EXIT the kernel panics on that exit.

UniXNU's own scripts/make-data-seed.py is the supported filler: it copies /private/var from the
IPSW OS volume and then creates the directories the early boot tasks expect (keybags, mobile/tmp,
tmp, run, containers/{Bundle,Data/System,Shared/SystemGroup,Temp}).

Usage, on the runner (see .github/workflows/data-seed.yml):
    python3 scripts/make-data-seed-ci.py --unixnu ../UniXNU --gib 4 --build 24A446 --skip-setup
"""
import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


def attached_mounts(plist):
    """Every mounted volume of an attached image, in the order hdiutil reports them."""
    return [e['mount-point'] for e in plist.get('system-entities', []) if e.get('mount-point')]


def seed_tool(unixnu):
    """The seed-building script to run, working around an image type hdiutil may refuse.

    scripts/make-data-seed.py creates its scratch volume with `hdiutil create -type UDTO`, which is
    the read-only optical wrapper. Some macOS/hdiutil versions accept it for APFS and some refuse
    (the files are copied into the mounted volume afterwards, so a read-only wrapper cannot work).
    Probe it here instead of losing a full runner minute to a failure forty minutes in: if UDTO is
    refused, run a patched copy of the script with the plain read-write UDIF type.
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
    print('hdiutil refused an APFS UDTO image (this is the reason for the patched copy):')
    print((result.stderr or result.stdout).strip())
    patched = probe_dir / 'make-data-seed-udif.py'
    patched.write_text(text.replace("'-type', 'UDTO'", "'-type', 'UDIF'")
                           .replace('"-type", "UDTO"', '"-type", "UDIF"'))
    print(f'running the patched copy: {patched}')
    return patched


def seed_volume_uuid(unixnu, seed):
    """The APFS volume UUID inside a packed DBRDISK1 seed.

    The volume superblock is not at a fixed address (it comes from the container's object map), so
    walk the nonzero extents for the APSB magic and read apfs_vol_uuid at offset 0xD0, the same field
    tools/check-data-seed.py validates. Parsed here rather than by calling that tool, which lives in
    the development workspace and not in this repository.
    """
    import uuid as uuidlib
    sys.path.insert(0, str(unixnu / 'drivers/DarwinBoot/Test'))
    import packed_ramdisk                 # noqa: E402
    _logical, extents = packed_ramdisk.regions(seed.read_bytes())
    for _start, data in extents:
        blob = bytes(data)
        index = blob.find(b'APSB')
        if index < 0:
            continue
        raw = blob[index + 0xD0:index + 0xD0 + 16]
        if len(raw) == 16:
            return str(uuidlib.UUID(bytes=raw)).upper()
    return None


def configured_uuid(device):
    """CONFIG_XNU_OWNER_DATA_VOLUME_UUID as the selected defconfig spells it."""
    for config in sorted((device / 'configs').glob('*.config')) + sorted((device / 'configs').glob('*defconfig')):
        for line in config.read_text().splitlines():
            line = line.strip()
            if line.startswith('CONFIG_XNU_OWNER_DATA_VOLUME_UUID='):
                return line.split('=', 1)[1].strip().strip('"')
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--unixnu', type=Path, default=Path('../UniXNU'))
    parser.add_argument('--device', type=Path, default=Path('.'))
    parser.add_argument('--os-profile', default='ios-27.0.1-24A446')
    parser.add_argument('--component', default='OS')
    parser.add_argument('--gib', type=int, default=4)
    parser.add_argument('--build', default='24A446')
    parser.add_argument('--skip-setup', action='store_true')
    parser.add_argument('--output', type=Path, default=Path('data/data-seed-run.dbrdisk'))
    args = parser.parse_args()

    if not shutil.which('hdiutil'):
        raise SystemExit('hdiutil is missing: this script only runs on macOS')

    unixnu = args.unixnu.resolve()
    device = args.device.resolve()
    sys.path.insert(0, str(unixnu / 'scripts'))
    from unixnu import cli                    # noqa: E402
    from unixnu.config import Context         # noqa: E402
    from unixnu.ipsw import Ipsw              # noqa: E402

    # Ipsw() needs the same parsed command line the build commands use, so that the OS profile and
    # the device directory resolve exactly as they do for `unixnu build`.
    context = Context(cli.parser().parse_args(
        ['build', 'userdata', '-D', str(device), '--os', args.os_profile]))
    image = Ipsw(context).disk_image(args.component)
    print(f'OS disk image: {image} ({image.stat().st_size} bytes)')

    attach = json.loads(subprocess.check_output(
        ['hdiutil', 'attach', '-plist', '-readonly', '-nobrowse', '-noverify', '-noautofsck', str(image)]))
    volumes = attached_mounts(attach)
    print(f'attached volumes: {volumes}')
    device_entries = [e['dev-entry'] for e in attach.get('system-entities', []) if e.get('dev-entry')]
    disk = next((d for d in device_entries if d.rsplit('s', 1)[0].startswith('/dev/disk')), None)
    try:
        # The root volume is the one that carries /sbin/launchd and /private/var: an IPSW container
        # also mounts the other macOS/iOS volumes, and make-data-seed.py rejects anything else.
        root = None
        for mount in volumes:
            path = Path(mount)
            if (path / 'sbin/launchd').is_file() and (path / 'private/var').is_dir():
                root = path
                break
        if root is None:
            raise SystemExit(f'no mounted volume carries sbin/launchd and private/var: {volumes}')
        print(f'IPSW OS volume: {root}')
        source = root / 'private/var'
        entries = sorted(p.name for p in source.iterdir())
        print(f'private/var holds {len(entries)} entries: {entries}')

        output = (device / args.output if not args.output.is_absolute() else args.output).resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        tool = seed_tool(unixnu)
        command = [sys.executable, str(tool), str(root), str(output),
                   '--gib', str(args.gib), '--build', args.build]
        if args.skip_setup:
            command.append('--skip-setup')
        print('running: ' + ' '.join(command))
        subprocess.run(command, check=True)
    finally:
        if disk:
            subprocess.run(['hdiutil', 'detach', disk], check=False)

    print(f'seed written: {output} ({output.stat().st_size} bytes)')
    volume_uuid = seed_volume_uuid(unixnu, output)
    configured = configured_uuid(device)
    print(f'seed volume UUID: {volume_uuid}')
    print(f'defconfig CONFIG_XNU_OWNER_DATA_VOLUME_UUID: {configured}')
    if volume_uuid and configured and volume_uuid != configured:
        print('MISMATCH: set CONFIG_XNU_OWNER_DATA_VOLUME_UUID to the UUID above and commit the seed, '
              'or the kernel will not find this Data volume')
    print(json.dumps({'seed': str(output), 'bytes': output.stat().st_size,
                      'volume_uuid': volume_uuid, 'skip_setup': args.skip_setup}))


if __name__ == '__main__':
    main()
