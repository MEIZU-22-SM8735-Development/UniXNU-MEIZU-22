#!/usr/bin/env python3
"""Build the trust-cache bundle DarwinBoot accepts, from the staged IPSW modules.

Why this exists: DarwinBoot reads `kernel.macho.trustcache` and ValidTrustCaches() accepts only a
version-2 *bundle* -- a u32 module count, a table of u32 module offsets, then each module as a
complete version-2 trust cache (`u32 version == 2`, `u32 entries` at +20, `entries` records of
24 bytes: 20-byte hash, 1-byte hash type at +20, and three bytes that must be zero). Passing the
individual IPSW payloads does not work: they are IM4P containers, not trust caches, and the raw
`trst` IM4P was rejected as Compromised Data on another SM8550 board. The two Apple modules are
the StaticTrustCache and the Cryptex1,SystemTrustCache of the profile's IPSW; they are consumed
byte for byte, never re-signed, and are not stored in this repository.

Usage:
    make-trustcaches.py --ipsw-dir out/ipsw/<build> --output build/trustcaches.bundle
    make-trustcaches.py --static <static>.trustcache --system <cryptex>.trustcache --output FILE

Prints the bundle sha256 (the value board.toml [payload] trust_cache_sha256 pins) and validates
both the input modules and the finished bundle with the same rules as ValidTrustCaches().
"""

import argparse
import hashlib
import struct
import sys
from pathlib import Path


def der_item(data, pos):
    """One DER TLV: returns (tag, value, next position)."""
    if pos + 2 > len(data):
        raise SystemExit('truncated DER header')
    tag = data[pos]
    pos += 1
    length = data[pos]
    pos += 1
    if length & 0x80:
        count = length & 0x7f
        if count == 0 or count > 4:
            raise SystemExit(f'unsupported DER length encoding (0x{length:02x})')
        length = int.from_bytes(data[pos:pos + count], 'big')
        pos += count
    if pos + length > len(data):
        raise SystemExit('DER length runs past the end of the file')
    return tag, data[pos:pos + length], pos + length


def im4p_payload(path):
    """The OCTET STRING of an IM4P container, after checking its type string."""
    data = path.read_bytes()
    tag, body, _ = der_item(data, 0)
    if tag != 0x30:
        raise SystemExit(f'{path}: not a DER SEQUENCE')
    pos, strings, payload = 0, [], None
    while pos < len(body):
        child, value, pos = der_item(body, pos)
        if child == 0x16:
            strings.append(value)
        elif child == 0x04:
            payload = value
    if len(strings) < 2 or strings[0] != b'IM4P':
        raise SystemExit(f'{path}: not an IM4P container')
    if strings[1] not in (b'trst', b'trcs'):
        raise SystemExit(f'{path}: unexpected IM4P type {strings[1]!r}')
    if payload is None:
        raise SystemExit(f'{path}: IM4P has no payload')
    return payload


def check_module(name, module):
    """The per-module half of DarwinBoot's ValidTrustCaches()."""
    if len(module) < 24:
        raise SystemExit(f'{name}: module is {len(module)} bytes, shorter than a v2 header')
    version, entries = struct.unpack_from('<I', module, 0)[0], struct.unpack_from('<I', module, 20)[0]
    if version != 2:
        raise SystemExit(f'{name}: version {version}, DarwinBoot only accepts version 2')
    if len(module) != 24 + entries * 24:
        raise SystemExit(f'{name}: {len(module)} bytes do not match {entries} entries '
                         f'(expected {24 + entries * 24})')
    previous = None
    for entry in range(entries):
        record = module[24 + entry * 24:24 + entry * 24 + 24]
        if record[20] < 1 or record[20] > 4:
            raise SystemExit(f'{name}: entry {entry} has hash type {record[20]}, outside 1..4')
        current = record[:20]
        if previous is not None and previous >= current:
            raise SystemExit(f'{name}: entries are not in strictly ascending order at {entry}')
        previous = current
    return entries


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--static', type=Path,
                        help='IPSW StaticTrustCache member (IM4P)')
    parser.add_argument('--system', type=Path,
                        help='IPSW Cryptex1,SystemTrustCache member (IM4P)')
    parser.add_argument('--ipsw-dir', type=Path,
                        help='staged IPSW directory; locate both members by their component metadata '
                             'instead of naming the build-specific files')
    parser.add_argument('--output', required=True, type=Path,
                        help='bundle to write (kernel.macho.trustcache)')
    args = parser.parse_args()

    static, system = args.static, args.system
    if args.ipsw_dir is not None:
        import json
        found = {}
        for meta in sorted(args.ipsw_dir.glob('*.trustcache.json')):
            record = json.loads(meta.read_text())
            member = args.ipsw_dir / Path(record['member']).name
            if record.get('component') and member.is_file():
                found[record['component']] = member
        static = static or found.get('StaticTrustCache')
        system = system or found.get('Cryptex1,SystemTrustCache')
        if static is None or system is None:
            raise SystemExit(f'{args.ipsw_dir}: missing StaticTrustCache or Cryptex1,SystemTrustCache')
    if static is None or system is None:
        raise SystemExit('pass --static and --system, or --ipsw-dir')
    modules = [('StaticTrustCache', im4p_payload(static)),
               ('Cryptex1,SystemTrustCache', im4p_payload(system))]
    for name, module in modules:
        print(f'{name}: {len(module)} bytes, {check_module(name, module)} entries')

    count = len(modules)
    cursor = 4 + 4 * count
    starts = []
    for _name, module in modules:
        starts.append(cursor)
        cursor += len(module)
    if any(start & 3 for start in starts):
        raise SystemExit('a module start is not 4-byte aligned')
    bundle = struct.pack(f'<I{count}I', count, *starts) + b''.join(module for _name, module in modules)

    # The bundle half of ValidTrustCaches().
    if len(bundle) < 8:
        raise SystemExit('bundle is too small')
    got = struct.unpack_from('<I', bundle, 0)[0]
    if got != count or got == 0 or got > 128 or got > (len(bundle) - 4) // 4:
        raise SystemExit('bundle module count is invalid')
    for index in range(count):
        start = struct.unpack_from('<I', bundle, 4 + index * 4)[0]
        end = struct.unpack_from('<I', bundle, 8 + index * 4)[0] if index + 1 < count else len(bundle)
        if start < 4 + count * 4 or start & 3 or end > len(bundle) or end < start or end - start < 24:
            raise SystemExit(f'bundle module {index} has invalid bounds')
        if struct.unpack_from('<I', bundle, start)[0] != 2:
            raise SystemExit(f'bundle module {index} is not version 2')
        entries = struct.unpack_from('<I', bundle, start + 20)[0]
        if entries > (end - start - 24) // 24 or end - start != 24 + entries * 24:
            raise SystemExit(f'bundle module {index} has inconsistent entry count')

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(bundle)
    print(f'bundle: {len(bundle)} bytes, sha256 {hashlib.sha256(bundle).hexdigest()}')


if __name__ == '__main__':
    main()
