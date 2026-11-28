#!/usr/bin/env python3
"""Check a SHNGROOT root image the way the M2582 UFS driver will read it.

Validates the manifest (magic, version, entry count, trailing SHA-256) and re-hashes every window
and data object, so a 15 GiB image can be trusted before it is flashed.

usage: tools/check-userdata-root.py out/ipsw-work/userdata-root.img
"""
import argparse
import hashlib
from pathlib import Path
import struct


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path)
    parser.add_argument('--summary', action='store_true',
                        help='read the manifest only (no content hashing)')
    args = parser.parse_args()

    with args.image.open('rb') as handle:
        header = handle.read(4096)
        if header[0:8] != b'SHNGROOT':
            raise SystemExit(f'bad magic: {header[0:8]!r}')
        version, count, total = struct.unpack_from('<IIQ', header, 8)
        trailer = header[4064:4096]
        if hashlib.sha256(header[:4064]).digest() != trailer:
            raise SystemExit('manifest trailer does not match bytes 0..4063')
        size = args.image.stat().st_size
        if total != size:
            raise SystemExit(f'manifest image_bytes {total} != file size {size}')
        print(f'SHNGROOT v{version}: {count} entries, {size} bytes')
        expected_position = 1 << 20
        rows = []
        for index in range(count):
            name, offset, length, block, flags, digest, _ = struct.unpack_from(
                '<32sQQII32s40s', header, 24 + 128 * index)
            name = name.split(b'\0')[0].decode()
            rows.append((name, offset, length, block, flags, digest))
            kind = 'window' if flags == 1 else 'object'
            print(f'  {name:<15} {kind:<6} offset {offset:#014x} size {length:>12} block {block} flags {flags}')
            if offset < expected_position:
                raise SystemExit(f'{name}: offset {offset:#x} overlaps or is misaligned')
            expected_position = offset
        if args.summary:
            print('OK: manifest reads as SHNGROOT v%d with %d entries' % (version, count))
            return
        for name, offset, length, block, flags, digest in rows:
            handle.seek(offset)
            running = hashlib.sha256()
            remaining = length
            while remaining:
                chunk = handle.read(min(8 << 20, remaining))
                if not chunk:
                    raise SystemExit(f'{name}: short read, image truncated')
                running.update(chunk)
                remaining -= len(chunk)
            if running.digest() != digest:
                raise SystemExit(f'{name}: content hash does not match the manifest')
            print(f'  {name:<15} content hash OK')
        print('OK: manifest and every window/object verified')


if __name__ == '__main__':
    main()
