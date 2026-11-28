#!/usr/bin/env python3
"""Move an m2582 UNXNFAT1 payload into the raw ARM64 Image in boot_b."""

import argparse
import struct
import subprocess
import tempfile
from pathlib import Path


PAGE = 4096
FD_BASE = 0xA7100000
FD_SIZE = 0x300000
BOOT_BYTES = 96 * 1024 * 1024
AVB_SPACE = 2 * PAGE
DT_MAGIC = b"\xd0\x0d\xfe\xed"


def align_page(size):
    return (size + PAGE - 1) & -PAGE


def pack(source, boot_shim, fd, output):
    data = source.read_bytes()
    if len(data) < PAGE or data[:8] != b"ANDROID!" or struct.unpack_from("<I", data, 40)[0] != 4:
        raise ValueError("expected an Android v4 boot image before AVB post-processing")
    kernel_size, ramdisk_size = struct.unpack_from("<II", data, 8)
    signature_size, = struct.unpack_from("<I", data, 1580)
    ramdisk_offset = PAGE + align_page(kernel_size)
    used_size = ramdisk_offset + align_page(ramdisk_size)
    # mkbootimg can leave a zero-filled signature slot. A real signature or AVB
    # footer must be handled after relocating the payload.
    padding = data[used_size:]
    if len(data) < used_size or (padding and (len(padding) != signature_size or any(padding))):
        raise ValueError("expected an unsigned v4 image before AVB post-processing")
    kernel = data[PAGE:PAGE + kernel_size]
    packed = data[ramdisk_offset:ramdisk_offset + ramdisk_size]
    if len(packed) < 24 or len(packed) % 8 or not packed.startswith(b"UNXNFAT1"):
        raise ValueError("expected an aligned UNXNFAT1 ramdisk")
    if len(kernel) < FD_SIZE + 64 or kernel[56:60] != b"ARM\x64":
        raise ValueError("expected an uncompressed m2582 ARM64 kernel field")
    text_offset, dtb_offset = struct.unpack_from("<QQ", kernel, 8)
    if text_offset != FD_BASE or not FD_SIZE + 64 <= dtb_offset <= len(kernel) - 8:
        raise ValueError("invalid baseline ARM64 Image geometry")
    appended_dtb = kernel[dtb_offset:]
    if appended_dtb[:4] != DT_MAGIC or struct.unpack_from(">I", appended_dtb, 4)[0] != len(appended_dtb):
        raise ValueError("expected an appended DTB")

    firmware = fd.read_bytes()
    if len(firmware) != FD_SIZE or firmware[40:44] != b"_FVH":
        raise ValueError("expected the m2582 3 MiB firmware volume")

    with tempfile.TemporaryDirectory(prefix="m2582-embedded-") as directory:
        scratch = Path(directory)
        obj, binary = scratch / "shim.o", scratch / "shim.bin"
        subprocess.run(
            ["clang", "--target=aarch64-none-elf", "-c", "-DREQUIRES_KERNEL_HEADER=1",
             f"-DFD_BASE={FD_BASE}", f"-DFD_SIZE={FD_SIZE}",
             f"-DM2582_EMBEDDED_PAYLOAD_BYTES={len(packed)}", boot_shim, "-o", obj],
            check=True,
        )
        subprocess.run(["llvm-objcopy", "-O", "binary", obj, binary], check=True)
        shim = bytearray(binary.read_bytes())
        if shim[56:60] != b"ARM\x64" or struct.unpack_from("<Q", shim, 16)[0] != len(shim) + FD_SIZE:
            raise ValueError("BootShim's firmware offset disagrees with its binary size")

    image_bytes = len(shim) + len(firmware) + len(packed)
    # The original appended DTB remains available to ABL, outside ARM64 image_size.
    struct.pack_into("<QQ", shim, 8, 0, image_bytes)
    kernel = shim + firmware + packed + appended_dtb
    total = PAGE + align_page(len(kernel))
    if total > BOOT_BYTES - AVB_SPACE:
        raise ValueError(f"image exceeds boot_b after AVB metadata ({total} bytes before AVB)")
    header = bytearray(data[:PAGE])
    struct.pack_into("<II", header, 8, len(kernel), 0)
    output.write_bytes(header + kernel + bytes(total - PAGE - len(kernel)))
    print(f"{output}: kernel={len(kernel)}, embedded payload={len(packed)}, ramdisk=0")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="ungrafted v4 image with a UNXNFAT1 ramdisk")
    parser.add_argument("boot_shim", type=Path, help="BootShim.S from the m2582 UEFI overlay")
    parser.add_argument("fd", type=Path, help="m2582 FD with embedded payload support")
    parser.add_argument("output", type=Path, help="raw v4 image, before tools/graft-avb.py")
    args = parser.parse_args()
    if args.source.resolve() == args.output.resolve():
        parser.error("use different source and output paths")
    pack(args.source, args.boot_shim, args.fd, args.output)


if __name__ == "__main__":
    main()
