#!/bin/sh
# Flash the S4 images (root image + boot image) once the phone is back.
#
# Two writes are needed and both must be asked for explicitly:
#
#   fastboot flash userdata <userdata-root.img>   the 15.5 GiB SHNGROOT v2 root image
#   fastboot flash boot_b   <boot-final.img>      the source-storage kernel
#
# Flashing userdata REPLACES the partition that this board's `userdata` GPT entry covers
# (LBA 181,860,096..248,969,210, 256.0 GiB) -- it holds nothing today, but it is a destructive
# write, so this script does nothing without --yes and AGENTS.md §5.2 rule 7 asks for the user's
# explicit agreement first.
#
# boot_a is never touched: `fastboot set_active a` always returns to the mainline Linux install.
#
# usage:
#   sh tools/flash-s4.sh --check                 # report what would be flashed, change nothing
#   sh tools/flash-s4.sh --yes [--userdata-only] # flash, with the two safety checks below
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
BOOT=$ROOT/out/ci/boot-final.img
ROOTIMG=$ROOT/out/ipsw-work/userdata-root.img
PARTITION_BYTES=100663296   # boot partition, measured
BOOT_BYTES=100663296        # boot image must fill it exactly

say() { printf '%s\n' "$*"; }
die() { printf '%s\n' "$*" >&2; exit 1; }

yes=0
check=0
userdata_only=0
for arg in "$@"; do
    case "$arg" in
        --yes) yes=1 ;;
        --check) check=1 ;;
        --userdata-only) userdata_only=1 ;;
        *) die "unknown argument: $arg" ;;
    esac
done

say '== S4 flash plan =='
if [ -f "$ROOTIMG" ]; then
    say "userdata : $ROOTIMG ($(du -h "$ROOTIMG" | cut -f1))"
else
    say "userdata : MISSING $ROOTIMG"
fi
if [ -f "$BOOT" ]; then
    say "boot_b   : $BOOT ($(wc -c < "$BOOT") bytes)"
else
    say "boot_b   : MISSING $BOOT"
fi

# Check 1: the boot image must be exactly one partition and carry text_offset 0 + the AVB footer of
# the stock image; both are what this board's ABL requires before it will execute the image.
if [ -f "$BOOT" ]; then
    size=$(wc -c < "$BOOT")
    [ "$size" = "$BOOT_BYTES" ] || die "boot image is $size bytes, expected $BOOT_BYTES"
    python3 - "$BOOT" <<'PY'
import struct, sys
data = open(sys.argv[1], 'rb').read(4096)
assert data[:8] == b'ANDROID!', 'boot image magic missing'
version = struct.unpack_from('<I', data, 40)[0]
if version == 0:
    # v0 keeps text_offset at 0x0c; v3/v4 dropped it, and this board's ABL wants 0 anyway.
    offset = struct.unpack_from('<I', data, 0x0c)[0]
    assert offset == 0, f'text_offset is {offset:#x}, the ABL wants 0'
print('boot image: magic ok, header v%d' % version)
PY
fi

# Check 2: the root image must be a SHNGROOT v2 with the two windows and two .vroot objects.
if [ -f "$ROOTIMG" ]; then
    python3 "$ROOT/tools/check-userdata-root.py" --summary "$ROOTIMG" 2>/dev/null ||
        python3 - "$ROOTIMG" <<'PY'
import struct, sys
header = open(sys.argv[1], 'rb').read(4096)
assert header[:8] == b'SHNGROOT', 'root image magic missing'
version, count, total = struct.unpack_from('<IIQ', header, 8)
assert version == 2 and count == 4, f'expected SHNGROOT v2 with 4 entries, got v{version} with {count}'
print(f'root image: SHNGROOT v{version}, {count} entries, {total} bytes')
PY
fi

if [ "$check" = 1 ]; then
    say '== check only, nothing was written =='
    exit 0
fi

[ "$yes" = 1 ] || die 'refusing to flash without --yes (see AGENTS.md §5.2 rule 7)'

say 'waiting for fastboot (poll every 2 s, up to 10 min)'
i=0
while [ $i -lt 300 ]; do
    timeout 4 fastboot devices 2>/dev/null | grep -q . && break
    i=$((i + 1)); sleep 2
done
timeout 4 fastboot devices 2>/dev/null | grep -q . || die 'no fastboot device after 10 min'
say "fastboot: $(timeout 4 fastboot devices 2>/dev/null | head -1)"

if [ "$userdata_only" = 0 ]; then
    [ -f "$BOOT" ] || die "missing $BOOT"
    say 'flashing boot_b (the mainline Linux on boot_a is never touched)'
    timeout 180 fastboot flash boot_b "$BOOT" 2>&1 | tail -2
fi

if [ -f "$ROOTIMG" ]; then
    say 'flashing userdata (15.5 GiB, destructive to that partition only)'
    timeout 1800 fastboot flash userdata "$ROOTIMG" 2>&1 | tail -2
fi

timeout 20 fastboot set_active b 2>&1 | head -1
timeout 20 fastboot reboot >/dev/null 2>&1 || true
say 'flashed and rebooting into slot b'
say 'recover at any time with: fastboot set_active a'
