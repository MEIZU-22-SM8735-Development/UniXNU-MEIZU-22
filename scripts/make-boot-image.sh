#!/bin/sh
# Turn a CI artifact tree into a boot_b image this device's ABL accepts.
#
# The order is not negotiable: ABL rejects a v4 header whose text_offset is not 0, and it
# also rejects an image without an AVB footer carrying the stock os_version (rollback
# protection). See docs/PLAN-魅族22-UniXNU移植.md §3 and AGENTS.md traps 9 and 10.
#
# Usage: tools/make-boot-image.sh <artifact-dir> <output.img>
#   <artifact-dir> is a `gh run download` directory, i.e. it contains
#   images-ios-*/UniXNU/out/m2582/*/*/boot/boot-m2582-embedded.img
set -eu

WORKSPACE=$(cd "$(dirname "$0")/.." && pwd)
# The post-processing tools live in the workspace, one level above this repository.
TOOLS=$WORKSPACE/tools
if [ ! -f "$TOOLS/fix-text-offset.py" ]; then
    TOOLS=$(cd "$WORKSPACE/.." && pwd)/tools
fi
# The stock image supplies the AVB tail and os_version. It lives in the mainline Linux workspace,
# which is a sibling of this repository's parent; keep both layouts searchable and allow an
# explicit override for the day the tree moves.
STOCK=${STOCK_BOOT:-}
if [ -z "$STOCK" ]; then
    # Walk up from this repository until the mainline Linux workspace is a sibling or a parent
    # level entry; the two checkouts are siblings of this repository, not of its parent only.
    search=$WORKSPACE
    while [ -n "$search" ] && [ "$search" != "/" ]; do
        for candidate in "$search/Meizu_22_Linux" "$search/../Meizu_22_Linux"; do
            if [ -f "$candidate/extracted_20261120_183757/boot.img" ]; then
                STOCK="$candidate/extracted_20261120_183757/boot.img"
                break
            fi
        done
        [ -n "$STOCK" ] && break
        search=$(dirname "$search")
    done
fi

if [ $# -ne 2 ]; then
    printf 'usage: %s <artifact-dir> <output.img>\n' "$0" >&2
    exit 2
fi

artifact=$1
output=$2

embedded=$(find "$artifact" -name boot-m2582-embedded.img | head -n 1)
if [ -z "$embedded" ]; then
    printf 'no boot-m2582-embedded.img under %s\n' "$artifact" >&2
    exit 1
fi
if [ ! -f "$STOCK" ]; then
    printf 'stock image for the AVB tail is missing: %s\n' "$STOCK" >&2
    exit 1
fi

tmp=$(dirname "$output")/$(basename "$output" .img).to0.img
mkdir -p "$(dirname "$output")"
cp "$embedded" "$tmp"
python3 "$TOOLS/fix-text-offset.py" --image "$tmp"
python3 "$TOOLS/graft-avb.py" --stock "$STOCK" --image "$tmp" --output "$output"

printf '\n%s\n' "ready to flash (boot_b only; boot_a keeps mainline Linux):"
ls -l "$output"
printf 'sha256 %s\n' "$(sha256sum "$output" | cut -d' ' -f1)"
