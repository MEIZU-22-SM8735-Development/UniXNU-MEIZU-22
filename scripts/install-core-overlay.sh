#!/usr/bin/env bash
# Install this board's additions into a UniXNU core checkout.
#
# These files cannot live in the device repository alone, because the core only looks for them in
# its own tree:
#
#   profiles/os/<name>/     an OS profile the core does not ship upstream. This board needs one:
#                           UniXNU ships iPadOS 26/27 and macOS, and a payload's declared identity
#                           has to match the device class it is installed on.
#   scripts/*.py            a `[firmware] preflight` entry resolves against the build tree, whose
#                           scripts/ directory is populated from the core.
#
# It also installs reviewed XnuPrelink bindings, the interrupt-parent ADT fix,
# and the m2582 DarwinBoot text-console option.
#
# usage: scripts/install-core-overlay.sh <UniXNU checkout>
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
CORE=${1:?usage: install-core-overlay.sh <UniXNU checkout>}

[ -d "$CORE/profiles/os" ] && [ -d "$CORE/scripts" ] || {
  echo "$CORE is not a UniXNU checkout" >&2
  exit 1
}

for profile in "$HERE"/profiles/os/*/; do
  name=$(basename "$profile")
  if [ -d "$CORE/profiles/os/$name" ]; then
    echo "profile $name: already present in the core, leaving it alone"
    continue
  fi
  cp -a "$profile" "$CORE/profiles/os/$name"
  echo "profile $name: installed"
done

if [ -d "$HERE/core-overlay/scripts" ]; then
  for script in "$HERE"/core-overlay/scripts/*; do
    name=$(basename "$script")
    cp -a "$script" "$CORE/scripts/$name"
    echo "script $name: installed"
  done
fi

# The source-storage builder resolves --policy-dir inside the build tree, and the tree's scripts/
# comes from the core, so the signed policy headers travel the same way as the scripts.
if [ -d "$HERE/scripts/policies" ]; then
  mkdir -p "$CORE/scripts/policies"
  cp -a "$HERE"/scripts/policies/. "$CORE/scripts/policies/"
  echo "policies: installed under scripts/policies"
fi

# The USB console patches include QcomXnuUsbDebug.h, and the kernel compiles them in the bootstrap
# pass as well -- before any archive recipe has run. The tree's scripts/ directory is the only
# pre-build location a defconfig can name, so the module's public headers are installed here and
# configs/m2582_defconfig points -I at {tree}/scripts/qcom-xnu-usb-debug/include. Keeping the
# module as the single copy avoids a stale duplicate drifting from the archive it describes.
usb_module="$HERE/drivers/QcomXnuUsbDebug"
if [ -d "$usb_module/include" ]; then
  mkdir -p "$CORE/scripts/qcom-xnu-usb-debug"
  rm -rf "$CORE/scripts/qcom-xnu-usb-debug/include"
  cp -a "$usb_module/include" "$CORE/scripts/qcom-xnu-usb-debug/include"
  echo "QcomXnuUsbDebug: public headers installed under scripts/qcom-xnu-usb-debug/include"
else
  echo "QcomXnuUsbDebug: drivers/QcomXnuUsbDebug/include is missing" >&2
  exit 1
fi

# The touch HID bridge has to subclass IOHIDDevice, so it needs IOHIDFamily's headers. Those are
# Apple's and are not ours to vendor, but the core already fetches the pinned IOHIDFamily source (it is
# the same feed the target's IOHIDFamily is built from), so the headers are staged from there into the
# tree's scripts/ directory -- the only pre-build location a defconfig can name, exactly as the USB
# console's public header is handled above. This is a copy of Apple's source, so it is never written
# back into the device repository and never linked: the bridge links against the kernel's IOHIDFamily.
# `set -euo pipefail` is on, so an unmatched glob must not abort the install: collect first, then test.
# Match the exact commit pinned by this board's OS profile (IOHIDFamily-2238.120.5).
hid_pinned="e31e90a24c27ad6cbe981650d12a1a4124065b03"
hid_feed=
for candidate in "$CORE"/out/feeds/IOHIDFamily-*/IOHIDFamily; do
  [ -d "$candidate" ] || continue
  feed_root=$(dirname "$candidate")
  if [ -d "$feed_root/.git" ] && [ "$(git -C "$feed_root" rev-parse HEAD 2>/dev/null || true)" = "$hid_pinned" ]; then
    hid_feed=$candidate
    break
  fi
done
if [ -n "$hid_feed" ] && [ -f "$hid_feed/IOHIDDevice.h" ]; then
  mkdir -p "$CORE/scripts/m2582-hid"
  rm -rf "$CORE/scripts/m2582-hid/include"
  cp -a "$hid_feed" "$CORE/scripts/m2582-hid/include"
  echo "M2582HidInput: IOHIDFamily headers installed from $hid_feed under scripts/m2582-hid/include"
else
  # Not fatal: nothing in the default image needs them yet, and a tree that has not fetched the feed
  # cannot produce them. The HID recipe reports the same thing when it is asked to build.
  echo "M2582HidInput: no IOHIDFamily feed under $CORE/out/feeds; headers not staged" >&2
fi

for fixture in "$HERE"/core-overlay/kits/XnuPrelink/fixtures/fileset-*-symbols.json; do
  [ -f "$fixture" ] || continue
  # A fixture entry stored under a key the matcher does not read is silently ignored: the
  # binding never happens, the address still panics at runtime, and nothing in the build says
  # so. That happened with the pmap PPL stubs, which sat under "sites" while an editor changed
  # them to "data" (reviewed_data() keys by target, rebind() looks up the site). Check the
  # shape of every entry before installing it.
  python3 - "$fixture" <<'PY' || exit 1
import json, sys
path = sys.argv[1]
record = json.load(open(path))
allowed = {'inputs', 'functions', 'sites', 'data'}
unknown = set(record) - allowed
if unknown:
    sys.exit(f'{path}: unsupported fixture keys {sorted(unknown)}; the matcher only reads {sorted(allowed)}')
inputs = record.get('inputs') or {}
for field in ('kernelcache_sha256', 'entry'):
    if not inputs.get(field):
        sys.exit(f'{path}: inputs.{field} is missing')
for section, fields in (('functions', ('original', 'original_size', 'original_sha256', 'native_symbol', 'evidence')),
                        ('sites', ('site', 'native_symbol', 'evidence')),
                        ('data', ('original', 'native_symbol', 'evidence'))):
    for index, entry in enumerate(record.get(section, [])):
        for field in fields:
            if not entry.get(field):
                sys.exit(f'{path}: {section}[{index}] has no {field} (it would be skipped silently)')
print(f'{path}: {len(record.get("functions", []))} functions, '
      f'{len(record.get("sites", []))} sites, {len(record.get("data", []))} data')
PY
  cp -a "$fixture" "$CORE/kits/XnuPrelink/fixtures/"
  echo "fixture $(basename "$fixture"): installed"
done

patch="$HERE/core-overlay/patches/devicetree-aapl-phandle.patch"
if git -C "$CORE" apply --check "$patch" 2>/dev/null; then
  git -C "$CORE" apply "$patch"
else
  git -C "$CORE" apply --reverse --check "$patch"
fi

patch="$HERE/core-overlay/patches/owner-cache-carrier-volume-header.patch"
if git -C "$CORE" apply --check "$patch" 2>/dev/null; then
  git -C "$CORE" apply "$patch"
else
  git -C "$CORE" apply --reverse --check "$patch"
fi

# The ADT describes the hardware's DRAM bank while this loader hands XNU a window in another
# one, so /chosen/dram-base and dram-size are rewritten to the window at handoff. Done as a
# patch so the core checkout stays at its pinned revision.
patch="$HERE/core-overlay/patches/darwinboot-chosen-dram.patch"
loader="$CORE/drivers/DarwinBoot"
if git -C "$loader" apply --check "$patch" 2>/dev/null; then
  git -C "$loader" apply "$patch"
  echo "darwinboot: /chosen DRAM range is rewritten to the window"
else
  git -C "$loader" apply --reverse --check "$patch"
fi

# A release kernel panics unless the trust cache sits below its lowest segment
# ("TrustCache region is in an unexpected place", arm_vm_init.c), so the image places the cache
# first in the window and starts the kernel after it. Done as a patch so the core checkout stays
# at its pinned revision.
patch="$HERE/core-overlay/patches/darwinboot-trustcache-below-kernel.patch"
loader="$CORE/drivers/DarwinBoot"
if git -C "$loader" apply --check "$patch" 2>/dev/null; then
  git -C "$loader" apply "$patch"
  echo "darwinboot: trust cache is placed below the kernel for a release image"
else
  git -C "$loader" apply --reverse --check "$patch"
fi
