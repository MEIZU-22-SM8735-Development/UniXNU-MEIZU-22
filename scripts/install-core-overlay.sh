#!/usr/bin/env bash
# Install this board's additions into a UniXNU core checkout.
#
# Two things cannot live in the device repository alone, because the core only looks for them in
# its own tree:
#
#   profiles/os/<name>/     an OS profile the core does not ship upstream. This board needs one:
#                           UniXNU ships iPadOS 26/27 and macOS, and a payload's declared identity
#                           has to match the device class it is installed on.
#   scripts/*.py            a `[firmware] preflight` entry resolves against the build tree, whose
#                           scripts/ directory is populated from the core.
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
