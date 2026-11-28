#!/usr/bin/env bash
# Install this board's OS profiles into a UniXNU core checkout.
#
# UniXNU resolves an OS profile as <core>/profiles/os/<name>, so a profile the core does not ship
# upstream has to be placed there. This board needs one: UniXNU ships iPadOS 26/27 and macOS, and a
# payload's declared identity has to match the device class it is installed on, so iOS 27 is ours to
# describe.
#
# usage: scripts/install-os-profiles.sh <UniXNU checkout>
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
CORE=${1:?usage: install-os-profiles.sh <UniXNU checkout>}

[ -d "$CORE/profiles/os" ] || {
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
