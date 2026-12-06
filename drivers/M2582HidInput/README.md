# M2582HidInput

The bridge that makes touch reach iOS userland on this board.

Chain (iOS 27's IOHIDFamily, source pinned in `src/UniXNU/out/feeds/IOHIDFamily-*`):

```
M2582HidDevice : IOHIDDevice  ->  IOHIDInterface  ->  IOHIDEventDriver  ->  IOHIDEventService -> backboardd
                                  (published by IOHIDDevice)   (matches digitizer page 0x0D / usage 0x04)
```

Nothing here patches IOHIDFamily's virtual tables. The sheng port does that
(`scripts/build-sheng-hid-input.py` re-points 207 slots by their iPadOS 17 offsets) and refuses any
target that is not arm64 iOS 17 -- it cannot work on this board's arm64e iOS 27. A device that publishes
a well-formed Touch Screen descriptor gets Apple's own event driver, which is the supported path and does
not depend on any offset.

## State

| part | state |
|---|---|
| `M2582HidReportDescriptor.c/.h` | **done and tested** -- `sh Test/run.sh` walks the item stream and checks the report structs |
| `M2582HidDevice` (IOHIDDevice subclass) | not written; needs the IOHIDFamily headers on the compile line |
| feeding it | `drivers/M2582Touch` publishes `native_touch_xs/ys/ids/count/seq` (seqlock) |

## Open question before the class can be written

The class must `#include <IOKit/hid/IOHIDDevice.h>` and subclass it, so the archive needs the
IOHIDFamily headers at build time. They exist in the core checkout
(`out/feeds/IOHIDFamily-*/IOHIDFamily/`), not in the assembled tree, so one of these has to happen:

1. vendor the handful of headers into this repository under `core-overlay/include/hid/` (lint-able,
   no build-time dependency on a feed path), or
2. have `install-core-overlay.sh` copy them from the feed into `{tree}/scripts/m2582-hid/include`, the
   same way the USB console's public header is staged.

(2) matches how the rest of this board handles public headers; (1) is fewer moving parts.
