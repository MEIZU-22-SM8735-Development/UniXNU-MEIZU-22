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

## Where the headers come from (decided)

`scripts/install-core-overlay.sh` stages the pinned IOHIDFamily source from the core's feed
(`{core}/out/feeds/IOHIDFamily-*/IOHIDFamily`) into `{tree}/scripts/m2582-hid/include`, the same
pre-build location the USB console's public header uses. Apple's source is copied, never vendored into
this repository, and never linked: the bridge links against the kernel's own IOHIDFamily.

The recipe therefore compiles with `-I{tree}/scripts/m2582-hid/include` and reports a clear error if the
feed was never fetched (the staging step warns rather than failing, because the default image does not
need it).
