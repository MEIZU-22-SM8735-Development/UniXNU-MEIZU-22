# SM8735 / M2582 port of QcomXnuUsbDebug

Status: **bounded port as source; the equivalent controller path is proven on hardware
from the firmware side only.** The SM8735 profile, the DWC3 reset/failure fixes and the
usage of the inherited SMMU route exist here. Nothing in this module has run on the
device under XNU yet.

Evidence levels kept separate:

| level | state |
| --- | --- |
| host model checks (`tests/check.py`, clang 23.1.5 on Linux) | pass, 38/38, 2026-11-29 |
| freestanding cross-compile (`aarch64-none-elf`, `aarch64-unknown-windows-msvc`) | pass, no runtime imports |
| patch applies to the pinned iOS 27 tree | **not run** (needs the CI tree) |
| full kernel link with `libQcomXnuUsbDebug.a` | **not done** |
| CDC-ACM enumeration driven by *this module* on M2582 | **not done** |
| the same DWC3 + CDC-ACM path driven by the UEFI overlay on M2582 | **pass** (see §5) |

## 1. Ownership split on this board

M2582 has no bootloader or kernel-side USB owner that survives the handoff, so cold start
is **not** owned by this module. The UEFI overlay
`UniXNU-UEFI-MEIZU-22/Platforms/Meizu/m2582Pkg/Drivers/M2582UsbSerialDxe` performs the
whole cold start and then leaves the link live:

| stage | owner | state left behind |
| --- | --- | --- |
| RPMh rails, PMIH010X repeater, eUSB2, QMP PCS/serdes, GCC USB clocks, TCSR | firmware | running, not gated |
| `GCC_USB30_PRIM_BCR` pulse, `GCTL.CORESOFTRESET` (100 ms) | firmware | core out of reset, `DCTL` back to `0x00f00000` |
| QSCRATCH pipe mux, `HS_PHY_CTRL` VBUS/SESSVLD | firmware | PIPE powered, VBUS voting asserted |
| DWC3 device init, EP0, descriptors, CDC-ACM | XNU (this module) | — |

Consequences encoded in `soc/Sm8735.h`:

- `QUD_INHERITED_ROUTE 1` — the apps SMMU stream 0x40 → slot 3 → context bank 3 route is
  taken over as-is; no stream table, SMR or S2CR write is attempted.
- `QUD_PSCI_SMC_RESET 0` — the board's PE reset is owned by the existing UniXNU path; the
  SMC `SYSTEM_RESET` conduit is unqualified here.
- No clock, regulator or PHY writes from the kernel. If the firmware handoff regresses,
  the driver must fail qualification rather than retry cold start.

## 2. Register profile and where each value comes from

All values in `soc/Sm8735.h` carry their source in a comment; repeated here for review:

| item | value | source |
| --- | --- | --- |
| DWC3 core | `0x0a600000`, 1 MiB window | mainline `tuna-usb.dtsi` |
| GCC | `0x00100000`, only the `0x3a000` pages the qualifier reads | `tuna.dtsi` clock-controller node |
| apps SMMU | `0x15000000` | `tuna.dtsi` iommu node |
| USB SID | `0x40` | `tuna-usb.dtsi` `iommus` |
| inherited slot / bank | slot 3, context bank 3 | firmware snapshot readback (`M2582UfsSnapshotDxe`) |
| advertised stream groups | 138 (10 beyond the architected 128 are invisible) | same readback |
| CBCR set | `{0x39018, 0x39090, 0x39094, 0x3902c, 0x39028}` | `gcc-tuna.c` (core, cfg_noc, aggre_axi, mock_utmi, sleep) |
| BCR / GDSCR / CFG_GDSCR | `0x39000` / `0x39004` / `0x39008` | `gdsc.c`, `CFG_GDSCR` is four bytes after `GDSCR` |
| QSCRATCH `HS_PHY_CTRL` | core + `0xf8810` | `dwc3-qcom.c` (`+0xf8800` plus `+0x10`) |
| VBUS mask | bit 20 and bit 28 | same |
| private DMA arena | IOVA `0x90000000`, 32 KiB | firmware `dwc3_mem_region` lower/upper ranges |
| USB identity | `1209:316d`, `M2582XnuDebug`, `Meizu 22 XNU Debug` | bench identity shared with the firmware overlay |

## 3. Deviations from the reference implementation

Three changes to `usb/Dwc3.c` are not upstream behaviour. Each is measured, and each is
covered by a model test.

1. **`DWC3_SKIP_CSFTRST` build define.** `DCTL.CSFTRST` on M2582 reads back as 1 forever
   once asserted and a plain write of 0 is ignored, because the bit follows the core's
   internal reset state machine; `DSTS.DEVCTRLHLT` is never asserted either. The firmware
   already took the core through `GCC_USB30_PRIM_BCR` and `GCTL.CORESOFTRESET`, which
   leaves `DCTL` at its reset value, so `dwc3_init` waits 1 ms and does not touch the bit.
   The define is set in the consumer's build flags, never in this repository's defaults.
2. **EP0/EP1 force-end sweep on bus reset.** Clearing `active[]` alone leaves the hardware
   thinking the endpoint is busy; the `STARTTRANSFER` issued from the next `CONNECTDONE`
   was then refused with command status 1 (`trace 3 a=00000006 b=00001006`) right after the
   second bus reset of an enumeration attempt. The reset handler now issues
   `ENDTRANSFER | HIPRI_FORCERM` to EP0 and EP1 exactly like Linux'
   `dwc3_stop_active_transfers()`, ignoring the status of an endpoint that had nothing
   armed. This is what turned a stalled enumeration into a full one.
3. **Staged init failure codes.** `dwc3_init` returns `-41` when `DEPSTARTCFG` fails and
   `-42 - n` when endpoint *n* cannot be configured, instead of a bare `-4`. The console
   has no other way to say *where* init stopped.

`tests/test_dwc3.c` pins all three: the reset path now has to account for four
`ENDTRANSFER` commands (2 × 1 ms settle each), and the stuck-command case expects `-41`.

The patch set has the same property: `darwin25` *applies* to xnu-12377.121.6 with offsets and
still does not compile there, so the consumer uses `patches/darwin26/` (see §7) — the two
adaptations were found by compiling all six patched units with their own compile records and the
board's flags, which is now the check to rerun whenever the patch set or the XNU revision moves:

```sh
# per unit: the record's own arguments, plus the board's extra flags
clang @record-args -DXNU_QCOM_USB_DEBUG=1 -I<tree>/scripts/qcom-xnu-usb-debug/include -c <unit>
```

## 4. What is not covered by the host checks

- `tests/test_qualify.c` pins SM8550 SID/offset fixtures only. The SM8735 qualifier is
  covered by compilation under `soc/Sm8735.h` plus the layout-sensitive
  `tests/test_inspect.c` run, not by a hardware-derived qualification fixture.
- The SMMU domain test models the inherited route with a private eight-page CB3 mapping,
  including restoration and conflict refusal. It is a model of the register sequence, not
  a translation the hardware has performed for this driver.
- Nothing here verifies XNU mapping, cache or timing constraints; those live in
  `kernel/QcomXnuUsbDebug.c` and are only exercised by a linked kernel.

## 5. Hardware evidence that does exist (firmware side)

`M2582UsbSerialDxe` drives the **same** `usb/Dwc3.c` through `struct dwc3_platform` and the
same EP0 force-end logic, on this board, and the result was observed from a Linux host:

```
usb 3-2: new high-speed USB device number 12 using xhci_hcd
usb 3-2: New USB device found, idVendor=1209, idProduct=316d
usb 3-2: Product: Meizu 22 XNU Debug
cdc_acm 3-2:1.0: ttyACM0: USB ACM device
```

`cat /dev/ttyACM0` returns `M2582 UEFI USB CDC-ACM ready` and typed input is echoed back.
That establishes the controller, EP0 control path, descriptors, bulk endpoints and the
`DCTL.CSFTRST`/force-end fixes on this silicon. It does **not** establish the kernel-side
mapping, DMA domain or XNU integration.

Host-side note: a failed enumeration creates no sysfs node and no uevent, so
`lsusb`/`udevadm monitor` produce false negatives. Read the kernel log instead:
`journalctl -k --since "-3 min" | grep -E "usb 3-2|usb 4-2"`.

## 6. Reproduction

```sh
MODULE=UniXNU-MEIZU-22/drivers/QcomXnuUsbDebug
python3 -B "$MODULE/tests/check.py" --target-clang "$(command -v clang)" \
  --output tmp/qud-model-check
```

`--output` must name a new directory under `tmp/` or `.cache/`; the report lands in
`check-report.json`. The XNU integration check (`tests/check_xnu.py`) needs the pinned
tree and its compile records, so it runs on the CI host that owns them.

## 7. Consumer integration on this board

Everything below is in `UniXNU-MEIZU-22` (board repository), not in this module:

| piece | where |
| --- | --- |
| `darwin26` profile (`12377.121.6`, revision `ac9718fb…`) | `scripts/xnu_patches.py` |
| `--define DWC3_SKIP_CSFTRST` | `scripts/build.py` (`--define`, repeatable) |
| archive recipe | `core-overlay/scripts/build-qcom-xnu-usb-debug.py` |
| archive force-load and `-DXNU_QCOM_USB_DEBUG=1` | `configs/m2582_defconfig` |
| console tee and worker patches | `patches/xnu/series`, as `device:` references to `patches/darwin26/` |
| public header the patched units include | installed by `scripts/install-core-overlay.sh` to the tree's `scripts/qcom-xnu-usb-debug/include` |

The header cannot be staged by the archive recipe: the kernel's bootstrap pass compiles the six
patched units before any archive step runs, and the tree's `scripts/` is the only directory that
exists before the build.

`darwin26` is `darwin25` with two source adaptations, because darwin25 (iOS 26) *applies* to
12377 with offsets while not being source-compatible:

- `osfmk/kern/printf.c` gained its console byte before `disableConsoleOutput` was a declared
  symbol — in 12377 the variable is defined in `osfmk/console/serial_console.c` and declared in no
  header, so the added line now tests `!usb_via_pe_console` alone (the tee semantics the module
  documents: every console byte reaches USB exactly once).
- the worker patch's `master_cpu` global no longer exists; the boot CPU comes from
  `ml_get_boot_cpu_number()`, which the archive already imports.

Evidence for the adaptation: all six patched units compile with their own compile records, the
board's `XNU_EXTRA_CFLAGS` and `-DXNU_QCOM_USB_DEBUG=1` (see §4).

## 8. Remaining work before this is called supported

1. Run `tests/check_xnu.py` against the pinned iOS 27 tree on the CI host.
2. Boot `boot_b` and confirm the XNU console enumerates as `1209:316d` before claiming
   kernel-side enumeration.
3. Only then move to normal worker operation, bulk throughput, control commands and
   screenshots.
