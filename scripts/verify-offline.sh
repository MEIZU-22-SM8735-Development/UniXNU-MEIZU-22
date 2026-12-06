#!/bin/sh
# Verify everything this board's port can be verified without the phone.
#
# The point of this script is that the claim "all of it was checked locally" is one command and one
# output, not a list of things I say I ran. Each section names what it proves:
#
#   1. the ADT and the firmware device tree compile, and the nodes the drivers will match on are
#      actually in the compiled blob (touch @ spi4, USB DWC3, GPU/GMU as disabled);
#   2. the touch protocol decoder passes its host test under ASan/UBSan;
#   3. the resolved configuration still parses (components, patch series, device-tree wiring);
#   4. the S4 flash kit accepts both images and reports a plan it would execute.
#
# Nothing here touches the phone, writes a partition, or needs macOS.
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEVICE=$ROOT/UniXNU-MEIZU-22
SOC=$ROOT/UniXNU-SM8735-common
CORE=$ROOT/src/UniXNU
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

pass=0
fail=0
ok() { printf '  \033[32mPASS\033[0m %s\n' "$*"; pass=$((pass + 1)); }
no() { printf '  \033[31mFAIL\033[0m %s\n' "$*"; fail=$((fail + 1)); }

echo '== 1. device trees compile, and the nodes are really inside =='
if dtc -I dts -O dtb -o "$WORK/adt.dtb" -i "$SOC/dts" "$DEVICE/dts/m2582.dts" 2>"$WORK/adt.log"; then
    ok "ADT compiles ($(wc -c < "$WORK/adt.dtb") bytes)"
    dtc -I dtb -O dts "$WORK/adt.dtb" 2>/dev/null > "$WORK/adt.dts"
    for node in 'spi@a90000' 'touchscreen@0' 'usb@a600000' 'dwc3@a600000' 'gpu@3000000' 'gmu@3d37000'; do
        if grep -q "$node" "$WORK/adt.dts"; then ok "ADT carries $node"; else no "ADT is missing $node"; fi
    done
    # The GPU nodes must stay disabled: mainline has not brought this GPU up either.
    if awk '/gpu@3000000/,/};/' "$WORK/adt.dts" | grep -q 'status = "disabled"'; then
        ok 'gpu@3000000 is disabled'
    else
        no 'gpu@3000000 is not disabled'
    fi
    # A bus node the converter must translate through needs ranges, or the payload step refuses it
    # with "spi@a90000: ranges is required for address translation".
    # The converter parses a node's own reg with that node's cells: an override here made it read
    # the reg as address 0 and refuse the tree.
    if awk '/spi@a90000/,/touchscreen@0/' "$WORK/adt.dts" | grep -q '#address-cells'; then
        no 'spi@a90000 overrides #address-cells (the converter would misread its own reg)'
    else
        ok 'spi@a90000 inherits the bus cell sizes, so its reg parses as 0xa90000'
    fi
    # The converter refuses an exported node whose register base is below 16 MiB, which is what a SPI
    # chip select would be: touch facts must live on the controller node, not on the child.
    if awk '/touchscreen@0/,/};/' "$WORK/adt.dts" | grep -q 'adt-name'; then
        no 'touchscreen@0 is exported (its reg 0 would be rejected)'
    else
        ok 'touchscreen@0 is not exported; the touch facts ride on spi@a90000'
    fi
    for want in 0x4b0 0x88e3000 0x40 0x44030000; do
        if grep -qi "$want" "$WORK/adt.dts"; then ok "ADT carries $want"; else no "ADT is missing $want"; fi
    done
else
    no 'ADT does not compile'
    sed -n '1,5p' "$WORK/adt.log"
fi

if dtc -I dts -O dtb -o "$WORK/fw.dtb" -i "$DEVICE/dts" "$DEVICE/dts/m2582-firmware.dts" 2>"$WORK/fw.log"; then
    ok "firmware device tree compiles ($(wc -c < "$WORK/fw.dtb") bytes)"
    if dtc -I dtb -O dts "$WORK/fw.dtb" 2>/dev/null | grep -q 'linux,initrd-start'; then
        ok 'firmware tree carries /chosen linux,initrd-start (the payload hand-off)'
    else
        no 'firmware tree is missing /chosen linux,initrd-start'
    fi
else
    no 'firmware device tree does not compile'
fi

echo '== 2. touch protocol decoder (host test, ASan/UBSan) =='
if cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
      -I "$DEVICE/drivers/M2582Touch" \
      "$DEVICE/drivers/M2582Touch/TcmFrame.c" \
      "$DEVICE/drivers/M2582Touch/Test/tcm_frame_test.c" \
      -o "$WORK/tcm_test" 2>"$WORK/tcm_build.log"; then
    if "$WORK/tcm_test" > "$WORK/tcm_run.log" 2>&1; then
        ok "$(tail -1 "$WORK/tcm_run.log")"
        ok "cases: $(grep -c '^[a-z]' "$WORK/tcm_run.log") sections"
    else
        no 'touch host test failed'
        tail -5 "$WORK/tcm_run.log"
    fi
else
    no 'touch host test does not compile'
    tail -5 "$WORK/tcm_build.log"
fi

echo '== 2b. touch GPI DMA transport (host test, ASan/UBSan) =='
if cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
      -I "$DEVICE/drivers/M2582Touch" -I "$CORE/drivers/QcomGeniSpi" \
      "$DEVICE/drivers/M2582Touch/GpiSpi.c" \
      "$DEVICE/drivers/M2582Touch/Test/gpi_spi_test.c" \
      -o "$WORK/gpi_test" 2>"$WORK/gpi_build.log"; then
    if "$WORK/gpi_test" > "$WORK/gpi_run.log" 2>&1; then
        ok "$(tail -1 "$WORK/gpi_run.log")"
        ok "gpi cases: $(grep -c '^[a-z]' "$WORK/gpi_run.log") sections"
    else
        no 'touch GPI DMA host test failed'
        tail -5 "$WORK/gpi_run.log"
    fi
else
    no 'touch GPI DMA host test does not compile'
    tail -5 "$WORK/gpi_build.log"
fi

echo '== 2c. gpu phase 4 tables & pm4 encoding (host test, ASan/UBSan) =='
if cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
      -I "$DEVICE/drivers/M2582Gpu" \
      "$DEVICE/drivers/M2582Gpu/Test/gpu_phase4_test.c" \
      -o "$WORK/gpu4_test" 2>"$WORK/gpu4_build.log"; then
    if "$WORK/gpu4_test" > "$WORK/gpu4_run.log" 2>&1; then
        ok "$(tail -1 "$WORK/gpu4_run.log")"
        ok "gpu4 cases: $(grep -c '^[a-z]' "$WORK/gpu4_run.log") sections"
    else
        no 'gpu phase4 host test failed'
        tail -5 "$WORK/gpu4_run.log"
    fi
else
    no 'gpu phase4 host test does not compile'
    tail -5 "$WORK/gpu4_build.log"
fi

echo '== 3. resolved configuration =='
if [ -f "$CORE/unixnu" ]; then
    ( cd "$CORE" && ./unixnu defconfig m2582_defconfig -D ../../UniXNU-MEIZU-22 >/dev/null 2>&1 ) || true
    if ( cd "$CORE" && ./unixnu status --json 2>/dev/null > "$WORK/status.json" ); then
        python3 - "$WORK/status.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
components = len(d['components'])
patches = len(d['patch_order'])
profile = d['profiles']['os'].split('/')[-1]
device = d.get('device', '').split('/')[-1]
print(f'components={components} patches={patches} profile={profile} device={device}')
assert components == 7, f'expected 7 components, got {components}'
assert patches >= 80, f'expected at least 80 patches, got {patches}'
assert profile == 'ios-27.0.1-24A446', profile
PY
        ok "configuration resolves ($(python3 -c "import json,sys;d=json.load(open('$WORK/status.json'));print(len(d['components']),'components,',len(d['patch_order']),'patches')"))"
    else
        no 'unixnu status failed'
    fi
else
    no "no UniXNU checkout at $CORE"
fi

if grep -q 'source = "device:dts/m2582.dts"' "$DEVICE/board.toml"; then
    ok 'board.toml feeds the ADT from device:dts/m2582.dts (the nodes above reach the payload)'
else
    no 'board.toml does not point [device_tree] at the board DTS'
fi

echo '== 3b. the ADT converter itself accepts the tree =='
if python3 "$ROOT/tools/check-adt.py" --core "$CORE/scripts" "$DEVICE/dts/m2582.dts" "$SOC/dts" > "$WORK/conv.log" 2>&1; then
    ok "$(sed -n 's/^arm-io //p' "$WORK/conv.log")"
    ok "exported: $(sed -n 's/^exported: //p' "$WORK/conv.log")"
else
    no 'the ADT converter rejects the tree'
    tail -3 "$WORK/conv.log"
fi

echo '== 4. S4 flash kit =='
if sh "$ROOT/tools/flash-s4.sh" --check > "$WORK/flash.log" 2>&1; then
    ok "$(grep -c . "$WORK/flash.log") plan lines, both images accepted"
    grep -q 'check only, nothing was written' "$WORK/flash.log" && ok 'the kit wrote nothing'
else
    no 'flash kit check failed'
    tail -5 "$WORK/flash.log"
fi

echo '== 5. firmware -> kernel handoff page (touch + battery, both disabled) =='
# The page is the only contract between the firmware that owns SPI4/PMIC GLINK and the kernel
# that consumes it, so its layout, CRC range and fail-closed rules are checked here.
if cc -std=c11 -Wall -Wextra -Werror -I "$DEVICE/drivers/M2582Handoff" \
      -fsanitize=address,undefined -fno-sanitize-recover=all \
      "$DEVICE/drivers/M2582Handoff/Test/handoff_test.c" -o "$WORK/handoff_test" 2>"$WORK/handoff.log" \
   && "$WORK/handoff_test" >> "$WORK/handoff.log" 2>&1; then
    ok "$(grep -c '^PASS' "$WORK/handoff.log") handoff checks: layout, CRC range, fail-closed"
else
    no 'handoff page test failed'
    tail -5 "$WORK/handoff.log"
fi

echo
printf '== summary: %d passed, %d failed ==\n' "$pass" "$fail"
[ "$fail" = 0 ] || exit 1
