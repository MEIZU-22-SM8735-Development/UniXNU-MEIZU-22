// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Synaptics TCM touch over the GENI SPI controller, XNU side.
//
// The stack (docs/research/04-touch-synaptics-tcm.md):
//
//   QcomGeniSpi (core component)   -> geni_spi_init / setup / set_clock / transfer
//   this file                      -> SE4 mapping, TCM2 message loop, report decode
//   HID glue (sheng's NativeInput) -> reads the seqlock below
//
// Built and linked by this board now: build-m2582-touch.py is in [kernel] archives,
// CONFIG_XNU_EXTRA_LD_ARCHIVES force-loads the result, and the KernelConfigTables entry is compiled in
// because configs/m2582_defconfig defines XNU_M2582_TOUCH=1. It still does nothing without
// m2582-touch=1 on the command line: start() returns before its first MMIO.
//
// The controller's address cannot come from the device tree: the ADT converter refuses to export
// spi@a90000 (0xa90000 sits below the 16 MiB arm-io window base, see dts/m2582.dts), so the two
// windows are boot arguments instead:
//
//   m2582-touch=1                  enable (probe-only unless m2582-touch-report=1)
//   m2582-touch-se=0xa90000        serial-engine window
//   m2582-touch-qup=0xac0000       QUP wrapper window (hardware version only)
//   m2582-touch-sclk=100000000     input clock of the SE (gcc's se-clk; not derivable offline)
//   m2582-touch-speed=1000000      SPI clock to request (the mainline node asks for 1 MHz)
//   m2582-touch-report=1           also send ENABLE_REPORT and consume touch reports
//   m2582-touch-force=1            continue even if SE4 never reports clocked (for a boot whose purpose
//                                  is to doubt that halt bit)
//
// Probe-only (the default once enabled) reads frames and logs what it sees. That is deliberate: the
// SET_REPORT_CONFIG opcode is *not* one of the verified constants in TcmFrame.h, and a controller
// answering in a layout we did not request would decode as garbage. Proving the link first
// (marker 0xa5, an IDENTIFY report) is the step that makes the next one safe.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>
#include <sys/param.h>

extern "C" {
#include "GeniSpi.h"
#include "GpiSpi.h"
#include "TcmFrame.h"

// Published for the HID glue; the same arrays and widths it reads today. The firmware-page consumer
// (drivers/M2582Handoff) defines these as weak, so exactly one transport owns them at link time:
// the SPI transport here wins, and a board with only the handoff page keeps the weak copy.
volatile uint32_t native_touch_seq;
volatile uint32_t native_touch_count;
volatile uint32_t native_touch_hid_reports;
volatile int native_touch_xs[12], native_touch_ys[12], native_touch_ids[12];
}

#include "../M2582Ufs/SmmuTakeover.h"

// SE4's clock and pins, all of it derived from this device's own Linux drivers:
//
//   gcc-tuna.c  gcc_qupv3_wrap1_s4_clk_src   cmd_rcgr 0x183dc, hid_width 5, mnd_width 16, .hw_clk_ctrl
//               gcc_qupv3_wrap1_s4_clk       enable_reg 0x52008 bit 26, halt_reg 0x183cc, HALT_VOTED
//               ftbl_gcc_qupv3_wrap1_s0_clk_src  100 MHz = GPLL0 main / 6  -> source 1, divider field 11
//   pinctrl-tuna.c  ctl_reg = 0x100000 + 0x1000 * pin (this SoC has a non-zero REG_BASE), mux_bit
//              2 (a 4-bit function field); for gpio 16..19 the
//               function qup1_se4_l0..l3 is funcs[1], i.e. mux value 1
//   meizu-m2582-touch.dtsi  SPI4 on gpio 16/17/18/19, INT gpio 176, RESET gpio 189
//
// So the SE does not have to be left running by the firmware: this side can light it, exactly the way it
// already lights GPU clocks. Reading gcc and TLMM is safe; reading the SE is not, which is why all of this
// happens before the GENI window is mapped.
static const uint32_t kGccBase = 0x100000;
static const uint32_t kGccBytes = 0x60000;                  // covers 0x183dc and 0x52008
static const uint32_t kGccSe4Rcgr = 0x183dc;                // RCG command register; config is +4
static const uint32_t kGccSe4Vote = 0x52008;
static const uint32_t kGccSe4Halt = 0x183cc;
static const uint32_t kGccSe4VoteBit = 1u << 26;
static const uint32_t kGccWrapperCoreBit = 1u << 19;   // gcc_qupv3_wrap1_core_clk
// gcc-tuna.c:2185-2212: gcc_qupv3_wrap_1_m_ahb_clk is 0x52008 BIT(20) (halt 0x23000) and
// gcc_qupv3_wrap_1_s_ahb_clk is BIT(21) (halt 0x23004). BIT(18) is core_2x and BIT(17) drives no
// clock at all, so the previous pair voted the wrong two bits: the wrapper AHB stayed off and the
// first SE read would be an unclocked AHB access.
static const uint32_t kGccWrapperAhbBits = (1u << 20) | (1u << 21);
static const uint32_t kGccWrapperHalt = 0x23008;       // gcc_qupv3_wrap1_core_clk halt
static const uint32_t kGccWrapperMAhbHalt = 0x23000;  // gcc_qupv3_wrap_1_m_ahb_clk
static const uint32_t kGccWrapperSAhbHalt = 0x23004;  // gcc_qupv3_wrap_1_s_ahb_clk
static const uint32_t kGccHaltBit = 1u << 31;
static const uint32_t kGccNocFsmMask = 0x70000000u;   // CBCR_NOC_FSM_STATUS, GENMASK(30,28)
static const uint32_t kGccNocFsmOn = 0x20000000u;     // FSM_STATUS_ON
static const uint32_t kGccHwcgBit = 1u << 1;         // hwcg_bit of gcc_qupv3_wrap_1_s_ahb_clk
static const uint32_t kGccGpll0Cbcr = 0x52020;        // gcc_gpll0's own enable (bit 0)
static const uint32_t kGccRcgUpdate = 1u << 0;
static const uint32_t kGccRcgRootEnable = 1u << 1;
static const uint32_t kGccRcgRootOff = 1u << 31;
static const uint32_t kGccRcgCfgMask = 0x371fu | (1u << 20);  // source, divider, mode, hw_clk_ctrl
static const uint32_t kGccSe4Cfg = (1u << 8) | 11u | (1u << 20);  // source 1 (GPLL0 main), /6, hw ctrl

static const uint64_t kTlmmBase = 0xf000000;
static const uint32_t kTlmmBytes = 0x1c0000;                // covers gpio 16..19 and gpio 176/189
// pinctrl-tuna.c: ctl_reg = REG_BASE + REG_SIZE * id with REG_BASE 0x100000 -- unlike sm8750/sm8650,
// which start at zero. Omitting REG_BASE writes a megabyte below every pin's control register, and the
// read-back below would happily confirm the wrong word.
static const uint32_t kTlmmRegBase = 0x100000;
static const uint32_t kTlmmCtlStride = 0x1000;
static const uint32_t kTlmmMuxShift = 2;
static const uint32_t kTlmmMuxMask = 0xfu << kTlmmMuxShift;
// pinctrl-msm: msm_gpio_direction_output() writes the level into the io register's out_bit and then sets
// the ctl register's oe_bit (pinctrl-msm.c:576-602). For this SoC those are bit 1 and bit 9.
static const uint32_t kTlmmOutBit = 1;
static const uint32_t kTlmmOeBit = 9;
static const uint32_t kTlmmEgpioPresent = 1u << 11;
static const uint32_t kTlmmEgpioEnable = 1u << 12;
static const uint32_t kTlmmSe4Mux = 1u;                     // index of qup1_se4_lX in the pin's funcs
static const uint32_t kSe4FirstPin = 16;
static const uint32_t kSe4Pins = 4;
// The four pads are not in the order their numbers suggest. meizu-m2582-touch.dtsi:40-66 names them and
// pinctrl-tuna.c:1863-1870 confirms the function each one carries:
//   gpio16 = qup1_se4_l0 = MISO, gpio17 = l1 = MOSI, gpio18 = l2 = CLK, gpio19 = l3 = CS.
// All four mux with value 1 (l0..l3 are index 1 in each of those four function lists, right after gpio),
// so the mux write does not depend on this order -- the labels in the log do.
static const char *const kSe4PinNames[kSe4Pins] = { "MISO", "MOSI", "CLK", "CS" };
// Pull and drive fields, from the PINGROUP macro this board uses (pinctrl-tuna.c:24-30):
//   .pull_bit = 0 (2 bits), .drv_bit = 6 (3 bits), .mux_bit = 2, .oe_bit = 9, .egpio_enable = 12.
// A pull of 3 is pull up and 0 is none (pinctrl-msm.c:327-331, decoded the same way at :693), and drive
// register value N means (N + 1) * 2 mA (pinctrl-msm.c:333-336), so 2 mA is 0.
static const uint32_t kTlmmPullShift = 0;
static const uint32_t kTlmmPullMask = 0x3u << kTlmmPullShift;
static const uint32_t kTlmmPullUp = 3u;
static const uint32_t kTlmmPullNone = 0u;
static const uint32_t kTlmmDrvShift = 6;
static const uint32_t kTlmmDrvMask = 0x7u << kTlmmDrvShift;
static const uint32_t kTlmmDrv2mA = 0u;
static const uint32_t kTlmmDrv6mA = 2u;
static const uint32_t kGpioTouchAttn = 176;                 // active-low ATTN (interrupts = <176 IRQ_TYPE_LEVEL_LOW>)
static const uint32_t kGpioTouchReset = 189;                // active-low RESET (reset-gpios = <&tlmm 189 GPIO_ACTIVE_LOW>)

// Board power for the panel: two RPMh LDOs that nothing in this kernel turns on.
//
// A working boot of mainline Linux on this board (2026-12-07) shows where they are and what they carry:
//   /sys/kernel/debug/regulator/regulator_summary
//     ldod1    1 1 0 unknown 1712mV     <- vdd,  PM8550VS instance d LDO1 (1.71..1.95 V)
//     ldob22   1 1 0 unknown 2704mV     <- avdd, PMXR2230 LDO22           (2.70..3.40 V)
// Both have enable count 1, and drivers/input/touchscreen/synaptics_tcm_spi.c:96-111 is that consumer:
// syna_spi_power_on() enables avdd, waits 5 ms, then vdd (power down is vdd, 10 ms, avdd). Nothing else
// guarantees them, the bootloader leaves them off, and this kernel has no PMIC driver at all -- which is
// the standing explanation for a controller that answers every read with 0x00 and never raises ATTN.
//
// The vote encoding is drivers/regulator/qcom-rpmh-regulator.c:63-65,247-248,298:
//   addr + 0x0 (VRM_VOLTAGE) <- volts in millivolts
//   addr + 0x4 (ENABLE)      <- 1 to enable
// and addr is what the AOP command DB carries for that resource name, which is "ldo" + the PMIC's letter
// + the LDO number (qcom-rpmh-regulator.c:56-60,528-543): pmic-id "b" (pmxr2230) LDO22 -> ldob22,
// pmic-id "d" (pm8550vs-d) LDO1 -> ldod1. The names in the DT are not evidence -- regulator_name is
// whatever the board author wrote -- but the fact that both regulators registered at all is: without a
// command-DB address that driver fails with -ENODEV and the rail never appears.
// Sending the vote is the same TCS write the GPU module already uses for its corner votes, and that path
// is proven on this board (phase 1 votes cx.lvl and mxc.lvl and both complete).
static const uint64_t kCmdDbBase = 0x81c60000;              // aop_cmd_db_region, no-map
static const uint32_t kCmdDbBytes = 0x20000;
static const uint32_t kCmdDbDataOffset = 4 + 4 + 8 * 16 + 4 + 4;
static const uint32_t kCmdDbMaxEntries = 512;
static const uint64_t kRscBase = 0x17a20000;                // from the GPU module's dump: id=00030800
static const uint32_t kRscBytes = 0x4000;
static const uint32_t kRscTcsOff = 0xd00;
static const uint32_t kRscTcsStride = 0x2a0;
static const uint32_t kRscId = 0x00;
static const uint32_t kRscPrtnChld = 0x0c;
// RSC_DRV_IRQ_CLEAR: one bit per TCS, in the driver's own page (rpmh-rsc.c:463 writes BIT(tcs) here).
static const uint32_t kRscIrqClear = 0x08;
static const uint32_t kRscNumTcsShift = 6;
static const uint32_t kRscV3Control = 0x24;
static const uint32_t kRscV3Status = 0x28;
static const uint32_t kRscV3CmdEnable = 0x2c;
static const uint32_t kRscV3CmdMsgId = 0x34;
static const uint32_t kRscV3CmdAddr = 0x38;
static const uint32_t kRscV3CmdData = 0x3c;
static const uint32_t kRscV3CmdStatus = 0x40;
static const uint32_t kRscV3CmdRespData = 0x44;
static const uint32_t kRscV2Control = 0x14;
static const uint32_t kRscV2Status = 0x18;
static const uint32_t kRscV2CmdEnable = 0x1c;
static const uint32_t kRscV2CmdMsgId = 0x30;
static const uint32_t kRscV2CmdAddr = 0x34;
static const uint32_t kRscV2CmdData = 0x38;
static const uint32_t kRscV2CmdStatus = 0x3c;
static const uint32_t kRscV2CmdRespData = 0x40;
static const uint32_t kRscMsgIdWriteAck = 8u | (1u << 8) | (1u << 16);
static const uint32_t kRscCmdStatusIssued = 1u << 8;
static const uint32_t kRscCmdStatusComplete = 1u << 16;
static const uint32_t kRscActiveTcs = 0;
static const uint32_t kRscDrvId = 2;
static const uint32_t kRscAmcEnable = 1u << 16;
static const uint32_t kRscAmcTrigger = 1u << 24;
static const uint32_t kRpmhRegVoltage = 0x0;                // RPMH_REGULATOR_REG_VRM_VOLTAGE
static const uint32_t kRpmhRegEnable = 0x4;                 // RPMH_REGULATOR_REG_ENABLE
// MOTOR: the third command a working reference sends. The Xiaomi 15 (SM8750, same Synaptics TCM part
// family on SPI) votes every rail as {voltage, enable, mode=LDO_HPM} in one RPMh transaction
// (hakios-arm64e-dada, bsd/dev/hakios_dada_touch.c: VRM_MODE=8, VRM_MODE_LDO_HPM=7). Without the mode
// command the LDO is left in whatever mode it was in, which for a rail that has to source the panel is
// not the high-power one. Same device-tree range as ours: PMXR2230 LDO22 and PM8550VS-d LDO1.
static const uint32_t kRpmhRegMode = 0x8;
static const uint32_t kRpmhLdoHpm = 7u;
static const uint32_t kRailDefaultVddMv = 1712u;            // ldod1 as a working boot leaves it
static const uint32_t kRailDefaultAvddMv = 2704u;           // ldob22 as a working boot leaves it
static const unsigned kRailSettleMs = 5;                    // syna_spi_power_on(): avdd, 5 ms, vdd
// The two addresses this board's command DB actually carries (vendor-ref/cmd_db_dump.txt:41,51).
static const uint32_t kExpectedAvddAddr = 0x42d00u;         // ldob22, PMXR2230
static const uint32_t kExpectedVddAddr  = 0x41e00u;         // ldod1,  PM8550VS instance d
static const unsigned kRailOffMs = 20;                      // Linux's cold start: off, 20 ms, on

static const uint64_t kAppsSmmuBase = 0x15000000ULL;
static const uint32_t kAppsSmmuBytes = 0x100000u;
static const uint16_t kStreamGpiDma1 = 0xb6u;               // iommus = <&apps_smmu 0x00b6 0x0>
static const uint16_t kStreamQupv31  = 0xa3u;               // iommus = <&apps_smmu 0x00a3 0x0>

static const unsigned kDefaultSpiSpeedHz = 1000000;     // [measured] meizu-m2582-touch.dtsi, the child node
static const unsigned kDefaultSclkHz = 100000000;       // gcc se-clk; overridable, see the header comment
static const unsigned kDefaultPollMs = 4;               // 120 Hz input, four polls per frame
static const size_t kTcmBufCapacity = TCM_MESSAGE_HEADER + TCM_MAX_REPORT + 8u;

// Gunyah's EL2 MMIO trap decodes single plain ldr/str operands cleanly; keep SMMU MMIO non-inlined.
__attribute__((noinline)) static uint32_t
smmuMmioRead32 (uintptr_t base, uint32_t offset)
{
    uint32_t val = 0;
    uintptr_t addr = base + offset;
    __asm__ volatile ("ldr %w0, [%1]\n dsb ld" : "=r"(val) : "r"(addr) : "memory");
    return val;
}

__attribute__((noinline)) static void
smmuMmioWrite32 (uintptr_t base, uint32_t offset, uint32_t val)
{
    uintptr_t addr = base + offset;
    __asm__ volatile ("dsb st\n str %w0, [%1]\n dsb sy" : : "r"(val), "r"(addr) : "memory");
}

static void
touchCacheClean (void *, void *virt, size_t len)
{
    uintptr_t start = ((uintptr_t) virt) & ~63ULL;
    uintptr_t end = (((uintptr_t) virt) + len + 63ULL) & ~63ULL;
    __asm__ volatile ("dsb ishst" : : : "memory");
    for (uintptr_t p = start; p < end; p += 64) {
        __asm__ volatile ("dc cvac, %0" : : "r"(p) : "memory");
    }
    __asm__ volatile ("dsb sy" : : : "memory");
}

static void
touchCacheCleanInval (void *, void *virt, size_t len)
{
    uintptr_t start = ((uintptr_t) virt) & ~63ULL;
    uintptr_t end = (((uintptr_t) virt) + len + 63ULL) & ~63ULL;
    __asm__ volatile ("dsb ishst" : : : "memory");
    for (uintptr_t p = start; p < end; p += 64) {
        __asm__ volatile ("dc civac, %0" : : "r"(p) : "memory");
    }
    __asm__ volatile ("dsb sy" : : : "memory");
}

static void
touchCacheBarrier (void *)
{
    __asm__ volatile ("dsb sy" : : : "memory");
}

// Publish one decoded report. The sequence bump is what the HID glue uses as a seqlock; write the
// payload first and keep the counter odd only across the update.
// One writer at a time. A seqlock's whole guarantee rests on there being a single writer, and there are now
// two threads that publish (the transport's poll loop and the synthetic-tap thread); without this the
// sequence counter can be advanced by both at once and a reader can accept a torn payload with an even
// sequence number. IOLock is the mutex wrapper this kernel already links, and publish() never sleeps.
static IOLock *gPublishLock;

static void publish(const TcmReport &report)
{
    if (gPublishLock != nullptr) {
        IOLockLock (gPublishLock);
    }
    uint32_t count = report.count < 12 ? report.count : 12;
    if (report.has_active_count && report.active_objects < count) {
        count = report.active_objects;
    }
    native_touch_seq = native_touch_seq + 1;
    __asm__ volatile ("dmb ishst" : : : "memory");
    for (uint32_t i = 0; i < count; i++) {
        native_touch_xs[i] = report.objects[i].x;
        native_touch_ys[i] = report.objects[i].y;
        native_touch_ids[i] = report.objects[i].id;
    }
    native_touch_count = count;
    native_touch_hid_reports = native_touch_hid_reports + 1;
    __asm__ volatile ("dmb ishst" : : : "memory");
    native_touch_seq = native_touch_seq + 1;
    if (gPublishLock != nullptr) {
        IOLockUnlock (gPublishLock);
    }
}

// A scripted tap published through the same seqlock M2582HidDevice reads, so the whole userspace chain --
// seqlock -> IOHIDDevice::handleReport -> IOHIDInterface -> IOHIDEventDriver -> backboardd -- can be
// exercised without a finger, a working panel, or an interrupt. m2582-touch-inject=<n> repeats it n times;
// m2582-touch-inject-step-ms sets the dwell between edges (default 150).
static void touchInject(unsigned repeats, unsigned stepMs, const volatile bool *cancel)
{
    for (unsigned n = 0; n < repeats; n++) {
        if (cancel != nullptr && *cancel) {
            IOLog ("M2582Touch: injection cancelled after %u tap(s)\n", n);
            return;
        }
        TcmReport down = {};
        down.count = 1;
        down.objects[0].x = 200;
        down.objects[0].y = 400;
        down.objects[0].id = 1;
        down.objects[0].present = true;
        publish (down);
        IOLog ("M2582Touch: inject %u/%u down at 200,400\n", n + 1, repeats);
        if (cancel != nullptr && *cancel) return;
        IOSleep (stepMs);

        TcmReport move = {};
        move.count = 1;
        move.objects[0].x = 600;
        move.objects[0].y = 900;
        move.objects[0].id = 1;
        move.objects[0].present = true;
        publish (move);
        IOLog ("M2582Touch: inject %u/%u move to 600,900\n", n + 1, repeats);
        if (cancel != nullptr && *cancel) return;
        IOSleep (stepMs);

        TcmReport up = {};
        up.count = 0;
        publish (up);
        IOLog ("M2582Touch: inject %u/%u up (count=0)\n", n + 1, repeats);
        IOSleep (stepMs);
    }
}

class M2582Touch : public IOService
{
    OSDeclareDefaultStructors (M2582Touch)

public:
    bool start (IOService *provider) override;
    void stop (IOService *provider) override;

private:
    static void pollLoop (void *argument, wait_result_t waitResult);
    static void injectThread (void *argument, wait_result_t waitResult);
    static uint32_t readSE (void *context, uint32_t reg);
    static void writeSE (void *context, uint32_t reg, uint32_t value);
    static uint32_t readQUP (void *context, uint32_t reg);
    static void writeQUP (void *context, uint32_t reg, uint32_t value);
    static void delayUS (void *context, unsigned us);
    bool mapWindow (uint64_t physical, uint64_t bytes, OSSharedPtr<IOMemoryMap> &map, uintptr_t *base);
    bool powerTouchRails (void);
    uint32_t cmdDbAddress (uintptr_t db, const char *name) const;
    bool rscWrite (uintptr_t rsc, uint32_t address, uint32_t data, const char *what);
    bool seBringUp (void);
    void probeGpi (uint64_t gpiBase, uintptr_t seBase);
    bool bypassAppsSmmuStream (uint16_t stream, uint64_t dmaPhys, uint64_t dmaBytes, const char *label);
    bool bringUpGpi (uint64_t gpiPhys, uintptr_t seBase, uintptr_t qupBase);
    int spiTransfer (const uint8_t *tx, uint8_t *rx, size_t len, int keepCs);
    int tcmV1ReadFrame (uint8_t *msgBuf, size_t capacity, uint8_t *codeOut, uint16_t *lenOut, bool *eomOkOut);
    bool tcmV1Command (uint8_t cmd, const uint8_t *payload, uint16_t payloadLen,
                       uint8_t *respBuf, size_t respCap, uint8_t *statusOut, uint16_t *respLenOut);
    void queryController (void);
    void sendEnableReport (void);
    int touchPoll (bool decode);

    struct geni_spi fSpi;
    struct gpi_spi fGpiSpi;
    OSSharedPtr<IOBufferMemoryDescriptor> fGpiSlab;
    OSSharedPtr<IOMemoryMap> fSeMap;
    OSSharedPtr<IOMemoryMap> fQupMap;
    OSSharedPtr<IOMemoryMap> fGpiMap;
    OSSharedPtr<IOMemoryMap> fAppsSmmuMap;
    uintptr_t fAppsSmmuBase;
    uint8_t fBuffer[kTcmBufCapacity];
    TcmEntity fReportCfg[TCM_MAX_ENTITIES];
    size_t fReportCfgLen;
    bool fHaveReportCfg;
    uint16_t fMaxX;
    uint16_t fMaxY;
    uint16_t fMaxObjects;
    bool fUseGpi;
    volatile bool fRunning;
    volatile bool fReportEnabled;
    volatile bool fExited;
    bool fGccMapped;
    // Set when an RPMh transfer was left armed: every later vote on that TCS would be refused anyway,
    // and a half-powered panel reads exactly like "power was not the problem".
    bool fRscWedged{false};
    thread_t fThread;
    thread_t fInjectThread;
    unsigned fInjectTaps{0};
    volatile bool fCancelInject{false};
    unsigned fInjectStepMs{150};
    unsigned fSclkHz;
    unsigned fSpeedHz;
    uint64_t fFrames;
    uint64_t fErrors;
    uint64_t fNoCfgReports;
    unsigned fRawDumps;
    uint64_t fEomBad;
};

OSDefineMetaClassAndStructors (M2582Touch, IOService)

uint32_t
M2582Touch::readSE (void *context, uint32_t reg)
{
    return *(volatile uint32_t *) ((uintptr_t) context + reg);
}

void
M2582Touch::writeSE (void *context, uint32_t reg, uint32_t value)
{
    *(volatile uint32_t *) ((uintptr_t) context + reg) = value;
}

uint32_t
M2582Touch::readQUP (void *context, uint32_t reg)
{
    return *(volatile uint32_t *) ((uintptr_t) context + reg);
}

void
M2582Touch::writeQUP (void *context, uint32_t reg, uint32_t value)
{
    *(volatile uint32_t *) ((uintptr_t) context + reg) = value;
}

void
M2582Touch::delayUS (void *, unsigned us)
{
    IODelay (us);
}

bool
M2582Touch::mapWindow (uint64_t physical, uint64_t bytes, OSSharedPtr<IOMemoryMap> &map, uintptr_t *base)
{
    IODeviceMemory *memory = IODeviceMemory::withRange (physical, bytes);
    if (memory == nullptr) {
        return false;
    }
    // Device registers: uncached, so each read reaches the engine instead of a stale CPU line.
    map = OSSharedPtr<IOMemoryMap> (memory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release ();
    if (!map) {
        return false;
    }
    *base = (uintptr_t) map->getVirtualAddress ();
    return *base != 0;
}

// Find one resource in the AOP command DB and return the RPMh address it carries, or 0.
//
// Layout, as the GPU module already reads it (its dump on this board prints cx.lvl at 0x00030000):
// a 4-byte header, the magic db 30 03 0c, then eight 16-byte per-slave descriptors at offset 8, then the
// entries: 24 bytes each, an 8-byte NUL-padded name, the address at +16 and a length at +20.
uint32_t
M2582Touch::cmdDbAddress (uintptr_t db, const char *name) const
{
    uint8_t magic[4];
    for (unsigned i = 0; i < 4; i++) {
        magic[i] = *(volatile uint8_t *) (db + 4 + i);
    }
    if (magic[0] != 0xdb || magic[1] != 0x30 || magic[2] != 0x03 || magic[3] != 0x0c) {
        IOLog ("M2582Touch: cmd_db has no magic (%02x%02x%02x%02x); cannot look up %s\n",
            magic[0], magic[1], magic[2], magic[3], name);
        return 0;
    }
    uint8_t key[8] = { 0 };
    for (unsigned i = 0; i < 8 && name[i] != '\0'; i++) {
        key[i] = (uint8_t) name[i];
    }
    for (unsigned slave = 0; slave < 8; slave++) {
        uint32_t base = 8 + 16 * slave;
        uint32_t id = *(volatile uint16_t *) (db + base);
        uint32_t headerOffset = *(volatile uint16_t *) (db + base + 2);
        uint32_t count = *(volatile uint16_t *) (db + base + 6);
        if (id == 0) {
            break;              // cmd-db.c:160 stops at the first empty slot, and so do we
        }
        if (count == 0 || count > kCmdDbMaxEntries) {
            continue;
        }
        for (unsigned entry = 0; entry < count; entry++) {
            uint32_t at = kCmdDbDataOffset + headerOffset + 24 * entry;
            if (at + 24 > kCmdDbBytes) {
                break;
            }
            bool match = true;
            for (unsigned i = 0; i < 8 && match; i++) {
                match = (*(volatile uint8_t *) (db + at + i) == key[i]);
            }
            if (!match) {
                continue;
            }
            return *(volatile uint32_t *) (db + at + 16);
        }
    }
    return 0;
}

// One RPMh command through the RSC's ACTIVE TCS, exactly the sequence rpmh-rsc.c requires and the GPU
// module already runs for its corner votes: refuse a TCS that is still busy, clear the trigger and the
// enable with a read-back each, program the command, then pulse enable|trigger and require the command to
// be seen issued before it is seen complete.
bool
M2582Touch::rscWrite (uintptr_t rsc, uint32_t address, uint32_t data, const char *what)
{
    if (fRscWedged) {
        IOLog ("M2582Touch: %s: an earlier transfer left TCS%u armed; not voting again\n", what,
            kRscActiveTcs);
        return false;
    }
    const uint32_t id = *(volatile uint32_t *) (rsc + kRscId);
    const uint32_t major = (id >> 16) & 0xffu;
    if (id == 0 || id == 0xffffffffu) {
        IOLog ("M2582Touch: %s: the RSC reads %08x, which is not a version; refusing\n", what, id);
        return false;
    }
    const bool v3 = major >= 3u;
    const uint32_t control    = v3 ? kRscV3Control    : kRscV2Control;
    const uint32_t status     = v3 ? kRscV3Status     : kRscV2Status;
    const uint32_t cmdEnable  = v3 ? kRscV3CmdEnable  : kRscV2CmdEnable;
    const uint32_t cmdMsgId   = v3 ? kRscV3CmdMsgId   : kRscV2CmdMsgId;
    const uint32_t cmdAddr    = v3 ? kRscV3CmdAddr    : kRscV2CmdAddr;
    const uint32_t cmdData    = v3 ? kRscV3CmdData    : kRscV2CmdData;
    const uint32_t cmdStatus  = v3 ? kRscV3CmdStatus  : kRscV2CmdStatus;
    const uint32_t cmdResp    = v3 ? kRscV3CmdRespData : kRscV2CmdRespData;
    const uint32_t config = *(volatile uint32_t *) (rsc + kRscPrtnChld);
    const uint32_t tcsCount = (config >> (kRscNumTcsShift * kRscDrvId)) & 0x3fu;
    if (kRscActiveTcs >= tcsCount || tcsCount < 3u) {
        IOLog ("M2582Touch: %s: TCS%u of %u on drv%u does not match the ACTIVE layout; refusing\n",
            what, kRscActiveTcs, tcsCount, kRscDrvId);
        return false;
    }
    const uint32_t tcs = kRscTcsOff + kRscTcsStride * kRscActiveTcs;
    volatile uint32_t *ctl = (volatile uint32_t *) (rsc + tcs + control);
    volatile uint32_t *stat = (volatile uint32_t *) (rsc + tcs + status);
    if ((*ctl & (kRscAmcEnable | kRscAmcTrigger)) != 0 ||
        *(volatile uint32_t *) (rsc + tcs + cmdEnable) != 0) {
        IOLog ("M2582Touch: %s: TCS%u is still in use (control %08x cmd_enable %08x); not competing\n",
            what, kRscActiveTcs, *ctl, *(volatile uint32_t *) (rsc + tcs + cmdEnable));
        return false;
    }
    IOLog ("M2582Touch: %s: addr=%08x data=%u on TCS%u of %u, layout v%u control=%08x status=%08x\n",
        what, address, data, kRscActiveTcs, tcsCount, v3 ? 3u : 2u, *ctl, *stat);

    *ctl = *ctl & ~kRscAmcTrigger;
    __asm__ volatile ("dsb sy" : : : "memory");
    if ((*ctl & kRscAmcTrigger) != 0) {
        IOLog ("M2582Touch: %s: the trigger will not clear; leaving TCS%u alone\n", what, kRscActiveTcs);
        return false;
    }
    *ctl = *ctl & ~kRscAmcEnable;
    __asm__ volatile ("dsb sy" : : : "memory");

    // Clear the completion status *before* the command is written and triggered. Doing it after the
    // trigger can wipe a COMPL the hardware raised while the last register writes were still in flight,
    // which then waits out the whole loop and leaves an armed TCS behind. The value read just before the
    // clear is logged because Linux never writes this register, so its clear semantics are assumed, not
    // documented: a non-zero value here means the block was carrying something (and if it is W1C, writing
    // 0 would leave it in place, which the next vote would then mistake for its own completion).
    volatile uint32_t *cmdStat = (volatile uint32_t *) (rsc + tcs + cmdStatus);
    const uint32_t cmdStatusBefore = *cmdStat;
    *cmdStat = 0;
    __asm__ volatile ("dsb sy" : : : "memory");

    *(volatile uint32_t *) (rsc + tcs + cmdMsgId) = kRscMsgIdWriteAck;
    *(volatile uint32_t *) (rsc + tcs + cmdAddr) = address;
    *(volatile uint32_t *) (rsc + tcs + cmdData) = data;
    *(volatile uint32_t *) (rsc + tcs + cmdEnable) = 1u;
    __asm__ volatile ("dsb sy" : : : "memory");
    *ctl = kRscAmcEnable;
    __asm__ volatile ("dsb sy" : : : "memory");
    *ctl = kRscAmcEnable | kRscAmcTrigger;
    __asm__ volatile ("dsb sy" : : : "memory");
    bool done = false, issued = false;
    // A second of wall clock, not a million IODelay(1) iterations: IODelay ends up in
    // delay_for_interval, which only spins while ml_delay_should_spin() says it may and otherwise does a
    // scheduled sleep -- so the iteration count is not a time bound at all. IOSleep always sleeps, so
    // 1000 of them are at least a second whatever the tick is, and the loop breaks as soon as COMPL
    // appears (typically on the first pass). Linux waits 10 s (rpmh.c:25); giving up early does not mean
    // the vote failed, and a premature give-up sets fRscWedged, which silently drops the other rail too.
    for (uint32_t i = 0; i < 1000u; i++) {
        const uint32_t cmd = *cmdStat;
        if ((cmd & kRscCmdStatusIssued) != 0) {
            issued = true;
        }
        if (issued && (cmd & kRscCmdStatusComplete) != 0) {
            done = true;
            break;
        }
        IOSleep (1);
    }
    if (!done) {
        // Last look: a completion raised between the final poll and here is still a completion.
        const uint32_t late = *cmdStat;
        if ((late & kRscCmdStatusComplete) != 0) {
            done = true;
        }
    }
    IOLog ("M2582Touch: %s: %s (cmd_status %08x was %08x tcs_status %08x resp %08x)\n", what,
        done ? "completed" : "did not complete", *cmdStat, cmdStatusBefore, *stat,
        *(volatile uint32_t *) (rsc + tcs + cmdResp));
    if (done) {
        // A completed transfer raises this driver's IRQ status. Nothing in this kernel handles that GIC
        // SPI, and the RSC keeps the line asserted until it is cleared (rpmh-rsc.c:463). The offset is
        // against tcs_base, not the driver base: rpmh-rsc.c:974 sets tcs_base = base + qcom,tcs-offset,
        // and on this board that offset is 0xd00 (tuna.dtsi:1225) -- the same 0xd00 the TCS itself sits
        // at. Writing base+8 instead lands in the driver page where Linux and UEFI define nothing, which
        // both misses the ack and pokes an undefined register.
        *(volatile uint32_t *) (rsc + kRscTcsOff + kRscIrqClear) = 1u << kRscActiveTcs;
        __asm__ volatile ("dsb sy" : : : "memory");
        *(volatile uint32_t *) (rsc + tcs + cmdEnable) = 0;
        __asm__ volatile ("dsb sy" : : : "memory");
        *ctl = *ctl & ~kRscAmcTrigger;
        __asm__ volatile ("dsb sy" : : : "memory");
        *ctl = *ctl & ~kRscAmcEnable;
        __asm__ volatile ("dsb sy" : : : "memory");
    }
    if (!done) {
        // The TCS stays armed on purpose -- tearing down a running AMC is how the RSC gets wedged -- but
        // that also blocks every later vote on it. Record it so no further rail is attempted this boot;
        // a stale vote is better than a half-powered panel that reads like "power was not the problem".
        IOLog ("M2582Touch: %s: TCS%u is left armed; no further RPMh votes this boot\n", what,
            kRscActiveTcs);
        fRscWedged = true;
    }
    return done;
}

// avdd, 5 ms, vdd -- the order syna_spi_power_on() uses, and the voltages a working boot leaves them at.
// Both writes are skipped when the resource is not in the command DB, so a board without these names just
// logs that and carries on.
bool
M2582Touch::powerTouchRails (void)
{
    OSSharedPtr<IOMemoryMap> dbMap, rscMap;
    uintptr_t db = 0, rsc = 0;
    if (!mapWindow (kCmdDbBase, kCmdDbBytes, dbMap, &db)) {
        IOLog ("M2582Touch: cannot map the command DB; the rails stay as they are\n");
        return false;
    }
    if (!mapWindow (kRscBase, kRscBytes, rscMap, &rsc)) {
        IOLog ("M2582Touch: cannot map the RSC; the rails stay as they are\n");
        return false;
    }
    // The PMIC5 LDOs step by 8 mV from a fixed base (qcom-rpmh-regulator.c:841-843), so a range check is
    // not enough: 2705 would be a voltage the part cannot produce and the RSC would answer with a value
    // that is not what was asked for. The defaults are the two a working boot settles on, which are
    // themselves steps ((2704 - 1504) / 8 = 150 and (1712 - 320) / 8 = 174).
    uint32_t avddMv = kRailDefaultAvddMv, vddMv = kRailDefaultVddMv;
    (void) PE_parse_boot_argn ("m2582-touch-avdd-mv", &avddMv, sizeof (avddMv));
    (void) PE_parse_boot_argn ("m2582-touch-vdd-mv", &vddMv, sizeof (vddMv));
    if (avddMv < 2704u || avddMv > 3400u || ((avddMv - 2704u) % 8u) != 0u) {
        IOLog ("M2582Touch: avdd %u mV is not a 8 mV step in 2704..3400; using %u\n", avddMv,
            kRailDefaultAvddMv);
        avddMv = kRailDefaultAvddMv;
    }
    if (vddMv < 1712u || vddMv > 1952u || ((vddMv - 1712u) % 8u) != 0u) {
        IOLog ("M2582Touch: vdd %u mV is not a 8 mV step in 1712..1952; using %u\n", vddMv,
            kRailDefaultVddMv);
        vddMv = kRailDefaultVddMv;
    }

    // Resolve both addresses before writing anything, and hold them against the values this exact board
    // is known to carry.
    //
    // This is the one place in this module where a bad number is not caught downstream, and the only
    // failure here that cannot be undone: a corner vote carries a level-table index the AOP can reject,
    // but a VRM vote carries a raw register address, so a wrong resource means "put 2.7 V on some other
    // rail and enable it" -- overvolting a 0.9 V DDR/UFS/core rail damages silicon, and reflashing does
    // not repair it.
    //
    // The 8-byte name compare already makes a *uniform* misparse fail closed (a shifted base or header
    // offset mismatches every name and both lookups return 0), but it cannot tell "the record named
    // ldob22" from "the address inside that record is right". The expected pair comes from this board's
    // own command-DB dump (vendor-ref/cmd_db_dump.txt:41 and :51, which is the vendor's
    // /sys/kernel/debug/cmd-db output): ldob22=0x42d00, ldod1=0x41e00 -- both in the same slave family
    // (bits 19:16 = 4) as the LDOs around them. m2582-touch-rail-any=1 skips the identity check, for a
    // board whose dump has not been read.
    const uint32_t avddAddr = cmdDbAddress (db, "ldob22");
    const uint32_t vddAddr = cmdDbAddress (db, "ldod1");
    if (avddAddr == 0 || vddAddr == 0) {
        IOLog ("M2582Touch: cmd_db gave avdd=%08x vdd=%08x, so at least one resource is missing; "
            "writing nothing\n", avddAddr, vddAddr);
        return false;
    }
    unsigned anyRail = 0;
    const bool identityWaived =
        PE_parse_boot_argn ("m2582-touch-rail-any", &anyRail, sizeof (anyRail)) && anyRail == 1;
    // The waiver drops only the identity check. The cheap structural ones stay in both paths: waiving them
    // too would leave the riskiest route -- an unread board -- as the least checked one.
    // RPMh regulator resources live in slave family 4 -- the working reference checks exactly this
    // ((address >> 16) & 0xf) == 4 before voting (hakios_dada_touch.c, ldo_on), and both of our rails
    // (0x42d00, 0x41e00) satisfy it. Anything outside that family is not an LDO and is not touched.
    if (avddAddr == vddAddr || (avddAddr & 0x3u) != 0u || (vddAddr & 0x3u) != 0u ||
        ((avddAddr >> 16) & 0xfu) != 4u || ((vddAddr >> 16) & 0xfu) != 4u) {
        IOLog ("M2582Touch: cmd_db gave avdd=%08x vdd=%08x, which cannot be two RPMh registers; "
            "writing nothing\n", avddAddr, vddAddr);
        return false;
    }
    if (!identityWaived && (avddAddr != kExpectedAvddAddr || vddAddr != kExpectedVddAddr)) {
        IOLog ("M2582Touch: cmd_db gave avdd=%08x vdd=%08x but this board carries %08x/%08x; "
            "writing nothing (m2582-touch-rail-any=1 overrides)\n", avddAddr, vddAddr,
            kExpectedAvddAddr, kExpectedVddAddr);
        return false;
    }
    IOLog ("M2582Touch: rails resolved: avdd=ldob22@%08x vdd=ldod1@%08x%s\n", avddAddr, vddAddr,
        identityWaived ? " (identity check waived)" : "");

    struct Rail {
        const char *resource;
        const char *label;
        uint32_t    address;
        uint32_t    millivolts;
    };
    // Cold start first. Linux's own touch driver does on -> 20 ms -> off -> 20 ms -> on
    // (synaptics_tcm_spi.c:190-207) and records that the controller only ever announced itself after a
    // real power-up, never after a reset-only cycle. What state these rails were in when XNU took over is
    // not observable: a hot reboot out of Linux leaves them on, a cold one leaves them off. Forcing the
    // same shape makes the two cases identical, and both rails have exactly one consumer -- this panel --
    // so a 20 ms outage costs nothing. Power-down order is the vendor's (vdd, then avdd).
    // These two are the first TCS transfers of this boot, and a failure here wedges the TCS and drops the
    // four votes that follow -- so they are checked, not ignored. If they fail the run is over anyway.
    if (!rscWrite (rsc, vddAddr + kRpmhRegEnable, 0u, "vdd (ldod1) off") ||
        !rscWrite (rsc, avddAddr + kRpmhRegEnable, 0u, "avdd (ldob22) off")) {
        IOLog ("M2582Touch: the rails could not be turned off, so a cold start is not possible; "
            "not voting them on either\n");
        return false;
    }
    IOSleep (kRailOffMs);

    const Rail rails[2] = {
        { "ldob22", "avdd (ldob22)", avddAddr, avddMv },
        { "ldod1",  "vdd (ldod1)",   vddAddr,  vddMv  },
    };
    bool all = true;
    for (unsigned i = 0; i < 2; i++) {
        const uint32_t addr = rails[i].address;
        const bool volt = rscWrite (rsc, addr + kRpmhRegVoltage, rails[i].millivolts, rails[i].label);
        if (!volt) {
            // Linux does the same (qcom-rpmh-regulator.c:301-304): a failed voltage vote returns before
            // the enable, so the rail cannot come up at whatever the PMIC happens to default to while the
            // log only says "incomplete".
            IOLog ("M2582Touch: %s: the voltage vote did not land; not enabling it\n", rails[i].label);
            all = false;
            continue;
        }
        const bool on = rscWrite (rsc, addr + kRpmhRegEnable, 1u, rails[i].label);
        if (!on) {
            all = false;
        }
        // The mode command the reference sends alongside the enable. A rail that has to source the panel
        // must be in high-power mode; leaving it in whatever the boot chain left can keep the output weak
        // enough that the controller never comes up even though both votes above "completed".
        if (on && !rscWrite (rsc, addr + kRpmhRegMode, kRpmhLdoHpm, rails[i].label)) {
            all = false;
        }
        // avdd settles before vdd comes up; the last rail still gets the same quiet time before the reset.
        IOSleep (kRailSettleMs);
    }
    // syna_spi_power_on() waits power-delay-ms (50, from this board's live DT) after the last rail before
    // it touches reset (synaptics_tcm_spi.c:32,103-118,213-216); the 5 ms between the two rails is the
    // other half of that sequence. Nothing here can undo a vote, so this is the one and only chance.
    IOSleep (50);
    IOLog ("M2582Touch: rails %s (avdd %u mV, vdd %u mV); 50 ms settle before reset\n",
        all ? "voted on" : "incomplete", avddMv, vddMv);
    return all;
}

// Light SE4 and mux its four pins, then verify the clock from gcc's halt bit. Everything here is a
// register this device's own Linux drivers describe; nothing is guessed, and every value read is printed
// so a wrong offset shows up as nonsense rather than as a silent no-op.
// The controller is held in reset until someone drives its reset line, and the vendor tree gives the
// sequence: assert for reset-active-ms (20), release, then wait reset-delay-ms (200) before the first
// command (vendor-ref/runtime-dt/live-fdt.dts:20864-20866; it also says reset-on-state = 0, i.e. reset is
// asserted low, which matches reset-gpios = <&tlmm 189 GPIO_ACTIVE_LOW> in meizu-m2582-touch.dtsi:104).
// The vdd/avdd rails are RPMh LDOs nobody enables for us; m2582-touch-power=1 votes them on (see
// powerTouchRails()) and runs before this, so by the time the line is released the part should have power.
// Without that argument this pulse is still the same pulse, just applied to a part that may be off.
static void
touchResetPulse (uintptr_t tlmm, uint32_t pin, bool assertLow)
{
    volatile uint32_t *ctl = (volatile uint32_t *) (tlmm + kTlmmRegBase + kTlmmCtlStride * pin);
    uint32_t beforeCtl = ctl[0];
    uint32_t beforeIo = ctl[1];
    // Function 0 is plain GPIO; the pull/drive settings stay as the firmware left them.
    ctl[0] = (beforeCtl & ~kTlmmMuxMask) | (0u << kTlmmMuxShift);
    // pinctrl-msm takes a pin back from the eGPIO block when it muxes to a non-egpio function: it sets
    // egpio_enable when the group has an egpio_present bit (pinctrl-msm.c:228-245; tuna: 11 -> 12,
    // pinctrl-tuna.c:29-30).
    if ((beforeCtl & kTlmmEgpioPresent) != 0u) {
        ctl[0] |= kTlmmEgpioEnable;
    }
    ctl[1] = assertLow ? (beforeIo & ~(1u << kTlmmOutBit)) : (beforeIo | (1u << kTlmmOutBit));
    ctl[0] |= (1u << kTlmmOeBit);
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Touch: reset gpio%u asserted (ctl %08x -> %08x, io %08x -> %08x)\n",
        pin, beforeCtl, ctl[0], beforeIo, ctl[1]);
    IOSleep (20);
    ctl[1] = assertLow ? (ctl[1] | (1u << kTlmmOutBit)) : (ctl[1] & ~(1u << kTlmmOutBit));
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Touch: reset gpio%u released (io=%08x); waiting 200 ms\n", pin, ctl[1]);
    IOSleep (200);
}

bool
M2582Touch::seBringUp (void)
{
    OSSharedPtr<IOMemoryMap> gccMap, tlmmMap;
    uintptr_t gcc = 0, tlmm = 0;

    fGccMapped = false;
    if (!mapWindow (kGccBase, kGccBytes, gccMap, &gcc)) {
        IOLog ("M2582Touch: cannot map gcc; the SE cannot be brought up\n");
        return false;
    }
    fGccMapped = true;

    // The clock source: GPLL0 main divided by six. Same read-modify-write the GPU module uses, including
    // the hardware-control bit this RCG declares.
    uint32_t cfgBefore = *(volatile uint32_t *) (gcc + kGccSe4Rcgr + 4);
    uint32_t cmdBefore = *(volatile uint32_t *) (gcc + kGccSe4Rcgr);
    IOLog ("M2582Touch: se4 rcg was cmd=%08x cfg=%08x\n", cmdBefore, cfgBefore);
    // clk_rcg2_configure()'s order: force the root on (the downstream branch is still gated), wait for
    // it, write the config, then pulse the update. Pulsing first -- which an earlier version did --
    // latches the bootloader's word and leaves this one in the shadow.
    *(volatile uint32_t *) (gcc + kGccSe4Rcgr) = cmdBefore | kGccRcgRootEnable;
    __asm__ volatile ("dsb sy" : : : "memory");
    bool rootOn = false;
    for (unsigned i = 0; i < 500; i++) {
        if ((*(volatile uint32_t *) (gcc + kGccSe4Rcgr) & kGccRcgRootOff) == 0) {
            rootOn = true;
            break;
        }
        IODelay (1);
    }
    *(volatile uint32_t *) (gcc + kGccSe4Rcgr + 4) = (cfgBefore & ~kGccRcgCfgMask) | kGccSe4Cfg;
    *(volatile uint32_t *) (gcc + kGccSe4Rcgr) =
        *(volatile uint32_t *) (gcc + kGccSe4Rcgr) | kGccRcgRootEnable | kGccRcgUpdate;
    __asm__ volatile ("dsb sy" : : : "memory");
    bool latched = false;
    for (unsigned i = 0; i < 5000; i++) {
        if ((*(volatile uint32_t *) (gcc + kGccSe4Rcgr) & kGccRcgUpdate) == 0) {
            latched = true;
            break;
        }
        IODelay (1);
    }
    *(volatile uint32_t *) (gcc + kGccSe4Rcgr) =
        *(volatile uint32_t *) (gcc + kGccSe4Rcgr) & ~kGccRcgRootEnable;
    __asm__ volatile ("dsb sy" : : : "memory");
    if (!rootOn || !latched) {
        IOLog ("M2582Touch: se4 rcg did not take the new divider (root %s, latch %s)\n",
            rootOn ? "on" : "never came on", latched ? "ok" : "timed out");
        return false;
    }
    IOLog ("M2582Touch: se4 rcg now cmd=%08x cfg=%08x (%s)\n",
        *(volatile uint32_t *) (gcc + kGccSe4Rcgr),
        *(volatile uint32_t *) (gcc + kGccSe4Rcgr + 4), latched ? "latched" : "did not latch");

    // The branch: a vote bit here, not a plain enable. The wrapper needs its own core clock voted in the
    // same register (bit 19) or the SE registers are not reachable even with the SE branch running, and
    // the board's DT also names the wrapper's M/S AHB clocks (bits 20 and 21).
    uint32_t vote = *(volatile uint32_t *) (gcc + kGccSe4Vote);
    uint32_t wanted = kGccSe4VoteBit | kGccWrapperCoreBit | kGccWrapperAhbBits;
    *(volatile uint32_t *) (gcc + kGccSe4Vote) = vote | wanted;
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Touch: se4/wrapper vote %08x -> %08x (se4 bit26, wrapper core bit19, ahb bits %#x)\n",
        vote, *(volatile uint32_t *) (gcc + kGccSe4Vote), kGccWrapperAhbBits);
    uint32_t wrapperHalt = *(volatile uint32_t *) (gcc + kGccWrapperHalt);
    IOLog ("M2582Touch: wrapper core halt=%08x (%s)\n", wrapperHalt,
        (wrapperHalt & kGccHaltBit) ? "halted" : "running");

    // Pins: mux value 1 selects qup1_se4_lX on each of the four, and the rest of the control register
    // (pull, drive strength, OE) is left as the firmware left it.
    if (!mapWindow (kTlmmBase, kTlmmBytes, tlmmMap, &tlmm)) {
        IOLog ("M2582Touch: cannot map TLMM; pins are whatever the firmware set\n");
    } else {
        for (uint32_t pin = kSe4FirstPin; pin < kSe4FirstPin + kSe4Pins; pin++) {
            volatile uint32_t *ctl =
                (volatile uint32_t *) (tlmm + kTlmmRegBase + kTlmmCtlStride * pin);
            uint32_t before = *ctl;
            // mux, and the electrical settings Linux asks for on the same four pads: drive-strength 6,
            // bias-disable (meizu-m2582-touch.dtsi:40-66). Only the mux used to be written, leaving the
            // firmware's strength in place; pinctrl-msm turns 6 mA into register 2 ((v + 1) * 2, -Werror
            // code path in pinctrl-msm.c:333-336) and "no pull" into 0.
            *ctl = (before & ~(kTlmmMuxMask | kTlmmPullMask | kTlmmDrvMask)) |
                (kTlmmSe4Mux << kTlmmMuxShift) | (kTlmmPullNone << kTlmmPullShift) |
                (kTlmmDrv6mA << kTlmmDrvShift);
            __asm__ volatile ("dsb sy" : : : "memory");
            IOLog ("M2582Touch: gpio%u(%s) ctl %08x -> %08x (mux %u, %u mA, no pull)\n", pin,
                kSe4PinNames[pin - kSe4FirstPin], before, *ctl,
                (unsigned) ((*ctl & kTlmmMuxMask) >> kTlmmMuxShift),
                (unsigned) (((*ctl & kTlmmDrvMask) >> kTlmmDrvShift) + 1u) * 2u);
        }
        // ATTN and RESET configured the way a working boot has them. Linux's debugfs/gpio prints
        //   gpio176 : in  high func0 2mA pull up
        //   gpio189 : out high func0 2mA no pull
        // and the cold-boot word here is 00000801, whose pull field (bits [1:0]) is 1 = pull down. Until
        // this runs ATTN is therefore pulled down and its in-bit says nothing at all about the controller:
        // it reads 0 whether the part is alive or not. With the pull-up in place the bit becomes evidence.
        {
            volatile uint32_t *attn = (volatile uint32_t *) (tlmm + kTlmmRegBase +
                kTlmmCtlStride * kGpioTouchAttn);
            uint32_t before = attn[0];
            uint32_t want = (before & ~(kTlmmMuxMask | kTlmmPullMask | kTlmmDrvMask |
                (1u << kTlmmOeBit)));
            want |= (0u << kTlmmMuxShift) | (kTlmmPullUp << kTlmmPullShift) |
                (kTlmmDrv2mA << kTlmmDrvShift);
            // pinctrl-msm.c:238-240 ("Claim ownership of pin if egpio capable") sets this whenever a pin
            // that has an eGPIO is muxed to a normal function, and the cold-boot word 00000801 has
            // bit11 set and bit12 clear. Without it the pin is still decoded as eGPIO (pinctrl-msm.c:696
            // reads bit12 == 0 as "egpio"), so the input path may not reach the TLMM sample register at
            // all and the in-bit would again mean nothing -- which is the one thing this write exists to
            // fix. touchResetPulse() already does exactly this for RESET.
            if ((before & kTlmmEgpioPresent) != 0u) {
                want |= kTlmmEgpioEnable;
            }
            attn[0] = want;
            __asm__ volatile ("dsb sy" : : : "memory");
            // Settle before reading the level: the pull was pull-*down* until a microsecond ago (the
            // cold-boot word is 00000801, pull = bits[1:0] = 1), and the pad plus the external pull-up
            // need microseconds to charge, far longer than the two instructions this used to take. Reading
            // immediately reports 0 almost every time, which would look like "the controller is asserting".
            IOSleep (1);
            // And keep the reading honest even now: with a pull-up present a LOW is strong evidence
            // (something pulls the line down against it, i.e. the controller is alive and asserting), while
            // a HIGH is inconclusive -- it is what an idle controller and an absent one both produce. The
            // trustworthy reading is the one taken after the reset, 200 ms later; this one is early.
            IOLog ("M2582Touch: gpio%u(ATTN) ctl %08x -> %08x (func 0, pull up, 2 mA, input); in=%u "
                "(early, before the reset pulse; trust the post-reset reading; low = asserting, "
                "high = no information)\n",
                kGpioTouchAttn, before, attn[0], attn[1] & 1u);
        }
        {
            volatile uint32_t *rst = (volatile uint32_t *) (tlmm + kTlmmRegBase +
                kTlmmCtlStride * kGpioTouchReset);
            uint32_t before = rst[0];
            rst[0] = (before & ~(kTlmmPullMask | kTlmmDrvMask)) |
                (kTlmmPullNone << kTlmmPullShift) | (kTlmmDrv2mA << kTlmmDrvShift);
            __asm__ volatile ("dsb sy" : : : "memory");
            IOLog ("M2582Touch: gpio%u(RESET) pull none, 2 mA (ctl %08x -> %08x)\n",
                kGpioTouchReset, before, rst[0]);
        }
        const uint32_t touchPins[2] = { kGpioTouchAttn, kGpioTouchReset };
        for (unsigned i = 0; i < 2; i++) {
            uint32_t pin = touchPins[i];
            volatile uint32_t *ctl =
                (volatile uint32_t *) (tlmm + kTlmmRegBase + kTlmmCtlStride * pin);
            uint32_t ctlVal = ctl[0];
            uint32_t ioVal = ctl[1];
            IOLog ("M2582Touch: gpio%u(%s) ctl=%08x io=%08x (in=%u out=%u oe=%u)\n",
                pin, pin == kGpioTouchAttn ? "ATTN" : "RESET", ctlVal, ioVal,
                ioVal & 1u, (ioVal >> 1) & 1u, (ctlVal >> 9) & 1u);
        }
        // Drive the reset line ourselves: without this the controller may never leave reset, and every
        // command would time out with nothing in the log to say why. m2582-touch-noreset=1 skips it.
        unsigned noreset = 0;
        if (PE_parse_boot_argn ("m2582-touch-noreset", &noreset, sizeof (noreset)) && noreset == 1) {
            IOLog ("M2582Touch: reset pulse skipped (m2582-touch-noreset=1)\n");
        } else {
            touchResetPulse (tlmm, kGpioTouchReset, true);
            volatile uint32_t *rstCtl =
                (volatile uint32_t *) (tlmm + kTlmmRegBase + kTlmmCtlStride * kGpioTouchReset);
            IOLog ("M2582Touch: after reset gpio%u ctl=%08x io=%08x; ATTN in=%u\n", kGpioTouchReset,
                rstCtl[0], rstCtl[1],
                *(volatile uint32_t *) (tlmm + kTlmmRegBase + kTlmmCtlStride * kGpioTouchAttn + 4) & 1u);
        }
    }

    // The clock is only real once the halt bit clears; that read is the gate for everything after.
    // clk_branch2_check_halt accepts either the halt bit clearing or the NoC FSM reporting ON, so a
    // branch that came up the second way is not called dead here.
    uint32_t gpll0 = *(volatile uint32_t *) (gcc + kGccGpll0Cbcr);
    IOLog ("M2582Touch: gcc gpll0 %08x (%s); the 100 MHz divider assumes it runs at 600 MHz\n", gpll0,
        (gpll0 & 1u) ? "on" : "OFF");
    // Wait for all four branches: the SE itself, the wrapper core, and both wrapper AHB clocks. The AHB
    // ones matter most -- they gate the register interface of every SE behind the wrapper, so proceeding
    // while they are halted turns the first read of seBase into an access with no clock behind it.
    struct { const char *name; uint32_t off; bool hwcg; bool up; } branches[] = {
        { "se4",           kGccSe4Halt,         false, false },
        { "wrapper core",  kGccWrapperHalt,     false, false },
        { "wrapper m_ahb", kGccWrapperMAhbHalt, false, false },
        // gcc-tuna.c:2199-2202 declares .hwcg_reg = 0x23004, .hwcg_bit = 1 for s_ahb, and
        // clk_branch_wait() returns success without ever looking at the halt bit when that bit is set
        // (clk-branch.c:16-24,72-73). Requiring the halt bit to clear here would therefore block this
        // bring-up forever on a branch the hardware is deliberately clock-gating.
        { "wrapper s_ahb", kGccWrapperSAhbHalt, true,  false },
    };
    for (unsigned b = 0; b < 4; ++b) {
        for (unsigned i = 0; i < 2000; i++) {
            uint32_t value = *(volatile uint32_t *) (gcc + branches[b].off);
            if (branches[b].hwcg && (value & kGccHwcgBit) != 0) {
                branches[b].up = true;
                break;
            }
            if ((value & kGccHaltBit) == 0 || (value & kGccNocFsmMask) == kGccNocFsmOn) {
                branches[b].up = true;
                break;
            }
            IODelay (1);
        }
        IOLog ("M2582Touch: %s halt=%08x -> %s\n", branches[b].name,
            *(volatile uint32_t *) (gcc + branches[b].off),
            branches[b].up ? "clocked" : "still halted");
    }
    return branches[0].up && branches[1].up && branches[2].up && branches[3].up;
}

bool
M2582Touch::start (IOService *provider)
{
    unsigned enabled = 0;

    // Default off: no argument, no service, no MMIO.
    if (!PE_parse_boot_argn ("m2582-touch", &enabled, sizeof (enabled)) || enabled != 1) {
        return false;
    }
    if (!IOService::start (provider)) {
        return false;
    }
    __builtin_memset (&fSpi, 0, sizeof (fSpi));
    __builtin_memset (&fGpiSpi, 0, sizeof (fGpiSpi));
    fGpiSlab = nullptr;
    fAppsSmmuMap = nullptr;
    fAppsSmmuBase = 0;
    fReportCfgLen = 0;
    fHaveReportCfg = false;
    fMaxX = 0;
    fMaxY = 0;
    fMaxObjects = 0;
    fUseGpi = false;
    fRunning = false;
    fReportEnabled = false;
    fExited = false;
    fGccMapped = false;
    fRscWedged = false;
    fThread = THREAD_NULL;
    fInjectThread = THREAD_NULL;
    fFrames = 0;
    fErrors = 0;
    fNoCfgReports = 0;
    fRawDumps = 0;
    fEomBad = 0;
    fSclkHz = kDefaultSclkHz;
    fSpeedHz = kDefaultSpiSpeedHz;

    unsigned long long se = 0, qup = 0, sclk = 0, speed = 0, report = 0;
    const bool haveSE = PE_parse_boot_argn ("m2582-touch-se", &se, sizeof (se));
    const bool haveQUP = PE_parse_boot_argn ("m2582-touch-qup", &qup, sizeof (qup));
    (void) PE_parse_boot_argn ("m2582-touch-sclk", &sclk, sizeof (sclk));
    (void) PE_parse_boot_argn ("m2582-touch-speed", &speed, sizeof (speed));
    (void) PE_parse_boot_argn ("m2582-touch-report", &report, sizeof (report));
    if (!haveSE || se == 0 || (se & 0xfff)) {
        IOLog ("M2582Touch: m2582-touch-se is required (the ADT does not export spi@a90000)\n");
        return false;
    }
    if (sclk >= 1000000 && sclk <= 400000000) {
        fSclkHz = (unsigned) sclk;
    }
    if (speed >= 100000 && speed <= 50000000) {
        fSpeedHz = (unsigned) speed;
    }
    fReportEnabled = report == 1;

    // The synthetic tap runs before any transport work on purpose: it exercises the userspace chain on a
    // boot where the panel, the GPI channel or the reset line is the thing that is broken, which is exactly
    // when a finger cannot be used to tell "no events" from "events never delivered".
    unsigned inject = 0, injectStepMs = 150;
    if (PE_parse_boot_argn ("m2582-touch-inject", &inject, sizeof (inject)) && inject != 0 &&
        inject <= 64) {
        if (gPublishLock == nullptr) {
            gPublishLock = IOLockAlloc ();
        }
        if (gPublishLock == nullptr) {
            IOLog ("M2582Touch: cannot allocate the publish lock; synthetic injection is skipped\n");
            inject = 0;
        }
    }
    if (inject != 0) {
        (void) PE_parse_boot_argn ("m2582-touch-inject-step-ms", &injectStepMs, sizeof (injectStepMs));
        if (injectStepMs < 20 || injectStepMs > 5000) {
            injectStepMs = 150;
        }
        IOLog ("M2582Touch: synthetic injection requested (%u tap(s), %u ms per edge, deferred 2 s)\n",
            inject, injectStepMs);
        // Cap the whole sequence: a leave-it-running tap must not outlive the boot's interest in it.
        if ((unsigned long long) inject * injectStepMs * 3ull > 30000ull) {
            IOLog ("M2582Touch: injection clamped from %u taps to a 30 s total (plus the 2 s defer)\n",
                inject);
            inject = (unsigned) (30000ull / (3ull * injectStepMs));
            if (inject == 0) {
                inject = 1;
            }
        }
        fInjectTaps = inject;
        fInjectStepMs = injectStepMs;
        retain ();
        if (kernel_thread_start (injectThread, this, &fInjectThread) == KERN_SUCCESS) {
            thread_deallocate (fInjectThread);
            fInjectThread = THREAD_NULL;
        } else {
            release ();
            IOLog ("M2582Touch: cannot start the injection thread; the tap is dropped\n");
        }
    }

    // Light SE4's clock and mux its pins before anything reads the GENI window. m2582-touch-force=1
    // continues even if the halt bit stays set, for a boot where that bit is the thing being doubted.
    //
    // Power comes first, and separately, because it is the one thing here that is not a QUP register: the
    // panel's two rails are the LDOs a working Linux boot enables at probe, and without them the rest of
    // this bring-up measures a part that is simply off. Off by default -- a rail vote changes board power
    // state, so it is opt-in and attributable.
    unsigned touchPower = 0;
    if (PE_parse_boot_argn ("m2582-touch-power", &touchPower, sizeof (touchPower)) && touchPower == 1) {
        if (!powerTouchRails ()) {
            IOLog ("M2582Touch: the rails are not confirmed on; the rest of the bring-up runs anyway\n");
        }
    }
    unsigned touchForce = 0;
    (void) PE_parse_boot_argn ("m2582-touch-force", &touchForce, sizeof (touchForce));
    if (!seBringUp ()) {
        // The override exists for one doubt: whether the halt bit tells the truth. It must not cover a
        // failure to map gcc at all -- then nothing was clocked, and reading the GENI window is the
        // unclocked access that hangs the AXI bus.
        if (touchForce != 1 || !fGccMapped) {
            IOLog ("M2582Touch: SE4 did not come up (%s); not reading the GENI window\n",
                fGccMapped ? "clock/latch failed; m2582-touch-force=1 overrides only the clock verdict"
                          : "gcc could not be mapped at all");
            return false;
        }
        IOLog ("M2582Touch: SE clock verdict overridden by m2582-touch-force=1; continuing\n");
    }

    uintptr_t seBase = 0, qupBase = 0;
    if (!mapWindow (se, 0x4000, fSeMap, &seBase)) {
        IOLog ("M2582Touch: cannot map SE window %llx\n", (unsigned long long) se);
        return false;
    }
    if (!haveQUP || qup == 0) {
        // geni_spi_read_info() reads QUPV3_HW_VER_REG from the wrapper, so it is as mandatory as the
        // SE window rather than an optional extra.
        IOLog ("M2582Touch: m2582-touch-qup is required (GENI reads the wrapper's hardware version)\n");
        return false;
    }
    if (!mapWindow (qup, 0x2000, fQupMap, &qupBase)) {
        IOLog ("M2582Touch: cannot map QUP wrapper %llx\n", (unsigned long long) qup);
        return false;
    }
    IOLog ("M2582Touch: se=%llx qup=%llx sclk=%u speed=%u report=%u\n", (unsigned long long) se,
        (unsigned long long) qup, fSclkHz, fSpeedHz, (unsigned) fReportEnabled);

    fSpi.se.ctx = (void *) seBase;
    fSpi.se.rd = readSE;
    fSpi.se.wr = writeSE;
    fSpi.se.delay_us = delayUS;
    if (qupBase != 0) {
        fSpi.wrapper.ctx = (void *) qupBase;
        fSpi.wrapper.rd = readQUP;
        fSpi.wrapper.wr = writeQUP;
    }
    // oversampling and tx_wm are derived by geni_spi_init() from the engine's HW_PARAM registers.
    fSpi.poll_limit = 100000;
    fSpi.poll_only = 1;

    uint32_t ifDisable = *(volatile uint32_t *) (seBase + 0x64);
    bool fifoDisabled = (ifDisable & 1u) != 0;
    IOLog ("M2582Touch: GENI_IF_DISABLE_RO=%08x fifo_if_disable=%u -> %s\n", ifDisable,
        ifDisable & 1u,
        fifoDisabled ? "FIFO mode is unavailable; this SE needs GPI DMA"
                     : "FIFO mode is available");

    unsigned gpiMode = fifoDisabled ? 1u : 0u;
    unsigned long long gpiBase = 0xa00000;
    (void) PE_parse_boot_argn ("m2582-touch-gpi", &gpiMode, sizeof (gpiMode));
    (void) PE_parse_boot_argn ("m2582-touch-gpi-base", &gpiBase, sizeof (gpiBase));
    if (gpiMode != 0 && gpiBase != 0 && (gpiBase & 0xfff) == 0) {
        probeGpi (gpiBase, seBase);
        if (fifoDisabled || gpiMode >= 2u) {
            if (!bringUpGpi (gpiBase, seBase, qupBase)) {
                IOLog ("M2582Touch: bringUpGpi failed\n");
                return false;
            }
            fUseGpi = true;
        }
    }

    if (!fUseGpi) {
        int result = geni_spi_init (&fSpi);
        if (result != 0) {
            IOLog ("M2582Touch: geni_spi_init failed: %d\n", result);
            return false;
        }
        result = geni_spi_setup (&fSpi, 0 /* SPI mode 0 */, 0 /* chip select */);
        if (result != 0) {
            IOLog ("M2582Touch: geni_spi_setup failed: %d\n", result);
            return false;
        }
        result = geni_spi_set_clock (&fSpi, fSpeedHz, fSclkHz, 0);
        if (result != 0) {
            IOLog ("M2582Touch: geni_spi_set_clock(%u,%u) failed: %d\n", fSpeedHz, fSclkHz, result);
            return false;
        }
        IOLog ("M2582Touch: GENI FIFO SE ready, proto=%u fw=%x hwparam=%x\n", fSpi.info.protocol,
            fSpi.info.fw_revision, fSpi.info.hw_param0);
    }

    queryController ();

    if (fReportEnabled) {
        sendEnableReport ();
    }

    fRunning = true;
    // Taken before the thread starts: a thread that is never scheduled must not miss its retain.
    retain ();
    if (kernel_thread_start (pollLoop, this, &fThread) != KERN_SUCCESS) {
        fRunning = false;
        fThread = THREAD_NULL;
        if (fUseGpi) {
            gpi_spi_deinit (&fGpiSpi);
            fUseGpi = false;
        }
        release ();
        return false;
    }
    IOLog ("M2582Touch: polling every %u ms (transport=%s report=%u)\n", kDefaultPollMs,
        fUseGpi ? "GPI" : "FIFO", (unsigned) fReportEnabled);
    return true;
}

// Read-only probe of gpi_dma1 (ee_offset = 0x10000 per qcom,sm6350-gpi-dma; GPII n at 0x10000 + 0x4000*n
// from gpi_dma1 base) and SE4 GENI_DMA_MODE_EN (0x258). Requires seBringUp() to have opened QUP1 AHB clocks.
void
M2582Touch::probeGpi (uint64_t gpiPhys, uintptr_t seBase)
{
    uintptr_t gpi = 0;
    if (!mapWindow (gpiPhys, 0x60000, fGpiMap, &gpi)) {
        IOLog ("M2582Touch: cannot map gpi_dma1 window %llx\n", (unsigned long long) gpiPhys);
        return;
    }
    uint32_t dmaEn = *(volatile uint32_t *) (seBase + 0x258);
    uint32_t geniStatus = *(volatile uint32_t *) (seBase + 0x40);
    IOLog ("M2582Touch: gpi@%llx se4 dma_mode_en=%08x geni_status=%08x\n",
        (unsigned long long) gpiPhys, dmaEn, geniStatus);
    for (uint32_t gpii = 1; gpii <= 4; gpii++) {
        uintptr_t base = gpi + 0x10000u + 0x4000u * gpii;
        uint32_t ch0 = *(volatile uint32_t *) (base + 0x000);
        uint32_t ch1 = *(volatile uint32_t *) (base + 0x080);
        uint32_t ev0 = *(volatile uint32_t *) (base + 0x1000);
        IOLog ("M2582Touch: gpii%u ch0_cntxt0=%08x ch1_cntxt0=%08x ev0_cntxt0=%08x\n",
            gpii, ch0, ch1, ev0);
    }
}

bool
M2582Touch::bypassAppsSmmuStream (uint16_t stream, uint64_t dmaPhys, uint64_t dmaBytes, const char *label)
{
    if (fAppsSmmuBase == 0 && !mapWindow (kAppsSmmuBase, kAppsSmmuBytes, fAppsSmmuMap, &fAppsSmmuBase)) {
        IOLog ("M2582Touch: cannot map apps_smmu @ %llx\n", (unsigned long long) kAppsSmmuBase);
        return false;
    }
    const uintptr_t base = fAppsSmmuBase;
    auto rd = [base](uint32_t off) -> uint32_t {
        return smmuMmioRead32 (base, off);
    };
    auto wr = [base](uint32_t off, uint32_t val) -> void {
        smmuMmioWrite32 (base, off, val);
    };
    UfsSmmuPlan plan = planUfsSmmu (stream, dmaPhys, dmaBytes, rd);
    if (plan.error != nullptr) {
        IOLog ("M2582Touch: apps_smmu plan stream=0x%x (%s) failed: %s (slot=%u bank=%u)\n",
            stream, label, plan.error, plan.slot, plan.bank);
        return false;
    }
    const char *err = configureUfsSmmu (plan, stream, rd, wr);
    if (err != nullptr) {
        IOLog ("M2582Touch: apps_smmu configure stream=0x%x (%s) failed: %s\n", stream, label, err);
        return false;
    }
    IOLog ("M2582Touch: apps_smmu stream=0x%x (%s) bypass bank=%u slot=%u reuse=%u\n",
        stream, label, plan.bank, plan.slot, plan.reuse ? 1u : 0u);
    return true;
}

bool
M2582Touch::bringUpGpi (uint64_t gpiPhys, uintptr_t seBase, uintptr_t qupBase)
{
    uintptr_t gpiBase = fGpiMap ? (uintptr_t) fGpiMap->getVirtualAddress () : 0;
    if (gpiBase == 0 && !mapWindow (gpiPhys, 0x60000, fGpiMap, &gpiBase)) {
        IOLog ("M2582Touch: cannot map gpi_dma1 @ %llx\n", (unsigned long long) gpiPhys);
        return false;
    }

    IOOptionBits opts = static_cast<IOOptionBits> (kIODirectionInOut) |
        static_cast<IOOptionBits> (kIOMemoryPhysicallyContiguous) |
        static_cast<IOOptionBits> (kIOMemoryMapperNone) |
        static_cast<IOOptionBits> (kIOMapCopybackCache);
    IOBufferMemoryDescriptor *slab =
        IOBufferMemoryDescriptor::inTaskWithOptions (kernel_task, opts, GPI_SLAB_TOTAL_BYTES, 4096);
    if (slab == nullptr) {
        IOLog ("M2582Touch: cannot allocate %u B GPI DMA slab\n", GPI_SLAB_TOTAL_BYTES);
        return false;
    }
    fGpiSlab = OSSharedPtr<IOBufferMemoryDescriptor> (slab, OSNoRetain);
    uint8_t *slabVirt = (uint8_t *) fGpiSlab->getBytesNoCopy ();
    IOByteCount segLen = 0;
    uint64_t slabPhys = fGpiSlab->getPhysicalSegment (0, &segLen, kIOMemoryMapperNone);
    if (slabVirt == nullptr || slabPhys == 0 || segLen < GPI_SLAB_TOTAL_BYTES || (slabPhys & 4095ULL) != 0) {
        IOLog ("M2582Touch: invalid GPI slab virt=%p phys=%llx seg=%llu\n",
            slabVirt, (unsigned long long) slabPhys, (unsigned long long) segLen);
        fGpiSlab = nullptr;
        return false;
    }
    __builtin_memset (slabVirt, 0, GPI_SLAB_TOTAL_BYTES);
    touchCacheCleanInval (nullptr, slabVirt, GPI_SLAB_TOTAL_BYTES);

    // Program apps_smmu bypass for gpi_dma1 (0xb6) and qupv3_1 (0xa3) before ringing any doorbell.
    if (!bypassAppsSmmuStream (kStreamGpiDma1, slabPhys, GPI_SLAB_TOTAL_BYTES, "gpi_dma1") ||
        !bypassAppsSmmuStream (kStreamQupv31, slabPhys, GPI_SLAB_TOTAL_BYTES, "qupv3_1")) {
        fGpiSlab = nullptr;
        return false;
    }

    __builtin_memset (&fGpiSpi, 0, sizeof (fGpiSpi));
    fGpiSpi.se.ctx = (void *) seBase;
    fGpiSpi.se.rd = readSE;
    fGpiSpi.se.wr = writeSE;
    fGpiSpi.se.delay_us = delayUS;
    fGpiSpi.wrapper.ctx = (void *) qupBase;
    fGpiSpi.wrapper.rd = readQUP;
    fGpiSpi.wrapper.wr = writeQUP;
    fGpiSpi.gpi.ctx = (void *) gpiBase;
    fGpiSpi.gpi.rd = readSE;
    fGpiSpi.gpi.wr = writeSE;
    fGpiSpi.gpi.delay_us = delayUS;
    fGpiSpi.cache.clean = touchCacheClean;
    fGpiSpi.cache.clean_inval = touchCacheCleanInval;
    fGpiSpi.cache.inval = touchCacheCleanInval;
    fGpiSpi.cache.barrier = touchCacheBarrier;
    fGpiSpi.slab_virt = slabVirt;
    fGpiSpi.slab_phys = slabPhys;
    fGpiSpi.slab_bytes = GPI_SLAB_TOTAL_BYTES;
    fGpiSpi.gpii_mask = 0x1eu;
    fGpiSpi.seid = 4u;
    fGpiSpi.poll_limit = 100000u;

    int rc = gpi_spi_init (&fGpiSpi);
    if (rc != 0) {
        IOLog ("M2582Touch: gpi_spi_init failed rc=%d ch0=%u ch1=%u ev=%u errlog=%08x\n",
            rc, fGpiSpi.last_ch0_state, fGpiSpi.last_ch1_state, fGpiSpi.last_ev_state,
            fGpiSpi.last_error_log);
        gpi_spi_deinit (&fGpiSpi);
        fGpiSlab = nullptr;
        return false;
    }
    // The SE clock-source index that CONFIG0 carries. Reference derives it from the SE rate table; until
    // that is ported, keep 0 and let m2582-touch-clksrc=1|5 probe the alternatives on hardware.
    // CONFIG0's clock-source field is a DFS index of the SE clock, and the SE register that consumes it keeps
    // only three bits (CLK_SEL_MSK = GENMASK(2,0), geni-se.h:151). Keep 0 -- the value the FIFO path sends
    // too -- and treat an override as a paired experiment: the divider comes from fSclkHz, so a different
    // DFS step only means something together with the frequency that step actually produces.
    unsigned clkSrcArg = 0;
    unsigned sclkHzArg = 0;
    if (PE_parse_boot_argn ("m2582-touch-clksrc", &clkSrcArg, sizeof (clkSrcArg)) && clkSrcArg <= 0x7u) {
        fGpiSpi.clk_src = clkSrcArg;
    }
    if (PE_parse_boot_argn ("m2582-touch-sclk", &sclkHzArg, sizeof (sclkHzArg)) &&
        sclkHzArg >= 1000000u && sclkHzArg <= 500000000u) {
        fSclkHz = sclkHzArg;
    }
    rc = gpi_spi_setup (&fGpiSpi, fSpeedHz, fSclkHz, 0 /* mode */, 0 /* cs */, 8 /* bpw */);
    if (rc != 0) {
        IOLog ("M2582Touch: gpi_spi_setup(%u,%u) failed rc=%d\n", fSpeedHz, fSclkHz, rc);
        gpi_spi_deinit (&fGpiSpi);
        fGpiSlab = nullptr;
        return false;
    }
    IOLog ("M2582Touch: GPI SPI ready gpii=%u proto=%u fw=%x qup=%x slab=%llx div=%u clk_src=%u "
        "ch0=%u ch1=%u ev=%u\n",
        fGpiSpi.gpii, fGpiSpi.info.protocol, fGpiSpi.info.fw_revision, fGpiSpi.info.qup_hw_version,
        (unsigned long long) slabPhys, fGpiSpi.clk_div, fGpiSpi.clk_src,
        fGpiSpi.last_ch0_state, fGpiSpi.last_ch1_state, fGpiSpi.last_ev_state);
    // The chip-select routing, read back. These are the one group of SPI registers the GPI path neither
    // programs nor reports (see se_init_gpi_mode in GpiSpi.c, which now writes demux 0/no-invert and is
    // fall-through for the read-back below). If a read of this controller comes back as 32 zero bits while
    // the GPI ring shows the transfer happened, "the chip was never selected" is the explanation that fits,
    // and this line is what distinguishes it from "the chip is not powered".
    IOLog ("M2582Touch: se spi routing: demux_sel=%08x output_inv=%08x trans_cfg=%08x word_len=%08x "
        "dma_mode_en=%08x\n",
        readSE ((void *) seBase, 0x250u), readSE ((void *) seBase, 0x24cu),
        readSE ((void *) seBase, 0x25cu), readSE ((void *) seBase, 0x268u),
        readSE ((void *) seBase, 0x258u));
    return true;
}

int
M2582Touch::spiTransfer (const uint8_t *tx, uint8_t *rx, size_t len, int keepCs)
{
    if (fUseGpi) {
        return gpi_spi_transfer (&fGpiSpi, tx, rx, len, keepCs);
    }
    uint8_t dummyTx[TCM_MESSAGE_HEADER + TCM_MAX_REPORT + 8u];
    const uint8_t *txPtr = tx;
    if (txPtr == nullptr && len <= sizeof (dummyTx)) {
        __builtin_memset (dummyTx, 0xff, len);
        txPtr = dummyTx;
    }
    return geni_spi_transfer (&fSpi, txPtr, rx, len, keepCs);
}

// Read one TouchComm v1 frame while keeping CS held between header and payload+EOM.
// Returns 0 when a valid 0xa5 message was read, 1 if idle (no marker or IDLE/0), negative on error.
int
M2582Touch::tcmV1ReadFrame (uint8_t *msgBuf, size_t capacity, uint8_t *codeOut, uint16_t *lenOut, bool *eomOkOut)
{
    if (capacity < TCM_MESSAGE_HEADER + 2u) {
        return -1;
    }
    uint8_t hdrTx[TCM_MESSAGE_HEADER] = { 0xff, 0xff, 0xff, 0xff };
    uint8_t hdrRx[TCM_MESSAGE_HEADER] = { 0 };
    if (spiTransfer (hdrTx, hdrRx, sizeof (hdrRx), 1) != 0) {
        return -1;
    }

    const bool hasMarker = (hdrRx[0] == TCM_MESSAGE_MARKER);
    if (!hasMarker && fRawDumps++ < 4u) {
        // A frame with no marker is the most informative thing a wrong clock phase or word length produces, so
        // log it instead of returning silently (bounded to the first four).
        IOLog ("M2582Touch: no 0xa5 marker, header=%02x%02x%02x%02x\n",
            hdrRx[0], hdrRx[1], hdrRx[2], hdrRx[3]);
    }
    const uint8_t code = hdrRx[1];
    const uint16_t length = (uint16_t) ((uint16_t) hdrRx[2] | ((uint16_t) hdrRx[3] << 8));
    int verdict = 1;
    size_t tailLen = 1u;
    if (hasMarker) {
        if (code == TCM_STATUS_IDLE && length == 0) {
            verdict = 1;
        } else if ((size_t) length + TCM_MESSAGE_HEADER + 1u > capacity ||
                   (fUseGpi && (size_t) length + 1u > GPI_DMA_BUF_BYTES)) {
            verdict = -2;
        } else {
            verdict = 0;
            tailLen = (size_t) length + 1u; // payload bytes + trailing 0x5a EOM byte
        }
    }

    uint8_t discard = 0xff;
    // Read two bytes more than the payload needs, because CS is released between the header and the tail
    // (keep_cs=0 below): if the SE's FRAGMENTATION never held the line, the chip prefixes the rest of the
    // message with 0xa5 0x03 -- a "continued read", no length -- and starts again from where it stopped
    // (the Xiaomi 15 port reads exactly this way, hakios_dada_touch.c "continued read"; its GENI path
    // requires the prefix and copies from have-2). Without this, that prefix would be taken as the first
    // two payload bytes: every byte shifts by two, the 0x5a EOM check lands two bytes early and a perfectly
    // good IDENTIFY reads as a corrupt frame.
    uint8_t tailBuf[GPI_DMA_BUF_BYTES + 2u];
    uint8_t *tailDst = (verdict == 0) ? tailBuf : &discard;
    const size_t tailAsk = (verdict == 0) ? (tailLen + 2u) : tailLen;
    if (verdict == 0 && (sizeof (tailBuf) < tailAsk)) {
        return -2;
    }
    if (spiTransfer (nullptr, tailDst, tailAsk, 0) != 0) {
        return -1;
    }
    if (verdict != 0) {
        return verdict;
    }

    const bool continued = (tailBuf[0] == TCM_MESSAGE_MARKER && tailBuf[1] == 0x03u);
    if (continued && fRawDumps < 4u) {
        IOLog ("M2582Touch: continued read behind a5 03 (code=%02x len=%u)\n", code, length);
    }
    __builtin_memcpy (msgBuf, hdrRx, sizeof (hdrRx));
    __builtin_memcpy (msgBuf + TCM_MESSAGE_HEADER, tailBuf + (continued ? 2u : 0u), tailLen);
    bool eomOk = (msgBuf[TCM_MESSAGE_HEADER + length] == TCM_V1_EOM);
    if (codeOut != nullptr) *codeOut = code;
    if (lenOut != nullptr) *lenOut = length;
    if (eomOkOut != nullptr) *eomOkOut = eomOk;
    return 0;
}

bool
M2582Touch::tcmV1Command (uint8_t cmd, const uint8_t *payload, uint16_t payloadLen,
                           uint8_t *respBuf, size_t respCap, uint8_t *statusOut, uint16_t *respLenOut)
{
    uint8_t pkt[64];
    if ((size_t) payloadLen + 3u > sizeof (pkt)) {
        return false;
    }
    pkt[0] = cmd;
    pkt[1] = (uint8_t) (payloadLen & 0xffu);
    pkt[2] = (uint8_t) (payloadLen >> 8);
    if (payloadLen > 0 && payload != nullptr) {
        __builtin_memcpy (pkt + 3, payload, payloadLen);
    }
    if (spiTransfer (pkt, nullptr, (size_t) payloadLen + 3u, 0) != 0) {
        IOLog ("M2582Touch: cmd 0x%02x TX failed (ev type=%x code=%x st=%x errlog=%08x)\n",
            cmd, fGpiSpi.last_ev_type, fGpiSpi.last_ev_code, fGpiSpi.last_ev_status, fGpiSpi.last_error_log);
        return false;
    }

    uint16_t total = 0;
    for (unsigned attempt = 0; attempt < 50u; attempt++) {
        IOSleep (10);
        uint8_t code = 0;
        uint16_t len = 0;
        bool eomOk = false;
        int rc = tcmV1ReadFrame (fBuffer, sizeof (fBuffer), &code, &len, &eomOk);
        if (rc == 1) {
            continue;
        }
        if (rc != 0) {
            IOLog ("M2582Touch: cmd 0x%02x read failed rc=%d\n", cmd, rc);
            return false;
        }
        if (code == TCM_STATUS_BUSY) {
            continue;
        }
        // One raw dump per command: whether the controller appends a CRC is decided by the firmware (the
        // vendor driver sniffs the IDENTIFY reply for the 0x5a5a marker and switches modes), so the only
        // way to know which mode we are in is to look at the bytes and at whether the trailer is 0x5a.
        if (!eomOk) {
            fEomBad++;
        }
        if (fRawDumps++ < 4u) {
            uint8_t first[8] = { 0 };
            unsigned n = len < sizeof (first) ? len : (unsigned) sizeof (first);
            for (unsigned i = 0; i < n; i++) {
                first[i] = fBuffer[TCM_MESSAGE_HEADER + i];
            }
            // The trailer separates the two modes without guessing a CRC variant: with no CRC the EOM byte
            // sits at HEADER+len, with a two-byte payload CRC it sits at HEADER+len+2.
            unsigned t = TCM_MESSAGE_HEADER + len;
            IOLog ("M2582Touch: cmd 0x%02x -> code 0x%02x len=%u eom=%u raw=%02x%02x%02x%02x "
                "tail[%u..]=%02x%02x%02x%02x eom_bad=%llu\n", cmd, code, len, eomOk ? 1u : 0u,
                first[0], first[1], first[2], first[3], t,
                fBuffer[t > 0u ? t - 1u : 0u], fBuffer[t], fBuffer[t + 1u], fBuffer[t + 2u],
                (unsigned long long) fEomBad);
        }
        if (code >= TCM_REPORT_IDENTIFY) {
            if (cmd == TCM_CMD_IDENTIFY && code == TCM_REPORT_IDENTIFY) {
                uint16_t copyLen = len <= respCap ? len : (uint16_t) respCap;
                if (respBuf != nullptr && copyLen > 0) {
                    __builtin_memcpy (respBuf, fBuffer + TCM_MESSAGE_HEADER, copyLen);
                }
                if (statusOut) *statusOut = code;
                if (respLenOut) *respLenOut = copyLen;
                return true;
            }
            continue;
        }
        if (code == TCM_STATUS_OK || code == TCM_STATUS_CONTINUED_READ) {
            if (respBuf != nullptr && total < respCap) {
                uint16_t avail = (uint16_t) (respCap - total);
                uint16_t copyLen = len <= avail ? len : avail;
                if (copyLen > 0) {
                    __builtin_memcpy (respBuf + total, fBuffer + TCM_MESSAGE_HEADER, copyLen);
                }
                total = (uint16_t) (total + copyLen);
            }
            if (statusOut) *statusOut = TCM_STATUS_OK;
            if (respLenOut) *respLenOut = total;
            if (code == TCM_STATUS_CONTINUED_READ) {
                continue;
            }
            return true;
        }
        if (statusOut) *statusOut = code;
        if (respLenOut) *respLenOut = len;
        IOLog ("M2582Touch: cmd 0x%02x returned status=0x%02x len=%u eom=%u\n",
            cmd, code, len, eomOk ? 1u : 0u);
        return false;
    }
    IOLog ("M2582Touch: cmd 0x%02x timed out waiting for response\n", cmd);
    return false;
}

void
M2582Touch::queryController (void)
{
    uint8_t resp[256];
    uint8_t status = 0;
    uint16_t respLen = 0;

    if (tcmV1Command (TCM_CMD_IDENTIFY, nullptr, 0, resp, sizeof (resp), &status, &respLen)) {
        char part[25];
        __builtin_memset (part, 0, sizeof (part));
        if (respLen >= 18u) {
            size_t n = respLen - 2u < 16u ? respLen - 2u : 16u;
            for (size_t i = 0; i < n; i++) {
                uint8_t c = resp[2u + i];
                part[i] = (c >= 0x20 && c <= 0x7e) ? (char) c : '.';
            }
        }
        uint32_t buildId = (respLen >= 22u)
            ? ((uint32_t) resp[18] | ((uint32_t) resp[19] << 8) |
               ((uint32_t) resp[20] << 16) | ((uint32_t) resp[21] << 24))
            : 0u;
        IOLog ("M2582Touch: IDENTIFY st=0x%02x len=%u ver=%u mode=0x%02x part='%s' build=%u\n",
            status, respLen, respLen >= 1 ? resp[0] : 0u, respLen >= 2 ? resp[1] : 0u,
            part, buildId);
    }

    if (tcmV1Command (TCM_CMD_GET_APPLICATION_INFO, nullptr, 0, resp, sizeof (resp), &status, &respLen)) {
        if (tcm_v1_parse_app_info (resp, respLen, &fMaxX, &fMaxY, &fMaxObjects)) {
            IOLog ("M2582Touch: APP_INFO len=%u max_x=%u max_y=%u max_objects=%u\n",
                respLen, fMaxX, fMaxY, fMaxObjects);
        } else {
            IOLog ("M2582Touch: APP_INFO short payload len=%u\n", respLen);
        }
    }

    if (tcmV1Command (TCM_CMD_GET_TOUCH_REPORT_CFG, nullptr, 0, resp, sizeof (resp), &status, &respLen)) {
        size_t parsedLen = 0;
        if (tcm_parse_v1_config (resp, respLen, fReportCfg, TCM_MAX_ENTITIES, &parsedLen)) {
            fReportCfgLen = parsedLen;
            fHaveReportCfg = true;
            IOLog ("M2582Touch: TOUCH_REPORT_CFG len=%u entities=%zu first=(0x%02x:%u,0x%02x:%u,0x%02x:%u)\n",
                respLen, fReportCfgLen,
                parsedLen > 0 ? fReportCfg[0].code : 0u, parsedLen > 0 ? fReportCfg[0].bits : 0u,
                parsedLen > 1 ? fReportCfg[1].code : 0u, parsedLen > 1 ? fReportCfg[1].bits : 0u,
                parsedLen > 2 ? fReportCfg[2].code : 0u, parsedLen > 2 ? fReportCfg[2].bits : 0u);
        } else {
            IOLog ("M2582Touch: TOUCH_REPORT_CFG parse failed len=%u\n", respLen);
        }
    }
}

// ENABLE_REPORT (0x05) with payload [REPORT_TOUCH (0x11)] per TouchComm v1 / synaptics_tcm2_ts.ko.
void
M2582Touch::sendEnableReport (void)
{
    uint8_t reportId = TCM_REPORT_TOUCH;
    uint8_t status = 0;
    uint16_t respLen = 0;
    uint8_t resp[32];
    bool ok = tcmV1Command (tcm_command_enable_report (), &reportId, 1, resp, sizeof (resp), &status, &respLen);
    IOLog ("M2582Touch: ENABLE_REPORT(0x%02x) %s st=0x%02x len=%u\n",
        reportId, ok ? "ok" : "failed", status, respLen);
    if (!ok) {
        fReportEnabled = false;
    }
}

int
M2582Touch::touchPoll (bool decode)
{
    uint8_t code = 0;
    uint16_t length = 0;
    bool eomOk = false;
    int rc = tcmV1ReadFrame (fBuffer, sizeof (fBuffer), &code, &length, &eomOk);
    if (rc != 0) {
        return rc;
    }
    if (!decode) {
        return 0;
    }
    TcmMessage message;
    TcmResult parsed = tcm_message_parse (fBuffer, TCM_MESSAGE_HEADER + length, &message);
    if (parsed != TCM_OK || !message.is_report || message.code != TCM_REPORT_TOUCH) {
        return 0;
    }
    const TcmEntity *cfg = fReportCfg;
    size_t cfgLen = fReportCfgLen;
    if (!fHaveReportCfg || cfgLen == 0) {
        // Without the controller's own report config the payload cannot be sliced: the layout is decided
        // by the firmware, and decoding with the built-in guess would publish plausible-looking garbage
        // coordinates through the seqlock -- worse than publishing nothing. Count it once and skip.
        if (fNoCfgReports++ == 0) {
            IOLog ("M2582Touch: touch report seen before the controller's report config arrived; "
                "skipping decode (further ones are counted, not logged)\n");
        }
        return 0;
    }
    TcmReport report;
    if (tcm_report_decode (cfg, cfgLen, message.payload, message.length, &report) != TCM_OK) {
        return -4;
    }
    publish (report);
    return 0;
}

void
M2582Touch::injectThread (void *argument, wait_result_t)
{
    M2582Touch *self = (M2582Touch *) argument;
    // The HID side is a different kext and its start order is not ours to pick, so wait long enough for it
    // to have published before writing the first edge. Two seconds is well past the point where the HID
    // device has started even on a slow boot, and it keeps the tap out of the transport bring-up window.
    IOSleep (2000);
    touchInject (self->fInjectTaps, self->fInjectStepMs, &self->fCancelInject);
    self->release ();
}

void
M2582Touch::pollLoop (void *argument, wait_result_t)
{
    M2582Touch *self = (M2582Touch *) argument;

    while (self->fRunning) {
        int result = self->touchPoll (self->fReportEnabled);
        if (result == 0) {
            if (self->fFrames++ == 0) {
                IOLog ("M2582Touch: first message (report=%u transport=%s)\n",
                    (unsigned) self->fReportEnabled, self->fUseGpi ? "GPI" : "FIFO");
            }
        } else if (result != 1) {
            // 1 is "no marker": the controller is idle between reports. Anything else is a real error.
            if ((self->fErrors++ & 0xff) == 0) {
                IOLog ("M2582Touch: poll error %d (frames=%llu, errors=%llu)\n", result,
                    (unsigned long long) self->fFrames, (unsigned long long) self->fErrors);
            }
        }
        IOSleep (kDefaultPollMs);
    }
    self->fExited = true;
    self->release ();
}

void
M2582Touch::stop (IOService *provider)
{
    fRunning = false;
    fCancelInject = true;
    if (fThread != THREAD_NULL) {
        for (unsigned spin = 0; spin < 200 && !fExited; spin++) {
            IOSleep (1);
        }
        if (!fExited) {
            // Deallocating a thread that is still inside our poll loop would free the structure under it,
            // and a transfer can take up to ~500 ms, so returning now means the DMA slab below must not
            // be released either: the running thread may still be using it.
            IOLog ("M2582Touch: poll thread still running at stop; leaving it, its reference and the DMA "
                "slab alone\n");
            // The injection thread keeps its own retain and is not joined here: it only writes the global
            // seqlock, which stays valid for the life of the kernel, and it checks fCancelInject before each
            // edge. So it may still be asleep for up to one step after this returns.
            fThread = THREAD_NULL;
            IOService::stop (provider);
            return;
        }
        thread_deallocate (fThread);
        fThread = THREAD_NULL;
    }
    if (fUseGpi) {
        gpi_spi_deinit (&fGpiSpi);
        fUseGpi = false;
    }
    fGpiSlab = nullptr;
    fAppsSmmuMap = nullptr;
    fAppsSmmuBase = 0;
    IOService::stop (provider);
}
