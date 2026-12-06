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
// Default off, twice over. The archive is not in this board's `archives` list and the
// KernelConfigTables entry that lets IOKit match it is behind XNU_M2582_TOUCH (see
// docs/FEATURES.md); even when both are on, start() returns false unless the command line carries
// m2582-touch=1.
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
//
// Probe-only (the default once enabled) reads frames and logs what it sees. That is deliberate: the
// SET_REPORT_CONFIG opcode is *not* one of the verified constants in TcmFrame.h, and a controller
// answering in a layout we did not request would decode as garbage. Proving the link first
// (marker 0xa5, an IDENTIFY report) is the step that makes the next one safe.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>
#include <sys/param.h>

extern "C" {
#include "GeniSpi.h"
#include "TcmFrame.h"

// Published for the HID glue; the same arrays and widths it reads today. The firmware-page consumer
// (drivers/M2582Handoff) defines these as weak, so exactly one transport owns them at link time:
// the SPI transport here wins, and a board with only the handoff page keeps the weak copy.
volatile uint32_t native_touch_seq;
volatile uint32_t native_touch_count;
volatile uint32_t native_touch_hid_reports;
volatile int native_touch_xs[12], native_touch_ys[12], native_touch_ids[12];
}

// gcc-tuna.c: gcc_qupv3_wrap1_s4_clk is voted in at 0x52008 bit 26 and its halt status lives at
// 0x183cc (BRANCH_HALT_VOTED, so bit 31 clear means running). Nothing on this side enables it: there is
// no TLMM or GCC driver in XNU, so the firmware has to have left QUPv3_1 SE4 clocked. Reading gcc is
// always safe; reading the SE is not, which is the whole reason this check comes first.
static const uint32_t kGccBase = 0x100000;
static const uint32_t kGccBytes = 0x20000;
static const uint32_t kGccQuPv3Wrap1S4Vote = 0x52008;
static const uint32_t kGccQuPv3Wrap1S4Halt = 0x183cc;
static const uint32_t kGccS4VoteBit = 1u << 26;
static const uint32_t kGccHaltBit = 1u << 31;

static const unsigned kDefaultSpiSpeedHz = 1000000;     // [measured] meizu-m2582-touch.dtsi, the child node
static const unsigned kDefaultSclkHz = 100000000;       // gcc se-clk; overridable, see the header comment
static const unsigned kDefaultPollMs = 4;               // 120 Hz input, four polls per frame

// Publish one decoded report. The sequence bump is what the HID glue uses as a seqlock; write the
// payload first and keep the counter odd only across the update.
static void publish(const TcmReport &report)
{
    uint32_t count = report.count < 12 ? report.count : 12;
    native_touch_seq = native_touch_seq + 1;
    for (uint32_t i = 0; i < count; i++) {
        native_touch_xs[i] = report.objects[i].x;
        native_touch_ys[i] = report.objects[i].y;
        native_touch_ids[i] = report.objects[i].id;
    }
    native_touch_count = count;
    native_touch_hid_reports = native_touch_hid_reports + 1;
    native_touch_seq = native_touch_seq + 1;
}

// One poll. Two transfers per message, because the controller answers only while the host clocks:
// first the 4-byte header (marker, code, little-endian length), then exactly the declared payload
// with chip select held across the pair. A single fixed 260-byte read (the first version) never sees
// RX_FIFO_LAST: with tx = NULL the engine does not drive the clock, so the controller never answers.
//
// `decode` is false in probe-only mode: the bytes are counted and logged, but nothing is published,
// because without SET_REPORT_CONFIG the controller's answer is not the layout we would decode.
// Returns 0 for "a message was read", 1 for "no marker" (idle), negative on a transport error.
static int touchPoll(struct geni_spi *spi, uint8_t *buffer, size_t capacity, bool decode)
{
    TcmMessage message;
    TcmEntity config[TCM_MAX_ENTITIES];
    size_t config_length;
    TcmReport report;
    uint8_t headerTx[TCM_MESSAGE_HEADER] = {0};
    uint8_t headerRx[TCM_MESSAGE_HEADER] = {0};

    if (capacity < TCM_MESSAGE_HEADER) {
        return -1;
    }
    if (geni_spi_transfer(spi, headerTx, headerRx, sizeof(headerRx), 1) != 0) {
        return -1;
    }
    // The second transfer is the only action that raises chip select (keep_cs maps to GENI's
    // M_PARAM_FRAGMENTATION; this driver never drives CS itself). So every path that gets past the
    // first transfer runs it, including the two that do not return data: an idle controller answers
    // without the marker, which is the normal probe-only case, and a bad length says so. Deciding
    // the verdict first and transferring once is what keeps the CS window paired with the header
    // window instead of staying open until some later successful frame.
    uint8_t payloadTx[TCM_MAX_REPORT];
    __builtin_memset(payloadTx, 0, sizeof(payloadTx));
    const bool marker = headerRx[0] == TCM_MESSAGE_MARKER;
    uint16_t length = 0;
    int verdict = 1;                                 // 1 = no marker (idle)
    if (marker) {
        length = (uint16_t)(headerRx[2] | (headerRx[3] << 8));
        if (length > capacity - TCM_MESSAGE_HEADER || length > sizeof(payloadTx)) {
            verdict = -2;
        } else {
            verdict = 0;
        }
    }
    const uint16_t io = (verdict == 0 && length) ? length : 1;   // one byte still closes the window
    if (geni_spi_transfer(spi, payloadTx, buffer + TCM_MESSAGE_HEADER, io, 0) != 0) {
        return -1;
    }
    if (verdict != 0) {
        return verdict;
    }
    __builtin_memcpy(buffer, headerRx, sizeof(headerRx));
    if (!decode) {
        return 0;
    }
    TcmResult parsed = tcm_message_parse(buffer, TCM_MESSAGE_HEADER + length, &message);
    if (parsed != TCM_OK || !message.is_report || message.code != TCM_REPORT_TOUCH) {
        return 0;
    }
    config_length = tcm_default_report_config(config, TCM_MAX_ENTITIES);
    if (config_length == 0) {
        return -3;
    }
    if (tcm_report_decode(config, config_length, message.payload, message.length, &report) != TCM_OK) {
        return -4;
    }
    publish(report);
    return 0;
}

class M2582Touch : public IOService
{
    OSDeclareDefaultStructors (M2582Touch)

public:
    bool start (IOService *provider) override;
    void stop (IOService *provider) override;

private:
    static void pollLoop (void *argument, wait_result_t waitResult);
    static uint32_t readSE (void *context, uint32_t reg);
    static void writeSE (void *context, uint32_t reg, uint32_t value);
    static uint32_t readQUP (void *context, uint32_t reg);
    static void writeQUP (void *context, uint32_t reg, uint32_t value);
    static void delayUS (void *context, unsigned us);
    bool mapWindow (uint64_t physical, uint64_t bytes, OSSharedPtr<IOMemoryMap> &map, uintptr_t *base);
    bool seClockRunning (void);
    void sendEnableReport (void);

    struct geni_spi fSpi;
    OSSharedPtr<IOMemoryMap> fSeMap;
    OSSharedPtr<IOMemoryMap> fQupMap;
    uint8_t fBuffer[TCM_MESSAGE_HEADER + TCM_MAX_REPORT];
    volatile bool fRunning;
    volatile bool fReportEnabled;
    volatile bool fExited;
    thread_t fThread;
    unsigned fSclkHz;
    unsigned fSpeedHz;
    uint64_t fFrames;
    uint64_t fErrors;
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

// Whether QUPv3_1 SE4 is clocked, from gcc alone. A halted branch means the GENI window at 0xa90000 has no
// clock behind it, and touching it then is the access that hangs the AXI bus on this board.
bool
M2582Touch::seClockRunning (void)
{
    OSSharedPtr<IOMemoryMap> map;
    uintptr_t base = 0;

    if (!mapWindow (kGccBase, kGccBytes, map, &base)) {
        IOLog ("M2582Touch: cannot map gcc to verify the SE clock\n");
        return false;
    }
    uint32_t vote = *(volatile uint32_t *) (base + kGccQuPv3Wrap1S4Vote);
    uint32_t halt = *(volatile uint32_t *) (base + kGccQuPv3Wrap1S4Halt);
    IOLog ("M2582Touch: gcc qupv3_wrap1_s4 vote=%08x (bit26 %u) halt=%08x (bit31 %u)\n", vote,
        (vote & kGccS4VoteBit) ? 1u : 0u, halt, (halt & kGccHaltBit) ? 1u : 0u);
    return (halt & kGccHaltBit) == 0;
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
    fRunning = false;
    fReportEnabled = false;
    fExited = false;
    fThread = THREAD_NULL;
    fFrames = 0;
    fErrors = 0;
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

    // The SE is only touched once gcc says it is clocked. m2582-touch-force=1 is for a boot where the
    // halt bit is being doubted, not for skipping the check routinely.
    unsigned touchForce = 0;
    (void) PE_parse_boot_argn ("m2582-touch-force", &touchForce, sizeof (touchForce));
    if (!seClockRunning ()) {
        if (touchForce != 1) {
            IOLog ("M2582Touch: QUPv3_1 SE4 has no clock (gcc halt bit still set): the firmware has to\n");
            IOLog ("M2582Touch: enable it first. Not reading the GENI window. Use m2582-touch-force=1 to\n");
            IOLog ("M2582Touch: override if the halt bit is the thing being doubted.\n");
            return false;
        }
        IOLog ("M2582Touch: SE clock check failed but m2582-touch-force=1; continuing\n");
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

    __builtin_memset (&fSpi, 0, sizeof (fSpi));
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
    IOLog ("M2582Touch: GENI SE ready, proto=%u fw=%x hwparam=%x\n", fSpi.info.protocol,
        fSpi.info.fw_revision, fSpi.info.hw_param0);

    if (fReportEnabled) {
        sendEnableReport ();
    }

    fRunning = true;
    // Taken before the thread starts: a thread that is never scheduled must not miss its retain.
    retain ();
    if (kernel_thread_start (pollLoop, this, &fThread) != KERN_SUCCESS) {
        fRunning = false;
        fThread = THREAD_NULL;
        release ();
        return false;
    }
    IOLog ("M2582Touch: polling every %u ms\n", kDefaultPollMs);
    return true;
}

// ENABLE_REPORT (0x05) is one of the verified command bytes: 0xa5, code, length little endian, then
// the payload the controller answers in. Kept separate from the poll loop so a probe-only image
// never writes to the controller at all.
void
M2582Touch::sendEnableReport (void)
{
    uint8_t command[TCM_MESSAGE_HEADER];
    command[0] = TCM_MESSAGE_MARKER;
    command[1] = tcm_command_enable_report ();
    command[2] = 0;                     // payload length: the status is the whole answer
    command[3] = 0;
    int result = geni_spi_transfer (&fSpi, command, nullptr, sizeof (command), 1);
    IOLog ("M2582Touch: ENABLE_REPORT sent: %d\n", result);
    if (result != 0) {
        fReportEnabled = false;
    }
}

void
M2582Touch::pollLoop (void *argument, wait_result_t)
{
    M2582Touch *self = (M2582Touch *) argument;

    while (self->fRunning) {
        int result = touchPoll (&self->fSpi, self->fBuffer, sizeof (self->fBuffer), self->fReportEnabled);
        if (result == 0) {
            if (self->fFrames++ == 0) {
                IOLog ("M2582Touch: first message (report=%u)\n", (unsigned) self->fReportEnabled);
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
    if (fThread != THREAD_NULL) {
        for (unsigned spin = 0; spin < 200 && !fExited; spin++) {
            IOSleep (1);
        }
        thread_deallocate (fThread);
        fThread = THREAD_NULL;
    }
    IOService::stop (provider);
}
