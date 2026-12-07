// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// IOHIDDevice subclass that feeds iOS 27's IOHIDInterface -> IOHIDEventDriver ->
// backboardd stack from the touch transport's native_touch_* seqlock.
//
// Compiled against OriginalHidDeviceABI.h (generated from hid-device-24A446.json)
// and loaded after com.apple.iokit.IOHIDFamily is registered by M2582HidStarter.
#include "OriginalHidDeviceABI.h"
#include "M2582HidReportDescriptor.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>

extern "C" {
extern volatile uint32_t native_touch_seq;
extern volatile uint32_t native_touch_count;
extern volatile uint32_t native_touch_hid_reports;
extern volatile int native_touch_xs[12];
extern volatile int native_touch_ys[12];
extern volatile int native_touch_ids[12];

IOService *m2582_hid_device_create(void);
uint32_t m2582_hid_abi_base_size(void);
}

#define super IOHIDDevice

class M2582HidDevice : public IOHIDDevice {
    OSDeclareDefaultStructors(M2582HidDevice)

public:
    using IOHIDDevice::getReport;
    using IOHIDDevice::setReport;

    bool handleStart(IOService *provider) override;
    void handleStop(IOService *provider) override;

    OSString *newTransportString() const override;
    OSString *newManufacturerString() const override;
    OSString *newProductString() const override;
    OSNumber *newVendorIDNumber() const override;
    OSNumber *newProductIDNumber() const override;
    OSNumber *newVersionNumber() const override;
    OSNumber *newPrimaryUsageNumber() const override;
    OSNumber *newPrimaryUsagePageNumber() const override;
    OSNumber *newLocationIDNumber() const override;
    OSNumber *newReportIntervalNumber() const override;

    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override;
    IOReturn getReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options) override;
    IOReturn setReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options = 0) override;

private:
    static void pollTimer(OSObject *owner, IOTimerEventSource *sender);
    void pollTouch(void);
    uint16_t scaleCoord(int raw, uint32_t rawMax, uint16_t logicalMax) const;
    IOReturn emitTouchReport(uint8_t contactId, uint8_t tipSwitch, uint16_t x, uint16_t y);
    IOReturn emitCountReport(uint8_t count);

    IOWorkLoop *fWorkLoop;
    IOTimerEventSource *fTimer;
    IOBufferMemoryDescriptor *fTouchBuf;
    IOBufferMemoryDescriptor *fCountBuf;
    uint32_t fPollMs;
    uint32_t fMaxX;
    uint32_t fMaxY;
    uint32_t fLastSeq;
    uint8_t fLastCount;
    uint8_t fActiveMask;
    uint16_t fLastX[kM2582HidMaxContacts];
    uint16_t fLastY[kM2582HidMaxContacts];
    uint64_t fTouchesEmitted;   // input reports actually handed to IOHIDDevice::handleReport
    uint64_t fCountEmitted;     // count reports (the "how many contacts" companion report)
    bool fStopping;
};

OSDefineMetaClassAndStructors(M2582HidDevice, IOHIDDevice)

// Fill a report descriptor without going through writeBytes()'s UPL assertion.
//
// The panic this exists for is writeBytes()'s first line (IOMemoryDescriptor.cpp:2877), and the chain
// starts at *creation*, not in IOHIDFamily: IOBufferMemoryDescriptor::withCapacity() carries
// kIOMemoryAutoPrepare (IOBufferMemoryDescriptor.cpp:194,241,318), so initWithOptions() calls prepare()
// before it returns (IOMemoryDescriptor.cpp:2433-2471). prepare() derives the UPL flag from the
// descriptor's direction (:4459-4475): kIODirectionOut becomes UPL_COPYOUT_FROM, and :4762 turns that into
// kIOMemoryPreparedReadOnly -- which nothing clears, because nobody completes a buffer that was never
// prepared by hand. An Out buffer is therefore read-only from the moment it exists, and the *first*
// writeBytes() asserts. That is why the 2026-12-07 run died on the first synthetic report and why no
// IOHIDFamily prepare() is involved.
//
// Two independent layers follow. The buffers are kIODirectionIn now (an input report flows device ->
// system, which is In, and In leaves uplFlags 0), and this helper prefers the buffer's own memory: XNU's
// own IOHIDDevice::handleReportWithTime() takes exactly that route for an IOBufferMemoryDescriptor
// (IOHIDDevice.cpp:2350-2353). Anything else is refused rather than handed to writeBytes(), which would
// assert again -- a wrong descriptor should fail the report, not panic the kernel.
// Returns the number of bytes written, like writeBytes().
static IOByteCount
writeReportBytes (IOMemoryDescriptor *report, const void *src, IOByteCount length)
{
    if (report == nullptr) {
        return 0;
    }
    IOBufferMemoryDescriptor *bmd = OSDynamicCast (IOBufferMemoryDescriptor, report);
    if (bmd == nullptr) {
        return 0;
    }
    void *dst = bmd->getBytesNoCopy ();
    if (dst == nullptr) {
        return 0;
    }
    if (length > bmd->getLength ()) {
        // Not a short write: the caller compares the result against the wire size, and a truncation
        // reported as success would leave the family parsing whatever the buffer held before.
        return 0;
    }
    __builtin_memcpy (dst, src, (size_t) length);
    return length;
}

static_assert(sizeof(IOHIDDevice) == 0xd0, "IOHIDDevice ABI size mismatch for 24A446");

uint32_t
m2582_hid_abi_base_size(void)
{
    return sizeof(IOHIDDevice);
}

IOService *
m2582_hid_device_create(void)
{
    return new M2582HidDevice;
}

bool
M2582HidDevice::handleStart(IOService *provider)
{
    // One experiment worth having: the only personality in this image that would take a Digitizer touch
    // interface without a usage-pair match is the "HID Fast Path" one, gated on SupportsIOFastPath. It has
    // its own assumptions about report handling, so it stays behind an argument: if a device with this
    // property set makes an IOHIDEventDriver instance appear, that is the cheap way through; if not, the
    // honest path is an IOHIDEventService subclass (Apple's own panels do that).
    unsigned fastPath = 0;
    if (PE_parse_boot_argn("m2582-hid-fastpath", &fastPath, sizeof(fastPath)) && fastPath == 1) {
        setProperty("SupportsIOFastPath", kOSBooleanTrue);
        IOLog("m2582-hid: SupportsIOFastPath set (m2582-hid-fastpath=1)\n");
    }
    if (!super::handleStart(provider)) {
        IOLog("m2582-hid: super::handleStart failed\n");
        return false;
    }

    fPollMs = 8;
    PE_parse_boot_argn("m2582-hid-poll-ms", &fPollMs, sizeof(fPollMs));
    if (fPollMs < 1 || fPollMs > 100) {
        fPollMs = 8;
    }

    fMaxX = kM2582HidCoordinateMaxX;
    PE_parse_boot_argn("m2582-hid-max-x", &fMaxX, sizeof(fMaxX));
    if (fMaxX == 0 || fMaxX > 65535) {
        fMaxX = kM2582HidCoordinateMaxX;
    }

    fMaxY = kM2582HidCoordinateMaxY;
    PE_parse_boot_argn("m2582-hid-max-y", &fMaxY, sizeof(fMaxY));
    if (fMaxY == 0 || fMaxY > 65535) {
        fMaxY = kM2582HidCoordinateMaxY;
    }

    // Wire sizes include the 1-byte report ID because the descriptor defines two report IDs.
    //
    // Direction is kIODirectionIn, not Out, and that is load-bearing at creation time. withCapacity()
    // passes kIOMemoryAutoPrepare, so the descriptor is prepared before withCapacity() returns
    // (IOBufferMemoryDescriptor.cpp:318, IOMemoryDescriptor.cpp:2433-2471); prepare() turns Out into
    // UPL_COPYOUT_FROM (:4460-4462) and hence into kIOMemoryPreparedReadOnly (:4762), which nothing ever
    // clears -- so an Out buffer is read-only from birth and its first writeBytes() asserts (:2877).
    // These carry input reports (device -> system), which is In, and In leaves uplFlags 0.
    fTouchBuf = IOBufferMemoryDescriptor::withCapacity(1 + sizeof(M2582HidTouchReport), kIODirectionIn);
    fCountBuf = IOBufferMemoryDescriptor::withCapacity(1 + sizeof(M2582HidCountReport), kIODirectionIn);
    if (!fTouchBuf || !fCountBuf) {
        IOLog("m2582-hid: cannot allocate report buffers\n");
        OSSafeReleaseNULL(fTouchBuf);
        OSSafeReleaseNULL(fCountBuf);
        super::handleStop(provider);
        return false;
    }

    fWorkLoop = getWorkLoop();
    if (!fWorkLoop) {
        IOLog("m2582-hid: getWorkLoop returned null\n");
        OSSafeReleaseNULL(fTouchBuf);
        OSSafeReleaseNULL(fCountBuf);
        super::handleStop(provider);
        return false;
    }
    fWorkLoop->retain();

    fTimer = IOTimerEventSource::timerEventSource(this, &M2582HidDevice::pollTimer);
    if (!fTimer || fWorkLoop->addEventSource(fTimer) != kIOReturnSuccess) {
        IOLog("m2582-hid: cannot attach poll timer to workLoop\n");
        OSSafeReleaseNULL(fTimer);
        OSSafeReleaseNULL(fWorkLoop);
        OSSafeReleaseNULL(fTouchBuf);
        OSSafeReleaseNULL(fCountBuf);
        super::handleStop(provider);
        return false;
    }

    setProperty(kIOHIDBuiltInKey, kOSBooleanTrue);
    setProperty("DisplayIntegrated", kOSBooleanTrue);
    setProperty(kIOHIDMaxInputReportSizeKey, (uint64_t)(1 + sizeof(M2582HidTouchReport)), 32);

    // Start one sequence behind: the first poll then publishes whatever state the transport already
    // has. That matters for the synthetic tap, which may land before this device starts -- with the
    // naive initialisation that update would look already-consumed and the whole chain would report
    // nothing while the seqlock did move.
    fLastSeq = native_touch_seq - 1u;
    fLastCount = 0;
    fActiveMask = 0;
    fTouchesEmitted = 0;
    fCountEmitted = 0;
    fStopping = false;
    // Userspace-readable state. The registry is the one channel every process can read without a console,
    // so the counters live there as properties and are refreshed as reports go out.
    setProperty("M2582HidTransport", "gpi-or-fifo-seqlock");
    setProperty("M2582HidTouches", (uint64_t) 0, 64);
    setProperty("M2582HidCounts", (uint64_t) 0, 64);

    fTimer->enable();
    fTimer->setTimeoutMS(fPollMs);
    IOLog("m2582-hid: M2582HidDevice started (poll=%ums range=%ux%u -> %ux%u)\n",
          fPollMs, fMaxX, fMaxY, kM2582HidCoordinateMaxX, kM2582HidCoordinateMaxY);
    return true;
}

void
M2582HidDevice::handleStop(IOService *provider)
{
    fStopping = true;
    if (fTimer) {
        fTimer->cancelTimeout();
        fTimer->disable();
        if (fWorkLoop) {
            fWorkLoop->removeEventSource(fTimer);
        }
        OSSafeReleaseNULL(fTimer);
    }
    OSSafeReleaseNULL(fWorkLoop);
    OSSafeReleaseNULL(fTouchBuf);
    OSSafeReleaseNULL(fCountBuf);
    super::handleStop(provider);
}

OSString *
M2582HidDevice::newTransportString() const
{
    return OSString::withCString("SPI");
}

OSString *
M2582HidDevice::newManufacturerString() const
{
    return OSString::withCString("Synaptics");
}

OSString *
M2582HidDevice::newProductString() const
{
    return OSString::withCString("Meizu 22 Touch Screen");
}

OSNumber *
M2582HidDevice::newVendorIDNumber() const
{
    return OSNumber::withNumber(0x06cbULL, 32);
}

OSNumber *
M2582HidDevice::newProductIDNumber() const
{
    return OSNumber::withNumber(0x2582ULL, 32);
}

OSNumber *
M2582HidDevice::newVersionNumber() const
{
    return OSNumber::withNumber(0x0100ULL, 32);
}

OSNumber *
M2582HidDevice::newPrimaryUsagePageNumber() const
{
    return OSNumber::withNumber(0x0dULL, 32);  // Digitizer
}

OSNumber *
M2582HidDevice::newPrimaryUsageNumber() const
{
    return OSNumber::withNumber(0x04ULL, 32);  // Touch Screen
}

OSNumber *
M2582HidDevice::newLocationIDNumber() const
{
    return OSNumber::withNumber(0x00a90000ULL, 32);  // QUPv3 SE4 base
}

OSNumber *
M2582HidDevice::newReportIntervalNumber() const
{
    return OSNumber::withNumber((uint64_t)fPollMs * 1000ULL, 32);
}

IOReturn
M2582HidDevice::newReportDescriptor(IOMemoryDescriptor **descriptor) const
{
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::withBytes(
        kM2582HidReportDescriptor, kM2582HidReportDescriptorLength, kIODirectionNone);
    if (!mem) {
        return kIOReturnNoMemory;
    }
    *descriptor = mem;
    return kIOReturnSuccess;
}

IOReturn
M2582HidDevice::getReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options)
{
    if (!report || reportType != kIOHIDReportTypeInput) {
        return kIOReturnUnsupported;
    }
    uint8_t reportId = (uint8_t)(options & 0xff);
    if (reportId == kM2582HidReportIdCount) {
        uint8_t buf[1 + sizeof(M2582HidCountReport)] = { kM2582HidReportIdCount, fLastCount };
        if (writeReportBytes(report, buf, sizeof(buf)) != sizeof(buf)) {
            return kIOReturnUnderrun;
        }
        return kIOReturnSuccess;
    }
    if (reportId == kM2582HidReportIdTouch) {
        uint8_t buf[1 + sizeof(M2582HidTouchReport)] = { kM2582HidReportIdTouch, 0 };
        if (writeReportBytes(report, buf, sizeof(buf)) != sizeof(buf)) {
            return kIOReturnUnderrun;
        }
        return kIOReturnSuccess;
    }
    return kIOReturnUnsupported;
}

IOReturn
M2582HidDevice::setReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits)
{
    return kIOReturnUnsupported;
}

void
M2582HidDevice::pollTimer(OSObject *owner, IOTimerEventSource *)
{
    M2582HidDevice *self = OSDynamicCast(M2582HidDevice, owner);
    if (!self || self->fStopping) {
        return;
    }
    self->pollTouch();
    if (!self->fStopping && self->fTimer) {
        self->fTimer->setTimeoutMS(self->fPollMs);
    }
}

uint16_t
M2582HidDevice::scaleCoord(int raw, uint32_t rawMax, uint16_t logicalMax) const
{
    if (raw <= 0) {
        return 0;
    }
    uint32_t v = (uint32_t)raw;
    if (rawMax != logicalMax && rawMax > 0) {
        v = (uint32_t)(((uint64_t)v * logicalMax + (rawMax / 2)) / rawMax);
    }
    return (v > logicalMax) ? logicalMax : (uint16_t)v;
}

IOReturn
M2582HidDevice::emitTouchReport(uint8_t contactId, uint8_t tipSwitch, uint16_t x, uint16_t y)
{
    uint8_t wire[1 + sizeof(M2582HidTouchReport)];
    M2582HidTouchReport payload;
    payload.contactId = contactId;
    payload.tipSwitch = tipSwitch;
    payload.x = x;
    payload.y = y;
    wire[0] = kM2582HidReportIdTouch;
    __builtin_memcpy(wire + 1, &payload, sizeof(payload));
    if (writeReportBytes(fTouchBuf, wire, sizeof(wire)) != sizeof(wire)) {
        IOLog("m2582-hid: cannot fill the touch report buffer (%u bytes)\n", (unsigned) sizeof(wire));
        return kIOReturnUnderrun;
    }
    if (fTouchesEmitted < 8u) {
        // Bracketing probe, and it sits *after* the fill on purpose: if it is the last line in a log, the
        // fill succeeded and whatever went wrong happened inside IOHIDFamily's handleReport; if it is
        // missing, the fill (or the caller) is where the run stopped.
        IOLog ("m2582-hid: emit touch id=%u tip=%u (%u,%u) -> IOHIDDevice::handleReport\n",
            contactId, tipSwitch, x, y);
    }
    IOReturn rc = super::handleReport(fTouchBuf, kIOHIDReportTypeInput, 0);
    if (++fTouchesEmitted <= 8u || (fTouchesEmitted % 8u) == 0u) {
        setProperty("M2582HidTouches", fTouchesEmitted, 64);
        setProperty("M2582HidLast", tipSwitch ? "down" : "up");
        setProperty("M2582HidRc", (uint64_t) (uint32_t) rc, 32);
    }
    return rc;
}

IOReturn
M2582HidDevice::emitCountReport(uint8_t count)
{
    uint8_t wire[1 + sizeof(M2582HidCountReport)];
    wire[0] = kM2582HidReportIdCount;
    wire[1] = count;
    if (writeReportBytes(fCountBuf, wire, sizeof(wire)) != sizeof(wire)) {
        IOLog("m2582-hid: cannot fill the count report buffer (%u bytes)\n", (unsigned) sizeof(wire));
        return kIOReturnUnderrun;
    }
    if (fCountEmitted < 8u) {
        // Same bracket as the touch path, so a panic inside the count report's handleReport is
        // distinguishable from one inside ours.
        IOLog ("m2582-hid: emit count=%u -> IOHIDDevice::handleReport\n", (unsigned) count);
    }
    IOReturn rc = super::handleReport(fCountBuf, kIOHIDReportTypeInput, 0);
    if (++fCountEmitted <= 8u || (fCountEmitted % 8u) == 0u) {
        setProperty("M2582HidCounts", fCountEmitted, 64);
        setProperty("M2582HidContacts", (uint64_t) count, 32);
        setProperty("M2582HidRc", (uint64_t) (uint32_t) rc, 32);
    }
    return rc;
}

void
M2582HidDevice::pollTouch(void)
{
    uint32_t count = 0;
    int xs[kM2582HidMaxContacts];
    int ys[kM2582HidMaxContacts];
    int ids[kM2582HidMaxContacts];
    uint32_t seq1 = 0;
    bool stable = false;

    for (unsigned attempt = 0; attempt < 8; attempt++) {
        seq1 = native_touch_seq;
        __asm__ volatile("dmb ishld" : : : "memory");
        if (seq1 & 1u) {
            continue;
        }
        uint32_t rawCount = native_touch_count;
        count = (rawCount > kM2582HidMaxContacts) ? kM2582HidMaxContacts : rawCount;
        for (uint32_t i = 0; i < count; i++) {
            xs[i] = native_touch_xs[i];
            ys[i] = native_touch_ys[i];
            ids[i] = native_touch_ids[i];
        }
        __asm__ volatile("dmb ishld" : : : "memory");
        uint32_t seq2 = native_touch_seq;
        if (seq1 == seq2) {
            stable = true;
            break;
        }
    }

    if (!stable || seq1 == fLastSeq) {
        return;
    }
    fLastSeq = seq1;
    // Publish what the seqlock said, not just what we did with it: "publisher advanced but this device never
    // saw a change" and "nothing advanced at all" are different failures and the counters alone cannot tell
    // them apart.
    setProperty("M2582HidSeq", (uint64_t) seq1, 32);
    setProperty("M2582HidPubs", (uint64_t) native_touch_hid_reports, 64);
    setProperty("M2582HidContactsSeen", (uint64_t) count, 32);

    uint8_t nextMask = 0;
    uint16_t nextX[kM2582HidMaxContacts] = {};
    uint16_t nextY[kM2582HidMaxContacts] = {};
    uint8_t activeCount = 0;

    for (uint32_t i = 0; i < count; i++) {
        int rawId = ids[i];
        uint8_t cid = (rawId >= 0 && rawId < kM2582HidMaxContacts) ? (uint8_t)rawId : (uint8_t)i;
        if (nextMask & (1u << cid)) {
            continue;
        }
        nextMask |= (uint8_t)(1u << cid);
        nextX[cid] = scaleCoord(xs[i], fMaxX, kM2582HidCoordinateMaxX);
        nextY[cid] = scaleCoord(ys[i], fMaxY, kM2582HidCoordinateMaxY);
        activeCount++;
    }

    uint8_t liftedMask = (uint8_t)(fActiveMask & ~nextMask);
    uint8_t emitted = 0;

    for (uint8_t cid = 0; cid < kM2582HidMaxContacts; cid++) {
        if (nextMask & (1u << cid)) {
            fLastX[cid] = nextX[cid];
            fLastY[cid] = nextY[cid];
            emitTouchReport(cid, 1, nextX[cid], nextY[cid]);
            emitted++;
        } else if (liftedMask & (1u << cid)) {
            emitTouchReport(cid, 0, fLastX[cid], fLastY[cid]);
            emitted++;
        }
    }

    if (emitted > 0 || fLastCount != 0 || activeCount != 0) {
        emitCountReport(activeCount);
    }
    fActiveMask = nextMask;
    fLastCount = activeCount;
}
