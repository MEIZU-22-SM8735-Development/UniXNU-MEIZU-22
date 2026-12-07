// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Starter IOService matched on IOResources/IOBSD when XNU_M2582_HID=1.
// Default-off at runtime unless `m2582-hid=1` is present in boot-args: loads
// com.apple.iokit.IOHIDFamily, registers M2582HidDevice (late-bound ABI), and
// publishes a Touch Screen HID device on a clean nub.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
void m2582_hid_device_static_init(void) __asm__("__GLOBAL__sub_I_M2582HidDevice.cpp");
IOService *m2582_hid_device_create(void);
uint32_t m2582_hid_abi_base_size(void);

volatile uint32_t native_touch_seq __attribute__((weak));
volatile uint32_t native_touch_count __attribute__((weak));
volatile uint32_t native_touch_hid_reports __attribute__((weak));
volatile int native_touch_xs[12] __attribute__((weak));
volatile int native_touch_ys[12] __attribute__((weak));
volatile int native_touch_ids[12] __attribute__((weak));
}

class M2582HidStarter : public IOService {
    OSDeclareDefaultStructors(M2582HidStarter)

public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;

private:
    static void starterThread(void *argument, wait_result_t waitResult);
    void bringUp(void);

    IOService *fNub;
    IOService *fHidDevice;
    bool fStarted;
};

OSDefineMetaClassAndStructors(M2582HidStarter, IOService)

bool
M2582HidStarter::start(IOService *provider)
{
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("m2582-hid", &enabled, sizeof(enabled)) || enabled != 1) {
        return false;
    }
    if (fStarted || !IOService::start(provider)) {
        return false;
    }
    fStarted = true;
    retain();

    thread_t thread = THREAD_NULL;
    kern_return_t kr = kernel_thread_start(&M2582HidStarter::starterThread, this, &thread);
    if (kr != KERN_SUCCESS) {
        IOLog("m2582-hid: kernel_thread_start failed 0x%x\n", kr);
        release();
        return false;
    }
    thread_deallocate(thread);
    return true;
}

void
M2582HidStarter::stop(IOService *provider)
{
    if (fHidDevice) {
        if (fNub) {
            fHidDevice->stop(fNub);
            fHidDevice->detach(fNub);
        }
        OSSafeReleaseNULL(fHidDevice);
    }
    if (fNub) {
        fNub->stop(provider);
        fNub->detach(provider);
        OSSafeReleaseNULL(fNub);
    }
    IOService::stop(provider);
}

void
M2582HidStarter::starterThread(void *argument, wait_result_t)
{
    M2582HidStarter *self = (M2582HidStarter *)argument;
    self->bringUp();
    self->release();
}

void
M2582HidStarter::bringUp(void)
{
    OSDictionary *matching = IOService::serviceMatching("IOPlatformExpertDevice");
    IOService *platform = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    OSSafeReleaseNULL(matching);
    IOService *parent = platform ? platform : IOService::getResourceService();
    if (!parent) {
        IOLog("m2582-hid: no parent service available\n");
        OSSafeReleaseNULL(platform);
        return;
    }

    OSReturn status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    IOLog("m2582-hid: OSKextLoadKextWithIdentifier(IOHIDFamily) -> 0x%x\n", status);
    if (status != kOSReturnSuccess) {
        OSSafeReleaseNULL(platform);
        return;
    }

    // The userspace half of the chain only exists if the kexts that build it are in this kernel image:
    // IOHIDInterface is created by IOHIDDevice::start(), and IOHIDEventDriver is the plugin that turns its
    // reports into digitizer events for backboardd. Neither is compiled into this kernel, so ask the class
    // registry -- absent means "no events will ever reach userspace", which is worth knowing before
    // blaming the transport.
    const OSSymbol *baseSym = OSSymbol::withCString("IOHIDDevice");
    const OSMetaClass *baseMeta = baseSym ? OSMetaClass::getMetaClassWithName(baseSym) : nullptr;
    OSSafeReleaseNULL(baseSym);
    uint32_t expectedSize = m2582_hid_abi_base_size();
    if (!baseMeta || baseMeta->getClassSize() != expectedSize) {
        IOLog("m2582-hid: IOHIDDevice ABI size mismatch (runtime=%u built=%u)\n",
              baseMeta ? baseMeta->getClassSize() : 0u, expectedSize);
        OSSafeReleaseNULL(platform);
        return;
    }
    // The slots this archive does not override branch to absolute addresses derived from the pinned
    // kernelcache (original-addresses.S), so they are only valid when the prelinked image carries
    // that same IOHIDFamily at the same rebased offsets. getClassSize() cannot distinguish the two
    // -- a stale collection_slide still reports 0xd0 -- so record the metaclass the registry holds.
    // Do not compare it against a bound symbol here: that would dereference an address this check
    // exists to distrust, and the address of the bound pointer variable is never the class object.
    // A build-time check of native_original_branches is the honest place for this.
    IOLog("m2582-hid: IOHIDDevice metaclass %p size=%u\n", (void *)baseMeta, baseMeta->getClassSize());

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        IOLog("m2582-hid: OSMetaClass::preModLoad failed\n");
        OSSafeReleaseNULL(platform);
        return;
    }
    m2582_hid_device_static_init();
    status = OSMetaClass::postModLoad(handle);
    if (status != kOSReturnSuccess) {
        IOLog("m2582-hid: OSMetaClass::postModLoad failed 0x%x\n", status);
        OSSafeReleaseNULL(platform);
        return;
    }

    IOService *nub = new IOService;
    if (!nub || !nub->init()) {
        IOLog("m2582-hid: nub alloc/init failed\n");
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(platform);
        return;
    }
    nub->setName("M2582TouchHidNub");
    if (!nub->attach(parent) || !nub->start(parent)) {
        IOLog("m2582-hid: nub attach/start failed\n");
        nub->detach(parent);
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(platform);
        return;
    }

    IOService *hid = m2582_hid_device_create();
    if (!hid || !hid->metaCast("IOHIDDevice")) {
        IOLog("m2582-hid: M2582HidDevice alloc or metaCast failed\n");
        OSSafeReleaseNULL(hid);
        nub->stop(parent);
        nub->detach(parent);
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(platform);
        return;
    }

    if (!hid->init() || !hid->attach(nub) || !hid->start(nub)) {
        IOLog("m2582-hid: M2582HidDevice init/attach/start failed\n");
        hid->detach(nub);
        OSSafeReleaseNULL(hid);
        nub->stop(parent);
        nub->detach(parent);
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(platform);
        return;
    }

    fNub = nub;
    fHidDevice = hid;
    IOLog("m2582-hid: M2582HidDevice published on IORegistry (IOHIDDevice -> IOHIDInterface)\n");

    // (d) is a service question, not a class question. IOHIDEventDriver is a codeless kext: its classes live
    // in IOHIDFamily, so asking the class registry always answers "present" once IOHIDFamily started, which
    // says nothing about whether anything will turn our reports into digitizer events. What matters is
    // whether a driver instance appears for the interface, so wait for one and report the verdict.
    OSDictionary *driverMatch = IOService::serviceMatching("IOHIDEventDriver");
    IOService *driver = driverMatch ? IOService::waitForMatchingService(driverMatch, 3000000000ULL) : nullptr;
    // Attach the verdict to *our* interface. Any IOHIDEventDriver instance can satisfy the wait (a keyboard
    // or a sensor elsewhere in the system would), so the provider chain is what makes the answer mean
    // something: the driver's provider should be an IOHIDInterface whose own provider is this device.
    IOService *eventInterface = driver ? driver->getProvider() : nullptr;
    IOService *eventDevice = eventInterface ? eventInterface->getProvider() : nullptr;
    const bool ours = driver != nullptr &&
        ((eventDevice != nullptr && eventDevice == fHidDevice) || eventInterface == fHidDevice);
    if (ours) {
        IOLog("m2582-hid: an IOHIDEventDriver attached to THIS interface -> reports reach a digitizer "
              "driver\n");
        driver->release();
    } else {
        unsigned fastPath = 0;
        const bool fastPathSet = PE_parse_boot_argn("m2582-hid-fastpath", &fastPath, sizeof(fastPath)) &&
            fastPath == 1;
        if (driver != nullptr) {
            IOLog("m2582-hid: an IOHIDEventDriver exists but its provider is not this interface "
                  "(provider=%p); no digitizer driver took our reports (fastpath experiment %s)\n",
                  (void *) eventInterface, fastPathSet ? "was on" : "was off");
            driver->release();
        } else {
            // Neutral wording on purpose: no match within 3 s means "nothing took this interface", which is
            // what both a missing personality and a driver that failed its own start look like from here.
            IOLog("m2582-hid: nothing took our IOHIDInterface within 3 s, so reports stop at IOHIDInterface "
                  "(fastpath experiment %s; see docs/FEATURES.md 3.2.a)\n",
                  fastPathSet ? "was on" : "was off");
        }
    }
    OSSafeReleaseNULL(driverMatch);
    OSSafeReleaseNULL(platform);
}
