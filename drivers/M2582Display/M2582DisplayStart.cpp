/*
 * Start the display stand-ins at the point the kernel's own patch series offers.
 *
 * The cores' offline-component-load patch calls `native_mobile_display_provider_probe()` from bsd_init(),
 * right after vfsinit() and before anything in userspace runs. That is the same place the Xiaomi 15 port
 * starts its two stand-ins from (its platform expert's start(): MiniIOSurfaceStart(this);
 * MiniIOMobileFramebufferStart(this)), and it is late enough for the IORegistry to exist and early enough
 * that launchd cannot have asked for a display yet.
 *
 * The provider is the platform expert: both stand-ins attach their service to it and publish properties
 * there, which is what that port does with `this` (their platform expert) as well.
 *
 * This only runs when CONFIG_XNU_NATIVE_MOBILE_DISPLAY is 1, because that is the config that compiles the
 * call into IOUserClient.cpo (build-xnu-4k-baseline.sh:382). Enabling it here also means the board no longer
 * selects Apple's IOMobileGraphicsFamily/IOSurface components in the prelink, which is what makes these
 * stand-ins possible at all: they define classes with Apple's names.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>

#include "MiniDrivers.h"

extern "C" void native_mobile_display_provider_probe(void)
{
    IOService * platform = IOService::getPlatform();

    if (platform == nullptr) {
        IOLog("M2582Display: no platform expert to start the display stand-ins on\n");
        return;
    }
    IOLog("M2582Display: starting the IOSurface and IOMobileFramebuffer stand-ins on %s\n",
        platform->getName() ? platform->getName() : "?");
    MiniIOSurfaceStart(platform);
    MiniIOMobileFramebufferStart(platform);
}
