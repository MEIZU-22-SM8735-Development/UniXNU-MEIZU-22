// SPDX-License-Identifier: BSD-2-Clause-Patent
// Platform callbacks and startup probe for AppleKeyStoreState.
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSData.h>
#include <pexpert/pexpert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" IOService *native_keyevents_allocate(void);

extern "C" {
volatile uint32_t native_keyevents_stage = 0;
volatile uint32_t native_keyevents_status = 0;
volatile uint64_t native_keyevents_service = 0;
volatile uint32_t native_keyevents_refused_opens = 0;
volatile uint32_t native_aks_opens = 0;
volatile uint32_t native_aks_calls = 0;
}

extern "C" bool native_aks_state_enabled(void)
{
    uint32_t enabled = 0;
    return PE_parse_boot_argn("aks", &enabled, sizeof(enabled)) && enabled == 1;
}

extern "C" uint32_t native_aks_lock_state(void)
{
    uint32_t sls = 0;
    PE_parse_boot_argn("aks-sls", &sls, sizeof(sls));
    return sls;
}

extern "C" void native_keyevents_open_refused(void)
{
    const uint32_t count = __atomic_add_fetch(&native_keyevents_refused_opens, 1, __ATOMIC_RELAXED);
    if (count == 1)
        printf("AppleKeyStore: open refused (aks=1 not set)\n");
}

extern "C" void native_aks_opened(void)
{
    const uint32_t count = __atomic_add_fetch(&native_aks_opens, 1, __ATOMIC_RELAXED);
    if (count == 1)
        printf("AppleKeyStore: user client opened (sls=%u)\n", native_aks_lock_state());
}

extern "C" void native_aks_call(uint32_t selector, int32_t result)
{
    (void)selector;
    (void)result;
    __atomic_add_fetch(&native_aks_calls, 1, __ATOMIC_RELAXED);
}

extern "C" size_t native_aks_device_id(uint8_t *out, size_t capacity)
{
    if (!out || !capacity)
        return 0;
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (!chosen)
        return 0;
    size_t written = 0;
    bool nonzero = false;
    OSData *uid = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
    if (uid && uid->getLength() > 0) {
        const size_t n = uid->getLength() < capacity ? uid->getLength() : capacity;
        const auto *bytes = static_cast<const uint8_t *>(uid->getBytesNoCopy());
        memcpy(out, bytes, n);
        for (size_t i = 0; i < n; ++i)
            nonzero |= (out[i] != 0);
        written += n;
    }
    if (written && nonzero && written < capacity) {
        OSData *cid = OSDynamicCast(OSData, chosen->getProperty("chip-id"));
        if (cid && cid->getLength() > 0 && written + cid->getLength() <= capacity) {
            memcpy(out + written, cid->getBytesNoCopy(), cid->getLength());
            written += cid->getLength();
        }
    }
    chosen->release();
    return nonzero ? written : 0;
}

extern "C" void native_keyevents_start(IOService *provider)
{
    if (!provider)
        return;
    native_keyevents_stage = 1;
    if (OSDictionary *matching = IOService::serviceMatching("AppleKeyStore")) {
        OSIterator *it = IOService::getMatchingServices(matching);
        matching->release();
        if (it) {
            OSObject *existing = it->getNextObject();
            it->release();
            if (existing) {
                native_keyevents_stage = 2;
                native_keyevents_status = 1;
                return;
            }
        }
    }
    IOService *aks = native_keyevents_allocate();
    if (!aks) {
        native_keyevents_stage = 3;
        printf("SourceStorage: AppleKeyStore allocation failed\n");
        return;
    }
    if (!aks->init() || !aks->attach(provider) || !aks->start(provider)) {
        aks->release();
        native_keyevents_stage = 4;
        printf("SourceStorage: AppleKeyStore start failed\n");
        return;
    }
    native_keyevents_service = reinterpret_cast<uintptr_t>(aks);
    native_keyevents_stage = 5;
    native_keyevents_status = 1;
    printf("SourceStorage: AppleKeyStore started (aks=%d sls=%u)\n",
           native_aks_state_enabled() ? 1 : 0, native_aks_lock_state());
}
