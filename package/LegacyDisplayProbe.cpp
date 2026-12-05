// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal Meizu 22 GOP display probe: exposes the firmware framebuffer under
// IOResources / /arm-io/gop-display so NativeLegacyDisplay publishes an
// IOMobileFramebufferLegacy service using pure CPU scanout.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSerialize.h>
#include <mach/kmod.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/proc.h>

extern "C" kmod_info_t g_kernel_kmod_info;
extern "C" void native_legacy_display_static_init(void) __asm__("__GLOBAL__sub_I_NativeLegacyDisplay.cpp");
extern "C" IOService *native_legacy_display_allocate(void);
extern "C" void native_gop_presenter_static_init(void) __asm__("__GLOBAL__sub_I_NativeGOPPresenter.cpp");
extern "C" IOService *native_gop_presenter_create(void);
extern "C" bool native_gop_gpu_offer(IOService *, void *display, IOMemoryDescriptor *, uint64_t stride,
                                     uint32_t width, uint32_t height, uint32_t format);
extern "C" void native_gop_presenter_set_source(IOService *presenter, IOService *nub);
extern "C" const unsigned native_legacy_request_layout[6] __attribute__((weak_import));
extern "C" void m2582_sample_ui_stacks(void) __attribute__((weak_import));

static IOService *pendingLegacyDisplay;
static IOService *activeGOPPresenter, *activeGOPNub, *activeLegacyDisplay;
static IORegistryEntry *unitScaleChosen;
static bool unitScaleAdded, unitRotationAdded;

static void finishUnitScalePolicy(bool keep)
{
    if (unitScaleChosen && !keep) {
        if (unitScaleAdded)
            unitScaleChosen->removeProperty("display-scale");
        if (unitRotationAdded)
            unitScaleChosen->removeProperty("display-rotation");
    }
    OSSafeReleaseNULL(unitScaleChosen);
    unitScaleAdded = false;
    unitRotationAdded = false;
}

static bool publishOrMatchWord(IORegistryEntry *entry, const char *key, uint32_t value, bool &added)
{
    OSObject *previous = entry->getProperty(key);
    if (previous) {
        OSData *data = OSDynamicCast(OSData, previous);
        uint32_t word = 0;
        if (!data || data->getLength() != sizeof(word))
            return false;
        memcpy(&word, data->getBytesNoCopy(), sizeof(word));
        return word == value;
    }
    OSData *data = OSData::withBytes(&value, sizeof(value));
    bool result = data && entry->setProperty(key, data);
    OSSafeReleaseNULL(data);
    added = result;
    return result;
}

extern "C" {
volatile uint32_t native_legacy_stage;
volatile int native_legacy_meta_status = -1;
volatile uint32_t native_legacy_init_result, native_legacy_start_result, native_legacy_probe_match;
volatile uint32_t native_legacy_parent_match, native_legacy_object_size, native_legacy_released;
volatile uint64_t native_legacy_object, native_legacy_nub;
volatile uint32_t native_legacy_guard_slot;
volatile uint64_t native_legacy_guard_object, native_legacy_guard_caller;
volatile int native_legacy_surface_status = -1;
volatile uint32_t native_legacy_surface_found;
volatile uint64_t native_legacy_video_base, native_legacy_video_bytes;
volatile uint64_t native_legacy_gop_map, native_legacy_gop_virtual, native_legacy_gop_physical, native_legacy_gop_bytes;
volatile uint32_t native_legacy_gop_width, native_legacy_gop_height;
volatile uint32_t native_legacy_registration_calls, native_legacy_properties_length;
volatile uint32_t native_legacy_dt_attached;
volatile int native_legacy_unit_scale_status = -1;
volatile uint32_t native_legacy_unit_scale_calls, native_legacy_chosen_scale, native_legacy_chosen_rotation;
volatile uint32_t native_legacy_pm_stage, native_legacy_pm_calls, native_legacy_pm_callbacks, native_legacy_pm_ordinal;
volatile int native_legacy_pm_status = -1;
volatile uint32_t native_legacy_swap_validation_calls, native_legacy_swap_validation_result, native_legacy_swap_validation_reason;
volatile uint64_t native_legacy_swap_request, native_legacy_swap_surface;
volatile uint32_t native_legacy_transfer_calls;
volatile int native_legacy_transfer_status = -1;
volatile uint64_t native_legacy_transfer_bytes, native_legacy_transfer_request;
volatile uint32_t native_legacy_retirement_calls, native_legacy_retired_generation, native_legacy_presented_generation,
    native_legacy_retired_frames;
volatile uint64_t native_legacy_retired_current, native_legacy_retired_pending;
char native_legacy_properties[4096];
volatile uint32_t native_legacy_client_calls, native_legacy_client_type;
volatile int native_legacy_client_pid, native_legacy_client_status = -1;
volatile uint64_t native_legacy_client_task, native_legacy_client_object;
char native_legacy_client_class[64];
volatile uint32_t native_legacy_swap_accepted_count, native_legacy_swap_rejected_count, native_legacy_rej_reason;
volatile uint64_t native_legacy_rej_surfaces[4], native_legacy_rej_surface[7];
volatile uint32_t native_legacy_rej_state[3], native_legacy_rej_options[3], native_legacy_rej_size[2],
    native_legacy_rej_rects[2][4];
char native_legacy_rej_class[32];
volatile uint32_t native_legacy_frame_count;
volatile uint64_t native_legacy_copy_n, native_legacy_copy_last, native_legacy_copy_max, native_legacy_copy_sum,
    native_legacy_copy_bytes_last, native_legacy_copy_bytes_sum;
volatile uint32_t native_legacy_gpu_fallbacks, native_legacy_gpu_last_status;
extern kern_return_t OSKextLoadKextWithIdentifier(const char *);

bool native_legacy_prepare_scanout(void) { return true; }

void native_legacy_pm_observed(unsigned stage, IOReturn status, unsigned long ordinal)
{
    native_legacy_pm_stage = stage;
    native_legacy_pm_status = status;
    native_legacy_pm_ordinal = (uint32_t)ordinal;
    native_legacy_pm_calls = native_legacy_pm_calls + 1;
    if (stage == 3)
        native_legacy_pm_callbacks = native_legacy_pm_callbacks + 1;
}

void native_legacy_surface_rejected(uint64_t width, uint64_t height, uint32_t format, uint32_t planes,
                                    uint64_t stride, uint64_t allocation, uint64_t bytes)
{
    native_legacy_rej_surface[0] = width;
    native_legacy_rej_surface[1] = height;
    native_legacy_rej_surface[2] = format;
    native_legacy_rej_surface[3] = planes;
    native_legacy_rej_surface[4] = stride;
    native_legacy_rej_surface[5] = allocation;
    native_legacy_rej_surface[6] = bytes;
}

void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx, uint64_t miny,
                                  uint64_t maxx, uint64_t maxy)
{
    uint32_t n = native_legacy_frame_count;
    native_legacy_frame_count = n + 1;
    if (n < 16)
        printf("m2582-fb: frame %u kind=%u lit=%llu bbox=(%llu,%llu)-(%llu,%llu)\n",
               n, kind, count, minx, miny, maxx, maxy);
}

void native_legacy_frame_colors_observed(const uint32_t *, const uint64_t *, uint64_t) {}
// Swap stages (1 validated, 2 fence wait, 3 fence passed, 4 flipped, 5 latched, 6 retired, 7 GPU
// offer, 8 blank) and refresh-tick events (0 armed, 1 sent, 2 idle, 3 behind). The counted values
// are the same states the original code records in native_legacy_snap; counting them here keeps the
// port's own report self-contained and independent of the prelinked family's counters.
volatile uint32_t native_legacy_stage_events[9], native_legacy_vsync_events[4];
// The boot-phase text console (drivers/QcomXnuUsbDebug) owns the lower half of the panel and has to
// stop painting once the compositor presents. It exposes the switch itself: that module imports a
// fixed set of kernel symbols, so it cannot read a flag defined in this archive, and the dependency
// already runs this way (this file calls qcom_usb_debug_register_framebuffer).
extern "C" void qcom_usb_debug_screen_off(void) __attribute__((weak_import));
static volatile uint32_t consoleHandedOver;

void native_legacy_swap_stage(unsigned stage)
{
    if (stage < 9)
        native_legacy_stage_events[stage] = native_legacy_stage_events[stage] + 1;
}

void native_legacy_vsync_observed(unsigned event, unsigned)
{
    if (event < 4)
        native_legacy_vsync_events[event] = native_legacy_vsync_events[event] + 1;
}

void native_legacy_swap_validation_observed(bool accepted, unsigned reason, const void *request, const void *surface)
{
    if (accepted) {
        native_legacy_swap_accepted_count = native_legacy_swap_accepted_count + 1;
        // The panel now belongs to the compositor. Two consoles paint over the same pages: XNU's
        // video console (vcputc, which this switch turns off through gc_pause) and the boot-phase
        // text console in QcomUsbScreen.c, which watches the flag below. Leaving either one running
        // overwrites every composited frame with kernel text -- measured on 2026-12-05, where three
        // complete frames reached the GOP and the panel still showed only the log.
        if (!consoleHandedOver) {
            consoleHandedOver = 1;
            initialize_screen(nullptr, kPEDisableScreen);
            if (&qcom_usb_debug_screen_off)
                qcom_usb_debug_screen_off();
            printf("m2582-fb: text console released to the compositor on the first accepted swap\n");
        }
    } else {
        native_legacy_swap_rejected_count = native_legacy_swap_rejected_count + 1;
        native_legacy_rej_reason = reason;
        if (native_legacy_swap_rejected_count <= 8)
            printf("m2582-fb: swap rejected reason=%u req=%p surface=%p\n", reason, request, surface);
    }
    native_legacy_swap_validation_calls = native_legacy_swap_validation_calls + 1;
    native_legacy_swap_validation_result = accepted;
    native_legacy_swap_validation_reason = reason;
    native_legacy_swap_request = (uintptr_t)request;
    native_legacy_swap_surface = (uintptr_t)surface;
}

void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t bytes)
{
    native_legacy_copy_bytes_last = bytes;
    native_legacy_copy_bytes_sum = native_legacy_copy_bytes_sum + bytes;
    native_legacy_copy_n = native_legacy_copy_n + 1;
    native_legacy_copy_last = ticks;
    native_legacy_copy_sum = native_legacy_copy_sum + ticks;
    if (ticks > native_legacy_copy_max)
        native_legacy_copy_max = ticks;
}

__attribute__((noinline)) void native_legacy_transfer_observed(IOReturn status, const void *request, uint64_t bytes)
{
    native_legacy_transfer_calls = native_legacy_transfer_calls + 1;
    native_legacy_transfer_status = status;
    native_legacy_transfer_request = (uintptr_t)request;
    native_legacy_transfer_bytes = bytes;
    if (status != kIOReturnSuccess && native_legacy_transfer_calls <= 8)
        printf("m2582-fb: transfer failed status=0x%08x bytes=%llu\n", (unsigned)status, bytes);
}

// Periodic display counters (m2582-fb-stats=0 turns them off), bounded to 45 lines over 15 minutes.
// From the outside, "the panel never updates" covers three different faults that need opposite
// fixes: the compositor never asks for a swap, it asks and the request is refused, or frames are
// copied and the panel shows something else. Only counters separate them, and a port that reports
// nothing but "transfer failed" has no way to tell them apart.
static void displayStatsThread(void *, wait_result_t)
{
    for (unsigned i = 0; i < 45; i++) {
        IOSleep(20000);
        printf("m2582-fb: stats clients=%u frames=%u sw=%u rej=%u rejreason=%u copies=%llu bytes=%llu "
               "maxticks=%llu fallbacks=%u vsync=%u/%u/%u/%u "
               "stages=%u,%u,%u,%u,%u,%u,%u,%u\n",
               native_legacy_client_calls, native_legacy_frame_count,
               native_legacy_swap_accepted_count, native_legacy_swap_rejected_count, native_legacy_rej_reason,
               native_legacy_copy_n, native_legacy_copy_bytes_sum, native_legacy_copy_max,
               native_legacy_gpu_fallbacks,
               native_legacy_vsync_events[0], native_legacy_vsync_events[1],
               native_legacy_vsync_events[2], native_legacy_vsync_events[3],
               native_legacy_stage_events[1], native_legacy_stage_events[2],
               native_legacy_stage_events[3], native_legacy_stage_events[4],
               native_legacy_stage_events[5], native_legacy_stage_events[6],
               native_legacy_stage_events[7], native_legacy_stage_events[8]);
        uintptr_t disp = (uintptr_t)native_legacy_object;
        if (disp != 0) {
            uint64_t cur = *(const volatile uint64_t *)(disp + 6720);
            uint64_t head = *(const volatile uint64_t *)(disp + 6728);
            uint64_t tail = *(const volatile uint64_t *)(disp + 6736);
            uint64_t vsclients = *(const volatile uint64_t *)(disp + 6840);
            uint32_t stc = *(const volatile uint32_t *)(disp + 0x1c0c);
            uint32_t std_ = *(const volatile uint32_t *)(disp + 0x1c10);
            printf("m2582-fb: state cur=0x%llx head=0x%llx tail=0x%llx vsc=0x%llx st=%u/%u\n",
                   (unsigned long long)cur, (unsigned long long)head, (unsigned long long)tail,
                   (unsigned long long)vsclients, stc, std_);
        }
        if ((i == 2 || i == 4) && &m2582_sample_ui_stacks) {
            m2582_sample_ui_stacks();
        }
    }
}

static void startStatsThread(void)
{
    static bool started;
    if (started)
        return;
    started = true;
    unsigned on = 1;
    PE_parse_boot_argn("m2582-fb-stats", &on, sizeof(on));
    if (!on) {
        printf("m2582-fb: stats disabled by m2582-fb-stats=0\n");
        return;
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(displayStatsThread, nullptr, &thread) != KERN_SUCCESS) {
        printf("m2582-fb: stats thread failed to start\n");
        return;
    }
    thread_deallocate(thread);
}

bool native_legacy_gpu_offer(void *, IOMemoryDescriptor *, uint64_t, uint32_t, uint32_t, uint32_t)
{
    return false;
}

void native_legacy_gpu_fallback_observed(int status)
{
    native_legacy_gpu_last_status = (uint32_t)status;
    native_legacy_gpu_fallbacks = native_legacy_gpu_fallbacks + 1;
}

__attribute__((noinline)) void native_legacy_retirement_observed(IOService *display)
{
    const unsigned char *bytes = reinterpret_cast<const unsigned char *>(display);
    uint64_t current = 0, pending = 0;
    memcpy(&current, bytes + 6720, 8);
    memcpy(&pending, bytes + 6728, 8);
    native_legacy_retired_current = current;
    native_legacy_retired_pending = pending;
    native_legacy_retirement_calls = native_legacy_retirement_calls + 1;
}

void native_legacy_registration_observed(IOService *display)
{
    native_legacy_registration_calls = native_legacy_registration_calls + 1;
    OSSerialize *xml = OSSerialize::withCapacity(2048);
    if (xml && display->serializeProperties(xml)) {
        unsigned size = xml->getLength();
        if (size >= sizeof(native_legacy_properties))
            size = sizeof(native_legacy_properties) - 1;
        memcpy(native_legacy_properties, xml->text(), size);
        native_legacy_properties[size] = 0;
        native_legacy_properties_length = size;
    }
    OSSafeReleaseNULL(xml);
    printf("m2582-fb: IOMobileFramebufferLegacy registered (calls=%u props=%u)\n",
           native_legacy_registration_calls, native_legacy_properties_length);
    for (unsigned pos = 0; pos < native_legacy_properties_length;) {
        char chunk[192];
        unsigned len = native_legacy_properties_length - pos;
        if (len >= sizeof(chunk))
            len = sizeof(chunk) - 1;
        memcpy(chunk, native_legacy_properties + pos, len);
        chunk[len] = 0;
        printf("m2582-fb: props[%u]: %s\n", pos, chunk);
        pos += len;
    }
    startStatsThread();
}

void native_legacy_client_enter(task_t task, uint32_t type)
{
    native_legacy_client_calls = native_legacy_client_calls + 1;
    native_legacy_client_task = (uintptr_t)task;
    native_legacy_client_type = type;
    native_legacy_client_pid = task ? proc_pid((proc_t)get_bsdtask_info(task)) : 0;
}

void native_legacy_client_observed(IOReturn status, IOUserClient *client)
{
    native_legacy_client_status = status;
    native_legacy_client_object = (uintptr_t)client;
    if (client)
        strlcpy(native_legacy_client_class, client->getMetaClass()->getClassName(), sizeof(native_legacy_client_class));
    if (native_legacy_client_calls <= 16 || status)
    {
        // The pid alone does not say whether the compositor is the client. backboardd opening this
        // service is the difference between "the display works and nobody draws" and "the process
        // that draws never started", and the two need opposite fixes.
        char name[64] = {};
        proc_name(native_legacy_client_pid, name, sizeof(name));
        printf("m2582-fb: newUserClient pid=%d name=%s type=%u status=0x%x class=%s\n",
               native_legacy_client_pid, name[0] ? name : "?", native_legacy_client_type,
               (unsigned)status, native_legacy_client_class);
    }
}

__attribute__((noinline)) bool native_legacy_gop_mapping_observed(IOService *object, IOMemoryMap *mapping,
                                                                   uint32_t width, uint32_t height)
{
    if ((uintptr_t)object != native_legacy_object)
        panic("NativeLegacyDisplay: wrong mapping owner");
    native_legacy_gop_map = (uintptr_t)mapping;
    native_legacy_gop_virtual = mapping->getVirtualAddress();
    native_legacy_gop_physical = mapping->getPhysicalAddress();
    native_legacy_gop_bytes = mapping->getLength();
    native_legacy_gop_width = width;
    native_legacy_gop_height = height;
    printf("m2582-fb: GOP mapped %ux%u pa=0x%llx bytes=%llu\n",
           width, height, native_legacy_gop_physical, native_legacy_gop_bytes);

    unsigned enabled = 0;
    PE_parse_boot_argn("offline-legacy-unit-scale", &enabled, sizeof(enabled));
    if (!enabled)
        return true;
    native_legacy_unit_scale_calls = native_legacy_unit_scale_calls + 1;
    native_legacy_unit_scale_status = 1;
    unsigned phase = 0;
    PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
    PE_Video video = {};
    if (enabled < 1 || enabled > 3 || phase != 4 || unitScaleChosen || PE_current_console(&video) ||
        video.v_width != width || video.v_height != height || video.v_rotate ||
        mapping->getPhysicalAddress() != video.v_baseAddr)
        return false;

    unitScaleChosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (!unitScaleChosen ||
        !publishOrMatchWord(unitScaleChosen, "display-scale", enabled, unitScaleAdded) ||
        !publishOrMatchWord(unitScaleChosen, "display-rotation", video.v_rotate, unitRotationAdded)) {
        finishUnitScalePolicy(false);
        return false;
    }
    OSData *scale = OSDynamicCast(OSData, unitScaleChosen->getProperty("display-scale"));
    OSData *rotation = OSDynamicCast(OSData, unitScaleChosen->getProperty("display-rotation"));
    uint32_t actualScale = 0, actualRotation = 0;
    if (!scale || !rotation || scale->getLength() != 4 || rotation->getLength() != 4) {
        finishUnitScalePolicy(false);
        return false;
    }
    memcpy(&actualScale, scale->getBytesNoCopy(), 4);
    memcpy(&actualRotation, rotation->getBytesNoCopy(), 4);
    native_legacy_chosen_scale = actualScale;
    native_legacy_chosen_rotation = actualRotation;
    native_legacy_unit_scale_status = (actualScale == enabled && actualRotation == video.v_rotate) ? 0 : 2;
    if (native_legacy_unit_scale_status) {
        finishUnitScalePolicy(false);
        return false;
    }
    return true;
}

__attribute__((noreturn, noinline)) void native_legacy_backend_guard(unsigned slot, void *object, void *caller)
{
    native_legacy_guard_slot = slot;
    native_legacy_guard_object = (uintptr_t)object;
    native_legacy_guard_caller = (uintptr_t)caller;
    panic("NativeLegacyDisplay: leaf=%u caller=%llx stage=%u PM=%u swap=%u/%u copy=%08x bytes=%llu retire=%u",
          slot, (uint64_t)(uintptr_t)caller, native_legacy_stage, native_legacy_pm_stage,
          native_legacy_swap_validation_result, native_legacy_swap_validation_reason,
          (unsigned)native_legacy_transfer_status, native_legacy_transfer_bytes, native_legacy_retirement_calls);
}

static void reportNotPublished(void)
{
    if (native_legacy_stage == 10)
        return;
    printf("m2582-fb: NOT published: stage=%u meta=%d init=%u surface=%d/%u probe=%u start=%u dt=%u scale=%d\n",
           native_legacy_stage, native_legacy_meta_status, native_legacy_init_result,
           native_legacy_surface_status, native_legacy_surface_found, native_legacy_probe_match,
           native_legacy_start_result, native_legacy_dt_attached, native_legacy_unit_scale_status);
}

void native_legacy_display_probe(void)
{
    if (native_legacy_stage)
        return;
    native_legacy_stage = 1;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        reportNotPublished();
        return;
    }
    native_legacy_display_static_init();
    native_gop_presenter_static_init();
    native_legacy_meta_status = OSMetaClass::postModLoad(handle);
    if (native_legacy_meta_status) {
        reportNotPublished();
        return;
    }
    PE_Video video = {};
    native_legacy_stage = 2;
    if (PE_current_console(&video) || !video.v_baseAddr || !video.v_width || !video.v_height ||
        video.v_depth != 32 || video.v_rotate || video.v_width > 16384 || video.v_height > 16384 ||
        video.v_rowBytes < video.v_width * 4 || video.v_rowBytes > UINT64_MAX / video.v_height) {
        printf("m2582-fb: invalid console video base=0x%lx %lux%lu depth=%lu rot=%u row=%lu\n",
               video.v_baseAddr, video.v_width, video.v_height, video.v_depth,
               (unsigned)video.v_rotate, video.v_rowBytes);
        reportNotPublished();
        return;
    }
    IOService *display = native_legacy_display_allocate();
    native_legacy_object = (uintptr_t)display;
    if (!display) {
        reportNotPublished();
        return;
    }
    native_legacy_object_size = display->getMetaClass()->getClassSize();
    native_legacy_parent_match = (display->metaCast("IOMobileFramebufferLegacy") &&
                                  display->metaCast("IOMobileFramebuffer") &&
                                  display->metaCast("IOService"));
    native_legacy_stage = 3;
    native_legacy_init_result = display->init();
    unsigned phase = 1;
    PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
    if (native_legacy_init_result && (phase == 2 || phase == 3 || phase == 4)) {
        pendingLegacyDisplay = display;
        printf("m2582-fb: early probe OK (%lux%lu @ 0x%lx phase=%u)\n",
               video.v_width, video.v_height, video.v_baseAddr, phase);
        return;
    }
    native_legacy_stage = 7;
    display->release();
    native_legacy_released = 1;
    native_legacy_stage = 8;
    reportNotPublished();
}

void native_legacy_display_late_probe(void)
{
    IOService *display = pendingLegacyDisplay;
    if (!display) {
        reportNotPublished();
        return;
    }
    pendingLegacyDisplay = nullptr;

    native_legacy_surface_status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOSurface");
    OSDictionary *matching = OSDictionary::withCapacity(1);
    {
        const OSObject *names[] = {OSString::withCString("IOCoreSurfaceRoot"), OSString::withCString("IOSurfaceRoot")};
        OSArray *list = (names[0] && names[1]) ? OSArray::withObjects(names, 2) : nullptr;
        if (!matching || !list || !matching->setObject(gIONameMatchKey, list))
            OSSafeReleaseNULL(matching);
        OSSafeReleaseNULL(list);
        for (const OSObject *name : names)
            if (name)
                name->release();
    }
    IOService *surface = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    native_legacy_surface_found = (surface != nullptr);
    OSSafeReleaseNULL(surface);
    OSSafeReleaseNULL(matching);

    PE_Video video = {};
    if (!native_legacy_surface_status && native_legacy_surface_found && !PE_current_console(&video) &&
        video.v_baseAddr && video.v_width && video.v_height && video.v_depth == 32 && !video.v_rotate &&
        video.v_width <= 16384 && video.v_height <= 16384 &&
        video.v_rowBytes >= video.v_width * 4 && video.v_rowBytes <= UINT64_MAX / video.v_height) {
        native_legacy_video_base = video.v_baseAddr;
        native_legacy_video_bytes = video.v_rowBytes * video.v_height;
        native_legacy_stage = 4;

        IOService *nub = new IOService;
        native_legacy_nub = (uintptr_t)nub;
        bool nubAttached = false, nubStarted = false, attached = false, started = false;
        IORegistryEntry *displayTreeParent = nullptr;
        bool dtAttached = false;
        IOService *parent = IOService::getResourceService();
        IODeviceMemory *memory = IODeviceMemory::withRange(video.v_baseAddr, video.v_rowBytes * video.v_height);
        OSArray *ranges = OSArray::withCapacity(1);

        if (nub && memory && ranges && parent && nub->init()) {
            ranges->setObject(memory);
            nub->setDeviceMemory(ranges);
            nub->setName("NativeGOPFramebuffer");
            nubAttached = nub->attach(parent);
            if (nubAttached)
                nubStarted = nub->start(parent);
            if (nubStarted) {
                unsigned phase = 0;
                PE_parse_boot_argn("offline-legacy-phase", &phase, sizeof(phase));
                if (phase == 4) {
                    displayTreeParent = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
                    const char type[] = "display-subsystem";
                    OSData *data = OSData::withBytes(type, sizeof(type));
                    if (displayTreeParent && data && nub->setProperty("device_type", data)) {
                        nub->setName("gop-display", gIODTPlane);
                        dtAttached = nub->attachToParent(displayTreeParent, gIODTPlane);
                    }
                    OSSafeReleaseNULL(data);
                    native_legacy_dt_attached = dtAttached;
                }
                if (phase == 3) {
                    IOService *presenter = native_gop_presenter_create();
                    bool presenterAttached = false;
                    if (presenter && presenter->init() &&
                        (presenterAttached = presenter->attach(nub)) && presenter->start(nub)) {
                        activeGOPPresenter = presenter;
                        activeGOPNub = nub;
                        nub = nullptr;
                        nubAttached = false;
                        nubStarted = false;
                    } else {
                        if (presenterAttached)
                            presenter->detach(nub);
                        OSSafeReleaseNULL(presenter);
                    }
                } else {
                    SInt32 score = 0;
                    native_legacy_probe_match = (phase != 4 || dtAttached) && display->probe(nub, &score) == display;
                    if (native_legacy_probe_match)
                        attached = display->attach(nub);
                    if (attached) {
                        native_legacy_stage = 5;
                        started = display->start(nub);
                        native_legacy_start_result = started;
                    }
                    if (started && phase == 4) {
                        activeLegacyDisplay = display;
                        activeGOPNub = nub;
                        native_legacy_stage = 10;
                        finishUnitScalePolicy(true);
                        OSSafeReleaseNULL(displayTreeParent);
                        printf("m2582-fb: NativeLegacyDisplay started (%lux%lu, pure CPU GOP scanout)\n",
                               video.v_width, video.v_height);
                        return;
                    }
                }
            }
        }
        native_legacy_stage = 6;
        finishUnitScalePolicy(false);
        if (started)
            display->stop(nub);
        if (attached)
            display->detach(nub);
        if (dtAttached)
            nub->detachFromParent(displayTreeParent, gIODTPlane);
        if (nubStarted)
            nub->stop(parent);
        if (nubAttached)
            nub->detach(parent);
        OSSafeReleaseNULL(ranges);
        OSSafeReleaseNULL(memory);
        OSSafeReleaseNULL(nub);
        OSSafeReleaseNULL(displayTreeParent);
    }
    native_legacy_stage = 7;
    display->release();
    native_legacy_released = 1;
    native_legacy_stage = 8;
    reportNotPublished();
}
}
