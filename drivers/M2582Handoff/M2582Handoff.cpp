// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// M2582Handoff: the kernel side of the firmware -> kernel page (M2582Handoff.h).
//
// The firmware owns SPI4 and the PMIC GLINK context. It samples touch and battery there and seals
// one 4 KiB page; this service reads that page and republishes the content where the rest of the
// system already looks:
//
//   * battery state as properties of this node, so a user-space reader (ioreg) or a later
//     AppleSmartBattery shim can consume it without another transport;
//   * touch samples through the same seqlock globals the SPI transport fills, which is the
//     contract the HID glue reads.
//
// Default off. start() returns false unless the kernel command line carries m2582-handoff=1, so an
// image that ships this module behaves exactly like one that does not: no page is read, no thread
// is started, no property is published.
//
// The page itself is validated as a whole on every poll (magic, version, seqlock parity, ring
// bounds, CRC32). A page that fails any check is dropped; half-written data is never consumed.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>
#include <kern/processor.h>
#include <arm/cpu_topology.h>
#include <machine/machine_routines.h>
#include <vm/vm_kern.h>
#include <sys/param.h>

#include "M2582Handoff.h"

#define kM2582HandoffBootArg   "m2582-handoff"
#define kM2582HandoffRegion    "m2582,handoff-region"
#define kM2582HandoffPollMs    8

// The HID glue reads these globals; a board whose touch transport is not built keeps them at zero.
// Weak so the SPI transport (drivers/M2582Touch) can define them instead without a duplicate
// symbol when both are ever built together.
extern "C" {
volatile uint32_t native_touch_seq __attribute__((weak));
volatile uint32_t native_touch_count __attribute__((weak));
volatile uint32_t native_touch_hid_reports __attribute__((weak));
volatile int native_touch_xs[12] __attribute__((weak));
volatile int native_touch_ys[12] __attribute__((weak));
volatile int native_touch_ids[12] __attribute__((weak));
}

class M2582Handoff : public IOService
{
	OSDeclareDefaultStructors (M2582Handoff)

public:
	bool start (IOService *provider) override;
	void stop (IOService *provider) override;

private:
	static void pollLoop (void *argument, wait_result_t waitResult);
	void publishTouch (const struct m2582_handoff_page *page);
	void publishBattery (const struct m2582_handoff_page *page);

	struct m2582_handoff_page *fPage;
	volatile bool fRunning;
	volatile bool fExited;
	thread_t fThread;
	uint32_t fLastTouchTimestamp;
	uint32_t fBatteryTicks;
	uint64_t fTouchSamples;
};

OSDefineMetaClassAndStructors (M2582Handoff, IOService)

bool
M2582Handoff::start (IOService *provider)
{
	unsigned enabled = 0;

	// Default off: no argument, no page, no service.
	if (!PE_parse_boot_argn (kM2582HandoffBootArg, &enabled, sizeof (enabled)) || enabled != 1) {
		return false;
	}
	if (!IOService::start (provider)) {
		return false;
	}
	fPage = nullptr;
	fRunning = false;
	fExited = false;
	fThread = THREAD_NULL;
	fLastTouchTimestamp = ~0u;   // 0 is the producer's "unset" value; ~0 forces the first publish
	fBatteryTicks = 0;
	fTouchSamples = 0;

	// The firmware advertises the page in the device tree: one 16-byte OSData, { physical, bytes }.
	// Both ends treat it as a raw window, exactly like the GPU addon region.
	IORegistryEntry *chosen = IORegistryEntry::fromPath ("/chosen", gIODTPlane);
	if (chosen == nullptr) {
		IOLog ("M2582Handoff: no /chosen node\n");
		return false;
	}
	OSData *region = OSDynamicCast (OSData, chosen->getProperty (kM2582HandoffRegion));
	if (region == nullptr || region->getLength () != 2 * sizeof (uint64_t)) {
		IOLog ("M2582Handoff: /chosen/%s is missing or not {physical,bytes}\n", kM2582HandoffRegion);
		chosen->release ();
		return false;
	}
	// The property is raw OSData: copy instead of aliasing it, so an unaligned or differently
	// aligned property buffer cannot fault on the load.
	uint64_t words[2] = {0, 0};
	__builtin_memcpy (words, region->getBytesNoCopy (), sizeof (words));
	const uint64_t physical = words[0];
	const uint64_t bytes = words[1];
	chosen->release ();
	if (physical == 0 || (physical & 4095) || bytes < 4096) {
		IOLog ("M2582Handoff: region %llx+%llx is not a page-aligned window\n",
		    (unsigned long long) physical, (unsigned long long) bytes);
		return false;
	}

	fPage = (struct m2582_handoff_page *) ml_static_ptovirt (physical);
	if (fPage == nullptr) {
		IOLog ("M2582Handoff: region %llx is not in the kernel's physical map\n",
		    (unsigned long long) physical);
		return false;
	}
	// Not sealed yet is normal: the firmware may publish the region before its sampler runs. The
	// poll loop picks the page up on the first sealed version.
	if (!m2582_handoff_validate (fPage)) {
		IOLog ("M2582Handoff: page at %llx is advertised but not sealed yet\n",
		    (unsigned long long) physical);
	}
	setProperty ("M2582HandoffPhysical", (unsigned long long) physical, 64);
	setProperty ("M2582HandoffBytes", (unsigned long long) bytes, 64);

	fRunning = true;
	// The reference belongs to the thread but is taken before it starts: a thread that is never
	// scheduled would otherwise miss its own retain and the object could be freed under it.
	retain ();
	if (kernel_thread_start (pollLoop, this, &fThread) != KERN_SUCCESS) {
		fRunning = false;
		fThread = THREAD_NULL;
		release ();
		return false;
	}
	IOLog ("M2582Handoff: consuming %llx+%llx every %d ms\n", (unsigned long long) physical,
	    (unsigned long long) bytes, kM2582HandoffPollMs);
	// One line the bring-up checklist can read back: what the topology parser made of /cpus, and how
	// many processors the machine layer actually registered. A single-CPU boot reports 1/1 here even
	// though the device tree lists all eight cores, which is what a missing or rejected PSCI conduit
	// looks like from the kernel side.
	const ml_topology_info_t *topology = ml_get_topology_info ();
	if (topology != nullptr) {
		IOLog ("M2582Handoff: topology num_cpus=%u boot_cpu=%u\n", topology->num_cpus,
		    (unsigned) ml_get_boot_cpu_number ());
	}
	return true;
}

void
M2582Handoff::pollLoop (void *argument, wait_result_t)
{
	M2582Handoff *self = (M2582Handoff *) argument;

	while (self->fRunning) {
		if (m2582_handoff_validate (self->fPage)) {
			self->publishTouch (self->fPage);
			// Battery changes slowly; one property update per 64 polls keeps the registry quiet.
			if ((self->fBatteryTicks++ & 63u) == 0) {
				self->publishBattery (self->fPage);
			}
		}
		IOSleep (kM2582HandoffPollMs);
	}
	self->fExited = true;
	self->release ();
}

// Publish the newest sample. The producer leaves touch_head just past the sample it wrote, so the
// newest one sits at touch_head - 1. The timestamp de-duplicates the polls that land inside one
// sampling interval, so the seqlock counter advances once per sample, not once per poll.
void
M2582Handoff::publishTouch (const struct m2582_handoff_page *page)
{
	// validate() ran just before this, but the producer may begin a new sample in between. Remember
	// the sequence, sample, then re-read it: an odd or changed value means the sample is in flight.
	const uint32_t seq = page->seq;
	uint32_t head = page->touch_head;

	if ((seq & 1u) || head >= M2582_TOUCH_RING) {
		return;
	}
	const struct m2582_touch_sample *sample =
	    &page->touch[(head + M2582_TOUCH_RING - 1u) % M2582_TOUCH_RING];
	if (sample->timestamp_us == fLastTouchTimestamp) {
		return;
	}
	fLastTouchTimestamp = sample->timestamp_us;

	m2582_handoff_barrier ();
	if (page->seq != seq) {
		return;                 // rewritten while we read: drop this round
	}

	uint32_t count = sample->points;
	if (count > 12u) {
		count = 12u;
	}
	native_touch_seq = native_touch_seq + 1;
	for (uint32_t index = 0; index < count; index++) {
		native_touch_xs[index] = sample->point[index].x;
		native_touch_ys[index] = sample->point[index].y;
		native_touch_ids[index] = sample->point[index].contact_id;
	}
	native_touch_count = count;
	native_touch_hid_reports = native_touch_hid_reports + 1;
	native_touch_seq = native_touch_seq + 1;
	fTouchSamples++;
}

void
M2582Handoff::publishBattery (const struct m2582_handoff_page *page)
{
	const struct m2582_battery_block *battery = &page->battery;
	const struct m2582_thermal_block *thermal = &page->thermal;

	setProperty ("M2582BatteryPresent", (bool) (battery->present != 0));
	setProperty ("M2582BatteryVoltageUV", (unsigned long long) (int64_t) battery->voltage_uv, 64);
	setProperty ("M2582BatteryCurrentUA", (unsigned long long) (uint32_t) battery->current_ua, 32);
	setProperty ("M2582BatterySoCPct", (unsigned long long) (int64_t) battery->soc_pct, 64);
	setProperty ("M2582BatteryTempDeciC", (unsigned long long) (uint32_t) battery->temp_deci_c, 32);
	setProperty ("M2582BatteryChargerOnline", (unsigned long long) battery->charger_online, 64);
	setProperty ("M2582BatteryStatus", (unsigned long long) battery->status, 64);

	// The thermal block is advisory: the firmware owns the policy (JEITA and throttling stay
	// there), and nothing in the kernel reads these values to make decisions.
	setProperty ("M2582ThermalValidMask", (unsigned long long) thermal->valid_mask, 64);
	// A reader without the HID glue (this board ships no consumer yet) can still see that samples
	// are arriving: the counter is what ioreg reports.
	setProperty ("M2582TouchSamples", (unsigned long long) fTouchSamples, 64);
	if (thermal->valid_mask & M2582_THERMAL_CPU) {
		setProperty ("M2582ThermalCPUDeciC", (unsigned long long) (uint32_t) thermal->cpu_deci_c, 32);
	}
	if (thermal->valid_mask & M2582_THERMAL_GPU) {
		setProperty ("M2582ThermalGPUDeciC", (unsigned long long) (uint32_t) thermal->gpu_deci_c, 32);
	}
	if (thermal->valid_mask & M2582_THERMAL_BATTERY) {
		setProperty ("M2582ThermalBatteryDeciC",
		    (unsigned long long) (uint32_t) thermal->battery_deci_c, 32);
	}
	if (thermal->valid_mask & M2582_THERMAL_CHARGER) {
		setProperty ("M2582ThermalChargerDeciC",
		    (unsigned long long) (uint32_t) thermal->charger_deci_c, 32);
	}
}

void
M2582Handoff::stop (IOService *provider)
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
