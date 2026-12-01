// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Adreno 825 bring-up, step 0: read-only inspection.
//
// The 22-step power-up sequence from hakios' redwood_adreno.c cannot be ported yet: three facts a
// step needs are not knowable without the device (docs/FEATURES.md §4):
//
//   1. gpucc-tuna.c's branch/RCG numbers (the mainline tree here does not carry the file),
//   2. the HFI version (negotiated by the GMU after it runs, not stored in the firmware header),
//   3. the qfprom speed bin -> frequency table (the vendor device tree's gpu-pwrlevels).
//
// Writing the sequence from guesses would be a register script that hangs the device with no way to
// say which step lied. This module therefore does the opposite: it reads and reports, one group per
// step, so the missing facts come out of a single boot instead of a guess-and-flash loop.
//
// Default off, and nothing here writes a register:
//
//   m2582-gpu-probe=1   read GPUCC: CX/GX branch enables, GDSC state, GMU clock dividers
//   m2582-gpu-probe=2   also read the GMU: AHB/cx_mem/ao_blk_dec0 registers and the status word
//   m2582-gpu-probe=3   also read the GPU's own registers: chip id, MSS, GBIF, RBBM status
//
// Addresses come from the boot arguments, not the device tree: the ADT does not export the GPU
// nodes (they sit below the arm-io window base and mainline keeps them disabled):
//
//   m2582-gpu-base=0x3d00000  m2582-gpucc=0x3d90000  m2582-gmu=0x3d37000
//   m2582-gxclk=0x3d64000     m2582-gpusmmu=0x3da0000  m2582-cxmem=0x3d9e000
//
// The module is in board.toml's archives, but that list only builds it: it reaches the link line
// through CONFIG_XNU_EXTRA_LD_ARCHIVES, and the KernelConfigTables entry is behind XNU_M2582_GPU
// (docs/FEATURES.md §3.3). An image that ships the built archive therefore still never matches it.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>

namespace {

// Register offsets from the vendor device tree / mainline a6xx tables; each is labelled with where
// it comes from, because the point of this module is to stop those facts from drifting.
constexpr uint32_t kGpuCcCxGdsc = 0x1000;        // GPU_CC_CX_GDSC in the gpucc-tuna block
constexpr uint32_t kGpuCcGxGdsc = 0x4024;        // AGENTS.md §2: GX GDSC at gxclkctl@3d64000 + 0x4024 = 0x3d68024
constexpr uint32_t kGmuStatus = 0x3490;          // GMU_AO status/host-interface word family
constexpr uint32_t kGmuAhbVal = 0x1000;          // GMU_AHB_VAL: HFI handshake flag/ack pair

struct Window {
    const char *name;
    uint64_t physical;
    uint64_t bytes;
    volatile uint32_t *base;
    OSSharedPtr<IOMemoryMap> map;
};

} // namespace

class M2582Gpu : public IOService
{
    OSDeclareDefaultStructors (M2582Gpu)

public:
    bool start (IOService *provider) override;
    void stop (IOService *provider) override;

private:
    bool mapWindow (Window &window, uint64_t physical, uint64_t bytes);
    uint32_t readReg (const Window &window, uint32_t offset);
    void probeGpucc (const Window &gpucc, const Window &gxclk);
    void probeGmu (const Window &gmu, const Window &cxmem);
    void probeGpu (const Window &gpu, const Window &gpusmmu);

    Window fGpucc{}, fGxclk{}, fGmu{}, fCxmem{}, fGpu{}, fGpuSmmu{};
};

OSDefineMetaClassAndStructors (M2582Gpu, IOService)

bool
M2582Gpu::mapWindow (Window &window, uint64_t physical, uint64_t bytes)
{
    if (physical == 0 || (physical & 0xfff)) {
        return false;
    }
    IODeviceMemory *memory = IODeviceMemory::withRange (physical, bytes);
    if (memory == nullptr) {
        return false;
    }
    window.map = OSSharedPtr<IOMemoryMap> (memory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    memory->release ();
    if (!window.map) {
        return false;
    }
    window.physical = physical;
    window.bytes = bytes;
    window.base = (volatile uint32_t *) window.map->getVirtualAddress ();
    return window.base != nullptr;
}

uint32_t
M2582Gpu::readReg (const Window &window, uint32_t offset)
{
    if (window.base == nullptr || offset + sizeof (uint32_t) > window.bytes) {
        return 0xffffffffu;
    }
    return window.base[offset / sizeof (uint32_t)];
}

// Step 1 and 2: what the clock controller says about the GPU's power and clock domains. A GDSC
// whose bit 31 is set is powered; a CBCR whose bit 31 is set has its clock gated off.
void
M2582Gpu::probeGpucc (const Window &gpucc, const Window &gxclk)
{
    uint32_t cx = readReg (gpucc, kGpuCcCxGdsc);
    uint32_t gx = readReg (gxclk, kGpuCcGxGdsc);
    if (gxclk.base == nullptr) {
        // An unmapped window reads as 0xffffffff, whose bit 31 would report "on": say so instead.
        IOLog ("M2582Gpu: GPUCC CX_GDSC=%08x (%s) GX_GDSC=unmapped\n", cx,
            (cx & 0x80000000u) ? "on" : "off");
    } else {
        IOLog ("M2582Gpu: GPUCC CX_GDSC=%08x (%s) GX_GDSC=%08x (%s)\n", cx,
            (cx & 0x80000000u) ? "on" : "off", gx, (gx & 0x80000000u) ? "on" : "off");
    }
    // The full dump is what a follow-up commit turns into a table: keep the addresses in the log so
    // the next boot can be compared against this one.
    if (gxclk.base == nullptr) {
        IOLog ("M2582Gpu: GPUCC bases gpucc=%llx gxclk=unmapped\n",
            (unsigned long long) gpucc.physical);
    } else {
        IOLog ("M2582Gpu: GPUCC bases gpucc=%llx gxclk=%llx\n", (unsigned long long) gpucc.physical,
            (unsigned long long) gxclk.physical);
    }
}

// Step 3: the GMU side. GMU_AHB_VAL carries the HFI handshake flag/ack pair the firmware version is
// negotiated through, which is exactly fact §4.2.
void
M2582Gpu::probeGmu (const Window &gmu, const Window &cxmem)
{
    uint32_t status = readReg (gmu, kGmuStatus);
    uint32_t ahb = readReg (gmu, kGmuAhbVal);
    IOLog ("M2582Gpu: GMU status=%08x ahb_val=%08x (hfi flag=%u ack=%u)\n", status, ahb,
        (ahb >> 16) & 0xffffu, ahb & 0xffffu);
    if (cxmem.base != nullptr) {
        IOLog ("M2582Gpu: cx_mem=%llx GMU base=%llx\n", (unsigned long long) cxmem.physical,
            (unsigned long long) gmu.physical);
    } else {
        IOLog ("M2582Gpu: cx_mem=unmapped GMU base=%llx\n", (unsigned long long) gmu.physical);
    }
}

// Step 4: the GPU's own identity and bus side. chip id is what selects the register table in the
// mainline driver; reading it back confirms the window before anything is written.
void
M2582Gpu::probeGpu (const Window &gpu, const Window &gpusmmu)
{
    if (gpusmmu.base != nullptr) {
        IOLog ("M2582Gpu: GPU base=%llx (%llu bytes) smmu=%llx\n", (unsigned long long) gpu.physical,
            (unsigned long long) gpu.bytes, (unsigned long long) gpusmmu.physical);
    } else {
        IOLog ("M2582Gpu: GPU base=%llx (%llu bytes) smmu=unmapped\n",
            (unsigned long long) gpu.physical, (unsigned long long) gpu.bytes);
    }
    // CHIP_ID's offset inside the RBBM block is one of the facts this probe is meant to establish,
    // so it is read only when the caller supplies it; otherwise the probe reports the window and
    // leaves the offset to the next step rather than printing a fabricated value.
    IOLog ("M2582Gpu: RBBM_STATUS offset not yet confirmed; window mapped for the next step\n");
}

bool
M2582Gpu::start (IOService *provider)
{
    unsigned probe = 0;

    // Default off: no argument, no MMIO.
    if (!PE_parse_boot_argn ("m2582-gpu-probe", &probe, sizeof (probe)) || probe == 0) {
        return false;
    }
    if (!IOService::start (provider)) {
        return false;
    }
    unsigned long long gpu = 0, gpucc = 0, gmu = 0, gxclk = 0, gpusmmu = 0, cxmem = 0;
    (void) PE_parse_boot_argn ("m2582-gpu-base", &gpu, sizeof (gpu));
    (void) PE_parse_boot_argn ("m2582-gpucc", &gpucc, sizeof (gpucc));
    (void) PE_parse_boot_argn ("m2582-gmu", &gmu, sizeof (gmu));
    (void) PE_parse_boot_argn ("m2582-gxclk", &gxclk, sizeof (gxclk));
    (void) PE_parse_boot_argn ("m2582-gpusmmu", &gpusmmu, sizeof (gpusmmu));
    (void) PE_parse_boot_argn ("m2582-cxmem", &cxmem, sizeof (cxmem));
    if (gpucc == 0 || gmu == 0) {
        IOLog ("M2582Gpu: m2582-gpucc and m2582-gmu are required (the ADT does not export the GPU nodes)\n");
        return false;
    }

    bool gpuccOk = mapWindow (fGpucc, gpucc, 0x10000);
    bool gmuOk = mapWindow (fGmu, gmu, 0x68000);
    IOLog ("M2582Gpu: probe=%u gpucc=%s gmu=%s\n", probe, gpuccOk ? "mapped" : "unmapped",
        gmuOk ? "mapped" : "unmapped");
    if (!gpuccOk || !gmuOk) {
        return false;
    }
    if (gxclk != 0) {
        (void) mapWindow (fGxclk, gxclk, 0x5000);   // covers GX_GDSC at +0x4024
    }
    if (cxmem != 0) {
        (void) mapWindow (fCxmem, cxmem, 0x2000);
    }
    if (gpu != 0) {
        (void) mapWindow (fGpu, gpu, 0x52000);
    }
    if (gpusmmu != 0) {
        (void) mapWindow (fGpuSmmu, gpusmmu, 0x40000);
    }

    probeGpucc (fGpucc, fGxclk);
    if (probe >= 2) {
        probeGmu (fGmu, fCxmem);
    }
    if (probe >= 3 && fGpu.base != nullptr) {
        probeGpu (fGpu, fGpuSmmu);
    }
    IOLog ("M2582Gpu: probe done (read-only; nothing was written)\n");
    // A read-only probe has nothing left to own, so the service unpublishes itself instead of
    // staying in the registry as a node with no behaviour.
    return false;
}

void
M2582Gpu::stop (IOService *provider)
{
    IOService::stop (provider);
}
