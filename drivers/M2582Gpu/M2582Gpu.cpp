// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Adreno 825 (SM8735 "tuna") bring-up.
//
// The sequence is hakios' redwood_adreno.c / hakios_dada_gpu.c, which is the only public description
// of how this generation is powered without Linux: phase 1 lights GCC's GPU branches, the CX power
// domain, the GPU's PLL and the clock tree the GMU runs on. Every register below is taken from this
// tree's own sources rather than guessed, and each carries the file it came from:
//
//   GPUCC (0x3d90000)  drivers/clk/qcom/gpucc-tuna.c   -- PLL0 is LUCID_OLE, not SM8750's taycan
//   GCC   (0x100000)   drivers/clk/qcom/gcc-tuna.c     -- the GPU's GPLL0 taps are CBCR branches
//   CX    GDSC         drivers/clk/qcom/gdsc.c         -- enable at 0x9080, STATUS at 0x9094
//   GX    GDSC         drivers/clk/qcom/gxclkctl-kaanapali.c (.gdscr = 0x4024)
//   GMU   registers    Linux's registers/adreno/*.xml via hakios_gen8_regs.h, word numbers
//
// Two facts about this SoC decide the shape of the phase (both are vendor changes in gdsc.c):
//
//   1. The CX domain is sequenced by the RSC, not by the CPU: gdsc_toggle_logic() drops and re-raises
//      the cx.lvl vote because "the ARC regulator's send path skips the RPMh write when the
//      aggregated level has not moved". An XNU without an RSC voter cannot re-trigger it, so phase 1
//      only *requests* the collapse bit and reports what happened instead of waiting for it.
//   2. "The status bit never comes good for this domain on this SoC": the vendor's own wake path
//      enables the rail and goes straight on to the GMU clocks. So a CX status of 0 is not a failure
//      and must not stop the phase -- the clock tree below it is what the next phase needs anyway.
//
// GX is not touched here. gdsc_gx_do_nothing_enable() shows the OS never powers that domain: only its
// vdd_gx rail (an RPMh ARC vote, phase 4) is enabled, and the GMU firmware raises GX itself in reply
// to the "OOB GPU" request. Its status is read at gdscr + 4 (CFG_GDSCR_OFFSET), bit 16.
//
// Default off. Nothing is written unless a boot argument asks for it:
//
//   m2582-gpu=1        report the pre-state, then run phase 1 to the first step that fails
//   m2582-gpu=0        report the pre-state only (read-only; same registers, no writes)
//   m2582-gpu-skip=M   1 GCC branches, 2 the CX request, 4 PLL0, 8 the two RCGs, 16 the GPUCC clocks
//
// The addresses default to this board's own and can be overridden, so a wrong base is a boot argument
// and not a rebuild: m2582-gpu-base / m2582-gpucc / m2582-gcc.
//
// The archive is built by scripts/build-m2582-gpu.py, but that only *builds* it: it reaches the link
// line through CONFIG_XNU_EXTRA_LD_ARCHIVES and the KernelConfigTables entry is behind XNU_M2582_GPU
// (docs/FEATURES.md §3.3). An image that ships the built archive and neither of those behaves exactly
// like one without it.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>

namespace {

// ---- GCC: the GPU's two GPLL0 taps and the two bus clocks (gcc-tuna.c) -----------------------------
constexpr uint32_t kGccGpuGpll0CphCbcr    = 0x71150;   // gcc_gpu_gpll0_cph_clk_src
constexpr uint32_t kGccGpuGpll0DivCphCbcr = 0x71154;   // gcc_gpu_gpll0_div_cph_clk_src
constexpr uint32_t kGccGpuGemnocGfxCbcr   = 0x71010;   // gcc_gpu_gemnoc_gfx_clk
constexpr uint32_t kGccDdrssGpuAxiCbcr    = 0x71158;   // gcc_ddrss_gpu_axi_clk

// ---- GPUCC (gpucc-tuna.c) --------------------------------------------------------------------------
constexpr uint32_t kPll0             = 0x0000;   // CLK_ALPHA_PLL_TYPE_LUCID_OLE register layout
constexpr uint32_t kPllMode          = 0x00;
constexpr uint32_t kPllOpmode        = 0x04;
constexpr uint32_t kPllL             = 0x10;
constexpr uint32_t kPllAlpha         = 0x14;
constexpr uint32_t kPllUserCtl       = 0x18;
constexpr uint32_t kPllUserCtlU      = 0x1c;
constexpr uint32_t kPllConfigCtl     = 0x20;
constexpr uint32_t kPllConfigCtlU    = 0x24;
constexpr uint32_t kPllConfigCtlU1   = 0x28;
constexpr uint32_t kPllTestCtl       = 0x2c;
constexpr uint32_t kPllTestCtlU      = 0x30;
constexpr uint32_t kPllTestCtlU1     = 0x34;
constexpr uint32_t kPllTestCtlU2     = 0x38;

constexpr uint32_t kCxGdscr          = 0x9080;   // gpu_cc_cx_gdsc.gdscr
constexpr uint32_t kCxGdsHwCtrl      = 0x9094;   // ...gds_hw_ctrl: where the status bit is read
constexpr uint32_t kGmuRcgr          = 0x9318;   // gpu_cc_gmu_clk_src (cmd at +0, cfg at +4)
constexpr uint32_t kHubRcgr          = 0x93ec;   // gpu_cc_hub_clk_src

constexpr uint32_t kGpuccAhb         = 0x90bc;   // gpu_cc_ahb_clk, BRANCH_HALT_DELAY
constexpr uint32_t kGpuccCxo         = 0x90e4;   // gpu_cc_cxo_clk, BRANCH_HALT
constexpr uint32_t kGpuccCxGmu       = 0x90d4;   // gpu_cc_cx_gmu_clk, BRANCH_HALT_VOTED
constexpr uint32_t kGpuccHubAon      = 0x93e8;   // gpu_cc_hub_aon_clk
constexpr uint32_t kGpuccHubCxInt    = 0x90e8;   // gpu_cc_hub_cx_int_clk
constexpr uint32_t kGpuccMemnocGfx   = 0x90f4;   // gpu_cc_memnoc_gfx_clk
constexpr uint32_t kGpuccSmmuVote    = 0x7000;   // gpu_cc_hlos1_vote_gpu_smmu_clk

// PLL0's programmed values, gpucc-tuna.c's gpu_cc_pll0_config. l = 0x34 + 0x1555/65536 times the
// 19.2 MHz crystal is 1000 MHz; the even tap the GMU takes is half of that.
constexpr uint32_t kPllLValue        = 0x34u | (0x44u << 16) | (0x44u << 24);   // l, cal_l, ringosc
constexpr uint32_t kPllAlphaValue    = 0x1555;
constexpr uint32_t kPllConfigCtlVal  = 0x20485699;
constexpr uint32_t kPllConfigCtlUVal = 0x00182261;
constexpr uint32_t kPllConfigCtlU1Val = 0x82aa299c;
constexpr uint32_t kPllUserCtlVal    = 0x00000400;
constexpr uint32_t kPllUserCtlUVal   = 0x00000005;
constexpr uint32_t kPllTestCtlVal    = 0x00000000;
constexpr uint32_t kPllTestCtlUVal   = 0x00000003;
constexpr uint32_t kPllTestCtlU1Val  = 0x00009000;
constexpr uint32_t kPllTestCtlU2Val  = 0x00000034;

// gpu_cc_gmu_clk_src: source 2 (PLL0's even tap), pre-divider 1 -> the GMU's 500 MHz.
// gpu_cc_hub_clk_src: source 5 (GPLL0's main output), pre-divider 3 -> the hub's 200 MHz.
// The word also carries CFG_HW_CLK_CTRL (bit 20) because both RCGs declare .hw_clk_ctrl.
constexpr uint32_t kRcgGmuCfg        = (2u << 8) | 1u | (1u << 20);
constexpr uint32_t kRcgHubCfg        = (5u << 8) | 3u | (1u << 20);
constexpr uint32_t kRcgCfgMask       = 0x71fu | (1u << 20);   // [4:0] divider, [10:8] source, bit 20

constexpr uint32_t kPllOutCtrl       = 1u << 0;    // PLL_MODE bit 0
constexpr uint32_t kPllResetN        = 1u << 2;    // PLL_MODE bit 2
constexpr uint32_t kPllLockDet       = 1u << 31;   // PLL_MODE bit 31
constexpr uint32_t kPllOutMask       = 0x7u;       // PLL_USER_CTL [2:0]: main, even, odd
constexpr uint32_t kPllRun           = 0x1;        // PLL_OPMODE

constexpr uint32_t kRcgUpdate        = 1u << 0;    // RCG command register
constexpr uint32_t kCbcrEnable       = 1u << 0;
constexpr uint32_t kCbcrOff          = 1u << 31;

// clk-branch.c decides whether an enabled branch is "running" from the polarity of its halt bit:
// BRANCH_HALT is done when the bit clears, BRANCH_HALT_ENABLE when it sets, and BRANCH_HALT_DELAY /
// BRANCH_HALT_SKIP have no bit to look at. The four GCC GPU clocks and the GPUCC ones below do not all
// share a polarity, so each call says which one it has.
enum HaltCheck {
    kHaltClears,    // BRANCH_HALT / BRANCH_HALT_VOTED: running when bit 31 is 0
    kHaltSets,      // BRANCH_HALT_ENABLE / _VOTED:     running when bit 31 is 1
    kHaltNoCheck,   // BRANCH_HALT_DELAY / _SKIP:       nothing to poll
};

constexpr uint32_t kGdscEnable       = 1u << 0;    // SW_COLLAPSE: 1 asks for power off
constexpr uint32_t kGdscRetainFf     = 1u << 11;
constexpr uint32_t kGdscPowerOn      = 1u << 31;
constexpr uint32_t kGdscPowerUpDone  = 1u << 16;   // CFG_GDSCR completion bit (the GX domain)
constexpr uint32_t kGdscPowerDnDone  = 1u << 15;

// ---- The GPU window: GMU, GX clock controller and cx_misc all live inside it -----------------------
// Upstream's device tree splits them into 0x3d00000+0x52000 (3D core), 0x3d37000+0x68000 (GMU) and
// 0x3d64000+0x6000 (gxclkctl); one mapping of 0xa0000 covers all three, which is what hakios does and
// what makes the word-numbered GMU registers below work with a single base.
constexpr uint32_t kGxGdscr          = 0x68024;   // gxclkctl (0x3d64000) + 0x4024
constexpr uint32_t kGxCfgGdscr       = kGxGdscr + 4;
constexpr uint32_t kGmuAlwaysOnLo    = 0x7e100;   // G8_GMU_ALWAYS_ON_COUNTER_L (word 0x1f840)
constexpr uint32_t kGmuCm3Sysreset   = 0x7e000;   // G8_GMU_CM3_SYSRESET (word 0x1f800)
constexpr uint32_t kGmuCoreFwVersion = 0x74fe0;   // G8_GMU_CORE_FW_VERSION (word 0x1d3f8)

constexpr uint64_t kCrystalHz        = 19200000;  // bi_tcxo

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
    bool mapWindow (Window &window, const char *name, uint64_t physical, uint64_t bytes);
    uint32_t read32 (const Window &window, uint32_t offset);
    void write32 (const Window &window, uint32_t offset, uint32_t value);
    bool waitBits (const Window &window, uint32_t offset, uint32_t mask, uint32_t value, uint32_t us);
    bool clockOn (const Window &window, uint32_t offset, const char *name, HaltCheck check, bool must);
    bool rcgSet (uint32_t command, uint32_t config, const char *name);
    bool pll0On (void);
    void reportState (const char *when);
    bool phasePower (uint32_t skip);

    Window fGcc{}, fGpucc{}, fGpu{};
    uint32_t fPhase{0};
};

OSDefineMetaClassAndStructors (M2582Gpu, IOService)

bool
M2582Gpu::mapWindow (Window &window, const char *name, uint64_t physical, uint64_t bytes)
{
    window.name = name;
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
M2582Gpu::read32 (const Window &window, uint32_t offset)
{
    if (window.base == nullptr || offset + sizeof (uint32_t) > window.bytes) {
        return 0xffffffffu;
    }
    return window.base[offset / sizeof (uint32_t)];
}

void
M2582Gpu::write32 (const Window &window, uint32_t offset, uint32_t value)
{
    if (window.base == nullptr || offset + sizeof (uint32_t) > window.bytes) {
        return;
    }
    window.base[offset / sizeof (uint32_t)] = value;
}

// Poll a register until (value & mask) == expected. Linux waits 1 us per iteration; the same budget is
// used here so a stuck step costs the same as it would upstream.
bool
M2582Gpu::waitBits (const Window &window, uint32_t offset, uint32_t mask, uint32_t value, uint32_t us)
{
    for (uint32_t i = 0; i < us; i++) {
        if ((read32 (window, offset) & mask) == value) {
            return true;
        }
        IODelay (1);
    }
    return (read32 (window, offset) & mask) == value;
}

// A CBCR is running when its enable bit is set and its halt bit says so. BRANCH_HALT_VOTED branches
// keep the halt bit where it was when nobody voted for them, which is why the callers say whether the
// step is required: a non-required one reports and the phase goes on.
bool
M2582Gpu::clockOn (const Window &window, uint32_t offset, const char *name, HaltCheck check, bool must)
{
    uint32_t before = read32 (window, offset);

    write32 (window, offset, before | kCbcrEnable);
    bool running;
    if (check == kHaltNoCheck) {
        IODelay (10);
        running = true;
    } else if (check == kHaltSets) {
        running = waitBits (window, offset, kCbcrOff, kCbcrOff, 200);
    } else {
        running = waitBits (window, offset, kCbcrOff, 0, 200);
    }
    IOLog ("M2582Gpu: %u: %s %s (%08x -> %08x)%s\n", fPhase, name, running ? "on" : "stays halted",
        before, read32 (window, offset), (!running && !must) ? ", not relied on" : "");
    return running || !must;
}

// One RCG: write the source/divider word, then ask the block to latch it and wait for the request to
// clear. Mirror of clk-rcg2.c's __clk_rcg2_configure + update_config.
bool
M2582Gpu::rcgSet (uint32_t command, uint32_t config, const char *name)
{
    uint32_t before = read32 (fGpucc, command + 4);

    write32 (fGpucc, command + 4, (before & ~kRcgCfgMask) | config);
    write32 (fGpucc, command, read32 (fGpucc, command) | kRcgUpdate);
    if (!waitBits (fGpucc, command, kRcgUpdate, 0, 5000)) {
        IOLog ("M2582Gpu: %u: %s does not take its source (cmd %08x cfg %08x -> %08x)\n", fPhase, name,
            read32 (fGpucc, command), before, read32 (fGpucc, command + 4));
        return false;
    }
    IOLog ("M2582Gpu: %u: %s cfg %08x -> %08x\n", fPhase, name, before, read32 (fGpucc, command + 4));
    return true;
}

// PLL0, programmed exactly as clk_lucid_ole_pll_configure() then alpha_pll_lucid_evo_enable() do.
bool
M2582Gpu::pll0On (void)
{
    uint32_t mode = read32 (fGpucc, kPll0 + kPllMode);
    uint32_t opmode = read32 (fGpucc, kPll0 + kPllOpmode);

    if ((opmode & kPllRun) && (mode & kPllOutCtrl)) {
        IOLog ("M2582Gpu: %u: PLL0 runs already (mode %08x opmode %08x)\n", fPhase, mode, opmode);
        return true;
    }

    write32 (fGpucc, kPll0 + kPllL, kPllLValue);
    write32 (fGpucc, kPll0 + kPllAlpha, kPllAlphaValue);
    write32 (fGpucc, kPll0 + kPllConfigCtl, kPllConfigCtlVal);
    write32 (fGpucc, kPll0 + kPllConfigCtlU, kPllConfigCtlUVal);
    write32 (fGpucc, kPll0 + kPllConfigCtlU1, kPllConfigCtlU1Val);
    write32 (fGpucc, kPll0 + kPllUserCtl, kPllUserCtlVal);
    write32 (fGpucc, kPll0 + kPllUserCtlU, kPllUserCtlUVal);
    write32 (fGpucc, kPll0 + kPllTestCtl, kPllTestCtlVal);
    write32 (fGpucc, kPll0 + kPllTestCtlU, kPllTestCtlUVal);
    write32 (fGpucc, kPll0 + kPllTestCtlU1, kPllTestCtlU1Val);
    write32 (fGpucc, kPll0 + kPllTestCtlU2, kPllTestCtlU2Val);

    write32 (fGpucc, kPll0 + kPllMode, read32 (fGpucc, kPll0 + kPllMode) & ~kPllOutCtrl);
    write32 (fGpucc, kPll0 + kPllOpmode, 0);                                        // standby
    write32 (fGpucc, kPll0 + kPllMode, read32 (fGpucc, kPll0 + kPllMode) | kPllResetN);

    // alpha_pll_lucid_evo_enable() opens with the same reset de-assert the configure step has just
    // done, then sets RUN; only the mode change is left to do here.
    write32 (fGpucc, kPll0 + kPllOpmode, kPllRun);
    if (!waitBits (fGpucc, kPll0 + kPllMode, kPllLockDet, kPllLockDet, 1500)) {
        IOLog ("M2582Gpu: %u: PLL0 does not lock (mode %08x opmode %08x)\n", fPhase,
            read32 (fGpucc, kPll0 + kPllMode), read32 (fGpucc, kPll0 + kPllOpmode));
        return false;
    }
    write32 (fGpucc, kPll0 + kPllUserCtl, read32 (fGpucc, kPll0 + kPllUserCtl) | kPllOutMask);
    write32 (fGpucc, kPll0 + kPllMode, read32 (fGpucc, kPll0 + kPllMode) | kPllOutCtrl);
    IOLog ("M2582Gpu: %u: PLL0 locked (mode %08x user %08x L %08x)\n", fPhase,
        read32 (fGpucc, kPll0 + kPllMode), read32 (fGpucc, kPll0 + kPllUserCtl),
        read32 (fGpucc, kPll0 + kPllL));
    return true;
}

// What the GPU's power and clock tree looks like right now. Read only, and it runs before the phase
// touches anything, so the log carries the state XNU was handed.
//
// Only the GMU, gxclkctl and cx_misc offsets inside the window are read: those sit in the block's
// always-on domain, while the 3D core itself (0x3d00000 and up) has an unknown power state at this
// point and is deliberately left alone (AGENTS.md §8 #11 is what an unpowered block costs).
void
M2582Gpu::reportState (const char *when)
{
    uint32_t cx = read32 (fGpucc, kCxGdscr);
    uint32_t cxStatus = read32 (fGpucc, kCxGdsHwCtrl);
    uint32_t gxCfg = read32 (fGpu, kGxCfgGdscr);
    uint32_t counter = read32 (fGpu, kGmuAlwaysOnLo);

    IOLog ("M2582Gpu: %s: CX_GDSCR=%08x (%s requested) CX status=%08x (%s)\n", when, cx,
        (cx & kGdscEnable) ? "off" : "on", cxStatus, (cxStatus & kGdscPowerOn) ? "on" : "off");
    IOLog ("M2582Gpu: %s: GX cfg=%08x (up=%u down=%u)\n", when, gxCfg,
        (gxCfg & kGdscPowerUpDone) ? 1u : 0u, (gxCfg & kGdscPowerDnDone) ? 1u : 0u);
    IOLog ("M2582Gpu: %s: PLL0 mode=%08x opmode=%08x L=%08x\n", when, read32 (fGpucc, kPll0 + kPllMode),
        read32 (fGpucc, kPll0 + kPllOpmode), read32 (fGpucc, kPll0 + kPllL));
    IOLog ("M2582Gpu: %s: rcg gmu=%08x hub=%08x\n", when, read32 (fGpucc, kGmuRcgr + 4),
        read32 (fGpucc, kHubRcgr + 4));
    IOLog ("M2582Gpu: %s: cbcr gpll0=%08x gpll0div=%08x gemnoc=%08x ddraxi=%08x\n", when,
        read32 (fGcc, kGccGpuGpll0CphCbcr), read32 (fGcc, kGccGpuGpll0DivCphCbcr),
        read32 (fGcc, kGccGpuGemnocGfxCbcr), read32 (fGcc, kGccDdrssGpuAxiCbcr));
    IOLog ("M2582Gpu: %s: cbcr ahb=%08x cxo=%08x cx_gmu=%08x hub_aon=%08x hub_cx_int=%08x memnoc=%08x smmu=%08x\n",
        when, read32 (fGpucc, kGpuccAhb), read32 (fGpucc, kGpuccCxo), read32 (fGpucc, kGpuccCxGmu),
        read32 (fGpucc, kGpuccHubAon), read32 (fGpucc, kGpuccHubCxInt), read32 (fGpucc, kGpuccMemnocGfx),
        read32 (fGpucc, kGpuccSmmuVote));
    IOLog ("M2582Gpu: %s: gmu sysreset=%08x fw=%08x counter=%u\n", when,
        read32 (fGpu, kGmuCm3Sysreset), read32 (fGpu, kGmuCoreFwVersion), counter);
}

// Phase 1. Each skip bit exists for the same reason hakios has one: when a step upsets something else
// on the board, the way to find out which is to leave it out and boot again.
bool
M2582Gpu::phasePower (uint32_t skip)
{
    uint32_t before, after;

    fPhase = 1;
    if (skip != 0) {
        IOLog ("M2582Gpu: 1: skipping %#x of this phase\n", skip);
    }

    // GCC first: the hub clock's parent is GPLL0, and that tap is a clock branch on this SoC (SM8750
    // reaches it through the APCS vote register instead).
    IOLog ("M2582Gpu: 1: GCC: the GPU's GPLL0 taps and bus clocks\n");
    if (!(skip & 1)) {
        if (!clockOn (fGcc, kGccGpuGpll0CphCbcr, "gcc gpu_gpll0_cph", kHaltSets, true) ||
            !clockOn (fGcc, kGccGpuGpll0DivCphCbcr, "gcc gpu_gpll0_div_cph", kHaltSets, false) ||
            !clockOn (fGcc, kGccGpuGemnocGfxCbcr, "gcc gpu_gemnoc_gfx", kHaltClears, false) ||
            !clockOn (fGcc, kGccDdrssGpuAxiCbcr, "gcc ddrss_gpu_axi", kHaltNoCheck, false)) {
            return false;
        }
    }

    // The CX request. Do not wait for the status bit: on this SoC it does not come good for this
    // domain, and the vendor's wake path does not wait for it either.
    IOLog ("M2582Gpu: 1: CX power request (GDSCR %08x, status %08x)\n", read32 (fGpucc, kCxGdscr),
        read32 (fGpucc, kCxGdsHwCtrl));
    if (!(skip & 2)) {
        write32 (fGpucc, kCxGdscr,
            (read32 (fGpucc, kCxGdscr) | kGdscRetainFf) & ~kGdscEnable);
        IODelay (50);
        (void) waitBits (fGpucc, kCxGdsHwCtrl, kGdscPowerOn, kGdscPowerOn, 10000);
        IOLog ("M2582Gpu: 1: CX after request: GDSCR %08x status %08x\n", read32 (fGpucc, kCxGdscr),
            read32 (fGpucc, kCxGdsHwCtrl));
    }

    // GX must be off here. If it is already up, an earlier kernel left it and starting over the top of
    // a live domain is what hangs the bus.
    if (read32 (fGpu, kGxCfgGdscr) & kGdscPowerUpDone) {
        IOLog ("M2582Gpu: 1: THE 3D CORE HAS POWER ALREADY (gx cfg %08x): not starting over it\n",
            read32 (fGpu, kGxCfgGdscr));
        return false;
    }

    IOLog ("M2582Gpu: 1: PLL0 for the GMU's 500 MHz\n");
    if (!(skip & 4) && !pll0On ()) {
        return false;
    }

    IOLog ("M2582Gpu: 1: GMU clock from PLL0's even tap, hub clock from GPLL0\n");
    if (!(skip & 8)) {
        if (!rcgSet (kGmuRcgr, kRcgGmuCfg, "gmu_clk_src") ||
            !rcgSet (kHubRcgr, kRcgHubCfg, "hub_clk_src")) {
            return false;
        }
    }

    IOLog ("M2582Gpu: 1: GPUCC clocks\n");
    if (!(skip & 16)) {
        if (!clockOn (fGpucc, kGpuccAhb, "ahb", kHaltNoCheck, false) ||
            !clockOn (fGpucc, kGpuccCxo, "cxo", kHaltClears, true) ||
            !clockOn (fGpucc, kGpuccHubAon, "hub_aon", kHaltClears, true) ||
            !clockOn (fGpucc, kGpuccHubCxInt, "hub_cx_int", kHaltClears, true) ||
            !clockOn (fGpucc, kGpuccCxGmu, "cx_gmu", kHaltClears, true) ||
            !clockOn (fGpucc, kGpuccMemnocGfx, "memnoc_gfx", kHaltClears, false)) {
            return false;
        }
        // The SMMU's vote branch needs AHB, which is why it comes after the list above.
        (void) clockOn (fGpucc, kGpuccSmmuVote, "smmu vote", kHaltClears, false);
    }

    // The crystal counter is the phase's proof: it only runs once the GMU's always-on domain has its
    // clock. 100 ms of a 19.2 MHz counter is 1,920,000 ticks; the log says what it actually saw.
    before = read32 (fGpu, kGmuAlwaysOnLo);
    IODelay (100000);
    after = read32 (fGpu, kGmuAlwaysOnLo);
    IOLog ("M2582Gpu: 1: GMU crystal counter %u -> %u (%u ticks in 100 ms, %u expected)\n", before,
        after, after - before, (uint32_t) (kCrystalHz / 10));
    return true;
}

bool
M2582Gpu::start (IOService *provider)
{
    unsigned phase = 0;
    uint32_t skip = 0;
    unsigned long long gpu = 0, gpucc = 0, gcc = 0;

    // Default off: no argument, no MMIO at all.
    if (!PE_parse_boot_argn ("m2582-gpu", &phase, sizeof (phase))) {
        return false;
    }
    if (!IOService::start (provider)) {
        return false;
    }

    (void) PE_parse_boot_argn ("m2582-gpu-base", &gpu, sizeof (gpu));
    (void) PE_parse_boot_argn ("m2582-gpucc", &gpucc, sizeof (gpucc));
    (void) PE_parse_boot_argn ("m2582-gpu-gcc", &gcc, sizeof (gcc));
    (void) PE_parse_boot_argn ("m2582-gpu-skip", &skip, sizeof (skip));
    if (gpu == 0) {
        gpu = 0x3d00000;
    }
    if (gpucc == 0) {
        gpucc = 0x3d90000;
    }
    if (gcc == 0) {
        gcc = 0x100000;
    }

    bool gpuOk = mapWindow (fGpu, "gpu", gpu, 0xa0000);
    bool gpuccOk = mapWindow (fGpucc, "gpucc", gpucc, 0x9800);
    bool gccOk = mapWindow (fGcc, "gcc", gcc, 0x80000);
    IOLog ("M2582Gpu: phase=%u gpu=%s gpucc=%s gcc=%s\n", phase, gpuOk ? "mapped" : "unmapped",
        gpuccOk ? "mapped" : "unmapped", gccOk ? "mapped" : "unmapped");
    if (!gpuOk || !gpuccOk || !gccOk) {
        return false;
    }

    reportState ("before");
    if (phase == 0) {
        IOLog ("M2582Gpu: read-only report done; nothing was written\n");
        return false;
    }

    bool ok = phasePower (skip);
    reportState ("after");
    IOLog ("M2582Gpu: %s\n", ok ? "phase 1 done" : "phase 1 stopped at the step above");
    // Nothing owns the GPU yet, so the service unpublishes itself instead of staying in the registry
    // as a node with no behaviour.
    return false;
}

void
M2582Gpu::stop (IOService *provider)
{
    IOService::stop (provider);
}
