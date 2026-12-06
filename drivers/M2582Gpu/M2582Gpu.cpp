// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Adreno 825 (SM8735 "tuna") bring-up, phase 1: the GPU's clocks and its PLL.
//
// The sequence follows hakios' redwood_adreno.c / hakios_dada_gpu.c, which is the only public
// description of how this generation is powered without Linux, but every register, value and halt
// polarity below is taken from this tree's own Linux drivers instead of from that port, because the
// two SoCs disagree in the places that matter:
//
//   GPUCC (0x3d90000)  drivers/clk/qcom/gpucc-tuna.c    PLL0 is LUCID_OLE, not SM8750's taycan
//   GCC   (0x100000)   drivers/clk/qcom/gcc-tuna.c      the GPU's GPLL0 taps are CBCR branches
//   branches           drivers/clk/qcom/clk-branch.c    a halt bit's polarity is not universal
//   RCGs               drivers/clk/qcom/clk-rcg.h        F()'s divider argument is 2*h-1
//   PLL                drivers/clk/qcom/clk-alpha-pll.c  lucid_ole configure, then lucid_evo enable
//   CX domain          drivers/clk/qcom/gdsc.c           enable in 0x9080, status in 0x9094
//   GX domain          drivers/clk/qcom/gxclkctl-kaanapali.c
//   GMU registers      drivers/gpu/drm/msm/registers/adreno/a6xx_gmu.xml (the A8XX- rows)
//
// What this phase deliberately does NOT do is power the CX domain on. Two facts decide that:
//
//   1. The CX domain is sequenced by the RSC, not by the CPU. gdsc_toggle_logic() first enables the
//      cx.lvl rail (regulator_enable + icc_set_bw) and only then writes the collapse bit; if the rail
//      vote fails it returns without touching the bit at all. An XNU with no RPMh/ARC voter cannot
//      supply that vote, so its write to the bit would be the one thing that "cannot come back up"
//      (gpucc-tuna.c: without the supply "this domain cannot come back up").
//   2. The GPU, the GMU and gxclkctl are all children of that domain (meizu-m2582.dts power-domains:
//      "cx", "gmu", "gx"), so nothing in their windows is readable until it is up.
//
// So this module *checks* CX and refuses to program anything below it when the check fails. If the
// firmware left CX up, the clock tree can be lit and the phase proves it with the GMU's 19.2 MHz
// always-on counter. If it did not, the log says so and names the missing piece, which is the answer
// the next commit needs.
//
// Every write is tracked with the value it replaced, and a failed phase walks that list backwards, so
// an abort cannot leave a half-lit clock tree behind for the rest of the boot.
//
// Boot arguments, all off unless given:
//
//   m2582-gpu=1        report the state, then run phase 1 to the first step that fails
//   m2582-gpu=0        report GCC, GPUCC and the command DB. It makes exactly one write --
//                      gcc_gpu_cfg_ahb_clk, the interface clock GPUCC is read through, which gcc-tuna.c
//                      forces on at probe for the same reason -- and does not sample the GMU/gxclkctl
//                      windows, whose access clock (GPU_CC_AHB_CLK) only phase 1 enables
//   m2582-gpu-keep=1   keep what phase 1 lit. The default hands the block back, because nothing in
//                      XNU owns these clocks: a later Linux boot would reprogram PLL0 anyway, but it
//                      would find GPUCC branches already enabled that its own framework believes are
//                      off, and no boot here has been shown to clear GPUCC state without a power cycle
//   m2582-gpu-skip=M   1 omit the GCC block (and stop before the clock sources), 2 stop before the CX
//                      check, 4 stop before PLL0, 8 stop before the RCGs, 16 stop before the rest of
//                      the GPUCC clocks
//   m2582-gpu-strict-cx=1   require the status register to agree with the GDSCR before believing
//                      the CX domain is up (the default trusts the GDSCR, which is the only bit the
//                      Linux code does not itself disown)
//   m2582-gpu-cmddb=0  skip the read-only AOP command-DB scan (it runs by default: it is RAM)
//   m2582-gpu-rsc=0    skip the read-only APSS RSC probe (also on by default). It reports the
//                      controller version, the TCS count and every TCS's control/status word, so
//                      the TCS that would carry a cx.lvl vote is derived from measured state before
//                      anything is written to the block that stalls the board when a vote is refused
//   m2582-gpu-vote=L   issue one cx.lvl vote at level L (hex or decimal, one of the values the command-DB
//                      scan prints), and then request the CX domain -- clearing SW_COLLAPSE is only a
//                      backed request once this kernel holds the rail. Off by default: this is the only
//                      write in the module aimed at a block whose refusal resets the phone
//   m2582-gpu-vote-gfx=L  the same for gfx.lvl, which the board's device tree says the GMU's clock HAL
//                      needs (without it GMU_PWR_CLK_STATUS reads 3 and the firmware gives up)
//   m2582-gpu-force-base=1  accept a window base that is not this board's
//
// Every argument is validated: an unparsable value is refused rather than read as a number, and a
// window base that is not this board's is refused unless it is asked for explicitly.
//
// The archive is built by scripts/build-m2582-gpu.py, and that only *builds* it: it reaches the link
// line through CONFIG_XNU_EXTRA_LD_ARCHIVES and the KernelConfigTables entry is behind XNU_M2582_GPU
// (docs/FEATURES.md §3.3).
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>

namespace {

// ---- this board's windows (tuna.dtsi, and the live device tree for the command DB) ----------------
constexpr uint64_t kGccBase     = 0x100000;    // gcc: clock-controller@100000, 0x80000
constexpr uint64_t kGpuccBase   = 0x3d90000;   // gpucc: clock-controller@3d90000, 0x9800
constexpr uint64_t kGmuBase     = 0x3d37000;   // gmu: gmu@3d37000, 0x68000
constexpr uint64_t kGxClkBase   = 0x3d64000;   // gxclkctl: clock-controller@3d64000, 0x6000
constexpr uint64_t kCmdDbBase   = 0x81c60000;  // aop_cmd_db_region@81c60000, 0x20000, no-map

// The APSS RSC's drv@2, which is the channel the AP uses for active-only votes
// (live device tree: apps_rsc@17a00000, drv@2 with qcom,tcs-offset 0xd00 and qcom,tcs-distance 0x2a0).
// Reading it is how the next step is de-risked: the RSC is the block that stalls the board when a vote is
// refused, so its version, TCS count and per-TCS state are measured before anything is written.
constexpr uint64_t kRscBase     = 0x17a20000;
constexpr uint32_t kRscBytes    = 0x10000;
constexpr uint32_t kRscTcsOff   = 0xd00;
constexpr uint32_t kRscTcsStride = 0x2a0;
constexpr uint32_t kRscId       = 0x00;    // RSC_DRV_ID: major in bits 16..23, minor in 8..15
constexpr uint32_t kRscPrtnChld = 0x0c;    // DRV_PRNT_CHLD_CONFIG: TCS count and commands per TCS
constexpr uint32_t kRscNumTcsShift = 6;    // per drv id, 6 bits
constexpr uint32_t kRscNcptShift   = 27;   // 5 bits
// Register offsets inside a TCS, as rpmh-rsc.c lays them out for a version >= 3 controller.
constexpr uint32_t kRscV3Control   = 0x24;
constexpr uint32_t kRscV3Status    = 0x28;
constexpr uint32_t kRscV3CmdEnable = 0x2c;
constexpr uint32_t kRscV2Control   = 0x14;
constexpr uint32_t kRscV2Status    = 0x18;
constexpr uint32_t kRscV2CmdEnable = 0x1c;
// The command registers inside a TCS, again per layout (rpmh-rsc.c's two tables).
constexpr uint32_t kRscV3CmdMsgId  = 0x34;
constexpr uint32_t kRscV3CmdAddr   = 0x38;
constexpr uint32_t kRscV3CmdData   = 0x3c;
constexpr uint32_t kRscV3CmdStatus = 0x40;
constexpr uint32_t kRscV3CmdRespData = 0x44;
constexpr uint32_t kRscV2CmdMsgId  = 0x30;
constexpr uint32_t kRscV2CmdAddr   = 0x34;
constexpr uint32_t kRscV2CmdData   = 0x38;
constexpr uint32_t kRscV2CmdStatus = 0x3c;
constexpr uint32_t kRscV2CmdRespData = 0x40;
// CMD_MSGID_LEN (8 bytes) | CMD_MSGID_WRITE | CMD_MSGID_RESP_REQ, as rpmh-rsc.c builds it for a request
// that wants a completion.
constexpr uint32_t kRscMsgIdWriteAck = 8u | (1u << 8) | (1u << 16);
constexpr uint32_t kRscCmdStatusIssued = 1u << 8;
constexpr uint32_t kRscCmdStatusComplete = 1u << 16;
// The ACTIVE group's first TCS. rpmh_probe_tcs_config() walks the DT's (type, count) pairs in order and
// hands out ids to every non-CONTROL group with a non-zero count, so the id depends on pair order. This
// board's rsc node (tuna.dtsi) is <ACTIVE_TCS 3> <SLEEP_TCS 2> <WAKE_TCS 2> <CONTROL_TCS 0>, so ACTIVE
// is 0..2. The probe prints every TCS's words, and the vote refuses if the id it would use is past the
// count the controller reports, so a wrong ordering shows up as a refusal rather than a stray write.
constexpr uint32_t kRscActiveTcs   = 0;
// DRV_PRNT_CHLD_CONFIG carries one 6-bit TCS count per DRV; this module talks to drv 2.
constexpr uint32_t kRscDrvId       = 2;
constexpr uint32_t kRscAmcEnable   = 1u << 16;
constexpr uint32_t kRscAmcTrigger  = 1u << 24;
constexpr uint32_t kRscMaxTcs      = 8;    // per drv; mainline's MAX_TCS_PER_TYPE bound

constexpr uint32_t kGccBytes    = 0x80000;
constexpr uint32_t kGpuccBytes  = 0x9800;
constexpr uint32_t kGmuBytes    = 0x68000;
constexpr uint32_t kGxClkBytes  = 0x6000;
constexpr uint32_t kCmdDbBytes  = 0x20000;

// ---- GCC: the GPU's two GPLL0 taps and the bus clocks (gcc-tuna.c) ---------------------------------
constexpr uint32_t kGccGpuCfgAhbCbcr      = 0x71004;   // gcc_gpu_cfg_ahb_clk, forced on by gcc-tuna probe
constexpr uint32_t kGccGpuGemnocGfxCbcr   = 0x71010;   // gcc_gpu_gemnoc_gfx_clk
constexpr uint32_t kGccGpuGpll0CphCbcr    = 0x71150;   // gcc_gpu_gpll0_cph_clk_src
constexpr uint32_t kGccGpuGpll0DivCphCbcr = 0x71154;   // gcc_gpu_gpll0_div_cph_clk_src
constexpr uint32_t kGccDdrssGpuAxiCbcr    = 0x71158;   // gcc_ddrss_gpu_axi_clk

// ---- GPUCC: PLL0 (gpucc-tuna.c), LUCID_OLE layout (clk-alpha-pll.c) ---------------------------------
constexpr uint32_t kPllMode          = 0x00;
constexpr uint32_t kPllOpmode        = 0x04;
constexpr uint32_t kPllL             = 0x10;
constexpr uint32_t kPllAlpha         = 0x14;
constexpr uint32_t kPllUserCtl       = 0x18;
constexpr uint32_t kPllUserCtlU      = 0x1c;
constexpr uint32_t kPllConfigCtl     = 0x20;
constexpr uint32_t kPllConfigCtlU    = 0x24;
constexpr uint32_t kPllConfigCtlU1   = 0x28;
constexpr uint32_t kPllTestCtlU      = 0x30;
constexpr uint32_t kPllTestCtlU1     = 0x34;
constexpr uint32_t kPllTestCtlU2     = 0x38;

constexpr uint32_t kCxGdscr          = 0x9080;   // gpu_cc_cx_gdsc.gdscr: SW_COLLAPSE and RETAIN_FF
constexpr uint32_t kCxGdsHwCtrl      = 0x9094;   // ...gds_hw_ctrl: where gdsc.c reads the status
constexpr uint32_t kGmuRcgr          = 0x9318;   // gpu_cc_gmu_clk_src: command at +0, config at +4
constexpr uint32_t kHubRcgr          = 0x93ec;   // gpu_cc_hub_clk_src

constexpr uint32_t kGpuccAhb         = 0x90bc;   // gpu_cc_ahb_clk (BRANCH_HALT_DELAY; RAZ on tuna even when active)
constexpr uint32_t kGpuccDemet       = 0x9010;   // gpu_cc_demet_clk
constexpr uint32_t kGpuccCxGmu       = 0x90d4;   // gpu_cc_cx_gmu_clk
constexpr uint32_t kGpuccGxGmu       = 0x9060;   // gpu_cc_gx_gmu_clk (the GX-side consumer of the same source)
constexpr uint32_t kGpuccCxo         = 0x90e4;   // gpu_cc_cxo_clk
constexpr uint32_t kGpuccHubCxInt    = 0x90e8;   // gpu_cc_hub_cx_int_clk
constexpr uint32_t kGpuccSmmuVote    = 0x7000;   // gpu_cc_hlos1_vote_gpu_smmu_clk
// Five always-on branches set unconditionally by gpucc-tuna.c probe():
constexpr uint32_t kGpuccRsccXoAon   = 0x9004;   // gpu_cc_rscc_xo_aon_clk
constexpr uint32_t kGpuccCxoAon      = 0x9008;   // gpu_cc_cxo_aon_clk
constexpr uint32_t kGpuccSleep       = 0x90cc;   // gpu_cc_sleep_clk
constexpr uint32_t kGpuccCb          = 0x93a4;   // gpu_cc_cb_clk
constexpr uint32_t kGpuccRsccHubAon  = 0x93a8;   // gpu_cc_rscc_hub_aon_clk

// gpucc-tuna.c's gpu_cc_pll0_config. l = 0x34 + 0x1555/65536 times the 19.2 MHz crystal is 1 GHz;
// the even tap the GMU takes is half of that. The L word carries two calibration fields, and
// clk_lucid_ole_pll_configure() fills both with TRION_PLL_CAL_VAL (0x44) rather than with cal_l --
// they agree here only because this SoC's config also says 0x44.
constexpr uint32_t kPllLValue         = 0x34u | (0x44u << 16) | (0x44u << 24);
constexpr uint32_t kPllAlphaValue     = 0x1555;
constexpr uint32_t kPllConfigCtlVal   = 0x20485699;
constexpr uint32_t kPllConfigCtlUVal  = 0x00182261;
constexpr uint32_t kPllConfigCtlU1Val = 0x82aa299c;
constexpr uint32_t kPllUserCtlVal     = 0x00000400;   // BIT(10): the even post-divider
constexpr uint32_t kPllUserCtlUVal    = 0x00000005;
constexpr uint32_t kPllTestCtlUVal    = 0x00000003;
constexpr uint32_t kPllTestCtlU1Val   = 0x00009000;
constexpr uint32_t kPllTestCtlU2Val   = 0x00000034;

// clk-rcg.h: `#define F(f, s, h, m, n) { (f), (s), (2 * (h) - 1), (m), (n) }`, and clk-rcg2.c writes
// that field to the register unchanged. So the divider "3" in gpucc-tuna.c's 200 MHz hub entry is the
// hardware divider, and the field is 2*3-1 = 5. (The GMU's divider is 1, where both readings agree,
// which is exactly what makes the hub's easy to get wrong.)
constexpr uint32_t kRcgGmuCfg        = (2u << 8) | 1u | (1u << 20);   // PLL0 even tap, /1  -> 500 MHz
constexpr uint32_t kRcgHubCfg        = (5u << 8) | 5u | (1u << 20);   // GPLL0 main,    /3  -> 200 MHz
// The fields this driver replaces are exactly the ones Linux replaces, in one read-modify-write:
//   source select  CFG_SRC_SEL_MASK       0x700   (__clk_rcg2_configure_parent)
//   divider        BIT(hid_width)-1       0x01f   (__clk_rcg2_configure_mnd, hid_width 5)
//   mode           CFG_MODE_MASK          0x3000
//   hardware ctrl  CFG_HW_CLK_CTRL_MASK   BIT(20)
// Leaving the source bits out would OR two parent selects together -- old 2 with new 5 is 7, which is
// not even in gpucc-tuna.c's parent_map_0 -- and leaving the mode bits out would preserve a dual-edge
// mode the bootloader may have left set.
constexpr uint32_t kRcgCfgMask       = 0x371fu | (1u << 20);

constexpr uint32_t kPllOutCtrl       = 1u << 0;    // PLL_MODE: outputs enabled
constexpr uint32_t kPllResetN        = 1u << 2;    // PLL_MODE: reset released
constexpr uint32_t kPllLockDet       = 1u << 31;   // PLL_MODE: locked
constexpr uint32_t kPllOutMask       = 0x7u;       // PLL_USER_CTL[2:0]: main, even, odd
constexpr uint32_t kPllVoteRun       = 1u << 25;   // PLL_USER_CTL: FSM/vote mode instead of OPMODE
constexpr uint32_t kPllPcalNotDone   = 1u << 8;    // PLL_MODE: calibration has not run
constexpr uint32_t kPllRun           = 0x1;        // PLL_OPMODE
constexpr uint32_t kPllStandby       = 0x0;

constexpr uint32_t kRcgUpdate        = 1u << 0;    // command register: latch the config
constexpr uint32_t kRcgRootEnable    = 1u << 1;    // command register: force the root on
constexpr uint32_t kRcgRootOff       = 1u << 31;   // command register: the root is off
constexpr uint32_t kCbcrEnable       = 1u << 0;
constexpr uint32_t kCbcrOff          = 1u << 31;   // halt bit, polarity depends on the branch

constexpr uint32_t kGdscCollapse     = 1u << 0;    // SW_COLLAPSE: 1 asks for power off
constexpr uint32_t kGdscPowerOn      = 1u << 31;   // PWR_ON status bit
constexpr uint32_t kGdscRetainFf     = 1u << 11;   // RETAIN_FF, set by gdsc_retain_ff_on()

// ---- gxclkctl and the GMU, both children of the CX domain -------------------------------------------
constexpr uint32_t kGxGdscr          = 0x4024;   // gx_clkctl_gx_gdsc.gdscr, base 0x3d64000 -> 0x3d68024
constexpr uint32_t kGxCfgGdscr       = kGxGdscr + 4;   // POLL_CFG_GDSCR: the completion bits
constexpr uint32_t kGdscPowerUpDone  = 1u << 16;
constexpr uint32_t kGdscPowerDnDone  = 1u << 15;

// 4 * the word index in a6xx_gmu.xml's A8XX- rows, relative to the GPU base 0x3d00000, minus this
// window's own base: GMU_CORE_FW_VERSION 0x1d3f8 -> 0x74fe0, GMU_CM3_SYSRESET 0x1f800 -> 0x7e000,
// GMU_ALWAYS_ON_COUNTER_L 0x1f840 -> 0x7e100, GMU_PWR_CLK_STATUS 0x1f7e8 -> 0x7dfa0.
constexpr uint32_t kGmuFwVersion     = 0x74fe0 - 0x37000;
constexpr uint32_t kGmuCm3Sysreset   = 0x7e000 - 0x37000;
constexpr uint32_t kGmuAlwaysOnLo    = 0x7e100 - 0x37000;
constexpr uint32_t kGmuPwrClkStatus  = 0x7dfa0 - 0x37000;

constexpr uint32_t kCrystalHz        = 19200000;   // bi_tcxo, and the GMU counter's rate
constexpr uint32_t kCounterWindowUs  = 20000;      // 20 ms -> 384,000 ticks at 19.2 MHz
constexpr uint32_t kCounterExpected  = (uint32_t) ((uint64_t) kCrystalHz * kCounterWindowUs / 1000000);

// clk-branch.c: a branch is running when its halt bit clears, when it sets (BRANCH_HALT_ENABLE), or
// when the NoC FSM reports ON (CBCR_NOC_FSM_STATUS == FSM_STATUS_ON) regardless of the polarity.
enum HaltCheck {
    kHaltClears,     // BRANCH_HALT / BRANCH_HALT_VOTED
    kHaltSets,       // BRANCH_HALT_ENABLE / BRANCH_HALT_ENABLE_VOTED
    kHaltHwcg,       // the same bit is hardware clock gating (declared hwcg_bit): not observable
    kHaltNoCheck,    // BRANCH_HALT_DELAY / BRANCH_HALT_SKIP
};
constexpr uint32_t kCbcrNocFsmStatus = 0x70000000u;   // GENMASK(30, 28)
constexpr uint32_t kFsmStatusOn      = 0x20000000u;   // BIT(1) inside that field
constexpr uint32_t kCbcrHwcg         = 1u << 1;       // the branch's hwcg_bit, where one is declared

// Linux's command DB: 4 bytes of version, the 4-byte magic, eight resource headers, a checksum and a
// reserved word, then the entries and their data (drivers/soc/qcom/cmd-db.c).
constexpr uint32_t kCmdDbDataOffset  = 4 + 4 + 8 * 16 + 4 + 4;
constexpr uint32_t kCmdDbMaxEntries  = 512;
constexpr uint32_t kCmdDbMaxLevels   = 16;

// IOKit matches this personality again later in boot -- measured three times in one boot on
// 2026-12-06, the third after launchd was up -- because start() returns false and the provider
// re-attempts. Each attempt is a full register sweep, so it runs once per boot and says so.
bool gRan = false;

struct Window {
    const char *name;
    uint64_t physical;
    uint64_t bytes;
    volatile uint8_t *base;
    OSSharedPtr<IOMemoryMap> map;
};

// A write and the value it replaced, so a failed phase can put everything back. The window is named by
// pointer rather than copied: copying one would duplicate its IOMemoryMap reference.
struct Change {
    const Window *window;
    uint32_t offset;
    uint32_t original;
};
// Room for a whole phase: 1 gcc_gpu_cfg_ahb (in start()) + 4 GCC branches + 5 gpucc probe CBCRs +
// 1 AHB + 1 cxo + ~19 PLL0 writes + 4 per RCG (force on, config, latch, force off) + 4 more GPUCC
// branches (hub_cx_int, cx_gmu, demet, smmu vote) = ~43. A budget that runs out mid-phase would
// abort a phase that was otherwise working, so keep comfortable headroom.
constexpr unsigned kMaxChanges = 80;

} // namespace

class M2582Gpu : public IOService
{
    OSDeclareDefaultStructors (M2582Gpu)

public:
    bool start (IOService *provider) override;
    void stop (IOService *provider) override;

private:
    bool mapWindow (Window &window, const char *name, uint64_t physical, uint64_t bytes);
    uint32_t read32 (const Window &window, uint32_t offset) const;
    uint16_t read16 (const Window &window, uint32_t offset);
    bool writeTracked (const Window &window, uint32_t offset, uint32_t value);
    bool touchedRcg (uint32_t command) const;
    uint32_t originalOf (const Window &window, uint32_t offset) const;
    bool rcgRelatch (uint32_t command, uint32_t commandOriginal);
    void unwind (void);
    bool waitBits (const Window &window, uint32_t offset, uint32_t mask, uint32_t value, uint32_t us);
    bool branchRunning (const Window &window, uint32_t offset, HaltCheck check);
    bool clockOn (const Window &window, uint32_t offset, const char *name, HaltCheck check, bool must);
    bool rcgSet (uint32_t command, uint32_t config, const char *name);
    bool pll0On (void);

    void reportGccGpucc (const char *when);
    bool cXPowered (uint32_t *gdscr, uint32_t *status);
    void reportGpuBlock (const char *when);
    void reportCmdDb (void);
    void reportRsc (void);
    bool rscActiveTcsIdle (void);
    bool rscVote (uint32_t address, uint32_t value, const char *name);
    bool requestCxUp (void);
    void restoreCx (void);
    bool phasePower (uint32_t skip);

    Window fGcc{}, fGpucc{}, fGmu{}, fGxClk{}, fCmdDb{}, fRsc{};
    Change fChanges[kMaxChanges]{};
    unsigned fChangeCount{0};
    uint32_t fPhase{0};
    bool fTrackOverflow{false};
    bool fStoppedEarly{false};
    bool fStrictCx{false};
    bool fGmuReadable{false};
    bool fKeep{false};
    // Sampled by unwind() just before it restores gcc_gpu_cfg_ahb -- the last thing it restores,
    // and the clock that makes reading GPUCC legal. Reading them afterwards would be the access
    // this whole module exists to avoid.
    uint32_t fRestored[4]{};
    bool fRestoredValid{false};
    uint32_t fCxLevelAddr{0};
    uint32_t fGfxLevelAddr{0};
    uint32_t fMxcLevelAddr{0};
    uint32_t fCxLevelCount{0};
    uint32_t fMxcLevelCount{0};
    bool fVotedMxc{false};
    uint32_t fMxcVoteCorner{0};
    bool fCxRequested{false};
    bool fVotedCx{false};
    uint32_t fCxVoteLevel{0};
    unsigned fLatchFailures{0};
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
    window.base = (volatile uint8_t *) window.map->getVirtualAddress ();
    return window.base != nullptr;
}

uint32_t
M2582Gpu::read32 (const Window &window, uint32_t offset) const
{
    if (window.base == nullptr || offset + sizeof (uint32_t) > window.bytes) {
        return 0xffffffffu;
    }
    volatile uint32_t *word = (volatile uint32_t *) (window.base + offset);
    return *word;
}

uint16_t
M2582Gpu::read16 (const Window &window, uint32_t offset)
{
    if (window.base == nullptr || offset + sizeof (uint16_t) > window.bytes) {
        return 0xffffu;
    }
    volatile uint16_t *half = (volatile uint16_t *) (window.base + offset);
    return *half;
}

// Every write goes through here, so unwind() can put back exactly what was there before -- including
// the registers written twice in one sequence (PLL_MODE), where only the first original matters.
bool
M2582Gpu::writeTracked (const Window &window, uint32_t offset, uint32_t value)
{
    if (window.base == nullptr || offset + sizeof (uint32_t) > window.bytes) {
        IOLog ("M2582Gpu: %u: refusing a write outside the %s window (offset %#x)\n", fPhase,
            window.name, offset);
        return false;
    }
    if (fChangeCount >= kMaxChanges) {
        // Better to stop than to write something the unwind list cannot undo.
        if (!fTrackOverflow) {
            IOLog ("M2582Gpu: %u: the change list is full; not writing any further\n", fPhase);
            fTrackOverflow = true;
        }
        return false;
    }
    fChanges[fChangeCount].window = &window;
    fChanges[fChangeCount].offset = offset;
    fChanges[fChangeCount].original = read32 (window, offset);
    fChangeCount++;
    *(volatile uint32_t *) (window.base + offset) = value;
    __asm__ volatile ("dsb sy" : : : "memory");
    return true;
}

// Whether this phase wrote either register of an RCG (its command word or its config word).
bool
M2582Gpu::touchedRcg (uint32_t command) const
{
    for (unsigned i = 0; i < fChangeCount; i++) {
        if (fChanges[i].window == &fGpucc &&
            (fChanges[i].offset == command || fChanges[i].offset == command + 4)) {
            return true;
        }
    }
    return false;
}

// The earliest value recorded for one register is the one the bootloader/immediate predecessor left;
// later entries for the same register are the phase's own intermediate writes.
uint32_t
M2582Gpu::originalOf (const Window &window, uint32_t offset) const
{
    for (unsigned i = 0; i < fChangeCount; i++) {
        if (fChanges[i].window == &window && fChanges[i].offset == offset) {
            return fChanges[i].original;
        }
    }
    return read32 (window, offset);
}

// Restore one RCG: put its config word back, then ask the block to latch it. This has to happen *here*,
// while the reverse pass still has the RCG's parent programmed -- a latch needs a toggling parent, and
// the parent is always an earlier write, so LIFO has not restored it yet. Doing it after the whole pass
// (as an earlier version did) pulsed an RCG whose source was already back to the bootloader's value.
bool
M2582Gpu::rcgRelatch (uint32_t command, uint32_t commandOriginal)
{
    if (fGpucc.base == nullptr || command + 4 > fGpucc.bytes) {
        return false;
    }
    uint32_t original = read32 (fGpucc, command);
    // clk_rcg2_set_force_enable() waits for the root to come on and refuses to go further if it does
    // not; issuing the update anyway would leave CMD_UPDATE pending for something else to complete.
    *(volatile uint32_t *) (fGpucc.base + command) = original | kRcgRootEnable;
    __asm__ volatile ("dsb sy" : : : "memory");
    if (!waitBits (fGpucc, command, kRcgRootOff, 0, 500)) {
        IOLog ("M2582Gpu: restore: %s root did not turn on (%08x); not latching\n",
            (command == kGmuRcgr) ? "gmu_clk_src" : "hub_clk_src", read32 (fGpucc, command));
        *(volatile uint32_t *) (fGpucc.base + command) = commandOriginal;
        __asm__ volatile ("dsb sy" : : : "memory");
        return false;
    }
    *(volatile uint32_t *) (fGpucc.base + command) =
        (read32 (fGpucc, command) | kRcgRootEnable) | kRcgUpdate;
    __asm__ volatile ("dsb sy" : : : "memory");
    bool latched = waitBits (fGpucc, command, kRcgUpdate, 0, 5000);
    IOLog ("M2582Gpu: restore: %s %s\n", (command == kGmuRcgr) ? "gmu_clk_src" : "hub_clk_src",
        latched ? "latched its restored divider" : "did not latch in time");
    // Put the command word back as it was found: the pulse and the force-enable both wrote it. The
    // reverse pass will write this word's own original again a moment later; leaving the correct value
    // here means the intermediate state is never the phase's force-enable.
    *(volatile uint32_t *) (fGpucc.base + command) = commandOriginal;
    __asm__ volatile ("dsb sy" : : : "memory");
    return latched;
}

void
M2582Gpu::unwind (void)
{
    if (fChangeCount == 0) {
        IOLog ("M2582Gpu: nothing had been written, so nothing is undone\n");
        return;
    }
    // The two command words are rewritten by the latch, so their bootloader values are captured before
    // the reverse pass consumes the list.
    uint32_t gmuCommandOriginal = originalOf (fGpucc, kGmuRcgr);
    uint32_t hubCommandOriginal = originalOf (fGpucc, kHubRcgr);
    bool gmuTouched = touchedRcg (kGmuRcgr);
    bool hubTouched = touchedRcg (kHubRcgr);

    IOLog ("M2582Gpu: undoing %u register write(s)\n", fChangeCount);
    while (fChangeCount > 0) {
        fChangeCount--;
        const Change &change = fChanges[fChangeCount];
        // gcc_gpu_cfg_ahb is restored last (it was written first) and is the interface clock every
        // GPUCC read goes through, so the post-restore state is sampled here, while it is still on.
        if (change.window == &fGcc && change.offset == kGccGpuCfgAhbCbcr) {
            fRestored[0] = read32 (fGpucc, kGmuRcgr + 4);
            fRestored[1] = read32 (fGpucc, kHubRcgr + 4);
            fRestored[2] = read32 (fGpucc, kPllMode);
            fRestored[3] = read32 (fGpucc, kGmuRcgr);
            fRestoredValid = true;
        }
        *(volatile uint32_t *) (change.window->base + change.offset) = change.original;
        __asm__ volatile ("dsb sy" : : : "memory");
        // The moment an RCG's config word is back, latch it: its parent is still programmed because the
        // parent was written earlier and LIFO has not reached it yet.
        if (change.window == &fGpucc && change.offset == kGmuRcgr + 4) {
            if (!rcgRelatch (kGmuRcgr, gmuCommandOriginal)) {
                fLatchFailures++;
            }
        } else if (change.window == &fGpucc && change.offset == kHubRcgr + 4) {
            if (!rcgRelatch (kHubRcgr, hubCommandOriginal)) {
                fLatchFailures++;
            }
        }
    }
    // An RCG whose config word was never written needs no latch; one whose command word was written but
    // whose config was not (a failure inside rcgSet before the config) only needs its word put back,
    // which the reverse pass already did.
    (void) gmuTouched;
    (void) hubTouched;
}

// Poll a register until (value & mask) == expected, 1 us at a time like Linux.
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

bool
M2582Gpu::branchRunning (const Window &window, uint32_t offset, HaltCheck check)
{
    uint32_t value = read32 (window, offset);

    if (check == kHaltNoCheck) {
        // BRANCH_HALT_DELAY has no bit to poll, but Linux still gives it 10 us before returning, and
        // gpu_cc_ahb_clk is exactly that flavour.
        IODelay (10);
        return true;
    }
    // A branch declared with hwcg_reg/hwcg_bit keeps its halt bit under hardware control, so the bit
    // says nothing about this clock: clk-branch.c short-circuits exactly this case.
    if (check == kHaltHwcg && (value & kCbcrHwcg) != 0) {
        // Hardware gating is on: the halt bit no longer describes this clock, so it is unobservable
        // rather than dead.
        return true;
    }
    if ((value & kCbcrNocFsmStatus) == kFsmStatusOn) {
        return true;
    }
    return (check == kHaltSets) ? ((value & kCbcrOff) != 0) : ((value & kCbcrOff) == 0);
}

// A CBCR is on when its enable bit is set and its halt bit says so. BRANCH_HALT_VOTED branches keep the
// halt bit where it was when nobody voted for them, which is why the caller says whether the step is
// required: a non-required one reports and the phase goes on.
bool
M2582Gpu::clockOn (const Window &window, uint32_t offset, const char *name, HaltCheck check, bool must)
{
    uint32_t before = read32 (window, offset);

    if (!writeTracked (window, offset, before | kCbcrEnable)) {
        return false;
    }
    bool running = false;
    for (uint32_t i = 0; i < 200; i++) {
        if (branchRunning (window, offset, check)) {
            running = true;
            break;
        }
        IODelay (1);
    }
    uint32_t after = read32 (window, offset);
    IOLog ("M2582Gpu: %u: %s %s (%08x -> %08x)%s\n", fPhase, name, running ? "on" : "not running",
        before, after,
        (check == kHaltHwcg && (after & kCbcrHwcg) != 0) ? " (hardware-gated, not observable)" :
        ((!running && !must) ? ", not relied on" : ""));
    return running || !must;
}

// One RCG, in the order clk_rcg2_shared_enable() uses: force the root on, wait for it, write the
// parked configuration, latch it, then drop the force. clk_rcg2_shared_set_rate() itself only parks
// the value while the branch is off, so this is the sequence that actually applies it.
bool
M2582Gpu::rcgSet (uint32_t command, uint32_t config, const char *name)
{
    uint32_t before = read32 (fGpucc, command + 4);

    // clk_rcg2_set_force_enable(): force the root on and wait for it, because the branch this source
    // feeds is still gated and the RCG would otherwise not latch the new divider.
    if (!writeTracked (fGpucc, command, read32 (fGpucc, command) | kRcgRootEnable)) {
        return false;
    }
    if (!waitBits (fGpucc, command, kRcgRootOff, 0, 500)) {
        IOLog ("M2582Gpu: %u: %s does not turn on (cmd %08x)\n", fPhase, name,
            read32 (fGpucc, command));
        return false;
    }
    // The configuration first, then the command that latches it -- the other order latches the old
    // divider and leaves the new one parked.
    if (!writeTracked (fGpucc, command + 4, (before & ~kRcgCfgMask) | config) ||
        !writeTracked (fGpucc, command, read32 (fGpucc, command) | kRcgUpdate)) {
        return false;
    }
    if (!waitBits (fGpucc, command, kRcgUpdate, 0, 5000)) {
        IOLog ("M2582Gpu: %u: %s does not take its source (cmd %08x cfg %08x -> %08x)\n", fPhase, name,
            read32 (fGpucc, command), before, read32 (fGpucc, command + 4));
        return false;
    }
    if (!writeTracked (fGpucc, command, read32 (fGpucc, command) & ~kRcgRootEnable)) {
        return false;
    }
    IOLog ("M2582Gpu: %u: %s cfg %08x -> %08x\n", fPhase, name, before, read32 (fGpucc, command + 4));
    return true;
}

// PLL0: clk_lucid_ole_pll_configure() then alpha_pll_lucid_evo_enable().
bool
M2582Gpu::pll0On (void)
{
    uint32_t mode = read32 (fGpucc, kPllMode);
    uint32_t opmode = read32 (fGpucc, kPllOpmode);
    uint32_t user = read32 (fGpucc, kPllUserCtl);
    uint32_t l = read32 (fGpucc, kPllL);

    IOLog ("M2582Gpu: %u: PLL0 inherited mode=%08x opmode=%08x L=%08x user=%08x\n", fPhase, mode,
        opmode, l, user);

    // Two states this driver must not "fix": a PLL running under an FSM voter is driven by someone
    // else's protocol, and a PLL that has not calibrated yet needs the PCAL path, not a rewrite.
    if (user & kPllVoteRun) {
        IOLog ("M2582Gpu: %u: PLL0 is in FSM/vote mode (user %08x); not reprogramming it\n", fPhase, user);
        return false;
    }
    // Recompute the frequency. l = 52 + 0x1555/65536 = 52.0833 * 19.2 MHz = 1000 MHz; a PLL the
    // bootloader left at another rate would silently give the GMU the wrong clock.
    // L carries two calibration fields in bits 16..31 that a bootloader-programmed PLL may have
    // written differently; the divider is the low byte, so only that and the alpha are the rate.
    bool sameRate = ((l & 0xffu) == (kPllLValue & 0xffu)) &&
                    (read32 (fGpucc, kPllAlpha) == kPllAlphaValue);
    if ((opmode & kPllRun) && (mode & kPllOutCtrl)) {
        // "enabled" is not "usable": trion_pll_is_enabled() is a Linux convenience that says nothing
        // about the lock, and everything downstream is programmed against this output.
        bool locked = (mode & kPllLockDet) != 0;
        bool outputs = (user & kPllOutMask) == kPllOutMask;
        bool evenTap = (user & kPllUserCtlVal) == kPllUserCtlVal;
        IOLog ("M2582Gpu: %u: PLL0 runs already at %s rate, %s, outputs %s, even tap %s (user %08x)\n",
            fPhase, sameRate ? "the expected" : "a DIFFERENT", locked ? "locked" : "NOT locked",
            outputs ? "on" : "OFF", evenTap ? "on" : "OFF", user);
        if (!sameRate || !locked) {
            return false;
        }
        // A PLL that is locked but whose outputs or even tap are gated still gives the GMU no clock,
        // and every check downstream would pass on a dead tap. Program the two missing bits.
        if (!evenTap && !writeTracked (fGpucc, kPllUserCtl, user | kPllUserCtlVal)) {
            return false;
        }
        if (!outputs &&
            !writeTracked (fGpucc, kPllUserCtl, read32 (fGpucc, kPllUserCtl) | kPllOutMask)) {
            return false;
        }
        if (!evenTap || !outputs) {
            // Those writes landed on a PLL that was already running, so the lock sampled above is a
            // reading from before them. Take it again rather than claiming a state that may have moved.
            if (!waitBits (fGpucc, kPllMode, kPllLockDet, kPllLockDet, 1500)) {
                IOLog ("M2582Gpu: %u: PLL0 lost its lock while the missing outputs were enabled "
                    "(mode %08x)\n", fPhase, read32 (fGpucc, kPllMode));
                return false;
            }
            IOLog ("M2582Gpu: %u: PLL0 re-locked after enabling its missing outputs\n", fPhase);
        }
        return true;
    }

    if (!writeTracked (fGpucc, kPllL, kPllLValue) ||
        !writeTracked (fGpucc, kPllAlpha, kPllAlphaValue) ||
        !writeTracked (fGpucc, kPllConfigCtl, kPllConfigCtlVal) ||
        !writeTracked (fGpucc, kPllConfigCtlU, kPllConfigCtlUVal) ||
        !writeTracked (fGpucc, kPllConfigCtlU1, kPllConfigCtlU1Val) ||
        !writeTracked (fGpucc, kPllUserCtl, kPllUserCtlVal) ||
        !writeTracked (fGpucc, kPllUserCtlU, kPllUserCtlUVal) ||
        // clk_alpha_pll_write_config() skips a zero, so Linux never clears TEST_CTL and neither do we.
        !writeTracked (fGpucc, kPllTestCtlU, kPllTestCtlUVal) ||
        !writeTracked (fGpucc, kPllTestCtlU1, kPllTestCtlU1Val) ||
        !writeTracked (fGpucc, kPllTestCtlU2, kPllTestCtlU2Val) ||
        // Match clk_lucid_ole_pll_configure() tail before checking PCAL_NOT_DONE.
        !writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) & ~kPllOutCtrl) ||
        !writeTracked (fGpucc, kPllOpmode, kPllStandby) ||
        !writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) | kPllResetN)) {
        return false;
    }

    // This SoC's PLL0 is handed over with PCAL_NOT_DONE set (measured: mode 0x00000100), which is the
    // cold-PLL case. Linux does not refuse it: _alpha_pll_lucid_evo_prepare() runs one enable/disable
    // cycle to let the hardware calibrate and only then programs the rate. Do the same, and say so,
    // because the difference between "calibrated" and "skipped" is invisible in the later logs.
    mode = read32 (fGpucc, kPllMode);
    if (mode & kPllPcalNotDone) {
        IOLog ("M2582Gpu: %u: PLL0 needs calibration (mode %08x after programming); running the prepare "
            "cycle\n", fPhase, mode);
        if (!writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) | kPllResetN) ||
            !writeTracked (fGpucc, kPllOpmode, kPllRun) ||
            !waitBits (fGpucc, kPllMode, kPllLockDet, kPllLockDet, 1500)) {
            IOLog ("M2582Gpu: %u: PLL0 did not lock during calibration (mode %08x opmode %08x)\n",
                fPhase, read32 (fGpucc, kPllMode), read32 (fGpucc, kPllOpmode));
            return false;
        }
        if (!writeTracked (fGpucc, kPllUserCtl, read32 (fGpucc, kPllUserCtl) | kPllOutMask) ||
            !writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) | kPllOutCtrl)) {
            return false;
        }
        // ... and back down, which is what leaves the calibration value latched. Reset is NOT
        // re-asserted: the evo prepare this PLL uses runs the non-reset disable, and re-arming the
        // reset domain is what would throw the calibration away and fail the phase one line later.
        if (!writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) & ~kPllOutCtrl) ||
            !writeTracked (fGpucc, kPllUserCtl, read32 (fGpucc, kPllUserCtl) & ~kPllOutMask) ||
            !writeTracked (fGpucc, kPllOpmode, kPllStandby) ||
            !writeTracked (fGpucc, kPllOpmode, kPllStandby)) {
            return false;
        }
        mode = read32 (fGpucc, kPllMode);
        IOLog ("M2582Gpu: %u: after the calibration cycle mode=%08x (%s)\n", fPhase, mode,
            (mode & kPllPcalNotDone) ? "still not calibrated" : "calibrated");
        if (mode & kPllPcalNotDone) {
            return false;
        }
    }

    if (!writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) & ~kPllOutCtrl) ||
        !writeTracked (fGpucc, kPllOpmode, kPllStandby) ||
        !writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) | kPllResetN) ||
        // alpha_pll_lucid_evo_enable() de-asserts the reset again and then asks for RUN.
        !writeTracked (fGpucc, kPllOpmode, kPllRun)) {
        return false;
    }
    if (!waitBits (fGpucc, kPllMode, kPllLockDet, kPllLockDet, 1500)) {
        IOLog ("M2582Gpu: %u: PLL0 does not lock (mode %08x opmode %08x)\n", fPhase,
            read32 (fGpucc, kPllMode), read32 (fGpucc, kPllOpmode));
        return false;
    }
    if (!writeTracked (fGpucc, kPllUserCtl, read32 (fGpucc, kPllUserCtl) | kPllOutMask) ||
        !writeTracked (fGpucc, kPllMode, read32 (fGpucc, kPllMode) | kPllOutCtrl)) {
        return false;
    }
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Gpu: %u: PLL0 locked (mode %08x user %08x L %08x)\n", fPhase,
        read32 (fGpucc, kPllMode), read32 (fGpucc, kPllUserCtl), read32 (fGpucc, kPllL));
    return true;
}

// The half of the state that can be read whatever the GPU's power state is. GCC is not in the CX
// domain, and gpucc's own registers answer while it is down (they are the domain's controller).
void
M2582Gpu::reportGccGpucc (const char *when)
{
    // Each register is sampled once: two reads of the same word can disagree when the domain is
    // moving, and a line whose value and wording come from different samples cannot be trusted.
    uint32_t gdscr = read32 (fGpucc, kCxGdscr);
    uint32_t status = read32 (fGpucc, kCxGdsHwCtrl);

    IOLog ("M2582Gpu: %s: CX GDSCR=%08x (%s) status=%08x (%s)\n", when, gdscr,
        (gdscr & kGdscCollapse) ? "collapse requested" : "on requested", status,
        (status & kGdscPowerOn) ? "on" : "off");
    IOLog ("M2582Gpu: %s: cbcr gpll0=%08x gpll0div=%08x gemnoc=%08x ddraxi=%08x cfgahb=%08x\n", when,
        read32 (fGcc, kGccGpuGpll0CphCbcr), read32 (fGcc, kGccGpuGpll0DivCphCbcr),
        read32 (fGcc, kGccGpuGemnocGfxCbcr), read32 (fGcc, kGccDdrssGpuAxiCbcr),
        read32 (fGcc, kGccGpuCfgAhbCbcr));
    IOLog ("M2582Gpu: %s: cbcr ahb=%08x cxo=%08x cx_gmu=%08x hub_cx_int=%08x demet=%08x smmu=%08x\n",
        when, read32 (fGpucc, kGpuccAhb), read32 (fGpucc, kGpuccCxo), read32 (fGpucc, kGpuccCxGmu),
        read32 (fGpucc, kGpuccHubCxInt), read32 (fGpucc, kGpuccDemet), read32 (fGpucc, kGpuccSmmuVote));
    IOLog ("M2582Gpu: %s: rcg gmu=%08x hub=%08x pll mode=%08x opmode=%08x\n", when,
        read32 (fGpucc, kGmuRcgr + 4), read32 (fGpucc, kHubRcgr + 4), read32 (fGpucc, kPllMode),
        read32 (fGpucc, kPllOpmode));
}

// Whether the CX domain is up, which decides whether anything in the GPU's own windows may be read.
// Two bits are candidates and neither has been measured on this board: gdsc.c reads the status
// through gds_hw_ctrl (0x9094) while the reference implementation's own check used the GDSCR's power
// bit (0x9080). The gate therefore wants *both*, because a false "powered" is the direction that walks
// into a block whose register interface may not be clocked. The default gate is the GDSCR's own power
// bit; `m2582-gpu-strict-cx=1` additionally demands 0x9094's, for a boot that is testing which of the
// two is truthful.
bool
M2582Gpu::cXPowered (uint32_t *gdscr, uint32_t *status)
{
    *gdscr = read32 (fGpucc, kCxGdscr);
    *status = read32 (fGpucc, kCxGdsHwCtrl);
    // An unbacked read answers all ones, and all ones has the power bit set: refuse the two values that
    // can only mean "this did not come from the block" rather than reading them as "powered".
    if (*gdscr == 0xffffffffu || *gdscr == 0 || *status == 0xffffffffu) {
        IOLog ("M2582Gpu: CX registers read %08x/%08x, which is not a state: treating CX as down\n",
            *gdscr, *status);
        return false;
    }
    bool gdscrOn = (*gdscr & kGdscPowerOn) != 0;
    bool statusOn = (*status & kGdscPowerOn) != 0;

    // The GDSCR's own power bit decides by default. It is the bit the reference port gates on
    // (hakios_dada_gpu.c), and it is the only one left: gdsc.c reads this domain's status through
    // gds_hw_ctrl (0x9094) and then says in as many words that "the status bit never comes good for
    // this domain on this SoC", so requiring it would make the gate impossible to open on a domain that
    // is genuinely powered. It is reported, not required; --strict-cx requires it for a boot whose
    // purpose is to settle which of the two is truthful.
    //
    // SW_COLLAPSE is *this* master's request bit on a VOTABLE domain (gpucc-tuna.c's .flags), so it can
    // read 1 while another master holds the domain up. It is logged, not treated as "down".
    if (*gdscr & kGdscCollapse) {
        // Someone asked this domain down. A VOTABLE GDSC can be held up by another master, but that
        // master can also collapse it at any moment, so a snapshot of the power bit taken under this
        // bit is not a state worth building a clock tree on.
        IOLog ("M2582Gpu: CX SW_COLLAPSE is set: the domain is being asked down, refusing to build "
            "under it\n");
        return false;
    }
    if (fStrictCx) {
        IOLog ("M2582Gpu: strict CX (m2582-gpu-strict-cx=1): gdscr=%d status=%d -> %s\n",
            gdscrOn ? 1 : 0, statusOn ? 1 : 0, (gdscrOn && statusOn) ? "powered" : "NOT powered");
        return gdscrOn && statusOn;
    }
    return gdscrOn;
}

// The GMU and gxclkctl halves, which are only meaningful (and only safe to touch) once CX is up.
void
M2582Gpu::reportGpuBlock (const char *when)
{
    uint32_t gx = read32 (fGxClk, kGxGdscr);
    uint32_t gxCfg = read32 (fGxClk, kGxCfgGdscr);

    IOLog ("M2582Gpu: %s: GX GDSCR=%08x (%s) cfg=%08x (up=%u down=%u)\n", when, gx,
        (gx & kGdscPowerOn) ? "powered" : "off", gxCfg,
        (gxCfg & kGdscPowerUpDone) ? 1u : 0u, (gxCfg & kGdscPowerDnDone) ? 1u : 0u);
    IOLog ("M2582Gpu: %s: gmu sysreset=%08x fw=%08x pwr_clk=%08x counter=%u\n", when,
        read32 (fGmu, kGmuCm3Sysreset), read32 (fGmu, kGmuFwVersion),
        read32 (fGmu, kGmuPwrClkStatus), read32 (fGmu, kGmuAlwaysOnLo));
}

// An entry id is exactly eight bytes, zero padded; the names below are C strings.
static bool
sameId (const char *id, const char *want)
{
    for (unsigned i = 0; i < 8; i++) {
        char expected = want[i];
        if (id[i] != expected) {
            return false;
        }
        if (expected == '\0') {
            return true;
        }
    }
    return true;
}

// The AOP command DB, read-only. It is reserved RAM (aop_cmd_db_region@81c60000, no-map), so reading
// it costs no peripheral access, and it is where the rail resources an RPMh voter would need live:
// "cx.lvl" and "gfx.lvl" with their level tables. The layout is drivers/soc/qcom/cmd-db.c.
void
M2582Gpu::reportCmdDb (void)
{
    static const char *const wanted[] = { "cx.lvl", "gfx.lvl", "mxc.lvl", "mx.lvl", "ebi", "ddr" };

    if (fCmdDb.base == nullptr) {
        return;
    }
    uint8_t magic[4];
    for (unsigned i = 0; i < 4; i++) {
        magic[i] = fCmdDb.base[4 + i];
    }
    if (magic[0] != 0xdb || magic[1] != 0x30 || magic[2] != 0x03 || magic[3] != 0x0c) {
        IOLog ("M2582Gpu: cmd_db at %llx has no magic (%02x%02x%02x%02x): not the command DB\n",
            (unsigned long long) fCmdDb.physical, magic[0], magic[1], magic[2], magic[3]);
        return;
    }
    unsigned found = 0;
    for (unsigned slave = 0; slave < 8; slave++) {
        uint32_t base = 8 + 16 * slave;
        uint32_t id = read16 (fCmdDb, base);
        uint32_t headerOffset = read16 (fCmdDb, base + 2);
        uint32_t dataOffset = read16 (fCmdDb, base + 4);
        uint32_t count = read16 (fCmdDb, base + 6);
        if (id == 0 || count == 0 || count > kCmdDbMaxEntries) {
            continue;
        }
        for (unsigned entry = 0; entry < count; entry++) {
            uint32_t at = kCmdDbDataOffset + headerOffset + 24 * entry;
            if (at + 24 > kCmdDbBytes) {
                break;
            }
            char name[9] = { 0 };
            for (unsigned i = 0; i < 8; i++) {
                name[i] = (char) fCmdDb.base[at + i];
            }
            bool interesting = false;
            for (unsigned w = 0; w < sizeof (wanted) / sizeof (wanted[0]); w++) {
                interesting = interesting || sameId (name, wanted[w]);
            }
            if (!interesting) {
                continue;
            }
            uint32_t address = read32 (fCmdDb, at + 16);
            uint32_t length = read16 (fCmdDb, at + 20);
            if (sameId (name, "cx.lvl")) {
                fCxLevelAddr = address;
            } else if (sameId (name, "gfx.lvl")) {
                fGfxLevelAddr = address;
            } else if (sameId (name, "mxc.lvl")) {
                // The GX domain's supply is this board's vdd_gx-supply, which the device tree wires to the
                // mxc.lvl voter -- not to gfx.lvl, which has no consumer here.
                fMxcLevelAddr = address;
            }
            uint32_t offset = read16 (fCmdDb, at + 22);
            uint32_t data = kCmdDbDataOffset + dataOffset + offset;
            if (data > kCmdDbBytes || length > kCmdDbBytes) {
                IOLog ("M2582Gpu: cmd_db %s addr=%08x len=%u is outside the region; skipped\n", name,
                    address, length);
                continue;
            }
            unsigned levels = length / 2u < kCmdDbMaxLevels ? length / 2u : kCmdDbMaxLevels;
            if (data + 2 * levels > kCmdDbBytes) {
                levels = (kCmdDbBytes > data) ? (kCmdDbBytes - data) / 2 : 0;
            }
            if (sameId (name, "cx.lvl")) {
                fCxLevelCount = levels;
            } else if (sameId (name, "mxc.lvl")) {
                fMxcLevelCount = levels;
            }
            IOLog ("M2582Gpu: cmd_db %s addr=%08x corners=%u:", name, address, levels);
            for (unsigned l = 0; l < levels; l++) {
                // Printed as [index]=vlvl, because a vote carries the index and not the level.
                IOLog (" [%u]=%04x", l, read16 (fCmdDb, data + 2 * l));
            }
            IOLog ("\n");
            found++;
        }
    }
    IOLog ("M2582Gpu: cmd_db carries %u of the requested resources\n", found);
}

// Phase 1. Every skip bit stops the phase *before* its step, so a step never runs without the one it
// depends on. The order follows a6xx_gmu_resume: both clock sources are set before the branches that
// divide from them are enabled (the hub source here, the GMU source after PLL0), and no GMU register is
// touched until the interface clock and the source above it are running -- an enable bit proves a gate,
// not a clock.
bool
M2582Gpu::phasePower (uint32_t skip)
{
    uint32_t gdscr = 0, status = 0;

    fPhase = 1;
    if (skip != 0) {
        IOLog ("M2582Gpu: 1: skip mask %#x\n", skip);
    }

    // Bit 1 is not "omit the GCC block and carry on": the hub source's parent is the GPU's GPLL0 tap,
    // `GPU_CC_AHB_CLK` hangs off the hub divider, and the GMU's register interface hangs off that.
    if (skip & 1) {
        IOLog ("M2582Gpu: 1: the GPU's GCC clock branches are skipped as asked, and everything below\n");
        IOLog ("M2582Gpu: 1: them depends on them; gcc_gpu_cfg_ahb (already lit by start()) is left as\n");
        IOLog ("M2582Gpu: 1: it is, since GPUCC cannot be read without it\n");
        IOLog ("M2582Gpu: 1: (hub_clk_src <- gcc gpu_gpll0_cph <- GPU_CC_AHB_CLK <- the GMU's "
            "registers): stopping before the CX check\n");
        fStoppedEarly = true;
        return true;
    }

    IOLog ("M2582Gpu: 1: GCC: the GPU's config AHB, GPLL0 taps and bus clocks\n");
    IODelay (20000);
    IOLog ("M2582Gpu: 1: gcc gpu_cfg_ahb was %08x\n", read32 (fGcc, kGccGpuCfgAhbCbcr));
    // gcc_gpu_cfg_ahb was lit by start() before the first GPUCC access and is not written again here.
    if (// gpu_gpll0_cph is BRANCH_HALT_ENABLE: the halt bit *sets* when the clock runs.
        !clockOn (fGcc, kGccGpuGpll0CphCbcr, "gcc gpu_gpll0_cph", kHaltSets, true) ||
        !clockOn (fGcc, kGccGpuGpll0DivCphCbcr, "gcc gpu_gpll0_div_cph", kHaltSets, false) ||
        // gemnoc declares hwcg_reg/hwcg_bit, so its halt bit is hardware gating, not a halt.
        !clockOn (fGcc, kGccGpuGemnocGfxCbcr, "gcc gpu_gemnoc_gfx", kHaltHwcg, false) ||
        !clockOn (fGcc, kGccDdrssGpuAxiCbcr, "gcc ddrss_gpu_axi", kHaltNoCheck, false)) {
        return false;
    }

    if (skip & 2) {
        IOLog ("M2582Gpu: 1: stopping before the CX check as asked\n");
        fStoppedEarly = true;
        return true;
    }

    // The CX domain is not ours to switch: gdsc.c would need an cx.lvl vote first and XNU has no voter.
    bool cxUp = cXPowered (&gdscr, &status);
    IOLog ("M2582Gpu: 1: CX GDSCR=%08x status=%08x -> %s\n", gdscr, status,
        cxUp ? "powered" : "NOT powered");
    if (!cxUp) {
        IOLog ("M2582Gpu: 1: stopping: the GPU, the GMU and gxclkctl are children of the CX domain\n");
        IOLog ("M2582Gpu: 1: and this kernel has no RPMh/ARC voter to bring it up. Nothing below the\n");
        IOLog ("M2582Gpu: 1: GCC block was touched, and what was lit there is being put back.\n");
        return false;
    }

    // gpucc-tuna.c probe() keeps these five always-on CBCRs enabled (cb, cxo_aon, rscc_hub_aon,
    // rscc_xo_aon, sleep) before any GPUCC consumer clock starts.
    (void) clockOn (fGpucc, kGpuccCb, "cb_clk", kHaltNoCheck, false);
    (void) clockOn (fGpucc, kGpuccCxoAon, "cxo_aon", kHaltNoCheck, false);
    (void) clockOn (fGpucc, kGpuccRsccHubAon, "rscc_hub_aon", kHaltNoCheck, false);
    (void) clockOn (fGpucc, kGpuccRsccXoAon, "rscc_xo_aon", kHaltNoCheck, false);
    (void) clockOn (fGpucc, kGpuccSleep, "sleep_clk", kHaltNoCheck, false);

    // The hub clock source, before the bus clock that divides from it. Its parent is GCC's GPLL0 tap,
    // which is already running, so nothing here waits for PLL0.
    IOLog ("M2582Gpu: 1: hub clock from GPLL0\n");
    IODelay (20000);
    if (!rcgSet (kHubRcgr, kRcgHubCfg, "hub_clk_src")) {
        return false;
    }

    // GPU_CC_AHB_CLK is the access clock of the whole block: the board's GMU node names it as the GMU's
    // "ahb", and Linux enables its clock list before the first GMU register access. On SM8735 (tuna),
    // gpucc-tuna.c marks it BRANCH_HALT_DELAY (write BIT(0), wait 10 us, never poll/read back), and
    // hardware dumps under mainline Linux (with GPU active and gpu_cc_ahb_clk en=2) also read
    // 0x90bc == 00000000. So a 0 readback is logged honestly rather than treated as a failure gate.
    if (!clockOn (fGpucc, kGpuccAhb, "ahb", kHaltNoCheck, false)) {
        return false;
    }
    uint32_t ahbReadback = read32 (fGpucc, kGpuccAhb);
    if ((ahbReadback & kCbcrEnable) == 0) {
        IOLog ("M2582Gpu: 1: ahb readback is %08x after BIT(0) write (expected on tuna: "
            "BRANCH_HALT_DELAY, 0x90bc also reads 0 when GPU is active on Linux); continuing\n",
            ahbReadback);
    }
    // cxo before the first GMU register, not after it. The board's GMU node declares cxo as one of its
    // seven clocks and a6xx_gmu_resume enables the whole list (rates first, then the branches) before it
    // touches a GMU register. Enabling it here costs nothing and is what makes the line below true.
    if (!clockOn (fGpucc, kGpuccCxo, "cxo", kHaltClears, true)) {
        return false;
    }
    // From here the GMU and gxclkctl windows may be sampled, and only from here.
    fGmuReadable = true;

    reportGpuBlock ("1: before");

    // GX belongs to the GMU firmware: the OS only votes its rail (gdsc_gx_do_nothing_enable), so a
    // powered GX means someone else is driving the core and this phase must not start under it. The
    // GX completion bit is one gdsc.c calls unreliable on this SoC, so the GX-side branch that a live
    // owner would hold (gpu_cc_gx_gmu_clk) is checked as a second, independent symptom.
    uint32_t gx = read32 (fGxClk, kGxGdscr);
    uint32_t gxCfg = read32 (fGxClk, kGxCfgGdscr);
    uint32_t gxGmu = read32 (fGpucc, kGpuccGxGmu);
    if ((gx & kGdscPowerOn) || (gxCfg & kGdscPowerUpDone) ||
        (((gxGmu & kCbcrEnable) != 0) && ((gxGmu & kCbcrOff) == 0))) {
        IOLog ("M2582Gpu: 1: THE 3D CORE LOOKS OWNED BY SOMEONE ELSE (gx gdscr %08x cfg %08x "
            "gx_gmu %08x): not starting over it\n", gx, gxCfg, gxGmu);
        IOLog ("M2582Gpu: 1: cx_gmu=%08x gmu_clk_src=%08x\n", read32 (fGpucc, kGpuccCxGmu),
            read32 (fGpucc, kGmuRcgr + 4));
        return false;
    }
    // The canary the board's own device tree names for a missing GX rail vote: with no rail,
    // GMU_PWR_CLK_STATUS reads 3 and the firmware's clock HAL gives up.
    uint32_t pwrClk = read32 (fGmu, kGmuPwrClkStatus);
    IOLog ("M2582Gpu: 1: GMU_PWR_CLK_STATUS=%08x%s\n", pwrClk,
        (pwrClk & 0x3) == 0x3 ? " (3: the GX rail is not voted, the GMU clock HAL will time out)" : "");

    if (skip & 4) {
        IOLog ("M2582Gpu: 1: stopping before PLL0 as asked\n");
        fStoppedEarly = true;
        return true;
    }
    IOLog ("M2582Gpu: 1: PLL0 for the GMU's 500 MHz\n");
    IODelay (20000);
    if (!pll0On ()) {
        return false;
    }

    if (skip & 8) {
        IOLog ("M2582Gpu: 1: stopping before the GMU clock source as asked\n");
        fStoppedEarly = true;
        return true;
    }
    IOLog ("M2582Gpu: 1: GMU clock from PLL0's even tap\n");
    IODelay (20000);
    if (!rcgSet (kGmuRcgr, kRcgGmuCfg, "gmu_clk_src")) {
        return false;
    }

    if (skip & 16) {
        IOLog ("M2582Gpu: 1: stopping before the rest of the GPUCC clocks as asked\n");
        fStoppedEarly = true;
        return true;
    }
    IOLog ("M2582Gpu: 1: the rest of the GPUCC clocks (the set the board's GMU node declares)\n");
    IODelay (20000);
    if (!clockOn (fGpucc, kGpuccHubCxInt, "hub_cx_int", kHaltClears, true) ||
        !clockOn (fGpucc, kGpuccCxGmu, "cx_gmu", kHaltClears, true) ||
        !clockOn (fGpucc, kGpuccDemet, "demet", kHaltClears, false)) {
        return false;
    }
    // The SMMU's vote branch needs AHB, which is why it comes after the list above.
    (void) clockOn (fGpucc, kGpuccSmmuVote, "smmu vote", kHaltClears, false);

    // The always-on counter is a liveness check of the GMU's always-on domain, not of the 500 MHz
    // source this phase sets up: it is clocked by bi_tcxo, so a dead gmu_clk_src would leave it ticking.
    uint32_t before = read32 (fGmu, kGmuAlwaysOnLo);
    IODelay (kCounterWindowUs);
    uint32_t after = read32 (fGmu, kGmuAlwaysOnLo);
    uint32_t ticks = after - before;
    IOLog ("M2582Gpu: 1: GMU crystal counter %u -> %u (%u ticks in %u us, %u a 19.2 MHz crystal "
        "implies)\n", before, after, ticks, kCounterWindowUs, kCounterExpected);
    if (ticks == 0) {
        IOLog ("M2582Gpu: 1: the counter did not move: the GMU's always-on domain has no clock\n");
        return false;
    }
    if (ticks + kCounterExpected / 10 < kCounterExpected ||
        ticks > kCounterExpected + kCounterExpected / 10) {
        // Reported, not fatal: 19.2 MHz is this board's timebase rather than something this driver
        // measured, and the source checks below are what decide the phase.
        IOLog ("M2582Gpu: 1: %u ticks is outside 10%% of the %u such a crystal implies\n", ticks,
            kCounterExpected);
    }

    // What actually decides the phase: the branch that consumes PLL0 reports running (it is `must`),
    // PLL0 is locked, and both clock sources read back as programmed. The last one is a write echo --
    // it proves the mux and divider latched, not that the muxed parent toggles -- so it is stated as
    // exactly that and the two GMU bus clocks, which cannot be observed, are not claimed.
    uint32_t gmuCfg = read32 (fGpucc, kGmuRcgr + 4);
    uint32_t hubCfg = read32 (fGpucc, kHubRcgr + 4);
    bool sources = ((gmuCfg & kRcgCfgMask) == kRcgGmuCfg) && ((hubCfg & kRcgCfgMask) == kRcgHubCfg);
    IOLog ("M2582Gpu: 1: clock sources latched gmu=%08x hub=%08x -> %s (a register echo, not a "
        "measurement of the parent)\n", gmuCfg, hubCfg,
        sources ? "as programmed" : "NOT as programmed");
    IOLog ("M2582Gpu: 1: gcc ddrss_gpu_axi=%08x and gemnoc=%08x are not observable here "
        "(BRANCH_HALT_SKIP and hardware-gated); phase 1 does not claim them\n",
        read32 (fGcc, kGccDdrssGpuAxiCbcr), read32 (fGcc, kGccGpuGemnocGfxCbcr));
    return sources;
}

// The APSS RSC, read only. Two things this establishes before anything is written to it:
//
//   1. the controller version, which decides whether a TCS register is at 0x14/0x18/0x1c or 0x24/0x28/0x2c
//      (rpmh-rsc.c reads RSC_DRV_ID and picks the table by major version);
//   2. how many TCSes exist and what they currently look like.
//
// The TCS that carries an active-only vote is not a register the AP can pick freely: it is assigned by the
// vendor's qcom,tcs-config, which on this board's live DT is <ACTIVE 3, SLEEP 2, WAKE 2, CONTROL 0, SOLVER 1>.
// Walking them in order and skipping CONTROL_TCS leaves ACTIVE 0..2, SLEEP 3..4, WAKE 5..6, SOLVER 7 --
// the derivation is printed so a wrong assumption is visible in the log instead of being a surprise in the
// write path.
void
M2582Gpu::reportRsc (void)
{
    if (fRsc.base == nullptr) {
        return;
    }
    uint32_t id = read32 (fRsc, kRscId);
    uint32_t major = (id >> 16) & 0xffu;
    uint32_t minor = (id >> 8) & 0xffu;
    uint32_t control = (major >= 3) ? kRscV3Control : kRscV2Control;
    uint32_t status = (major >= 3) ? kRscV3Status : kRscV2Status;
    uint32_t cmdEnable = (major >= 3) ? kRscV3CmdEnable : kRscV2CmdEnable;
    uint32_t config = read32 (fRsc, kRscPrtnChld);
    uint32_t tcsCount = (config >> (kRscNumTcsShift * kRscDrvId)) & 0x3fu;
    uint32_t ncpt = (config >> kRscNcptShift) & 0x1fu;

    IOLog ("M2582Gpu: rsc id=%08x (v%u.%u) config=%08x tcs=%u cmds_per_tcs=%u\n", id, major, minor,
        config, tcsCount, ncpt);
    IOLog ("M2582Gpu: rsc offsets taken from the v%u table: control=%#x status=%#x cmd_enable=%#x\n",
        (major >= 3) ? 3u : 2u, control, status, cmdEnable);
    if (tcsCount == 0 || tcsCount > kRscMaxTcs) {
        IOLog ("M2582Gpu: rsc reports %u TCSes, which is not a usable count; not reading them\n",
            tcsCount);
        return;
    }
    for (uint32_t tcs = 0; tcs < tcsCount; tcs++) {
        uint32_t base = kRscTcsOff + kRscTcsStride * tcs;
        uint32_t ctl = read32 (fRsc, base + control);
        uint32_t st = read32 (fRsc, base + status);
        uint32_t en = read32 (fRsc, base + cmdEnable);
        IOLog ("M2582Gpu: rsc tcs%u control=%08x status=%08x cmd_enable=%08x%s\n", tcs, ctl, st, en,
            (ctl & (kRscAmcEnable | kRscAmcTrigger)) ? " (amc busy/enabled)" : "");
    }
    // tuna.dtsi's rsc node is <ACTIVE_TCS 3> <SLEEP_TCS 2> <WAKE_TCS 2> <CONTROL_TCS 0>, and rpmh hands
    // out ids by walking those pairs in order, so ACTIVE is the first three.
    IOLog ("M2582Gpu: rsc active-only TCS group is derived as ids 0-%u; the vote uses %u. Nothing has "
        "been written to the RSC\n", kRscActiveTcs + 2u, kRscActiveTcs);
}

// Is the RSC's active-only TCS idle, i.e. is there a state where a vote could be issued at all? Reported
// only: a write here is the step that can stall the RSC, so it stays gated on a boot argument of its own.
bool
M2582Gpu::rscActiveTcsIdle (void)
{
    if (fRsc.base == nullptr) {
        return false;
    }
    uint32_t id = read32 (fRsc, kRscId);
    uint32_t major = (id >> 16) & 0xffu;
    uint32_t control = (major >= 3) ? kRscV3Control : kRscV2Control;
    uint32_t base = kRscTcsOff + kRscTcsStride * kRscActiveTcs;
    uint32_t ctl = read32 (fRsc, base + control);

    return (ctl & (kRscAmcEnable | kRscAmcTrigger)) == 0;
}


// One active-only vote on the APSS RSC. The value is the CORNER INDEX into the resource's level table, not
// the level's value: rpmhpd_send_corner() puts the index in cmd.data, and the table is what
// reportCmdDb() prints with indices. The sequence follows rpmh-rsc.c's __tcs_set_trigger(): clear the
// trigger, then the mode enable, then raise them in order, each write read back, and never tear down a
// transfer that has not been seen to finish -- a TCS that is still running is left alone and reported.
bool
M2582Gpu::rscVote (uint32_t address, uint32_t corner, const char *name)
{
    if (fRsc.base == nullptr) {
        IOLog ("M2582Gpu: vote %s: the RSC window is not mapped\n", name);
        return false;
    }
    uint32_t id = read32 (fRsc, kRscId);
    uint32_t major = (id >> 16) & 0xffu;
    if (id == 0xffffffffu || id == 0) {
        IOLog ("M2582Gpu: vote %s: the RSC reads %08x, which is not a version; refusing\n", name, id);
        return false;
    }
    bool v3 = major >= 3;
    uint32_t control = v3 ? kRscV3Control : kRscV2Control;
    uint32_t status = v3 ? kRscV3Status : kRscV2Status;
    uint32_t cmdEnable = v3 ? kRscV3CmdEnable : kRscV2CmdEnable;
    uint32_t cmdMsgId = v3 ? kRscV3CmdMsgId : kRscV2CmdMsgId;
    uint32_t cmdAddr = v3 ? kRscV3CmdAddr : kRscV2CmdAddr;
    uint32_t cmdData = v3 ? kRscV3CmdData : kRscV2CmdData;
    uint32_t cmdStatus = v3 ? kRscV3CmdStatus : kRscV2CmdStatus;
    uint32_t cmdRespData = v3 ? kRscV3CmdRespData : kRscV2CmdRespData;
    uint32_t config = read32 (fRsc, kRscPrtnChld);
    uint32_t tcsCount = (config >> (kRscNumTcsShift * kRscDrvId)) & 0x3fu;
    uint32_t tcs = kRscTcsOff + kRscTcsStride * kRscActiveTcs;
    uint32_t ctl = read32 (fRsc, tcs + control);
    uint32_t enabled = read32 (fRsc, tcs + cmdEnable);

    if (kRscActiveTcs >= tcsCount || tcsCount < 3) {
        IOLog ("M2582Gpu: vote %s: TCS%u / count %u on drv%u does not match this board's "
            "ACTIVE(0..2) layout; refusing\n", name, kRscActiveTcs, tcsCount, kRscDrvId);
        return false;
    }
    if ((ctl & (kRscAmcEnable | kRscAmcTrigger)) || enabled != 0) {
        IOLog ("M2582Gpu: vote %s: TCS%u is still in use (control %08x cmd_enable %08x); not competing\n",
            name, kRscActiveTcs, ctl, enabled);
        return false;
    }
    // Everything the write depends on, before the first store.
    IOLog ("M2582Gpu: vote %s: addr=%08x corner=%u on TCS%u of %u, layout v%u, base=%llx stride=%#x "
        "control=%08x status=%08x cmd_enable=%08x\n", name, address, corner, kRscActiveTcs, tcsCount,
        v3 ? 3u : 2u, (unsigned long long) fRsc.physical, kRscTcsStride, ctl, read32 (fRsc, tcs + status),
        enabled);

    // Ordered clears with a read-back each, as rpmh-rsc.c requires.
    *(volatile uint32_t *) (fRsc.base + tcs + control) = ctl & ~kRscAmcTrigger;
    __asm__ volatile ("dsb sy" : : : "memory");
    if (read32 (fRsc, tcs + control) & kRscAmcTrigger) {
        IOLog ("M2582Gpu: vote %s: the trigger will not clear; leaving TCS%u alone\n", name,
            kRscActiveTcs);
        return false;
    }
    *(volatile uint32_t *) (fRsc.base + tcs + control) = read32 (fRsc, tcs + control) & ~kRscAmcEnable;
    __asm__ volatile ("dsb sy" : : : "memory");

    *(volatile uint32_t *) (fRsc.base + tcs + cmdMsgId) = kRscMsgIdWriteAck;
    *(volatile uint32_t *) (fRsc.base + tcs + cmdAddr) = address;
    *(volatile uint32_t *) (fRsc.base + tcs + cmdData) = corner;
    *(volatile uint32_t *) (fRsc.base + tcs + cmdEnable) = 1u;
    __asm__ volatile ("dsb sy" : : : "memory");

    *(volatile uint32_t *) (fRsc.base + tcs + control) = kRscAmcEnable;
    __asm__ volatile ("dsb sy" : : : "memory");
    *(volatile uint32_t *) (fRsc.base + tcs + control) = kRscAmcEnable | kRscAmcTrigger;
    __asm__ volatile ("dsb sy" : : : "memory");

    // A second, not ten milliseconds: rpmh_write() waits ten seconds, and a rail vote is not fast.
    // A stale completion from an earlier transfer on this TCS would read as success, so clear it and
    // then require the command to be seen issued before it is seen complete.
    *(volatile uint32_t *) (fRsc.base + tcs + cmdStatus) = 0;
    __asm__ volatile ("dsb sy" : : : "memory");
    bool done = false, issued = false;
    for (uint32_t i = 0; i < 100000; i++) {
        uint32_t cmd = read32 (fRsc, tcs + cmdStatus);
        if (cmd & kRscCmdStatusIssued) {
            issued = true;
        }
        if ((cmd & kRscCmdStatusComplete) && issued) {
            done = true;
            break;
        }
        IODelay (1);
    }
    uint32_t cmdStatusValue = read32 (fRsc, tcs + cmdStatus);
    uint32_t statusValue = read32 (fRsc, tcs + status);
    uint32_t respDataValue = read32 (fRsc, tcs + cmdRespData);

    if (done) {
        // Only a finished transfer may be taken down: clear the command, then the trigger and the enable.
        *(volatile uint32_t *) (fRsc.base + tcs + cmdEnable) = 0;
        __asm__ volatile ("dsb sy" : : : "memory");
        *(volatile uint32_t *) (fRsc.base + tcs + control) =
            read32 (fRsc, tcs + control) & ~kRscAmcTrigger;
        __asm__ volatile ("dsb sy" : : : "memory");
        *(volatile uint32_t *) (fRsc.base + tcs + control) =
            read32 (fRsc, tcs + control) & ~kRscAmcEnable;
        __asm__ volatile ("dsb sy" : : : "memory");
    } else {
        // Do not touch a TCS whose transfer has not been seen to end: clearing its control word under a
        // running AMC is how the RSC is left wedged.
        IOLog ("M2582Gpu: vote %s: no completion after 1 s; the TCS is left as it is on purpose\n", name);
    }
    IOLog ("M2582Gpu: vote %s: %s (cmd_status %08x resp %08x status %08x control %08x)\n", name,
        done ? "completed" : "did NOT complete", cmdStatusValue, respDataValue, statusValue,
        read32 (fRsc, tcs + control));
    return done;
}

// Bring CX up once this module holds its rail vote. gdsc.c's own enable path is: get the rail, then clear
// SW_COLLAPSE with RETAIN_FF set, and do not trust the status bit to come good. We can now do the first
// part because the vote above is ours, so the second part is no longer the "unqualified write" it was
// before: it is backed by a level this kernel put there.
bool
M2582Gpu::requestCxUp (void)
{
    uint32_t gdscr = read32 (fGpucc, kCxGdscr);

    IOLog ("M2582Gpu: CX request: GDSCR was %08x (collapse %u, retain_ff %u)\n", gdscr,
        (gdscr & kGdscCollapse) ? 1u : 0u, (gdscr & kGdscRetainFf) ? 1u : 0u);
    // Written untracked on purpose: gdsc.c's own enable path leaves this domain requested and does not
    // wait for it (its status bit "never comes good" here), and a rollback that writes the collapse bit
    // back would collapse a domain this same run just asked up -- the sequence the header forbids.
    *(volatile uint32_t *) (fGpucc.base + kCxGdscr) = (gdscr | kGdscRetainFf) & ~kGdscCollapse;
    __asm__ volatile ("dsb sy" : : : "memory");
    // A short sample only, for the log. Nobody waits 1250 ms inside the I/O config thread's match.
    (void) waitBits (fGpucc, kCxGdscr, kGdscPowerOn, kGdscPowerOn, 20000);
    IOLog ("M2582Gpu: CX request: GDSCR now %08x, status %08x (a short sample; gdsc.c does not wait "
        "for this domain either)\n", read32 (fGpucc, kCxGdscr), read32 (fGpucc, kCxGdsHwCtrl));
    return true;
}

// Give the rail back. The GDSCR is not touched here: requestCxUp() wrote it through writeTracked, so the
// rollback already puts the collapse bit back where it was found. What the rollback cannot undo is the
// RPMh vote, which is not a register in any window this module tracks -- level 0 is a real "no vote" entry
// in this board's cx.lvl table, and releasing it is what a later phase would have to do anyway.
void
M2582Gpu::restoreCx (void)
{
    if (fVotedMxc && fMxcLevelAddr != 0) {
        IOLog ("M2582Gpu: releasing the mxc.lvl vote (was corner %u, now 0)\n", fMxcVoteCorner);
        if (rscVote (fMxcLevelAddr, 0, "mxc.lvl release")) {
            fVotedMxc = false;
        } else {
            IOLog ("M2582Gpu: the mxc.lvl release was refused; the GX rail stays voted\n");
        }
    }
    if (!fVotedCx || fCxLevelAddr == 0) {
        return;
    }
    IOLog ("M2582Gpu: releasing the cx.lvl vote (was %#x, now 0: no vote)\n", fCxVoteLevel);
    if (rscVote (fCxLevelAddr, 0, "cx.lvl release")) {
        fVotedCx = false;
    } else {
        IOLog ("M2582Gpu: the cx.lvl release was refused; the rail stays voted at %#x\n", fCxVoteLevel);
    }
}

bool
M2582Gpu::start (IOService *provider)
{
    unsigned phase = 0;
    uint32_t skip = 0;
    unsigned cmddb = 1;
    unsigned force = 0;
    unsigned strictCx = 0;
    unsigned keep = 0;
    unsigned rsc = 1;
    unsigned long long vote = 0, voteGfx = 0;
    unsigned long long gcc = 0, gpucc = 0, gmu = 0, gxclk = 0, cmddbBase = 0;

    // Default off: no argument, no MMIO at all.
    if (!PE_parse_boot_argn ("m2582-gpu", &phase, sizeof (phase))) {
        return false;
    }
    // The value is checked, not just its presence: PE_parse_boot_argn copies a non-numeric value into
    // the buffer (so `m2582-gpu=x` would arrive as 0x78 and look like a request to run the phase), and
    // nothing above phase 1 exists.
    if (phase > 1) {
        IOLog ("M2582Gpu: m2582-gpu=%u is not a phase this module has (0 = report, 1 = clocks); "
            "doing nothing\n", phase);
        return false;
    }
    if (gRan) {
        return false;
    }
    gRan = true;
    if (!IOService::start (provider)) {
        return false;
    }

    (void) PE_parse_boot_argn ("m2582-gpu-gcc", &gcc, sizeof (gcc));
    (void) PE_parse_boot_argn ("m2582-gpucc", &gpucc, sizeof (gpucc));
    (void) PE_parse_boot_argn ("m2582-gmu", &gmu, sizeof (gmu));
    (void) PE_parse_boot_argn ("m2582-gxclk", &gxclk, sizeof (gxclk));
    (void) PE_parse_boot_argn ("m2582-gpu-cmddb", &cmddb, sizeof (cmddb));
    (void) PE_parse_boot_argn ("m2582-gpu-cmddb-base", &cmddbBase, sizeof (cmddbBase));
    (void) PE_parse_boot_argn ("m2582-gpu-skip", &skip, sizeof (skip));
    (void) PE_parse_boot_argn ("m2582-gpu-force-base", &force, sizeof (force));
    (void) PE_parse_boot_argn ("m2582-gpu-strict-cx", &strictCx, sizeof (strictCx));
    fStrictCx = strictCx != 0;
    (void) PE_parse_boot_argn ("m2582-gpu-keep", &keep, sizeof (keep));
    fKeep = keep != 0;
    (void) PE_parse_boot_argn ("m2582-gpu-rsc", &rsc, sizeof (rsc));
    (void) PE_parse_boot_argn ("m2582-gpu-vote", &vote, sizeof (vote));
    (void) PE_parse_boot_argn ("m2582-gpu-vote-gfx", &voteGfx, sizeof (voteGfx));

    // The flags are range-checked too, for the same reason as the phase: `m2582-gpu-cmddb=off` parses
    // as the string "off" (0x66666f), which would leave the scan ON while reading like a request to
    // turn it off. Only the exact values below are accepted.
    if (cmddb > 1 || force > 1 || strictCx > 1 || keep > 1 || rsc > 1 || (skip & ~0x1fu) != 0) {
        IOLog ("M2582Gpu: refusing to run. As parsed: m2582-gpu=%u m2582-gpu-cmddb=%u "
            "m2582-gpu-rsc=%u m2582-gpu-force-base=%u m2582-gpu-strict-cx=%u m2582-gpu-keep=%u "
            "m2582-gpu-skip=%#x\n", phase, cmddb, rsc, force, strictCx, keep, skip);
        IOLog ("M2582Gpu: cmddb/force-base/strict-cx/keep take 0 or 1; skip takes the low five bits. "
            "A non-numeric value is copied in as text, so check the ones you meant to pass\n");
        return false;
    }

    if (gcc == 0) {
        gcc = kGccBase;
    }
    if (gpucc == 0) {
        gpucc = kGpuccBase;
    }
    if (gmu == 0) {
        gmu = kGmuBase;
    }
    if (gxclk == 0) {
        gxclk = kGxClkBase;
    }
    if (cmddbBase == 0) {
        cmddbBase = kCmdDbBase;
    }

    // A mistyped base is a read from whatever happens to live there, so only this board's values are
    // accepted unless the caller insists. The command DB is RAM and held to the same rule: a wrong
    // address there is a read of an unrelated page, which is exactly what the guard exists to stop.
    if (!force && (gcc != kGccBase || gpucc != kGpuccBase || gmu != kGmuBase || gxclk != kGxClkBase ||
            cmddbBase != kCmdDbBase)) {
        IOLog ("M2582Gpu: %llx/%llx/%llx/%llx/%llx is not this board's window set; refusing (use "
            "m2582-gpu-force-base=1)\n", gcc, gpucc, gmu, gxclk, cmddbBase);
        return false;
    }

    bool gccOk = mapWindow (fGcc, "gcc", gcc, kGccBytes);
    bool gpuccOk = mapWindow (fGpucc, "gpucc", gpucc, kGpuccBytes);
    bool gmuOk = mapWindow (fGmu, "gmu", gmu, kGmuBytes);
    bool gxOk = mapWindow (fGxClk, "gxclk", gxclk, kGxClkBytes);
    IOLog ("M2582Gpu: phase=%u gcc=%s gpucc=%s gmu=%s gxclk=%s\n", phase, gccOk ? "mapped" : "FAILED",
        gpuccOk ? "mapped" : "FAILED", gmuOk ? "mapped" : "FAILED", gxOk ? "mapped" : "FAILED");
    if (!gccOk || !gpuccOk) {
        return false;
    }

    // GPUCC is read on both paths, and gcc_gpu_cfg_ahb_clk is the interface clock that makes those
    // reads legal -- gcc-tuna.c forces this same bit on at probe for that reason. It is the one write
    // the read-only mode makes, it is made before the first GPUCC access, and it is what the log
    // reports so the value is not mistaken for the bootloader's.
    uint32_t cfgAhbBefore = read32 (fGcc, kGccGpuCfgAhbCbcr);
    (void) writeTracked (fGcc, kGccGpuCfgAhbCbcr, cfgAhbBefore | kCbcrEnable);
    IODelay (10);
    IOLog ("M2582Gpu: gcc gpu_cfg_ahb %08x -> %08x (the interface clock GPUCC is read through)\n",
        cfgAhbBefore, read32 (fGcc, kGccGpuCfgAhbCbcr));

    reportGccGpucc ("before");
    // The command DB has to be read before the vote: it is where cx.lvl's and mxc.lvl's addresses come
    // from, and an earlier version had the scan after the vote, which made the whole path a no-op.
    if (cmddb != 0) {
        if (mapWindow (fCmdDb, "cmd_db", cmddbBase, kCmdDbBytes)) {
            reportCmdDb ();
        } else {
            IOLog ("M2582Gpu: could not map the command DB at %llu; no rail data reported\n",
                cmddbBase);
        }
    } else {
        IOLog ("M2582Gpu: command DB scan disabled (m2582-gpu-cmddb=0); no rail data reported\n");
    }
    if (rsc != 0) {
        if (mapWindow (fRsc, "rsc", kRscBase, kRscBytes)) {
            reportRsc ();
            IOLog ("M2582Gpu: rsc active-only TCS is %s\n",
                rscActiveTcsIdle () ? "idle (a vote would be accepted)" : "BUSY (a vote now would be "
                "refused)");
            // The vote is opt-in and named: m2582-gpu-vote=<level>, a value from the cx.lvl table the scan
            // above printed. Nothing votes by default.
            if (vote != 0) {
                if (vote > 0xffffffffULL || (fCxLevelCount != 0 && vote >= fCxLevelCount)) {
                    IOLog ("M2582Gpu: -vote=%llu is out of range for cx.lvl (%u corners); nothing voted\n",
                        vote, fCxLevelCount);
                } else if (fCxLevelAddr == 0) {
                    IOLog ("M2582Gpu: vote requested but the command DB did not report cx.lvl\n");
                } else if (!rscVote (fCxLevelAddr, (uint32_t) vote, "cx.lvl")) {
                    IOLog ("M2582Gpu: the cx.lvl vote was refused; not treating CX as reachable\n");
                } else {
                    fVotedCx = true;
                    fCxVoteLevel = (uint32_t) vote;
                    IOLog ("M2582Gpu: cx.lvl voted at %#x; CX may now be requested\n", fCxVoteLevel);
                }
            }
            if (voteGfx != 0) {
                // Refused, deliberately. This board's GX rail is the mxc.lvl voter, and the board's own
                // notes say the APPS RSC must not vote Gx/mxc at all: an AP always-on 384 vote on mxc.lvl
                // is the recorded cause of the GPU's first hw init failing with -110. The GX rail belongs
                // to the GMU firmware and its voter, not to this module.
                IOLog ("M2582Gpu: -vote-gfx=%llu refused: mxc.lvl is the GX rail and this board records "
                    "an AP vote on it breaking the GPU's first hw init (-110); the GMU owns that rail\n",
                    voteGfx);
            }
            // Only with the rail voted is clearing SW_COLLAPSE a backed request rather than the unqualified
            // write the earlier phase deliberately refused to make.
            if (fVotedCx) {
                fCxRequested = requestCxUp ();
            }
        } else {
            IOLog ("M2582Gpu: could not map the APSS RSC at %llx; no RSC state reported\n",
                (unsigned long long) kRscBase);
        }
    } else {
        IOLog ("M2582Gpu: RSC probe disabled (m2582-gpu-rsc=0)\n");
    }

    // The read-only mode stops here on purpose. It has sampled GCC, GPUCC and the command DB, all of
    // which answer without this kernel enabling anything; the GMU and gxclkctl windows are *not*
    // sampled, because their access clock is GPU_CC_AHB_CLK and this mode does not enable it. A power
    // domain being up is not the same as a register interface being clocked, and the difference is what
    // hangs the AXI bus on this board.
    if (phase == 0) {
        uint32_t gdscr = 0, status = 0;
        bool cxUp = cXPowered (&gdscr, &status);
        IOLog ("M2582Gpu: read-only: CX %s; the GMU and gxclkctl windows were NOT sampled (that needs\n",
            cxUp ? "reports powered" : "does not report powered");
        IOLog ("M2582Gpu: read-only: GPU_CC_AHB_CLK, which only m2582-gpu=1 enables)\n");
        // The one write this mode makes was the interface clock; put it back so "read-only" means what
        // it says. The value it reads back is printed rather than assumed.
        unwind ();
        restoreCx ();
        IOLog ("M2582Gpu: read-only: gpu_cfg_ahb reads %08x after the restore\n",
            read32 (fGcc, kGccGpuCfgAhbCbcr));
        return false;
    }

    if (!gmuOk || !gxOk) {
        IOLog ("M2582Gpu: the GMU and gxclkctl windows are required for a phase; stopping\n");
        unwind ();
        restoreCx ();
        return false;
    }

    bool ok = phasePower (skip);
    if (ok) {
        // Only if this run actually made the GMU's register interface reachable: a phase that stopped
        // at a requested skip has not, and reading those four registers would be the exact access the
        // CX gate exists to prevent.
        if (fGmuReadable) {
            reportGpuBlock ("after");
        }
        if (fStoppedEarly) {
            IOLog ("M2582Gpu: phase 1 stopped at the requested step; the steps above it were not run, "
                "so nothing is claimed about them\n");
        } else {
            IOLog ("M2582Gpu: phase 1 finished: both clock sources echoed the values written and the "
                "GMU's always-on domain ticked (see the lines above)\n");
        }
        // Nothing in XNU owns these clocks. A later boot into Linux would reprogram PLL0 anyway
        // (gpucc-tuna probes with clk_lucid_ole_pll_configure unconditionally), but it would find GPUCC
        // branches already enabled that its own framework believes are off, and no boot here has been
        // shown to clear GPUCC state without a power cycle. So the default is to hand the block back;
        // m2582-gpu-keep=1 is for developing the next phase inside one boot.
        if (!fKeep) {
            unwind ();
            restoreCx ();
            IOLog ("M2582Gpu: teardown wrote back every register it changed; %u clock source(s) did not "
                "re-latch\n", fLatchFailures);
            if (fRestoredValid) {
                // Sampled inside unwind() before gcc_gpu_cfg_ahb went back: reading GPUCC now would be
                // the unclocked access this module exists to avoid.
                IOLog ("M2582Gpu: at teardown: gmu_clk_src=%08x hub_clk_src=%08x pll0 mode=%08x "
                    "gmu_clk_cmd=%08x\n", fRestored[0], fRestored[1], fRestored[2], fRestored[3]);
            }
            IOLog ("M2582Gpu: phase 1 left the block handed back (m2582-gpu-keep=1 keeps it instead)\n");
        } else {
            IOLog ("M2582Gpu: phase 1 kept what it lit (m2582-gpu-keep=1); only a power cycle is "
                "known to clear it\n");
        }
    } else {
        // Reported before the rollback, because afterwards gcc_gpu_cfg_ahb is back to the bootloader's
        // value and reading GPUCC would be the unclocked access this module exists to avoid.
        reportGccGpucc ("the state the phase reached");
        unsigned written = fChangeCount;
        unwind ();
        restoreCx ();
        IOLog ("M2582Gpu: phase 1 stopped; %u register(s) written back, %u clock source(s) did not "
            "re-latch\n", written, fLatchFailures);
        if (fRestoredValid) {
            IOLog ("M2582Gpu: at teardown: gmu_clk_src=%08x hub_clk_src=%08x pll0 mode=%08x "
                "gmu_clk_cmd=%08x\n", fRestored[0], fRestored[1], fRestored[2], fRestored[3]);
        }
    }
    // Nothing owns the GPU yet, so the service unpublishes itself instead of staying in the registry
    // as a node with no behaviour.
    return false;
}

void
M2582Gpu::stop (IOService *provider)
{
    IOService::stop (provider);
}
