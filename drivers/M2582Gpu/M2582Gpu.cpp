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
//   m2582-gpu=N        0 = read-only report, 1 = phase 1 (clocks + CX + PLL0 + GMU counter),
//                      2 = phase 1 + phase 2 (SMMU stream 5 + gen80600_gmu.bin load/boot + HFI queues),
//                      3 = phase 1..3 (perf/BW HFI tables + OOB GPU grant + GX GDSC + RBBM status),
//                      4 = phase 1..4 (GFX SMMU cb0 + SQE/AQE ucode + CP RB + PM4 proof)
//   m2582-gpu-keep=1   keep what the requested phase lit (default tears everything down cleanly)
//   m2582-gpu-skip=M   phase 1 step bitmask (0x1..0x1f)
//   m2582-gpu-bw=0|1   phase 3 DDR bandwidth voting (default 1)
//   m2582-gpu-speed=N  phase 3 initial OPP index 1..11 (default 3 = 510 MHz)
//   m2582-gpu-strict-cx=1 / m2582-gpu-cmddb=0 / m2582-gpu-rsc=0 / m2582-gpu-vote=L / m2582-gpu-force-base=1
//
// The archive is built by scripts/build-m2582-gpu.py and linked via CONFIG_XNU_EXTRA_LD_ARCHIVES.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <libkern/zlib.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>

#include "A825Phase4.h"

extern "C" int native_ram_block_gpu_addon (const uint8_t **data, uint64_t *bytes) __attribute__((weak_import));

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

// ---- phase 2/3 windows & Gen8 (SM8735 "tuna", gen8_6_0) constants ------------------------------------
constexpr uint64_t kGpuCoreBase = 0x03d00000;  // gpu@3d00000, size 0x60000 covers RBBM/CP/GBIF + RSCC (+0x50000)
constexpr uint32_t kGpuCoreBytes = 0x60000;
constexpr uint32_t kRsccOffset  = 0x50000;
constexpr uint64_t kCxMemBase   = 0x03d9e000;  // cx_mem, 0x2000
constexpr uint32_t kCxMemBytes  = 0x2000;
constexpr uint64_t kGmuSmmuBase = 0x03da0000;  // gpu_smmu@3da0000, 0x40000
constexpr uint32_t kGmuSmmuBytes = 0x40000;

constexpr uint32_t kGmuSplitBytes = 0x37000;   // byte boundary between fGpuCore and fGmu
constexpr uint32_t kG8RbbmStatus      = 0x00012;
constexpr uint32_t kG8RbbmInt0Status  = 0x0006a;
constexpr uint32_t kG8CpRbBase        = 0x00800;
constexpr uint32_t kG8GbifCxConfig    = 0x03c00;
constexpr uint32_t kG8GbifQsbSide0    = 0x03c03;
constexpr uint32_t kG8CxMiscSwFuse    = 0x00400; // word index inside fCxMem (0x3d9e000 + 0x1000)

constexpr uint32_t kG8GmuItcmStart    = 0x1b400;
constexpr uint32_t kG8GmuDtcmStart    = 0x1c400;
constexpr uint32_t kG8GmuCoreFwVer    = 0x1d3f8;
constexpr uint32_t kG8GmuIcacheCfg    = 0x1f400;
constexpr uint32_t kG8GmuDcacheCfg    = 0x1f401;
constexpr uint32_t kG8GmuSysBusCfg    = 0x1f40f;
constexpr uint32_t kG8GmuMrcQosCtrl   = 0x1f50b;
constexpr uint32_t kG8GmuPwrClkStatus = 0x1f7e8;
constexpr uint32_t kG8GmuRpmhPwrState = 0x1f7e9;
constexpr uint32_t kG8GmuFalIntf      = 0x1f7ec;
constexpr uint32_t kG8GmuFalNextIntf  = 0x1f7ed;
constexpr uint32_t kG8GmuCm3Sysreset  = 0x1f800;
constexpr uint32_t kG8GmuCm3BootCfg   = 0x1f801;
constexpr uint32_t kG8GmuHostStateClr = 0x1f813; // cleared by gen8_gmu_register_config
constexpr uint32_t kG8GmuCm3InitRes   = 0x1f81c;
constexpr uint32_t kG8GmuCm3Cfg       = 0x1f82d;
constexpr uint32_t kG8GmuHfiCtrlSt    = 0x1f980;
constexpr uint32_t kG8GmuHfiQtblInfo  = 0x1f984;
constexpr uint32_t kG8GmuHfiQtblAddr  = 0x1f985;
constexpr uint32_t kG8GmuHfiCtrlInit  = 0x1f986;
constexpr uint32_t kG8GmuG2hIntrClr   = 0x1f991;
constexpr uint32_t kG8GmuG2hIntrInfo  = 0x1f992;
constexpr uint32_t kG8GmuG2hIntrMask  = 0x1f993;
constexpr uint32_t kG8GmuH2gIntrSet   = 0x1f994;
constexpr uint32_t kG8GmuH2gIntrClr   = 0x1f995;
constexpr uint32_t kG8GmuGeneral8     = 0x1f9c8;
constexpr uint32_t kG8GmuGeneral9     = 0x1f9c9;
constexpr uint32_t kG8GmuGeneral10    = 0x1f9ca;
constexpr uint32_t kG8GmuGeneral11    = 0x1f9cb;
constexpr uint32_t kG8GmuAoIntrClr    = 0x23b04;
constexpr uint32_t kG8GmuAoIntrSt     = 0x23b05;
constexpr uint32_t kG8GmuAoIntrMask   = 0x23b06;
constexpr uint32_t kG8GmuRsccReq      = 0x23b07;
constexpr uint32_t kG8GmuRsccAck      = 0x23b08;
constexpr uint32_t kG8GmuAhbFence0    = 0x23b11;

constexpr uint32_t kG8RsccStatus0Drv0 = 0x00004;
constexpr uint32_t kG8RsccSeqBusyDrv0 = 0x00101;
constexpr uint32_t kG8GmuChipIdTuna   = 0x08060000u; // gen8_6_0

constexpr uint32_t kGmuStream         = 5;
constexpr uint32_t kGmuMatch          = 1;
constexpr uint32_t kGmuCtx            = 1;
constexpr uint32_t kGmuItcmIova       = 0x00000000u;
constexpr uint32_t kGmuDtcmIova       = 0x10004000u;
constexpr uint32_t kGmuTcmBytes       = 0x4000u;
constexpr uint32_t kGmuIcacheIova     = 0x00004000u;
constexpr uint32_t kGmuIcacheBytes    = 0x1000000u - 0x4000u;
constexpr uint32_t kGmuDummyIova      = 0x60000000u;
constexpr uint32_t kGmuDummyBytes     = 0x4000u;
constexpr uint32_t kGmuLogIova        = 0x60004000u;
constexpr uint32_t kGmuLogBytes       = 0x4000u;
constexpr uint32_t kGmuHfiIova        = 0x60008000u;
constexpr uint32_t kGmuHfiBytes       = 0x4000u;
constexpr uint32_t kGmuDebugIova      = 0x60400000u;
constexpr uint32_t kGmuDebugBytes     = 0x7000u;
constexpr uint32_t kGmuNmiPatchAddr   = 0x13694u;

constexpr uint32_t kHfiQueues         = 3;
// HFI_TABLE_QHDRS in a6xx_hfi.h: 3 default queues plus 14 dispatch slots the firmware fills in.
constexpr uint32_t kHfiTableQhdrs     = 17;
constexpr uint32_t kHfiQueueWords     = 1024;
constexpr uint32_t kHfiMsgBwTable     = 3;
constexpr uint32_t kHfiMsgStart       = 10;
constexpr uint32_t kHfiMsgCoreFwStart = 14;
constexpr uint32_t kHfiMsgTable       = 15;
constexpr uint32_t kHfiMsgGxBwPerfVote = 30;
constexpr uint32_t kHfiMsgPrepSlumber = 33;
constexpr uint32_t kHfiF2hError       = 100;
constexpr uint32_t kHfiTableGpuPerf   = 1;

constexpr uint32_t kSmmuIdr0          = 0x20;
constexpr uint32_t kSmmuIdr1          = 0x24;
constexpr uint32_t kSmmuIdr2          = 0x28;
constexpr uint32_t kSmmuScr0          = 0x00;
constexpr uint32_t kSmmuGfsr          = 0x48;
constexpr uint32_t kSmmuGfsynr0       = 0x50;
constexpr uint32_t kSmmuGfsynr1       = 0x54;
constexpr uint32_t kSmmuTlbAllNsnH    = 0x68;
constexpr uint32_t kSmmuTlbAllH       = 0x6c;
constexpr uint32_t kSmmuTlbGSync      = 0x70;
constexpr uint32_t kSmmuTlbGStatus    = 0x74;
constexpr uint32_t kSmmuSmrValid      = 1u << 31;
constexpr uint32_t kSmmuS2crFault     = 2u << 16;
constexpr uint32_t kSmmuCbarStage1    = (1u << 16) | (3u << 8) | (0xfu << 12);
constexpr uint32_t kSmmuCbSctlr       = 0x00;
constexpr uint32_t kSmmuCbTcr2        = 0x10;
constexpr uint32_t kSmmuCbTtbr0       = 0x20;
constexpr uint32_t kSmmuCbTtbr1       = 0x28;
constexpr uint32_t kSmmuCbTcr         = 0x30;
constexpr uint32_t kSmmuCbMair0       = 0x38;
constexpr uint32_t kSmmuCbMair1       = 0x3c;
constexpr uint32_t kSmmuCbFsr         = 0x58;
constexpr uint32_t kSmmuCbFar         = 0x60;
constexpr uint32_t kSmmuCbFsynr0      = 0x68;
constexpr uint32_t kSmmuCbTlbiasid    = 0x610;
constexpr uint32_t kSmmuCbTlbsync     = 0x7f0;
constexpr uint32_t kSmmuCbTlbstatus   = 0x7f4;
// M | TRE | AFE | CFRE | CFIE | S1_ASIDPNE, the set arm-smmu.c:1723-1731 programs for a stage-1
// context. CFIE (BIT(6)) is what turns a context fault into an interrupt instead of a silent stall.
constexpr uint32_t kSmmuSctlrOn       = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) |
                                        (1u << 6) | (1u << 12);
constexpr uint32_t kSmmuSctlrGfx      = kSmmuSctlrOn | (1u << 8); // + HUPCF
// IDR2 reports IAS=36, OAS=36 (0x00005511): T0SZ = 64 - 36 = 28, matching TCR2 PA=36 (1).
constexpr uint32_t kSmmuTcr36Bits     = 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23);
constexpr uint32_t kSmmuTcr2          = 1u | (1u << 4) | (7u << 15);
constexpr uint32_t kSmmuMair0         = 0xf404ff44u;
// CBnFSR's fault bits, and exactly arm-smmu.h:218-224's ARM_SMMU_CB_FSR_FAULT:
// MULTI(31) | SS(30) | UUT(8) | ASF(7) | TLBLKF(6) | TLBMCF(5) | EF(4) | PF(3) | AFF(2) | TF(1).
// The register is write-1-to-clear, so writing this mask clears them. Two traps live next door:
// FSR[10:9] is FORMAT (arm-smmu.h:203) and is 2 for every AArch64 context -- an earlier run of this
// module read 0x00000400 on a clean context -- so adding those bits to this mask, or testing `fsr != 0`
// instead of `fsr & this`, reports a fault forever. The observed 0x402 is therefore FORMAT=2 plus TF,
// i.e. one translation fault, not two. SS(30) is a real status bit and is part of this mask (Linux
// clears CBnFSR with exactly this value, arm-smmu.c:1692). SS only becomes relevant when a fault stalls,
// and stalling is CFCFG (SCTLR bit 7) -- kSmmuSctlrOn leaves it clear, so faults terminate and SS is
// expected to stay 0; if CFCFG is ever set, clearing FSR would need a CBn_RESUME=TERMINATE as well
// (arm-smmu.c:476-481).
constexpr uint32_t kSmmuFsrAll        = 0xc00001feu;
constexpr uint64_t kPteTable          = 3ULL;
constexpr uint64_t kPtePage           = 3ULL;
constexpr uint64_t kPteGmu            = (2ULL << 8) | (1ULL << 10) | (1ULL << 11);
// (2 << 6) is 0x80 = BIT(7) = PTE_RDONLY (AP[2]) -- see arch/arm64/include/asm/pgtable-hwdef.h:167-168,
// where PTE_USER (AP[1]) is BIT(6) and PTE_RDONLY (AP[2]) is BIT(7). So this really is a read-only
// mapping for EL1/EL0, which is what mainline gives the SQE/AQE firmware (MSM_BO_GPU_READONLY ->
// IOMMU_READ only). Do not "fix" it to (1 << 6): that would make the firmware pages writable and
// EL0-accessible.
constexpr uint64_t kPteGfxRo          = kPteGmu | (2ULL << 6);
constexpr uint64_t kPteAddrMask       = 0x0000fffffffff000ULL;
constexpr unsigned kMaxPtTables       = 64;
constexpr unsigned kBwLevelsMax       = 16;

// Phase 4 GFX SMMU (stream 0 -> ctx 0) & CP buffers (well above GMEM VA [0x04000000, 0x04260000)).
constexpr uint32_t kGfxStream         = 0;
constexpr uint32_t kGfxMatch          = 0;
constexpr uint32_t kGfxCtx            = 0;
// The board's GPU node declares two iommus entries, <&gpu_smmu 0 0> and <&gpu_smmu 1 0>
// (meizu-m2582.dts:216-217). arm-smmu gives every SID of one device the same context bank, so
// stream 1 needs its own stream-match register pointing at the same context: an unmatched stream is
// bypassed, and with IOVAs like 0x10000000 (the SQE firmware) a bypass means "use the IOVA as a
// physical address", which lands in a window with no slave. On this GPU an access with no slave
// response is not an error response, it wedges the AXI port -- the whole boot then dies silently
// when the CPU next reads a GPU register. Stream 1 therefore gets SMR slot 2 (slot 1 belongs to the
// GMU's stream 5).
constexpr uint32_t kGfxStream2        = 1;
constexpr uint32_t kGfxMatch2         = 2;
constexpr uint32_t kGfxSqeIova        = 0x10000000u;
constexpr uint32_t kGfxAqeIova        = 0x10100000u;
constexpr uint32_t kGfxRbIova         = 0x10200000u;
constexpr uint32_t kGfxMemptrsIova    = 0x10210000u;
constexpr uint32_t kGfxPwrupIova      = 0x10220000u;
constexpr uint32_t kGfxScratchIova    = 0x10230000u;
constexpr uint32_t kGfxPwrupBytes     = 8192u;
constexpr uint32_t kGfxMemptrsBytes   = 4096u;
constexpr uint32_t kGfxScratchBytes   = 4096u;
constexpr unsigned kBwWords           = 32 + 8 * kBwLevelsMax;

struct GpuBlock {
    uint32_t iova;
    uint32_t size;
    IOBufferMemoryDescriptor *desc;
    uint8_t *virt;
    uint64_t phys0;
    bool uncached;
};

struct GpuPt {
    IOBufferMemoryDescriptor *desc;
    uint64_t *virt;
    uint64_t phys;
    bool dirty;
};

struct GpuPtSet {
    GpuPt tables[kMaxPtTables]{};
    unsigned count{0};
};

struct FwBlockHeader {
    uint32_t address;
    uint32_t size;
    uint32_t type;
    uint32_t value;
};

struct HfiQueueHeader {
    uint32_t status, iova, type, size, msg_size, dropped, rx_watermark, tx_watermark;
    uint32_t rx_request, tx_request, read_index, write_index;
};

struct HfiTableHeader {
    uint32_t version, size, qhdr0_offset, qhdr_size, num_queues, active_queues;
};

static uint32_t __attribute__((noinline))
mmioLoad32 (const volatile uint8_t *base, uint32_t off)
{
    uint32_t val;
    __asm__ volatile ("ldr %w0, [%1]" : "=r"(val) : "r"(base + off) : "memory");
    return val;
}

static void __attribute__((noinline))
mmioStore32 (volatile uint8_t *base, uint32_t off, uint32_t val)
{
    __asm__ volatile ("str %w0, [%1]" : : "r"(val), "r"(base + off) : "memory");
}

// arm-smmu.c:1735-1748 arm_smmu_id_size_to_bits: IDR2 encodes an address size class, not a width.
static uint32_t
smmuIdSizeToBits (uint32_t code)
{
    switch (code) {
    case 0: return 32;
    case 1: return 36;
    case 2: return 40;
    case 3: return 42;
    case 4: return 44;
    case 5: return 48;
    default: return 0;
    }
}

static void
cleanCache (const void *ptr, uint32_t bytes)
{
    uintptr_t start = (uintptr_t) ptr & ~63ULL;
    uintptr_t end = (uintptr_t) ptr + bytes;
    for (uintptr_t p = start; p < end; p += 64) {
        __asm__ volatile ("dc civac, %0" : : "r"(p) : "memory");
    }
    __asm__ volatile ("dsb sy" : : : "memory");
}

// bzero() cannot be used on an uncached block. The kernel's bzero issues `dc zva`, which is only
// defined on cacheable Normal memory; for a kIOMapInhibitCache block this core raises an alignment
// fault (ESR 0x96000061, far = the zva operand) instead of zeroing. The phase-2 measurement died
// exactly there: pc = _bzero+0x48, the `dc zva` itself, called from phaseGmuBoot while clearing the
// 16 KiB ITCM block. Store through a volatile pointer instead -- the same access shape the firmware
// load already uses -- so the loop cannot be turned back into a bulk memset.
static void
zeroBlock (void *ptr, uint32_t bytes)
{
    volatile uint32_t *words = (volatile uint32_t *) ptr;
    volatile uint8_t *bytesPtr = (volatile uint8_t *) ptr;
    uint32_t wordCount = bytes >> 2;
    for (uint32_t i = 0; i < wordCount; ++i) {
        words[i] = 0;
    }
    for (uint32_t i = wordCount << 2; i < bytes; ++i) {
        bytesPtr[i] = 0;
    }
}

// Same reason as zeroBlock: a bulk copy into an uncached block is not a plain store loop on this
// core, so place firmware bytes through volatile 32-bit stores when the destination is uncached.
// Every block this firmware targets today is cacheable (the large 0x15868-byte ICACHE segment);
// the uncached DMEM/HFI blocks only ever carry runtime structures that are written word by word.
static void
copyBlockBytes (void *dst, const void *src, uint32_t bytes, bool uncached)
{
    if (!uncached) {
        memcpy (dst, src, bytes);
        return;
    }
    volatile uint32_t *words = (volatile uint32_t *) dst;
    const uint32_t *srcWords = (const uint32_t *) src;
    uint32_t wordCount = bytes >> 2;
    for (uint32_t i = 0; i < wordCount; ++i) {
        words[i] = srcWords[i];
    }
    volatile uint8_t *bytesPtr = (volatile uint8_t *) dst;
    for (uint32_t i = wordCount << 2; i < bytes; ++i) {
        bytesPtr[i] = ((const uint8_t *) src)[i];
    }
}

static voidpf
addonZalloc (voidpf /*opaque*/, uInt items, uInt size)
{
    vm_size_t bytes = (vm_size_t) items * size + 16;
    uint8_t *blk = (uint8_t *) IOMallocZero (bytes);
    if (!blk) {
        return Z_NULL;
    }
    memcpy (blk, &bytes, sizeof (bytes));
    return blk + 16;
}

static void
addonZfree (voidpf /*opaque*/, voidpf address)
{
    if (!address) {
        return;
    }
    uint8_t *blk = (uint8_t *) address - 16;
    vm_size_t bytes = 0;
    memcpy (&bytes, blk, sizeof (bytes));
    IOFree (blk, bytes);
}

static int32_t
smcCall (uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t *out1)
{
    uint64_t session = 0;
    bool resume = false;
    int busyRetries = 0;
    for (int i = 0; i < 100; ++i) {
        register uint64_t x0 __asm__("x0") = resume ? 1ULL : fn;
        register uint64_t x1 __asm__("x1") = a1;
        register uint64_t x2 __asm__("x2") = a2;
        register uint64_t x3 __asm__("x3") = a3;
        register uint64_t x4 __asm__("x4") = a4;
        register uint64_t x5 __asm__("x5") = a5;
        register uint64_t x6 __asm__("x6") = session;
        register uint64_t x7 __asm__("x7") = 0;
        __asm__ volatile ("smc #0"
            : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
            :
            : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        session = x6;
        if (x0 == 1ULL) {
            /* QCOM_SCM_INTERRUPTED: re-issue the same call with x0=1 and the session in x6
             * (qcom_scm-smc.c:44-54). This is the recoverable path, so keep looping. */
            resume = true;
            continue;
        }
        if (x0 == 2ULL) {
            /* QCOM_SCM_WAITQ_SLEEP: the call parked in a wait queue. Continuing needs the packed wq
             * context plus the WAITQ_RESUME svc (qcom_scm-smc.c:100-115), which this module does not
             * implement -- say so instead of reporting it as a generic failure. */
            IOLog ("M2582Gpu: SCM fn %#llx parked in WAITQ_SLEEP; resuming is not implemented\n", fn);
            if (out1) {
                *out1 = x1;
            }
            return 2;
        }
        int32_t ret = (int32_t) x0;
        /* QCOM_SCM_V2_EBUSY: the secure firmware is not ready yet. qcom_scm-smc.c backs off 30 ms
         * for up to 20 rounds instead of failing the call. */
        if (ret == -12 && busyRetries < 20) {
            ++busyRetries;
            IODelay (30000);
            continue;
        }
        if (out1) {
            *out1 = x1;
        }
        return ret;
    }
    return -1;
}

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
    void publishState (unsigned phase, bool ok);
    // Survives this service being detached (see publishState).
    IOService *fStateSink{nullptr};
    void reportCmdDb (void);
    void reportRsc (void);
    bool rscActiveTcsIdle (void);
    bool rscVote (uint32_t address, uint32_t value, const char *name);
    bool requestCxUp (void);
    void restoreCx (void);
    bool phasePower (uint32_t skip);

    uint32_t gpuReg (uint32_t wordReg) const;
    uint64_t gpuReg64 (uint32_t wordRegLo) const;
    void gpuRegWrite (uint32_t wordReg, uint32_t value);
    void gpuRegWrite64 (uint32_t wordRegLo, uint64_t value);
    void setAperture (uint32_t pipe);
    void writePipe (uint32_t pipe, uint32_t wordReg, uint32_t value);
    uint32_t rsccReg (uint32_t wordReg) const;
    uint32_t cxMiscReg (uint32_t wordReg) const;
    uint32_t lookupCmdDb (const char *name, uint16_t *levels, unsigned *levelCount,
        uint8_t *aux, unsigned *auxLen, unsigned auxMax) const;
    bool extractAddonFile (const char *target, uint8_t **dataOut, uint32_t *sizeOut);
    bool ptMapPage (GpuPtSet &pts, uint32_t iova, uint64_t phys, uint64_t leafAttrs);
    bool allocMappedBlock (GpuPtSet &pts, GpuBlock &blk, uint32_t iova, uint32_t bytes,
        bool uncached, uint64_t leafAttrs);
    bool allocGpuBlock (GpuBlock &blk, uint32_t iova, uint32_t bytes, bool uncached);
    bool spaceMapPage (uint32_t iova, uint64_t phys);
    bool programSmmuContext (uint32_t match, uint32_t stream, uint32_t ctx,
        uint32_t cbBase, uint32_t sctlrVal, GpuPtSet &pts);
    void disableSmmuContext (uint32_t match, uint32_t cbBase);
    bool cbFaulted (uint32_t ctx, uint32_t cbBase) const;
    bool spaceEnable (void);
    void spaceDisable (void);
    bool spaceFaulted (void) const;
    bool gfxSpaceEnable (void);
    void gfxSpaceDisable (void);
    bool loadGfxFirmware (const char *name, GpuBlock &blk, uint32_t iova);
    void rbEmit (uint32_t word);
    bool rbFlushAndIdle (const char *tag);
    void gmuLogTail (void) const;
    volatile HfiQueueHeader *hfiHeader (unsigned q) const;
    volatile uint32_t *hfiData (unsigned q) const;
    bool hfiReceive (unsigned q, uint32_t seqnum, uint32_t *errorOut) const;
    bool hfiSend (const char *what, uint32_t id, uint32_t *msg, uint32_t words);
    bool phaseGmuBoot (void);
    bool phaseCorePower (uint32_t speedIdx, bool bwOn);
    bool phaseCpInit (unsigned stopAt);
    void teardownPhase2 (void);
    void releasePhase2Memory (void);

    Window fGcc{}, fGpucc{}, fGmu{}, fGxClk{}, fCmdDb{}, fRsc{};
    Window fGpuCore{}, fCxMem{}, fGmuSmmu{};
    Change fChanges[kMaxChanges]{};
    unsigned fChangeCount{0};
    uint32_t fPhase{0};
    bool fTrackOverflow{false};
    bool fStoppedEarly{false};
    bool fStrictCx{false};
    bool fGmuReadable{false};
    bool fKeep{false};
    GpuPtSet fGmuPt{}, fGfxPt{};
    GpuBlock fGmuIcache{}, fGmuDummy{}, fGmuLog{}, fGmuHfi{}, fGmuDebug{};
    GpuBlock fGfxSqe{}, fGfxAqe{}, fGfxRb{}, fGfxMemptrs{}, fGfxPwrup{}, fGfxScratch{};
    uint32_t fSmmuPage{0x1000};
    uint32_t fSmmuPages{32};
    uint32_t fSmmuNumCb{0};
    uint32_t fSmmuCbBase{0};
    uint32_t fGfxCbBase{0};
    uint32_t fHfiSeq{0};
    uint32_t fRbWptr{0};
    uint32_t fCachedAperture{0xffffffffu};
    bool fGmuSpaceOn{false};
    bool fGfxSpaceOn{false};
    bool fGmuRuns{false};
    bool fCorePowered{false};
    bool fCpInitialized{false};
    // Set when the SQE was released but the GPU was deliberately left untouched afterwards. Teardown
    // must then neither write CP registers nor free the buffers the SQE may still be reading.
    bool fCpLeftRunning{false};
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
// Userspace-readable state. The registry is the one channel a process can read without the console, so what
// each phase established lives there as properties: a bring-up run can then be judged from userland (and
// from a later boot, after the fact) instead of only from the serial log.
void
M2582Gpu::publishState (unsigned phase, bool ok)
{
    // Written to both this service and its provider. When start() returns false the service is detached and
    // released, so only the provider's copy survives for userspace to read afterwards -- and a failed
    // bring-up is exactly the case whose state is worth reading later.
    IOService *targets[2] = { this, fStateSink };
    for (unsigned i = 0; i < 2; ++i) {
        IOService *dst = targets[i];
        if (dst == nullptr) {
            continue;
        }
        dst->setProperty ("M2582GpuPhase", (uint64_t) phase, 32);
        dst->setProperty ("M2582GpuOk", ok ? kOSBooleanTrue : kOSBooleanFalse);
        dst->setProperty ("M2582GpuCx", fVotedCx ? kOSBooleanTrue : kOSBooleanFalse);
        dst->setProperty ("M2582GpuGx", fVotedMxc ? kOSBooleanTrue : kOSBooleanFalse);
        dst->setProperty ("M2582GpuGmu", fGmuRuns ? kOSBooleanTrue : kOSBooleanFalse);
        dst->setProperty ("M2582GpuCore", fCorePowered ? kOSBooleanTrue : kOSBooleanFalse);
        dst->setProperty ("M2582GpuCp", fCpInitialized ? kOSBooleanTrue : kOSBooleanFalse);
        // Set when the SQE was released and the GPU was deliberately left untouched afterwards: the next
        // stage (submitting work from this driver's own ring) must not assume teardown ran.
        dst->setProperty ("M2582GpuCpLeftRunning", fCpLeftRunning ? kOSBooleanTrue : kOSBooleanFalse);
        dst->setProperty ("M2582GpuSmmuCtx", (uint64_t) kGfxCtx, 32);
        // Both of the GPU node's streams are mapped to this context; see kGfxStream2.
        dst->setProperty ("M2582GpuSmmuStreams", "0,1");
    }
}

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

uint32_t
M2582Gpu::gpuReg (uint32_t wordReg) const
{
    uint32_t byteOff = wordReg * 4u;
    if (byteOff >= kGmuSplitBytes) {
        return read32 (fGmu, byteOff - kGmuSplitBytes);
    }
    return read32 (fGpuCore, byteOff);
}

void
M2582Gpu::gpuRegWrite (uint32_t wordReg, uint32_t value)
{
    uint32_t byteOff = wordReg * 4u;
    if (byteOff >= kGmuSplitBytes) {
        if (fGmu.base != nullptr && byteOff - kGmuSplitBytes + 4u <= fGmu.bytes) {
            *(volatile uint32_t *) (fGmu.base + (byteOff - kGmuSplitBytes)) = value;
            __asm__ volatile ("dsb sy" : : : "memory");
        }
        return;
    }
    if (fGpuCore.base != nullptr && byteOff + 4u <= fGpuCore.bytes) {
        *(volatile uint32_t *) (fGpuCore.base + byteOff) = value;
        __asm__ volatile ("dsb sy" : : : "memory");
    }
}

void
M2582Gpu::gpuRegWrite64 (uint32_t wordRegLo, uint64_t value)
{
    gpuRegWrite (wordRegLo, (uint32_t) value);
    gpuRegWrite (wordRegLo + 1u, (uint32_t) (value >> 32));
}

uint64_t
M2582Gpu::gpuReg64 (uint32_t wordRegLo) const
{
    uint64_t lo = gpuReg (wordRegLo);
    uint64_t hi = gpuReg (wordRegLo + 1u);
    return (hi << 32) | lo;
}

void
M2582Gpu::setAperture (uint32_t pipe)
{
    uint32_t val = (pipe & 0xfu) << 12;
    if (fCachedAperture == val) {
        return;
    }
    gpuRegWrite (A8XX_CP_APERTURE_CNTL_HOST, val);
    fCachedAperture = val;
}

void
M2582Gpu::writePipe (uint32_t pipe, uint32_t wordReg, uint32_t value)
{
    setAperture (pipe);
    gpuRegWrite (wordReg, value);
}

uint32_t
M2582Gpu::rsccReg (uint32_t wordReg) const
{
    return read32 (fGpuCore, kRsccOffset + wordReg * 4u);
}

uint32_t
M2582Gpu::cxMiscReg (uint32_t wordReg) const
{
    return read32 (fCxMem, wordReg * 4u);
}

uint32_t
M2582Gpu::lookupCmdDb (const char *name, uint16_t *levels, unsigned *levelCount,
    uint8_t *aux, unsigned *auxLen, unsigned auxMax) const
{
    if (levelCount) {
        *levelCount = 0;
    }
    if (auxLen) {
        *auxLen = 0;
    }
    if (fCmdDb.base == nullptr) {
        return 0;
    }
    if (fCmdDb.base[4] != 0xdb || fCmdDb.base[5] != 0x30 || fCmdDb.base[6] != 0x03 || fCmdDb.base[7] != 0x0c) {
        return 0;
    }
    for (unsigned slave = 0; slave < 8; ++slave) {
        uint32_t sbase = 8 + 16 * slave;
        uint32_t id = mmioLoad32 (fCmdDb.base, sbase) & 0xffffu;
        uint32_t hOff = mmioLoad32 (fCmdDb.base, sbase) >> 16;
        uint32_t dWord = mmioLoad32 (fCmdDb.base, sbase + 4);
        uint32_t dOff = dWord & 0xffffu;
        uint32_t count = dWord >> 16;
        if (id == 0 || count == 0 || count > kCmdDbMaxEntries) {
            continue;
        }
        for (unsigned e = 0; e < count; ++e) {
            uint32_t at = kCmdDbDataOffset + hOff + 24 * e;
            if (at + 24 > kCmdDbBytes) {
                break;
            }
            char ename[9] = { 0 };
            for (unsigned i = 0; i < 8; ++i) {
                ename[i] = (char) fCmdDb.base[at + i];
            }
            if (!sameId (ename, name)) {
                continue;
            }
            uint32_t addr = read32 (fCmdDb, at + 16);
            uint32_t lenOff = read32 (fCmdDb, at + 20);
            uint32_t length = lenOff & 0xffffu;
            uint32_t off = lenOff >> 16;
            uint32_t data = kCmdDbDataOffset + dOff + off;
            if (data > kCmdDbBytes || length > kCmdDbBytes - data) {
                return 0;
            }
            if (aux && auxLen) {
                unsigned copy = length < auxMax ? length : auxMax;
                for (unsigned i = 0; i < copy; ++i) {
                    aux[i] = fCmdDb.base[data + i];
                }
                *auxLen = copy;
            }
            if (levels && levelCount) {
                unsigned n = length / 2u < kCmdDbMaxLevels ? length / 2u : kCmdDbMaxLevels;
                unsigned out = 0;
                for (unsigned l = 0; l < n; ++l) {
                    uint16_t v = (uint16_t) (fCmdDb.base[data + 2 * l] | (fCmdDb.base[data + 2 * l + 1] << 8));
                    if (l > 0 && v == 0) {
                        break;
                    }
                    levels[out++] = v;
                }
                *levelCount = out;
            }
            return addr;
        }
    }
    return 0;
}

bool
M2582Gpu::extractAddonFile (const char *target, uint8_t **dataOut, uint32_t *sizeOut)
{
    *dataOut = nullptr;
    *sizeOut = 0;
    const uint8_t *addon = nullptr;
    uint64_t addonBytes = 0;
    OSSharedPtr<IOMemoryMap> fallbackMap;

    if (&native_ram_block_gpu_addon && native_ram_block_gpu_addon (&addon, &addonBytes)) {
        // Loaded via NativeRamBlock's static ptovirt helper.
    } else {
        IORegistryEntry *mm = IORegistryEntry::fromPath ("/chosen/memory-map", gIODTPlane);
        if (mm) {
            OSData *prop = OSDynamicCast (OSData, mm->getProperty ("GpuAddon"));
            uint64_t phys = 0, sz = 0;
            if (prop && prop->getLength () == 16) {
                const uint8_t *b = (const uint8_t *) prop->getBytesNoCopy ();
                memcpy (&phys, b, 8);
                memcpy (&sz, b + 8, 8);
            }
            mm->release ();
            if (phys != 0 && sz >= 24 && sz <= (64ULL << 20) && (phys & 4095) == 0) {
                IODeviceMemory *mem = IODeviceMemory::withRange (phys, sz);
                if (mem) {
                    fallbackMap = OSSharedPtr<IOMemoryMap> (mem->map (kIOMapAnywhere), OSNoRetain);
                    mem->release ();
                    if (fallbackMap) {
                        addon = (const uint8_t *) fallbackMap->getVirtualAddress ();
                        addonBytes = sz;
                    }
                }
            }
        }
    }
    if (!addon || addonBytes < 24 || memcmp (addon, "NGPUADD2", 8) != 0) {
        IOLog ("M2582Gpu: 2: /chosen/memory-map/GpuAddon missing or not NGPUADD2 (pass GPU_FW=1 when packing boot.img)\n");
        return false;
    }
    uint32_t count = 0;
    uint64_t total = 0;
    memcpy (&count, addon + 8, 4);
    memcpy (&total, addon + 16, 8);
    if (total < 24 || total > addonBytes) {
        IOLog ("M2582Gpu: 2: malformed NGPUADD2 header (total=%llu bytes=%llu)\n",
            (unsigned long long) total, (unsigned long long) addonBytes);
        return false;
    }
    uint64_t at = 24;
    for (uint32_t i = 0; i < count; ++i) {
        if (at + 24 > total) {
            break;
        }
        uint32_t nameBytes = 0, mode = 0;
        uint64_t size = 0, packed = 0;
        memcpy (&nameBytes, addon + at, 4);
        memcpy (&mode, addon + at + 4, 4);
        memcpy (&size, addon + at + 8, 8);
        memcpy (&packed, addon + at + 16, 8);
        (void) mode;
        at += 24;
        uint64_t namePad = (nameBytes + 7ULL) & ~7ULL;
        uint64_t packPad = (packed + 7ULL) & ~7ULL;
        if (nameBytes == 0 || nameBytes > 160 || at + namePad > total || at + namePad + packPad > total) {
            return false;
        }
        const char *name = (const char *) (addon + at);
        const uint8_t *compressed = addon + at + namePad;
        at += namePad + packPad;
        if (name[nameBytes - 1] != '\0' || strcmp (name, target) != 0) {
            continue;
        }
        if (size == 0 || size > (16ULL << 20) || packed == 0 || packed > (16ULL << 20)) {
            IOLog ("M2582Gpu: 2: %s invalid sizes %llu/%llu\n", target,
                (unsigned long long) size, (unsigned long long) packed);
            return false;
        }
        uint8_t *out = (uint8_t *) IOMallocZero ((vm_size_t) size);
        if (!out) {
            return false;
        }
        z_stream zs{};
        zs.zalloc = addonZalloc;
        zs.zfree = addonZfree;
        zs.next_in = (Bytef *) (uintptr_t) compressed;
        zs.avail_in = (uInt) packed;
        zs.next_out = out;
        zs.avail_out = (uInt) size;
        int zrc = inflateInit (&zs);
        if (zrc == Z_OK) {
            zrc = inflate (&zs, Z_FINISH);
            inflateEnd (&zs);
        }
        if (zrc != Z_STREAM_END || zs.total_out != size || zs.avail_in != 0) {
            IOLog ("M2582Gpu: 2: inflate(%s) failed zrc=%d out=%lu want=%llu\n", target, zrc,
                (unsigned long) zs.total_out, (unsigned long long) size);
            IOFree (out, (vm_size_t) size);
            return false;
        }
        *dataOut = out;
        *sizeOut = (uint32_t) size;
        IOLog ("M2582Gpu: 2: loaded %s from GpuAddon (%u bytes)\n", target, *sizeOut);
        return true;
    }
    IOLog ("M2582Gpu: 2: %s not found inside NGPUADD2 (%u entries)\n", target, count);
    return false;
}

bool
M2582Gpu::ptMapPage (GpuPtSet &pts, uint32_t iova, uint64_t phys, uint64_t leafAttrs)
{
    auto allocPt = [&pts] () -> int {
        if (pts.count >= kMaxPtTables) {
            return -1;
        }
        IOOptionBits ptOpts = static_cast<IOOptionBits> (kIODirectionInOut) |
            static_cast<IOOptionBits> (kIOMemoryPhysicallyContiguous) |
            static_cast<IOOptionBits> (kIOMemoryMapperNone) |
            static_cast<IOOptionBits> (kIOMapCopybackCache);
        IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions (kernel_task, ptOpts, 4096, 4096);
        if (!d) {
            return -1;
        }
        IOByteCount len = 0;
        uint64_t p = d->getPhysicalSegment (0, &len, kIOMemoryMapperNone);
        uint64_t *v = (uint64_t *) d->getBytesNoCopy ();
        if (!p || !v || len < 4096 || (p & 4095) || (p >> 36) != 0) {
            d->release ();
            return -1;
        }
        zeroBlock (v, 4096);
        unsigned idx = pts.count++;
        pts.tables[idx] = { d, v, p, true };
        return (int) idx;
    };
    auto findByPhys = [&pts] (uint64_t p) -> int {
        for (unsigned i = 0; i < pts.count; ++i) {
            if (pts.tables[i].phys == p) {
                return (int) i;
            }
        }
        return -1;
    };

    if (pts.count == 0 && allocPt () != 0) {
        return false;
    }
    uint64_t a = iova;
    uint64_t *l1 = pts.tables[0].virt;
    uint32_t i1 = (uint32_t) ((a >> 30) & 0x1ffu);
    int idx2;
    if ((l1[i1] & 1ULL) == 0) {
        idx2 = allocPt ();
        if (idx2 < 0) {
            return false;
        }
        l1[i1] = pts.tables[idx2].phys | kPteTable;
        pts.tables[0].dirty = true;
    } else {
        idx2 = findByPhys (l1[i1] & kPteAddrMask);
        if (idx2 < 0) {
            return false;
        }
    }
    uint64_t *l2 = pts.tables[idx2].virt;
    uint32_t i2 = (uint32_t) ((a >> 21) & 0x1ffu);
    int idx3;
    if ((l2[i2] & 1ULL) == 0) {
        idx3 = allocPt ();
        if (idx3 < 0) {
            return false;
        }
        l2[i2] = pts.tables[idx3].phys | kPteTable;
        pts.tables[idx2].dirty = true;
    } else {
        idx3 = findByPhys (l2[i2] & kPteAddrMask);
        if (idx3 < 0) {
            return false;
        }
    }
    uint64_t *l3 = pts.tables[idx3].virt;
    uint32_t i3 = (uint32_t) ((a >> 12) & 0x1ffu);
    l3[i3] = phys | leafAttrs | kPtePage;
    pts.tables[idx3].dirty = true;
    return true;
}

bool
M2582Gpu::allocMappedBlock (GpuPtSet &pts, GpuBlock &blk, uint32_t iova, uint32_t bytes,
    bool uncached, uint64_t leafAttrs)
{
    uint32_t aligned = (bytes + 4095u) & ~4095u;
    IOOptionBits opts = static_cast<IOOptionBits> (kIODirectionInOut) |
        static_cast<IOOptionBits> (kIOMemoryMapperNone) |
        (uncached ? (static_cast<IOOptionBits> (kIOMemoryPhysicallyContiguous) |
                     static_cast<IOOptionBits> (kIOMapInhibitCache))
                  : static_cast<IOOptionBits> (kIOMapCopybackCache));
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithOptions (kernel_task, opts, aligned, 4096);
    if (!d) {
        IOLog ("M2582Gpu: %u: IOBufferMemoryDescriptor(%#x, uncached=%d) failed\n", fPhase, aligned, uncached ? 1 : 0);
        return false;
    }
    uint8_t *v = (uint8_t *) d->getBytesNoCopy ();
    if (!v) {
        d->release ();
        return false;
    }
    IOLog ("M2582Gpu: %u: block iova=%#x bytes=%u uncached=%d\n", fPhase, iova, aligned,
        uncached ? 1 : 0);
    zeroBlock (v, aligned);
    if (!uncached) {
        cleanCache (v, aligned);
    } else {
        __asm__ volatile ("dsb sy" : : : "memory");
    }
    uint64_t phys0 = 0;
    for (uint32_t off = 0; off < aligned; off += 4096) {
        IOByteCount segLen = 0;
        uint64_t p = d->getPhysicalSegment (off, &segLen, kIOMemoryMapperNone);
        if (!p || segLen < 4096 || (p & 4095) || (p >> 36) != 0) {
            IOLog ("M2582Gpu: %u: invalid physical segment off=%#x phys=%#llx len=%llu\n",
                fPhase, off, (unsigned long long) p, (unsigned long long) segLen);
            d->release ();
            return false;
        }
        if (off == 0) {
            phys0 = p;
        }
        if (!ptMapPage (pts, iova + off, p, leafAttrs)) {
            d->release ();
            return false;
        }
    }
    blk = { iova, aligned, d, v, phys0, uncached };
    return true;
}

bool
M2582Gpu::spaceMapPage (uint32_t iova, uint64_t phys)
{
    return ptMapPage (fGmuPt, iova, phys, kPteGmu);
}

bool
M2582Gpu::allocGpuBlock (GpuBlock &blk, uint32_t iova, uint32_t bytes, bool uncached)
{
    return allocMappedBlock (fGmuPt, blk, iova, bytes, uncached, kPteGmu);
}

bool
M2582Gpu::cbFaulted (uint32_t ctx, uint32_t cbBase) const
{
    if (fGmuSmmu.base == nullptr) {
        return false;
    }
    uint32_t fsr = mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbFsr);
    if ((fsr & kSmmuFsrAll) == 0) {
        return false;
    }
    uint32_t farLo = mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbFar);
    uint32_t farHi = mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbFar + 4);
    uint32_t fsynr = mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbFsynr0);
    IOLog ("M2582Gpu: %u: GPU SMMU ctx%u FAULT fsr=%08x far=%08x%08x fsynr0=%08x\n",
        fPhase, ctx, fsr, farHi, farLo, fsynr);
    return true;
}

bool
M2582Gpu::spaceFaulted (void) const
{
    return cbFaulted (kGmuCtx, fSmmuCbBase);
}

bool
M2582Gpu::programSmmuContext (uint32_t match, uint32_t stream, uint32_t ctx,
    uint32_t cbBase, uint32_t sctlrVal, GpuPtSet &pts)
{
    for (unsigned i = 0; i < pts.count; ++i) {
        if (pts.tables[i].dirty) {
            cleanCache (pts.tables[i].virt, 4096);
            pts.tables[i].dirty = false;
        }
    }
    uint64_t ttbr0 = pts.tables[0].phys | ((uint64_t) ctx << 48);
    uint32_t smr = kSmmuSmrValid | stream;

    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbSctlr, 0);
    mmioStore32 (fGmuSmmu.base, fSmmuPage + 0x800u + 4u * ctx, 1);
    mmioStore32 (fGmuSmmu.base, fSmmuPage + 4u * ctx, kSmmuCbarStage1);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTcr2, kSmmuTcr2);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTcr, kSmmuTcr36Bits);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTtbr0, (uint32_t) ttbr0);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTtbr0 + 4, (uint32_t) (ttbr0 >> 32));
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTtbr1, 0);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTtbr1 + 4, 0);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbMair0, kSmmuMair0);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbMair1, 0);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbFsr, kSmmuFsrAll);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTlbiasid, ctx);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbTlbsync, 1);
    bool synced = false;
    for (unsigned i = 0; i < 100000; ++i) {
        if ((mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbTlbstatus) & 1u) == 0) {
            synced = true;
            break;
        }
        IODelay (10);
    }
    if (!synced) {
        IOLog ("M2582Gpu: %u: GPU SMMU ctx%u TLB sync timed out\n", fPhase, ctx);
        return false;
    }
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbSctlr, sctlrVal);
    mmioStore32 (fGmuSmmu.base, 0xc00u + 4u * match, ctx);
    mmioStore32 (fGmuSmmu.base, 0x800u + 4u * match, smr);
    __asm__ volatile ("dsb sy" : : : "memory");

    uint32_t rSmr = mmioLoad32 (fGmuSmmu.base, 0x800u + 4u * match);
    uint32_t rS2cr = mmioLoad32 (fGmuSmmu.base, 0xc00u + 4u * match);
    uint32_t rSctlr = mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbSctlr);
    uint32_t rTtbr0 = mmioLoad32 (fGmuSmmu.base, cbBase + kSmmuCbTtbr0);
    if (rSmr != smr || (rS2cr & 0x300ffu) != ctx || (rSctlr & 1u) == 0 || rTtbr0 != (uint32_t) ttbr0) {
        IOLog ("M2582Gpu: %u: SMMU rejected ctx%u: smr=%08x s2cr=%08x sctlr=%08x ttbr0=%08x\n",
            fPhase, ctx, rSmr, rS2cr, rSctlr, rTtbr0);
        return false;
    }
    return true;
}

void
M2582Gpu::disableSmmuContext (uint32_t match, uint32_t cbBase)
{
    mmioStore32 (fGmuSmmu.base, 0x800u + 4u * match, 0);
    mmioStore32 (fGmuSmmu.base, 0xc00u + 4u * match, kSmmuS2crFault);
    mmioStore32 (fGmuSmmu.base, cbBase + kSmmuCbSctlr, 0);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbAllH, 0);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbAllNsnH, 0);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbGSync, 0);
    for (unsigned i = 0; i < 100000; ++i) {
        if ((mmioLoad32 (fGmuSmmu.base, kSmmuTlbGStatus) & 1u) == 0) {
            break;
        }
        IODelay (10);
    }
    uint32_t gfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
    // Log what is being cleared. This is the only place a global fault raised while the context bank was
    // still being set up would ever be visible: the SQE/AQE can fetch before their instruction bases are
    // programmed, and with an unmatched stream that fetch is aborted through sCR0.USFCFG rather than
    // recorded in a context bank -- which leaves nothing in CBn_FSR to look at afterwards.
    IOLog ("M2582Gpu: 4: clearing sGFSR=%08x after the stream match went live\n", gfsr);
    mmioStore32 (fGmuSmmu.base, kSmmuGfsr, gfsr);
    __asm__ volatile ("dsb sy" : : : "memory");
}

bool
M2582Gpu::spaceEnable (void)
{
    // Phase 2 died once with an SError (pc = _sleh_serror + 0x268, XNU reports only "Unhandled
    // implementation specific error") somewhere between the firmware load and the SCM call, and an
    // SError is asynchronous: it can surface at any later instruction, so the last line printed is
    // the only attribution available. Bracket each group of device writes with one.
    IOLog ("M2582Gpu: 2: space: sCR0=%08x idr1=%08x page=%#x numpage=%u cb%u=%#x\n",
        mmioLoad32 (fGmuSmmu.base, kSmmuScr0), mmioLoad32 (fGmuSmmu.base, kSmmuIdr1), fSmmuPage,
        fSmmuPages, kGmuCtx, fSmmuCbBase);
    uint32_t gfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
    // Logged because this clear is the only place a global fault raised while ctx0 was coming up is ever
    // visible: with the SQE halt now ahead of this function, an unmatched-stream abort (the AQE path,
    // which CP_SQE_CNTL does not control) lands here and would otherwise be wiped without a trace.
    IOLog ("M2582Gpu: 4: clearing sGFSR=%08x right after ctx%u went live\n", gfsr, kGfxCtx);
    mmioStore32 (fGmuSmmu.base, kSmmuGfsr, gfsr);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbAllH, 0);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbAllNsnH, 0);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbGSync, 0);
    for (unsigned i = 0; i < 100000; ++i) {
        if ((mmioLoad32 (fGmuSmmu.base, kSmmuTlbGStatus) & 1u) == 0) {
            break;
        }
        IODelay (10);
    }
    if (!programSmmuContext (kGmuMatch, kGmuStream, kGmuCtx, fSmmuCbBase, kSmmuSctlrOn, fGmuPt)) {
        return false;
    }

    // sCR0 last, exactly as arm-smmu.c:1731-1732 does ("Push the button"): the stream match and the
    // context bank are in place before clients start being translated.
    uint32_t gfsrNow = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
    mmioStore32 (fGmuSmmu.base, kSmmuGfsr, gfsrNow);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbGSync, 0);
    for (unsigned i = 0; i < 100000; ++i) {
        if ((mmioLoad32 (fGmuSmmu.base, kSmmuTlbGStatus) & 1u) == 0) {
            break;
        }
        IODelay (10);
    }
    uint32_t scr0 = mmioLoad32 (fGmuSmmu.base, kSmmuScr0);
    scr0 |= (1u << 1) | (1u << 2) | (1u << 4) | (1u << 5) |
            (1u << 10) | (1u << 11) | (1u << 12);
    scr0 &= ~((1u << 0) | (1u << 13) | (3u << 14));
    mmioStore32 (fGmuSmmu.base, kSmmuScr0, scr0);
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Gpu: 2: space: gfsr=%08x -> %08x, sCR0 -> %08x\n", gfsr, gfsrNow, scr0);
    fGmuSpaceOn = true;
    IOLog ("M2582Gpu: 2: SMMU stream %u -> ctx %u (%u PT pages)\n", kGmuStream, kGmuCtx, fGmuPt.count);
    return !spaceFaulted ();
}

void
M2582Gpu::spaceDisable (void)
{
    if (!fGmuSpaceOn || fGmuSmmu.base == nullptr) {
        return;
    }
    disableSmmuContext (kGmuMatch, fSmmuCbBase);
    fGmuSpaceOn = false;
}

bool
M2582Gpu::gfxSpaceEnable (void)
{
    if (fGmuSmmu.base == nullptr || fGfxPt.count == 0) {
        return false;
    }
    if (!programSmmuContext (kGfxMatch, kGfxStream, kGfxCtx, fGfxCbBase, kSmmuSctlrGfx, fGfxPt)) {
        return false;
    }
    // Second SID of the same device -> the same context bank. Only the stream-match pair is written:
    // the context bank is already configured by the call above.
    uint32_t smr2 = kSmmuSmrValid | kGfxStream2;
    mmioStore32 (fGmuSmmu.base, 0xc00u + 4u * kGfxMatch2, kGfxCtx);
    mmioStore32 (fGmuSmmu.base, 0x800u + 4u * kGfxMatch2, smr2);
    __asm__ volatile ("dsb sy" : : : "memory");
    uint32_t rSmr2 = mmioLoad32 (fGmuSmmu.base, 0x800u + 4u * kGfxMatch2);
    uint32_t rS2cr2 = mmioLoad32 (fGmuSmmu.base, 0xc00u + 4u * kGfxMatch2);
    if (rSmr2 != smr2 || (rS2cr2 & 0x300ffu) != kGfxCtx) {
        IOLog ("M2582Gpu: 4: SMMU rejected stream %u: smr=%08x s2cr=%08x\n",
            kGfxStream2, rSmr2, rS2cr2);
        return false;
    }
    uint32_t gfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
    mmioStore32 (fGmuSmmu.base, kSmmuGfsr, gfsr);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbAllNsnH, 0);
    mmioStore32 (fGmuSmmu.base, kSmmuTlbGSync, 0);
    for (unsigned i = 0; i < 100000; ++i) {
        if ((mmioLoad32 (fGmuSmmu.base, kSmmuTlbGStatus) & 1u) == 0) {
            break;
        }
        IODelay (10);
    }
    fGfxSpaceOn = true;
    IOLog ("M2582Gpu: 4: GFX SMMU stream %u -> ctx %u (cb=%#x, %u PT pages)\n",
        kGfxStream, kGfxCtx, fGfxCbBase, fGfxPt.count);
    return !cbFaulted (kGfxCtx, fGfxCbBase);
}

void
M2582Gpu::gfxSpaceDisable (void)
{
    if (!fGfxSpaceOn || fGmuSmmu.base == nullptr) {
        return;
    }
    disableSmmuContext (kGfxMatch, fGfxCbBase);
    // The second stream's match pair was added on the way in, so take it out here too: leaving
    // SMR[2] valid after the context bank's SCTLR.M went back to 0 would leave that stream translating
    // with no translation at all.
    mmioStore32 (fGmuSmmu.base, 0x800u + 4u * kGfxMatch2, 0u);
    mmioStore32 (fGmuSmmu.base, 0xc00u + 4u * kGfxMatch2, kSmmuS2crFault);
    __asm__ volatile ("dsb sy" : : : "memory");
    fGfxSpaceOn = false;
}

void
M2582Gpu::gmuLogTail (void) const
{
    if (!fGmuLog.virt || fGmu.base == nullptr) {
        return;
    }
    uint32_t next = gpuReg (kG8GmuGeneral9) & 0xffffu;
    cleanCache (fGmuLog.virt, fGmuLog.size);
    IOLog ("M2582Gpu: %u: GMU: init=%08x hfi=%08x g2h=%08x ao=%08x pwr=%08x rpmh=%08x log=%u\n",
        fPhase, gpuReg (kG8GmuCm3InitRes), gpuReg (kG8GmuHfiCtrlSt), gpuReg (kG8GmuG2hIntrInfo),
        gpuReg (kG8GmuAoIntrSt), gpuReg (kG8GmuPwrClkStatus), gpuReg (kG8GmuRpmhPwrState), next);
    const volatile uint32_t *words = (const volatile uint32_t *) fGmuLog.virt;
    uint32_t start = next > 16u ? next - 16u : 0u;
    for (uint32_t i = start; i < next && i + 2 <= fGmuLog.size / 16u; i += 2) {
        IOLog ("M2582Gpu: %u:   gmu log %x %x %x %x | %x %x %x %x\n", fPhase,
            words[4 * i], words[4 * i + 1], words[4 * i + 2], words[4 * i + 3],
            words[4 * i + 4], words[4 * i + 5], words[4 * i + 6], words[4 * i + 7]);
    }
    (void) spaceFaulted ();
}

volatile HfiQueueHeader *
M2582Gpu::hfiHeader (unsigned q) const
{
    return (volatile HfiQueueHeader *) (fGmuHfi.virt + sizeof (HfiTableHeader)) + q;
}

volatile uint32_t *
M2582Gpu::hfiData (unsigned q) const
{
    return (volatile uint32_t *) (fGmuHfi.virt + 4096u * (q + 1u));
}

bool
M2582Gpu::hfiReceive (unsigned q, uint32_t seqnum, uint32_t *errorOut) const
{
    volatile HfiQueueHeader *h = hfiHeader (q);
    volatile uint32_t *data = hfiData (q);
    bool answered = false;

    while (h->read_index != h->write_index) {
        uint32_t msg[8] = { 0 };
        uint32_t at = h->read_index % kHfiQueueWords;
        uint32_t words = (data[at] >> 8) & 0xffu;
        for (uint32_t i = 0; i < words; ++i) {
            if (i < 8) {
                msg[i] = data[at];
            }
            at = (at + 1u) % kHfiQueueWords;
        }
        h->read_index = ((at + 3u) / 4u * 4u) % kHfiQueueWords;
        if (((msg[0] >> 16) & 0xfu) == 1u && (msg[1] >> 20) == seqnum) {
            *errorOut = msg[2];
            answered = true;
        } else if ((msg[0] & 0xffu) == kHfiF2hError) {
            IOLog ("M2582Gpu: %u: GMU F2H error: %08x %08x %08x %08x\n",
                fPhase, msg[1], msg[2], msg[3], msg[4]);
        } else {
            IOLog ("M2582Gpu: %u: GMU q%u (%u words): %08x %08x %08x %08x\n",
                fPhase, q, words, msg[0], msg[1], msg[2], msg[3]);
        }
        if (words == 0) {
            break;
        }
    }
    return answered;
}

bool
M2582Gpu::hfiSend (const char *what, uint32_t id, uint32_t *msg, uint32_t words)
{
    volatile HfiQueueHeader *h = hfiHeader (0);
    volatile uint32_t *data = hfiData (0);
    uint32_t at = h->write_index % kHfiQueueWords;
    uint32_t seqnum = ++fHfiSeq % 0xfffu;
    uint32_t err = 0;
    bool answered = false;

    msg[0] = (seqnum << 20) | (words << 8) | id;
    IOLog ("M2582Gpu: %u: HFI -> %s (id=%u words=%u seq=%u)\n", fPhase, what, id, words, seqnum);
    uint32_t padded = ((words + 3u) / 4u) * 4u;
    for (uint32_t i = 0; i < padded; ++i) {
        data[at] = i < words ? msg[i] : 0xfafafafau;
        at = (at + 1u) % kHfiQueueWords;
    }
    __asm__ volatile ("dsb sy" : : : "memory");
    h->write_index = at;
    __asm__ volatile ("dsb sy" : : : "memory");
    gpuRegWrite (kG8GmuH2gIntrSet, 1u);

    for (unsigned i = 0; i < 10000; ++i) {
        IODelay (100);
        if (gpuReg (kG8GmuG2hIntrInfo) & 1u) {
            gpuRegWrite (kG8GmuG2hIntrClr, 1u);
            answered = hfiReceive (1, seqnum, &err);
            if (answered) {
                break;
            }
        }
    }
    (void) hfiReceive (2, ~0u, &err);
    if (!answered || err != 0) {
        IOLog ("M2582Gpu: %u: HFI %s %s (%#x)\n", fPhase, what, answered ? "rejected" : "timed out", err);
        gmuLogTail ();
        return false;
    }
    return true;
}

bool
M2582Gpu::phaseGmuBoot (void)
{
    fPhase = 2;

    if (!mapWindow (fGpuCore, "gpu_core", kGpuCoreBase, kGpuCoreBytes) ||
        !mapWindow (fCxMem, "cx_mem", kCxMemBase, kCxMemBytes) ||
        !mapWindow (fGmuSmmu, "gpu_smmu", kGmuSmmuBase, kGmuSmmuBytes)) {
        IOLog ("M2582Gpu: 2: failed to map phase 2 windows (gpu_core/cx_mem/gpu_smmu)\n");
        return false;
    }

    uint32_t idr0 = mmioLoad32 (fGmuSmmu.base, kSmmuIdr0);
    uint32_t idr1 = mmioLoad32 (fGmuSmmu.base, kSmmuIdr1);
    uint32_t scr0 = mmioLoad32 (fGmuSmmu.base, kSmmuScr0);
    uint32_t idr2 = mmioLoad32 (fGmuSmmu.base, kSmmuIdr2);
    // IDR1 is not "page count in the low byte": BIT(31) selects the page size shift,
    // GENMASK(30,28) is NUMPAGENDXB and GENMASK(7,0) is the *context bank count*.
    // arm-smmu.c:1864-1871 derives numpage = 1 << (NUMPAGENDXB + 1) precisely because
    // SMMU_CB(n) = (numpage + n) * page_size. With IDR1 = 0x40000016 that means numpage
    // 32 and CB1 at 0x21000; reading NUMCB (22) instead put every context register write
    // at 0x17000, inside the reserved half of the global register file.
    fSmmuPage = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
    fSmmuPages = 1u << (((idr1 >> 28) & 0x7u) + 1u);
    fSmmuNumCb = idr1 & 0xffu;
    fSmmuCbBase = (fSmmuPages + kGmuCtx) * fSmmuPage;
    fGfxCbBase = fSmmuPages * fSmmuPage;
    uint32_t ias = smmuIdSizeToBits (idr2 & 0xfu);
    uint32_t oas = smmuIdSizeToBits ((idr2 >> 4) & 0xfu);
    IOLog ("M2582Gpu: 2: gpu_smmu idr0=%08x idr1=%08x idr2=%08x scr0=%08x page=%#x numpage=%u "
        "numcb=%u cb%u=%#x ias=%u oas=%u\n",
        idr0, idr1, idr2, scr0, fSmmuPage, fSmmuPages, fSmmuNumCb, kGmuCtx, fSmmuCbBase, ias, oas);
    // arm-smmu.c:1865-1870 checks the mapped region against the geometry IDR1 reports; the difference
    // can only be a device tree window that is too small, which would put the context banks outside
    // the registers the hardware actually decodes -- the same external abort shape we just fixed.
    if (2u * fSmmuPages * fSmmuPage != kGmuSmmuBytes) {
        IOLog ("M2582Gpu: 2: gpu_smmu geometry covers %#x but the window is %#x; not writing it\n",
            2u * fSmmuPages * fSmmuPage, kGmuSmmuBytes);
        return false;
    }
    if (fSmmuNumCb <= kGmuCtx || fSmmuPage != 0x1000u ||
        fSmmuCbBase + fSmmuPage > kGmuSmmuBytes || ias < 36u || oas < 36u) {
        IOLog ("M2582Gpu: 2: unexpected gpu_smmu geometry; stopping before writing SMMU\n");
        return false;
    }
    for (unsigned i = 0; i < 6; ++i) {
        IOLog ("M2582Gpu: 2:   smr[%u]=%08x s2cr[%u]=%08x\n", i,
            mmioLoad32 (fGmuSmmu.base, 0x800u + 4u * i), i,
            mmioLoad32 (fGmuSmmu.base, 0xc00u + 4u * i));
    }

    uint8_t *fw = nullptr;
    uint32_t fwSize = 0;
    if (!extractAddonFile ("fw/gen80600_gmu.bin", &fw, &fwSize)) {
        return false;
    }

    if (!allocGpuBlock (fGmuIcache, kGmuIcacheIova, kGmuIcacheBytes, false) ||
        !allocGpuBlock (fGmuDummy, kGmuDummyIova, kGmuDummyBytes, true) ||
        !allocGpuBlock (fGmuLog, kGmuLogIova, kGmuLogBytes, false) ||
        !allocGpuBlock (fGmuHfi, kGmuHfiIova, kGmuHfiBytes, true) ||
        !allocGpuBlock (fGmuDebug, kGmuDebugIova, kGmuDebugBytes, false)) {
        IOFree (fw, fwSize);
        return false;
    }

    GpuBlock *memBlocks[] = { &fGmuIcache, &fGmuDummy, &fGmuDebug };
    gpuRegWrite (kG8GmuCm3Sysreset, 1);

    uint32_t words = 0, wrong = 0, inMem = 0;
    bool fwValid = true;
    for (int pass = 0; pass < 2 && fwValid; ++pass) {
        uint32_t at = 0;
        while (at + sizeof (FwBlockHeader) <= fwSize) {
            FwBlockHeader blk{};
            memcpy (&blk, fw + at, sizeof (blk));
            const uint8_t *data = fw + at + sizeof (blk);
            at += sizeof (blk) + blk.size;
            if (at > fwSize) {
                IOLog ("M2582Gpu: 2: GMU firmware block truncated\n");
                fwValid = false;
                break;
            }
            if (blk.size == 0) {
                continue;
            }
            if (blk.address - kGmuItcmIova < kGmuTcmBytes || blk.address - kGmuDtcmIova < kGmuTcmBytes) {
                uint32_t baseReg = (blk.address - kGmuItcmIova < kGmuTcmBytes)
                    ? (kG8GmuItcmStart + (blk.address - kGmuItcmIova) / 4u)
                    : (kG8GmuDtcmStart + (blk.address - kGmuDtcmIova) / 4u);
                for (uint32_t off = 0; off + 4u <= blk.size; off += 4u) {
                    uint32_t w = 0;
                    memcpy (&w, data + off, 4);
                    if (pass == 0) {
                        gpuRegWrite (baseReg + off / 4u, w);
                        words++;
                    } else if (gpuReg (baseReg + off / 4u) != w) {
                        wrong++;
                    }
                }
                continue;
            }
            if (pass == 1) {
                continue;
            }
            bool placed = false;
            for (GpuBlock *target : memBlocks) {
                if (blk.address >= target->iova &&
                    blk.size <= target->iova + target->size - blk.address) {
                    copyBlockBytes (target->virt + (blk.address - target->iova), data, blk.size,
                        target->uncached);
                    inMem += blk.size;
                    placed = true;
                    break;
                }
            }
            if (!placed) {
                IOLog ("M2582Gpu: 2: firmware block %#x (%#x bytes) outside GMU buffers\n",
                    blk.address, blk.size);
                fwValid = false;
                break;
            }
        }
    }
    IOFree (fw, fwSize);
    if (!fwValid || wrong != 0) {
        IOLog ("M2582Gpu: 2: firmware load failed (words=%u wrong=%u inMem=%u)\n", words, wrong, inMem);
        return false;
    }

    // Mainline a6xx_gmu.c:1212: gen8 GMU trace walker ends with NMIPENDSET store at M3 0x13694 (0x6008).
    // Replace with Thumb-2 NOP (0xbf00) before releasing CM3.
    uint32_t patchOff = kGmuNmiPatchAddr - kGmuIcacheIova;
    uint16_t origInsn = 0;
    memcpy (&origInsn, fGmuIcache.virt + patchOff, 2);
    uint16_t nopInsn = 0xbf00u;
    if (origInsn == 0x6008u) {
        memcpy (fGmuIcache.virt + patchOff, &nopInsn, 2);
    }
    // 0x1d3f8 is CM3 DTCM offset 0xff8, i.e. memory, not a status register (a6xx_gmu.c:311-313
    // reads it only to print a version). The firmware image never writes that word -- its four
    // data blocks end at 0xff0 -- so a plausible value here is retention from a previous boot with
    // the same firmware, not evidence that this CM3 is alive. Liveness is CM3_FW_INIT_RESULT.
    IOLog ("M2582Gpu: 2: TCM %u words (wrong=%u), mem %u bytes, M3 0x%x %04x -> %04x, "
        "dtcm[0xff8]=%08x (retained, not liveness)\n",
        words, wrong, inMem, kGmuNmiPatchAddr, origInsn,
        origInsn == 0x6008u ? nopInsn : origInsn, gpuReg (kG8GmuCoreFwVer));

    // The 16 MiB icache block reaches DRAM for the first time here: zeroBlock and the firmware copy
    // only filled cache lines, so this writeback is the first bus traffic to those pages.
    IOLog ("M2582Gpu: 2: cleaning icache (%u bytes)\n", fGmuIcache.size);
    cleanCache (fGmuIcache.virt, fGmuIcache.size);
    IOLog ("M2582Gpu: 2: icache writeback done\n");
    cleanCache (fGmuDebug.virt, fGmuDebug.size);
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Gpu: 2: cleanCache done (debug %u)\n", fGmuDebug.size);

    if (!spaceEnable ()) {
        return false;
    }
    IOLog ("M2582Gpu: 2: spaceEnable returned\n");

    // Raise the GX rail before the firmware starts, which is what Linux does: a6xx_gmu_resume()
    // calls a6xx_gmu_gxpd_get() right after pm_runtime_get_sync(), and its comment says that on a8xx
    // this is the only place raising the rail before the firmware starts (the vendor's
    // gen8_gmu_boot() votes it the same way). The rail here is the mxc.lvl voter. It sits after
    // spaceEnable() rather than before it so a failure in either step stays attributable.
    //
    // Level: 0x38 is index 2, the lowest mxc.lvl corner the command DB reports (MIN_SVS clamps up to
    // it), and it is the level the GPU's own lowest OPP uses. Nothing votes a fixed 384 here -- 384 is
    // 0x180, a *value* in that table, and passing a value as cmd.data is the recorded way to break the
    // GPU's first hw init (-110). m2582-gpu-gx=<index> overrides it; m2582-gpu-gx=0 skips the vote.
    unsigned gxLevel = 2;
    if (!PE_parse_boot_argn ("m2582-gpu-gx", &gxLevel, sizeof (gxLevel))) {
        gxLevel = 2;
    }
    if (gxLevel != 0) {
        if (fMxcLevelAddr == 0) {
            IOLog ("M2582Gpu: 2: no mxc.lvl address from the command DB; the GX rail stays unvoted "
                "(the firmware clock HAL may time out)\n");
        } else if (fMxcLevelCount != 0 && gxLevel >= fMxcLevelCount) {
            IOLog ("M2582Gpu: 2: -gx=%u is out of range for mxc.lvl (%u corners); not voting\n",
                gxLevel, fMxcLevelCount);
        } else if (!rscVote (fMxcLevelAddr, gxLevel, "mxc.lvl")) {
            IOLog ("M2582Gpu: 2: the mxc.lvl vote was refused; continuing without a GX rail\n");
        } else {
            fVotedMxc = true;
            fMxcVoteCorner = gxLevel;
            IOLog ("M2582Gpu: 2: mxc.lvl voted at index %u (the GX rail)\n", gxLevel);
        }
    } else {
        IOLog ("M2582Gpu: 2: -gx=0: skipping the GX rail vote (measurement only)\n");
    }


    volatile HfiTableHeader *tbl = (volatile HfiTableHeader *) fGmuHfi.virt;
    tbl->version = 0;
    // a6xx_hfi.c:1128-1142 sizes the table for 17 header slots (3 default + 14 dispatch) while
    // declaring only the 3 active ones: the firmware writes the hardware-scheduling dispatch
    // queues it creates into the spare slots, so a table sized for 3 headers puts those writes
    // outside the declared region. Only 3 are active either way.
    tbl->size = sizeof (HfiTableHeader) + kHfiTableQhdrs * sizeof (HfiQueueHeader);
    tbl->qhdr0_offset = sizeof (HfiTableHeader) / 4u;
    tbl->qhdr_size = sizeof (HfiQueueHeader) / 4u;
    tbl->num_queues = kHfiQueues;
    tbl->active_queues = kHfiQueues;
    for (unsigned i = 0; i < kHfiQueues; ++i) {
        volatile HfiQueueHeader *h = hfiHeader (i);
        h->iova = kGmuHfiIova + 4096u * (i + 1u);
        // Vendor priorities (a6xx_hfi.c:1145-1161): command 10, response 10, debug 40.
        h->type = ((i == 2u ? 40u : 10u) << 8) | i;
        h->status = 1;
        h->size = kHfiQueueWords;
        h->msg_size = 0;
        h->dropped = 0;
        h->rx_watermark = 1;
        h->tx_watermark = 1;
        h->rx_request = 1;
        h->tx_request = 0;
        h->read_index = 0;
        h->write_index = 0;
    }
    // The remaining header slots belong to the firmware; leave them zero.
    for (unsigned i = kHfiQueues; i < kHfiTableQhdrs; ++i) {
        volatile HfiQueueHeader *h = hfiHeader (i);
        for (unsigned w = 0; w < sizeof (HfiQueueHeader) / 4u; ++w) {
            ((volatile uint32_t *) h)[w] = 0;
        }
    }

    // Mainline a6xx_gmu.c:1161-1175: GENERAL_11 boot-walk queue in dummy +0x1000/+0x2000.
    volatile uint32_t *g11Q = (volatile uint32_t *) (fGmuDummy.virt + 0x1000u);
    volatile uint32_t *g11St = (volatile uint32_t *) (fGmuDummy.virt + 0x2000u);
    for (unsigned i = 0; i < 64; ++i) {
        g11St[i] = 0;
        g11Q[i] = 0;
    }
    g11St[0] = 0xfabafabau;
    g11St[3] = 0x80u;
    g11Q[0] = 8u;
    g11Q[2] = kGmuDummyIova + 0x2000u;
    __asm__ volatile ("dsb sy" : : : "memory");
    IOLog ("M2582Gpu: 2: HFI table and GENERAL_11 queue placed\n");

    uint64_t smcOut = ~0ULL;
    int32_t smcRet = smcCall ((1ULL << 30) | (2ULL << 24) | (0x28ULL << 8) | 1ULL,
        1ULL, (1ULL << 0) | (1ULL << 3), 0, 0, 0, &smcOut);
    // qcom_scm_gpu_init_regs() passes res = NULL (qcom_scm.c:2029-2038), so x1 carries nothing;
    // the fuse it sets is readable from CX_MISC and its low three bits are RAYTRACING|LPAC|FASTBLEND,
    // which is the only evidence that the call actually landed.
    uint32_t swFuse = cxMiscReg (kG8CxMiscSwFuse);
    IOLog ("M2582Gpu: 2: SCM gpu_init_regs -> %d, sw_fuse=%08x (bits0-2=%u)\n",
        smcRet, swFuse, swFuse & 0x7u);

    if (rsccReg (kG8RsccStatus0Drv0) & (1u << 16)) {
        gpuRegWrite (kG8GmuRsccReq, 2u);
        (void) waitBits (fGmu, kG8GmuRsccAck * 4u - kGmuSplitBytes, 2u, 2u, 10000);
        (void) waitBits (fGpuCore, kRsccOffset + kG8RsccSeqBusyDrv0 * 4u, ~0u, 0u, 10000);
        gpuRegWrite (kG8GmuRsccReq, 0u);
    }
    IOLog ("M2582Gpu: 2: RSCC status0=%08x seq_busy=%08x\n",
        rsccReg (kG8RsccStatus0Drv0), rsccReg (kG8RsccSeqBusyDrv0));

    gpuRegWrite (kG8GmuAoIntrClr, ~0u);
    gpuRegWrite (kG8GmuAoIntrMask, 0xffffffd6u);
    gpuRegWrite (kG8GmuG2hIntrClr, ~0u);
    gpuRegWrite (kG8GmuG2hIntrMask, 0xff7fffffu);
    gpuRegWrite (kG8GmuFalNextIntf, 1u);
    gpuRegWrite (kG8GmuFalIntf, 1u);
    gpuRegWrite (kG8GmuCm3InitRes, 0u);
    gpuRegWrite (kG8GmuCm3BootCfg, 2u);
    gpuRegWrite (kG8GmuHfiQtblAddr, kGmuHfiIova);
    gpuRegWrite (kG8GmuHfiQtblInfo, 1u);
    gpuRegWrite (kG8GmuRpmhPwrState, 0xfu);
    gpuRegWrite (kG8GmuAhbFence0, (1u << 31) | (0x32u << 18) | 0x8a0u);
    gpuRegWrite (kG8GmuCm3Cfg, 0x4052u);
    gpuRegWrite (kG8GmuGeneral10, kG8GmuChipIdTuna);
    gpuRegWrite (kG8GmuGeneral8, (kGmuLogIova & 0xfffff000u) | (kGmuLogBytes / 4096u - 1u));
    gpuRegWrite (kG8GmuGeneral11, kGmuDummyIova + 0x1000u);
    for (unsigned i = 0; i < 4; ++i) {
        gpuRegWrite (kG8GbifQsbSide0 + i, 0x00071e20u);
    }
    gpuRegWrite (kG8GbifCxConfig, 0x20023000u);
    gpuRegWrite (kG8GmuMrcQosCtrl, 0x33u);
    gpuRegWrite (kG8GmuHostStateClr, 0u);
    gpuRegWrite (kG8GmuH2gIntrClr, ~0u);

    uint32_t ver = gpuReg (kG8GmuCoreFwVer);
    uint32_t mask = (ver <= 0x20010004u) ? 0xffffffffu : 0x1feu;
    uint32_t want = (ver <= 0x20010004u) ? 0xbabefaceu : 0x100u;

    gpuRegWrite (kG8GmuCm3Sysreset, 1u);
    gpuRegWrite (kG8GmuGeneral9, 0u);
    gpuRegWrite (kG8GmuSysBusCfg, 1u);
    gpuRegWrite (kG8GmuIcacheCfg, 1u);
    gpuRegWrite (kG8GmuDcacheCfg, 1u);
    __asm__ volatile ("dsb sy" : : : "memory");
    fGmuRuns = true;
    gpuRegWrite (kG8GmuCm3Sysreset, 0u);

    uint32_t initRes = 0;
    for (unsigned i = 0; i < 1000; ++i) {
        IODelay (100);
        initRes = gpuReg (kG8GmuCm3InitRes);
        if ((initRes & mask) == want) {
            break;
        }
    }
    if ((initRes & mask) != want) {
        IOLog ("M2582Gpu: 2: GMU CM3 init timed out (init=%08x mask=%08x want=%08x)\n",
            initRes, mask, want);
        gmuLogTail ();
        return false;
    }
    IOLog ("M2582Gpu: 2: GMU CM3 running (init=%08x, log_wptr=%u)\n",
        initRes, gpuReg (kG8GmuGeneral9) & 0xffffu);

    gpuRegWrite (kG8GmuHfiCtrlInit, 1u);
    bool hfiUp = false;
    for (unsigned i = 0; i < 1000; ++i) {
        if (gpuReg (kG8GmuHfiCtrlSt) & 1u) {
            hfiUp = true;
            break;
        }
        IODelay (100);
    }
    if (!hfiUp) {
        IOLog ("M2582Gpu: 2: HFI queues did not start (ctrl_status=%08x)\n", gpuReg (kG8GmuHfiCtrlSt));
        gmuLogTail ();
        return false;
    }
    IOLog ("M2582Gpu: 2: HFI queues up (ctrl_status=%08x)\n", gpuReg (kG8GmuHfiCtrlSt));
    return !spaceFaulted ();
}

bool
M2582Gpu::phaseCorePower (uint32_t speedIdx, bool bwOn)
{
    fPhase = 3;
    if (!fGmuRuns) {
        return false;
    }
    struct SpeedEntry { uint32_t hz, lvl, bus; };
    static const SpeedEntry kGpuOpps[] = {
        { 0u,          0u,   0u },
        { 264000000u,  56u,  1u },
        { 362000000u,  64u,  2u },
        { 510000000u,  128u, 3u },
        { 643000000u,  192u, 3u },
        { 688000000u,  224u, 3u },
        { 763000000u,  256u, 4u },
        { 873000000u,  320u, 5u },
        { 937000000u,  384u, 5u },
        { 1050000000u, 400u, 6u },
        { 1100000000u, 416u, 6u },
        { 1150000000u, 432u, 6u },
    };
    static const struct { uint32_t hz, lvl; } kGmuOpps[] = {
        { 0u, 0u }, { 500000000u, 64u }, { 650000000u, 128u },
    };
    static const uint32_t kDdrKbps[] = {
        0u, 781250u, 5285156u, 8171875u, 12449218u, 16500000u, 18597656u,
    };
    constexpr unsigned kGpuOppCount = sizeof (kGpuOpps) / sizeof (kGpuOpps[0]);
    constexpr unsigned kGmuOppCount = sizeof (kGmuOpps) / sizeof (kGmuOpps[0]);
    constexpr unsigned kDdrCount = sizeof (kDdrKbps) / sizeof (kDdrKbps[0]);

    uint16_t gfx[kCmdDbMaxLevels]{}, mx[kCmdDbMaxLevels]{}, cx[kCmdDbMaxLevels]{}, gmxc[kCmdDbMaxLevels]{};
    unsigned gfxN = 0, mxN = 0, cxN = 0, gmxcN = 0;
    if (!lookupCmdDb ("gfx.lvl", gfx, &gfxN, nullptr, nullptr, 0) ||
        !lookupCmdDb ("mx.lvl", mx, &mxN, nullptr, nullptr, 0) ||
        !lookupCmdDb ("cx.lvl", cx, &cxN, nullptr, nullptr, 0) ||
        !gfxN || !mxN || !cxN) {
        IOLog ("M2582Gpu: 3: cmd_db missing gfx/mx/cx rails\n");
        return false;
    }
    if (!lookupCmdDb ("gmxc.lvl", gmxc, &gmxcN, nullptr, nullptr, 0) || !gmxcN) {
        memcpy (gmxc, mx, sizeof (mx));
        gmxcN = mxN;
    }

    auto arcIdx = [] (const uint16_t *list, unsigned n, uint32_t lvl) -> unsigned {
        for (unsigned i = 0; i < n; ++i) {
            if (list[i] >= lvl) {
                return i;
            }
        }
        return n ? n - 1u : 0u;
    };
    auto arcVote = [&] (uint32_t lvl, const uint16_t *pri, unsigned pn, const uint16_t *sec, unsigned sn) -> uint32_t {
        unsigned p = arcIdx (pri, pn, lvl);
        unsigned s = arcIdx (sec, sn, pri[p]);
        return ((uint32_t) pri[p] << 16) | (s << 8) | p;
    };

    uint32_t perf[3 + 2 + 3 * kGpuOppCount + 2 + 2 * kGmuOppCount]{};
    unsigned at = 0;
    perf[at++] = 0;
    perf[at++] = 0;
    perf[at++] = kHfiTableGpuPerf;
    perf[at++] = kGpuOppCount;
    perf[at++] = 3;
    for (unsigned i = 0; i < kGpuOppCount; ++i) {
        perf[at++] = arcVote (kGpuOpps[i].lvl, gfx, gfxN, gmxc, gmxcN);
        perf[at++] = (i == 0) ? 0xffffffffu
                              : ((0x3fffu << 14) | (arcIdx (mx, mxN, kGpuOpps[i].lvl) << 8) | 0xffu);
        perf[at++] = kGpuOpps[i].hz / 1000u;
    }
    perf[at++] = kGmuOppCount;
    perf[at++] = 2;
    for (unsigned i = 0; i < kGmuOppCount; ++i) {
        perf[at++] = arcVote (kGmuOpps[i].lvl, cx, cxN, mx, mxN);
        perf[at++] = kGmuOpps[i].hz / 1000u;
    }

    auto bcmCmd = [] (bool commit, bool valid, uint32_t x, uint32_t y) -> uint32_t {
        return ((commit ? 1u : 0u) << 30) | ((valid ? 1u : 0u) << 29) | ((x & 0x3fffu) << 14) | (y & 0x3fffu);
    };
    static const struct { const char *name; uint32_t buswidth; bool fixed; } kBcms[3] = {
        { "SH0", 16u, false },
        { "MC0", 4u,  false },
        { "ACV", 0u,  true  },
    };
    uint32_t bw[kBwWords]{};
    bw[2] = 1;
    bw[3] = 3;
    bw[4] = 1;
    bw[6] = lookupCmdDb ("CN0", nullptr, nullptr, nullptr, nullptr, 0);
    bw[12] = bcmCmd (true, false, 0, 0);
    bw[18] = bcmCmd (true, true, 0, 1);

    uint32_t unit[3]{}, width[3]{}, vcd[3]{};
    unsigned levels = bwOn ? kDdrCount : 1u;
    for (unsigned j = 0; j < 3; ++j) {
        uint8_t aux[16]{};
        unsigned auxLen = 0;
        bw[24 + j] = lookupCmdDb (kBcms[j].name, nullptr, nullptr, aux, &auxLen, sizeof (aux));
        if (bw[24 + j] != 0 && auxLen >= 8) {
            unit[j] = aux[0] | (aux[1] << 8) | (aux[2] << 16) | ((uint32_t) aux[3] << 24);
            width[j] = aux[4] | (aux[5] << 8);
            vcd[j] = aux[6];
        }
        if (bw[24 + j] == 0 || auxLen < 8 || (!kBcms[j].fixed && unit[j] == 0)) {
            levels = 1;
        }
    }
    if (!bw[6] || !bw[24] || !bw[25] || !bw[26]) {
        IOLog ("M2582Gpu: 3: cmd_db missing BCMs (CN0=%#x SH0=%#x MC0=%#x ACV=%#x)\n",
            bw[6], bw[24], bw[25], bw[26]);
        return false;
    }
    if (levels == 1) {
        bw[1] = 1;
        bw[5] = 7;
        for (unsigned j = 0; j < 3; ++j) {
            bw[32 + j] = bcmCmd (true, false, 0, 0);
        }
    } else {
        bw[1] = levels;
        for (unsigned i = 0; i < levels; ++i) {
            uint32_t *d = &bw[32 + 8u * i];
            for (unsigned j = 0; j < 3; ++j) {
                bool commit = (j == 2u) || (vcd[j] != vcd[j + 1]);
                if (kDdrKbps[i] == 0) {
                    d[j] = bcmCmd (commit, false, 0, 0);
                } else if (kBcms[j].fixed) {
                    d[j] = bcmCmd (commit, true, 0, 0);
                } else {
                    uint64_t peak = ((uint64_t) kDdrKbps[i] * width[j] / kBcms[j].buswidth) * 1000ULL / unit[j];
                    uint32_t v = (uint32_t) (peak < 1 ? 1 : (peak > 0x3fff ? 0x3fff : peak));
                    d[j] = bcmCmd (commit, true, v, v);
                }
            }
        }
        bw[5] = 0;
        for (unsigned j = 0; j < 3; ++j) {
            if (bw[32 + j] & (1u << 30)) {
                bw[5] |= 1u << j;
            }
        }
    }
    IOLog ("M2582Gpu: 3: sending perf(%u GPU, %u GMU) & bw(%u levels) tables\n",
        kGpuOppCount, kGmuOppCount, bw[1]);

    uint32_t empty[2] = { 0, 0 };
    if (!hfiSend ("perf table", kHfiMsgTable, perf, at) ||
        !hfiSend ("bw table", kHfiMsgBwTable, bw, kBwWords) ||
        !hfiSend ("core fw start", kHfiMsgCoreFwStart, empty, 2) ||
        !hfiSend ("start", kHfiMsgStart, empty, 1)) {
        return false;
    }

    uint32_t idx = (speedIdx >= 1 && speedIdx < kGpuOppCount) ? speedIdx : 3u;
    uint32_t bwIdx = (kGpuOpps[idx].bus < levels) ? kGpuOpps[idx].bus : 0u;
    uint32_t vote[4] = { 0u, 1u, idx, bwIdx };
    IOLog ("M2582Gpu: 3: voting %u MHz (idx=%u) bw=%u (%u KB/s)\n",
        kGpuOpps[idx].hz / 1000000u, idx, bwIdx, kDdrKbps[bwIdx]);
    if (!hfiSend ("gx bw/perf vote", kHfiMsgGxBwPerfVote, vote, 4)) {
        return false;
    }

    fCorePowered = true;
    gpuRegWrite (kG8GmuH2gIntrSet, 1u << 30);
    uint32_t g2h = 0;
    for (unsigned i = 0; i < 1000; ++i) {
        IODelay (100);
        g2h = gpuReg (kG8GmuG2hIntrInfo);
        if (g2h & ((1u << 31) | (1u << 15))) {
            break;
        }
    }
    gpuRegWrite (kG8GmuG2hIntrClr, g2h & ((1u << 31) | (1u << 15)));
    uint32_t gxGdscr = read32 (fGxClk, kGxGdscr);
    uint32_t pwrClk = gpuReg (kG8GmuPwrClkStatus);
    uint32_t rpmhState = gpuReg (kG8GmuRpmhPwrState);
    // a6xx_gmu.c:156-160: A8XX_GMU_PWR_CLK_STATUS bits[1:0] are active-low POWER_OFF|CLK_OFF
    // (3 = off, 0 = GX GDSC + clk on); RPMH_POWER_STATE transitions 0xf (slumber) -> 0 (active).
    IOLog ("M2582Gpu: 3: OOB GPU g2h=%08x gx_gdscr=%08x pwr_clk=%08x rpmh=%08x (0=gx on, active)\n",
        g2h, gxGdscr, pwrClk, rpmhState);
    if (!(g2h & ((1u << 31) | (1u << 15)))) {
        IOLog ("M2582Gpu: 3: OOB GPU grant timed out\n");
        gmuLogTail ();
        return false;
    }
    uint32_t rbbmStatus = gpuReg (kG8RbbmStatus);
    uint32_t int0Status = gpuReg (kG8RbbmInt0Status);
    uint32_t cpRbBase = gpuReg (kG8CpRbBase);
    bool faulted = spaceFaulted ();
    IOLog ("M2582Gpu: 3: 3D core up: RBBM_STATUS=%08x INT0=%08x CP_RB_BASE=%08x\n",
        rbbmStatus, int0Status, cpRbBase);
    IOLog ("M2582Gpu: 3: summary smmu=ctx%u(t0sz=28) oob=%08x gx=%08x pwr=%08x rpmh=%08x rbbm=%08x rb=%08x fault=%u\n",
        kGmuCtx, g2h, gxGdscr, pwrClk, rpmhState, rbbmStatus, cpRbBase, faulted ? 1u : 0u);
    return !faulted;
}

bool
M2582Gpu::loadGfxFirmware (const char *name, GpuBlock &blk, uint32_t iova)
{
    uint8_t *raw = nullptr;
    uint32_t rawBytes = 0;
    if (!extractAddonFile (name, &raw, &rawBytes)) {
        return false;
    }
    if (rawBytes <= 4u) {
        IOLog ("M2582Gpu: 4: firmware %s too small (%u B)\n", name, rawBytes);
        IOFree (raw, rawBytes);
        return false;
    }
    uint32_t codeBytes = rawBytes - 4u;
    if (!allocMappedBlock (fGfxPt, blk, iova, codeBytes, false, kPteGfxRo)) {
        IOFree (raw, rawBytes);
        return false;
    }
    copyBlockBytes (blk.virt, raw + 4, codeBytes, false);
    cleanCache (blk.virt, blk.size);
    IOFree (raw, rawBytes);
    IOLog ("M2582Gpu: 4: loaded %s (%u -> %u B at iova=%#x)\n", name, rawBytes, codeBytes, iova);
    return true;
}

void
M2582Gpu::rbEmit (uint32_t word)
{
    volatile uint32_t *ring = (volatile uint32_t *) fGfxRb.virt;
    ring[fRbWptr] = word;
    fRbWptr = (fRbWptr + 1u) % A8XX_RB_DWORDS;
}

bool
M2582Gpu::rbFlushAndIdle (const char *tag)
{
    __asm__ volatile ("dsb sy" : : : "memory");
    gpuRegWrite (A6XX_CP_RB_WPTR, fRbWptr);
    // Read the doorbell back. "RPTR stayed 0" cannot distinguish "the CP never consumed" from "the CPU
    // never rang", and the 2026-12-07 level-6 run had exactly that ambiguity: its rptr/shadow snapshot was
    // taken before this write, so both fields were 0 by construction.
    uint32_t wptrReg = gpuReg (A6XX_CP_RB_WPTR);

    volatile uint32_t *memptrs = (volatile uint32_t *) fGfxMemptrs.virt;
    uint32_t rptr = 0;
    uint32_t shadow = 0;
    uint32_t status = 0;
    bool idle = false;
    for (unsigned i = 0; i < 50000u; ++i) {
        // Idle is judged on the hardware-written shadow copy of rptr plus RBBM_STATUS, which is what
        // adreno_idle() does. CP_RB_RPTR is read below only to be printed, never to decide: a6xx_get_rptr()
        // prefers the shadow whenever the target has hw_apriv or whereami, and its WARN_ONCE is narrower
        // than "never read it" -- it fires for A6XX_GEN1 with IFPC and no whereami (a6xx_gpu.c:2383-2398).
        // This module disables IFPC in its CP_ME_INIT, so a 0 here is a real 0, not a stale read.
        rptr = gpuReg (A6XX_CP_RB_RPTR);
        shadow = memptrs[0];
        status = gpuReg (kG8RbbmStatus);
        if (shadow == fRbWptr && (status & ~1u) == 0u) {
            idle = true;
            break;
        }
        IODelay (10);
    }
    if (!idle) {
        // wptr_reg is the doorbell register read back: equal to wptr means the CPU's write reached the
        // register (not that the CP saw it), different means it did not. Without it "rptr stayed 0" is
        // ambiguous. cp_busy is RBBM_STATUS bit 2 (a6xx.xml, A8XX variant) -- the 2026-12-07 run's
        // 00880005 has it set, i.e. the CP is busy, not silent.
        //
        // The CP fault and protect registers are *pipe* scoped: they have to be read through the aperture,
        // and this driver leaves it at PIPE_NONE, where they read as unprogrammed copies -- the
        // `prot=deafbead` in the 2026-12-07 log was that sentinel, not a protection violation. CP_HW_FAULT
        // (0x821) is not even a gen8 register: mesa's a6xx.xml scopes it to A6XX-A7XX, and gen8 uses
        // CP_HW_FAULT_STATUS_PIPE (0x8b3). So read both on the BR pipe, then put the aperture back.
        setAperture (A8XX_PIPE_BR);
        uint32_t cpFault = gpuReg (A8XX_CP_HW_FAULT_STATUS_PIPE);
        uint32_t cpProtect = gpuReg (A8XX_CP_PROTECT_STATUS_PIPE);
        uint32_t cpIntr = gpuReg (A8XX_CP_INTERRUPT_STATUS_PIPE);
        uint32_t cpSqeState = gpuReg (A8XX_CP_SQE_STATUS_PIPE);
        setAperture (A8XX_PIPE_NONE);
        // RL error details are not behind the aperture; a8xx_gpu.c:1262-1267 reads them in its
        // CP_AHB_ERROR handler, which makes them the direct answer to "did the CP's AHB access bounce".
        uint32_t rlErr0 = gpuReg (A6XX_CP_RL_ERROR_DETAILS_0);
        uint32_t rlErr1 = gpuReg (A6XX_CP_RL_ERROR_DETAILS_1);
        IOLog ("M2582Gpu: 4: %s timeout wptr=%u wptr_reg=%u rptr=%u shadow=%u rbbm=%08x cp_busy=%u "
            "int0=%08x cp_hw_fault_br=%08x cp_protect_br=%08x cp_intr_br=%08x cp_sqe_br=%08x "
            "rl_err=%08x/%08x\n",
            tag, fRbWptr, wptrReg, rptr, shadow, status, (status >> 2) & 1u,
            gpuReg (kG8RbbmInt0Status), cpFault, cpProtect, cpIntr, cpSqeState, rlErr0, rlErr1);
        // CP_PROTECT_STATUS is a field, not a number: ADDR[17:0] | READ(20) | CP_HALTED(21) |
        // ACCESS_VIOLATION(22) (mesa a6xx.xml, A8XX variant). CP_HALTED set with ACCESS_VIOLATION is the
        // hardware's own way of saying "the engine started and then stopped".
        if (cpProtect != 0u) {
            IOLog ("M2582Gpu: 4: cp_protect_br: addr=%#x read=%u cp_halted=%u access_violation=%u\n",
                cpProtect & 0x3ffffu, (cpProtect >> 20) & 1u, (cpProtect >> 21) & 1u,
                (cpProtect >> 22) & 1u);
        }
        (void) cbFaulted (kGfxCtx, fGfxCbBase);
        (void) spaceFaulted ();
        gmuLogTail ();
        return false;
    }
    return true;
}

bool
M2582Gpu::phaseCpInit (unsigned stopAt)
{
    fPhase = 4;
    if (!fCorePowered || !fGmuRuns) {
        IOLog ("M2582Gpu: 4: requires Phase 3 active\n");
        return false;
    }

    if (!loadGfxFirmware ("fw/gen80000_sqe.fw", fGfxSqe, kGfxSqeIova) ||
        !loadGfxFirmware ("fw/gen80000_aqe.fw", fGfxAqe, kGfxAqeIova)) {
        return false;
    }
    if (!allocMappedBlock (fGfxPt, fGfxRb, kGfxRbIova, A8XX_RB_BYTES, true, kPteGmu) ||
        !allocMappedBlock (fGfxPt, fGfxMemptrs, kGfxMemptrsIova, kGfxMemptrsBytes, true, kPteGmu) ||
        !allocMappedBlock (fGfxPt, fGfxPwrup, kGfxPwrupIova, kGfxPwrupBytes, true, kPteGmu) ||
        !allocMappedBlock (fGfxPt, fGfxScratch, kGfxScratchIova, kGfxScratchBytes, true, kPteGmu)) {
        return false;
    }
    // Fail-safe gate before anything writes to the CP: a bus stall costs the whole boot. RBBM_STATUS idle
    // means `(status & ~1) == 0`, the same test a6xx_idle() and rbFlushAndIdle() use.
    //
    // The halt itself is NOT done here. It used to be, as of 34593fa, on the theory that halting before the
    // context bank can translate would close the window that lets the SQE fetch from IOVA 0. Hardware says
    // otherwise: with the halt moved here the boot stops dead right after this canary line -- no output, no
    // panic, no userspace -- and the phone ends up in a reboot loop (2026-12-08 evening run). CP_SQE_CNTL is
    // a command register on a core that phase 3 hands over already running; writing it while the SMMU still
    // has no context for this stream is what hangs. The halt goes back after gfxSpaceEnable(), which is the
    // order three earlier boots reached userspace with.
    // What those boots also showed is that the window is real (FSYNR0 0x00110062: IND=1 privileged fetch,
    // FAR=0, recorded against ctx0 before the release) -- but it will have to be closed by giving the CP a
    // legitimate base earlier or by resetting the domain, not by halting it at this point.
    bool cpIdle = false;
    for (unsigned i = 0; i < 1000u; ++i) {
        if ((gpuReg (kG8RbbmStatus) & ~1u) == 0u) {
            cpIdle = true;
            break;
        }
        IODelay (10);
    }
    if (!cpIdle) {
        IOLog ("M2582Gpu: 4: RBBM not idle (status=%08x); not touching the CP\n",
            gpuReg (kG8RbbmStatus));
        return false;
    }
    IOLog ("M2582Gpu: 4: cp canary rbbm=%08x (before the SMMU context exists)\n",
        gpuReg (kG8RbbmStatus));
    if (!gfxSpaceEnable ()) {
        return false;
    }

    // The SQE halt, in the order the boots that reached userspace used. Each step logs before it runs, so a
    // stall here names the instruction that caused it instead of stopping silently.
    {
        IOLog ("M2582Gpu: 4: halting the SQE after the context bank is enabled\n");
        uint32_t before = gpuReg (A8XX_CP_SQE_CNTL);
        IOLog ("M2582Gpu: 4:   CP_SQE_CNTL before=%08x\n", before);
        gpuRegWrite (A8XX_CP_SQE_CNTL, 3u);
        IOSleep (2);
        IOLog ("M2582Gpu: 4:   CP_SQE_CNTL after=%08x\n", gpuReg (A8XX_CP_SQE_CNTL));
        // The bases the bootloader left: if they are non-zero the SQE had somewhere legitimate to fetch from,
        // and the IOVA-0 story loses its producer.
        uint64_t beforeSqe = gpuReg64 (A8XX_CP_SQE_INSTR_BASE);
        uint64_t beforeAqe = gpuReg64 (A8XX_CP_AQE_INSTR_BASE_0);
        IOLog ("M2582Gpu: 4:   bases it had: sqe=%#llx aqe=%#llx\n",
            (unsigned long long) beforeSqe, (unsigned long long) beforeAqe);
        // Did the halt take? CP_SQE_CNTL cannot answer that (its readback is an echo), but RBBM_STATUS bit 2
        // is CP_BUSY and a halted SQE must stop being busy.
        bool cpQuiet = false;
        for (unsigned i = 0; i < 200u; ++i) {
            if ((gpuReg (kG8RbbmStatus) & (1u << 2)) == 0u) {
                cpQuiet = true;
                break;
            }
            IODelay (10);
        }
        IOLog ("M2582Gpu: 4: after the halt RBBM_STATUS=%08x cp_busy=%u%s\n", gpuReg (kG8RbbmStatus),
            (gpuReg (kG8RbbmStatus) >> 2) & 1u, cpQuiet ? "" : " (still busy)");
    }

    // Core non-context setup matching a8xx_gpu.c hw_init().
    fCachedAperture = 0xffffffffu;
    setAperture (A8XX_PIPE_NONE);

    gpuRegWrite (A6XX_GBIF_HALT, 0u);
    (void) gpuReg (A6XX_GBIF_HALT);
    gpuRegWrite (A8XX_RBBM_GBIF_HALT, 0u);
    (void) gpuReg (A8XX_RBBM_GBIF_HALT);

    gpuRegWrite (A6XX_RBBM_SECVID_TSB_CNTL, 0u);
    gpuRegWrite64 (A6XX_RBBM_SECVID_TSB_TRUSTED_BASE, 0ULL);
    gpuRegWrite (A6XX_RBBM_SECVID_TSB_TRUSTED_SIZE, 0u);
    gpuRegWrite (A8XX_RBBM_INT_CLEAR_CMD, 0xffffffffu);
    gpuRegWrite (A8XX_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);

    gpuRegWrite64 (A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN, A8XX_UCHE_GMEM_RANGE_MIN);
    gpuRegWrite64 (A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN, A8XX_UCHE_GMEM_RANGE_MIN);
    gpuRegWrite64 (A8XX_UCHE_TRAP_BASE, A8XX_UCHE_TRAP_BASE_ADDR);
    gpuRegWrite64 (A8XX_UCHE_WRITE_THRU_BASE, A8XX_UCHE_TRAP_BASE_ADDR);
    gpuRegWrite64 (A8XX_UCHE_CCHE_TRAP_BASE, A8XX_UCHE_TRAP_BASE_ADDR);
    gpuRegWrite64 (A8XX_UCHE_CCHE_WRITE_THRU_BASE, A8XX_UCHE_TRAP_BASE_ADDR);

    gpuRegWrite (A8XX_RBBM_PERFCTR_CNTL, 1u);
    gpuRegWrite (A8XX_RBBM_SLICE_PERFCTR_CNTL, 1u);
    gpuRegWrite (A8XX_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK1, 4u);
    gpuRegWrite (A8XX_CP_PERFCTR_CP_SEL (0), 1u);

    writePipe (A8XX_PIPE_BV, A8XX_GRAS_NC_MODE_CNTL, TUNA_GRAS_NC_MODE_CNTL);
    writePipe (A8XX_PIPE_BR, A8XX_GRAS_NC_MODE_CNTL, TUNA_GRAS_NC_MODE_CNTL);
    writePipe (A8XX_PIPE_BR, A8XX_RB_CCU_NC_MODE_CNTL, TUNA_RB_CCU_NC_MODE_CNTL);
    writePipe (A8XX_PIPE_BR, A8XX_RB_CMP_NC_MODE_CNTL, TUNA_RB_CMP_NC_MODE_CNTL);
    setAperture (A8XX_PIPE_NONE);
    gpuRegWrite (A6XX_SP_NC_MODE_CNTL, TUNA_SP_NC_MODE_CNTL);
    gpuRegWrite (A6XX_TPL1_NC_MODE_CNTL, TUNA_TPL1_NC_MODE_CNTL);

    for (uint32_t i = 0; i < 20u; ++i) {
        gpuRegWrite (A8XX_TPL1_BICUBIC_WEIGHTS_TABLE (i), kA825BicubicWeights[i]);
    }
    gpuRegWrite (A8XX_UCHE_CLIENT_PF, (1u << 7) | 1u);

    // Pipe-qualified non-context registers (a6xx_catalog.c: a825_nonctxt_regs[]).
    const size_t nonCtxtCount = sizeof (kA825NonCtxtRegs) / sizeof (kA825NonCtxtRegs[0]);
    for (uint32_t pipe = A8XX_PIPE_NONE; pipe <= A8XX_PIPE_DDE_BV; ++pipe) {
        if (pipe == A8XX_PIPE_LPAC) {
            continue;
        }
        setAperture (pipe);
        for (size_t i = 0; i < nonCtxtCount; ++i) {
            if ((kA825NonCtxtRegs[i].pipeMask & (1u << pipe)) != 0u) {
                gpuRegWrite (kA825NonCtxtRegs[i].offset, kA825NonCtxtRegs[i].value);
            }
        }
    }
    setAperture (A8XX_PIPE_NONE);

    gpuRegWrite (A8XX_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffffu);
    gpuRegWrite (A8XX_RBBM_SLICE_INTERFACE_HANG_INT_CNTL, 1u << 30);
    gpuRegWrite (A6XX_GPU_GMU_AO_GPU_CX_BUSY_MASK, 0xff000000u);
    gpuRegWrite (A8XX_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK0,
        (gpuReg (A8XX_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK0) & ~0xffu) | (1u << 5));
    gpuRegWrite (A8XX_GMU_CX_GMU_POWER_COUNTER_ENABLE, 1u);

    // CP register protection table (a6xx_catalog.c: a825_protect_regs[]).
    writePipe (A8XX_PIPE_BR, A8XX_CP_PROTECT_CNTL_PIPE, A8XX_CP_PROTECT_CNTL_VAL);
    writePipe (A8XX_PIPE_BV, A8XX_CP_PROTECT_CNTL_PIPE, A8XX_CP_PROTECT_CNTL_VAL);
    setAperture (A8XX_PIPE_NONE);
    uint32_t finalProtCfg = 0u;
    for (uint32_t i = 0; i < 64u; ++i) {
        if (kA825ProtectRegs[i] != 0u) {
            gpuRegWrite (A8XX_CP_PROTECT_GLOBAL (i), kA825ProtectRegs[i]);
            finalProtCfg = kA825ProtectRegs[i];
        }
    }
    writePipe (A8XX_PIPE_BR, A8XX_CP_PROTECT_PIPE (15), finalProtCfg);
    writePipe (A8XX_PIPE_BV, A8XX_CP_PROTECT_PIPE (15), finalProtCfg);
    setAperture (A8XX_PIPE_NONE);

    writePipe (A8XX_PIPE_BR, A6XX_RB_CTXT_SWITCH_GMEM_SAVE_RESTORE, 1u);
    for (uint32_t pipe = A8XX_PIPE_BR; pipe <= A8XX_PIPE_DDE_BV; ++pipe) {
        if (pipe == A8XX_PIPE_LPAC) {
            continue;
        }
        setAperture (pipe);
        gpuRegWrite (A8XX_CP_APRIV_CNTL_PIPE, pipe == A8XX_PIPE_BR ? A8XX_BR_APRIV_MASK : A8XX_APRIV_MASK);
        gpuRegWrite (A8XX_CP_INTERRUPT_STATUS_MASK_PIPE, A8XX_CP_INT_STATUS_MASK_PIPE_VAL);
        gpuRegWrite (A8XX_CP_HW_FAULT_STATUS_MASK_PIPE, A8XX_CP_HW_FAULT_MASK_PIPE_VAL);
    }
    setAperture (A8XX_PIPE_NONE);

    // Mask every GPU interrupt. Mainline unmasks these because it installs handlers for the GPU's
    // GIC SPIs; this kernel has none, so an unmasked hang/fault interrupt becomes an unclaimed
    // level-triggered line that nobody clears -- an interrupt storm, which is one way to lose a
    // boot with no panic and no further console output. This phase only polls, so the masks go to
    // zero and the hang detectors are left disabled until a real driver can service them.
    gpuRegWrite (A8XX_CP_INTERRUPT_STATUS_MASK_GLOBAL, 0u);
    gpuRegWrite (A8XX_RBBM_INT_0_MASK, 0u);
    // Keep the hang detectors themselves enabled (BIT(30) is the enable, not a mask). Masking the IRQ
    // output above is enough to avoid an interrupt storm, and leaving detection on preserves the one
    // hardware indication that the GPU wedged -- which is exactly what was missing when the boot died
    // with no panic and no output.
    gpuRegWrite (A8XX_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffffu);
    gpuRegWrite (A8XX_RBBM_SLICE_INTERFACE_HANG_INT_CNTL, 1u << 30);
    IOLog ("M2582Gpu: 4: interrupts masked (cp_int=%08x rbbm_int0=%08x)\n",
        gpuReg (A8XX_CP_INTERRUPT_STATUS_MASK_GLOBAL), gpuReg (A8XX_RBBM_INT_0_MASK));

    // SCM call binding context bank 0 aperture (qcom_scm_set_gpu_smmu_aperture(0)).
    uint64_t smcOut = ~0ULL;
    int32_t aptRet = smcCall (0x42000c1bULL, 4ULL, 0xffff0000ULL,
        0xffffffffULL, 0xffffffffULL, 0xffffffffULL, &smcOut);
    IOLog ("M2582Gpu: 4: SCM set_gpu_smmu_aperture(0) -> %d (out=%#llx)\n",
        aptRet, (unsigned long long) smcOut);

    // Program SQE/AQE & Ring 0 base/control/shadow pointers, then release SQE reset.
    //
    // The 2026-12-07 run ended here with no panic and no further line: the boot hung and the watchdog
    // reset the phone, which is what a bus stall on a GPU-core access looks like. Every line below is
    // a bracket so the next run names the access instead of leaving a bare "last line". The canary
    // read first proves the block still answers before anything is written to it.
    fRbWptr = 0u;
    // The halt itself happened before gfxSpaceEnable(); this only records what the block looks like now.
    IOLog ("M2582Gpu: 4: cp canary gbif=%08x sqe_cntl=%08x rb_cntl=%08x\n",
        gpuReg (A6XX_GBIF_HALT), gpuReg (A8XX_CP_SQE_CNTL), gpuReg (A6XX_CP_RB_CNTL));
    gpuRegWrite64 (A8XX_CP_SQE_INSTR_BASE, kGfxSqeIova);
    IOLog ("M2582Gpu: 4: wrote SQE_INSTR_BASE=%#x\n", kGfxSqeIova);
    gpuRegWrite64 (A8XX_CP_AQE_INSTR_BASE_0, kGfxAqeIova);
    IOLog ("M2582Gpu: 4: wrote AQE_INSTR_BASE_0=%#x\n", kGfxAqeIova);
    gpuRegWrite64 (A6XX_CP_RB_BASE, kGfxRbIova);
    gpuRegWrite (A6XX_CP_RB_CNTL, A8XX_RB_CNTL_32K);
    IOLog ("M2582Gpu: 4: wrote RB_BASE=%#x RB_CNTL=%#x (rbbm=%08x)\n", kGfxRbIova,
        A8XX_RB_CNTL_32K, gpuReg (kG8RbbmStatus));
    gpuRegWrite64 (A6XX_CP_RB_RPTR_ADDR, kGfxMemptrsIova);
    gpuRegWrite64 (A8XX_CP_RB_RPTR_ADDR_BV, kGfxMemptrsIova + 8ULL);
    IOLog ("M2582Gpu: 4: wrote RPTR_ADDR=%#x BV=%#x\n", kGfxMemptrsIova, kGfxMemptrsIova + 8u);
    // Read everything back before releasing the SQE. A write the block dropped (read-only while the
    // SQE is stopped, or a reserved slot) shows up here as a mismatch instead of as a CP that never
    // advances, which is much harder to tell apart from a hang.
    uint64_t rbSqe = gpuReg64 (A8XX_CP_SQE_INSTR_BASE);
    uint64_t rbAqe = gpuReg64 (A8XX_CP_AQE_INSTR_BASE_0);
    uint64_t rbRb = gpuReg64 (A6XX_CP_RB_BASE);
    uint32_t rbCntl = gpuReg (A6XX_CP_RB_CNTL);
    uint64_t rbRptr = gpuReg64 (A6XX_CP_RB_RPTR_ADDR);
    uint64_t rbBv = gpuReg64 (A8XX_CP_RB_RPTR_ADDR_BV);
    IOLog ("M2582Gpu: 4: cp readback sqe=%#llx aqe=%#llx rb=%#llx cntl=%08x rptr=%#llx bv=%#llx\n",
        (unsigned long long) rbSqe, (unsigned long long) rbAqe, (unsigned long long) rbRb, rbCntl,
        (unsigned long long) rbRptr, (unsigned long long) rbBv);
    // Compare instead of just printing: a base the block refused to take means the SQE would fetch from
    // wherever the old value points, and that is the write that turns a bring-up into a wedged bus.
    //
    // Only the low half of each 64-bit base is checked. Every IOVA used here is below 4 GiB, the register
    // file declares these as plain reg64 without a bitfield contract, and mainline never reads them back --
    // so an unimplemented high half would turn a correct write into a false failure and cost the run.
    // CP_RB_CNTL is masked to BUFSZ|BLKSZ (bits [4:0] and [9:8]) for the same reason: the rest of the word
    // has no documented write mask.
    constexpr uint32_t kRbCntlMask = 0x31fu;
    if ((uint32_t) rbSqe != kGfxSqeIova || (uint32_t) rbAqe != kGfxAqeIova ||
        (uint32_t) rbRb != kGfxRbIova || (rbCntl & kRbCntlMask) != A8XX_RB_CNTL_32K ||
        (uint32_t) rbRptr != kGfxMemptrsIova || (uint32_t) rbBv != (uint32_t) (kGfxMemptrsIova + 8u)) {
        IOLog ("M2582Gpu: 4: a CP base did not take; not releasing the SQE\n");
        return false;
    }
    if (stopAt <= 4) {
        // m2582-gpu=4 stops here on purpose: nothing above this point makes the GPU initiate a
        // transaction, so this level cannot wedge the bus. Levels 5..7 each add one such step, which
        // keeps every flash attributable and the recovery bounded.
        IOLog ("M2582Gpu: 4: stopping before the SQE release (m2582-gpu=4); "
            "use m2582-gpu=5 to release it\n");
        return true;
    }
    // Attribution for whatever the release produces.
    //
    // The context bank went live earlier (gfxSpaceEnable(), not the GMU's spaceEnable(): that one is
    // phase 2's stream 5), while SQE_INSTR_BASE/AQE_INSTR_BASE_0 are only written a few lines above --
    // and nothing reads them before overwriting, so the value the bootloader left there is unknown. An
    // instruction fetch landing there goes to IOVA 0, which nothing maps on purpose, so it faults. The
    // first hardware run of level 5 (2026-12-07) sampled FSR only *after* the release and could not tell
    // that window apart from a fault the release itself caused: it reported cb0_fsr=0x402 far=0, which
    // fits both. Sample before, clear, then sample after, so the second sample belongs to the release.
    //
    // FSR's fault bits are MULTI|SS|UUT|ASF|TLBLKF|TLBMCF|EF|PF|AFF|TF = 0xc00001fe, which is exactly
    // Linux's ARM_SMMU_CB_FSR_FAULT (arm-smmu.h:218-224). FSR[10:9] is FORMAT (arm-smmu.h:203) and is 2
    // for every AArch64 context -- an earlier run of this module read fsr=0x00000400 on a *clean* context
    // (docs/progress/2026-11-28-S4-UFS真机探针验证.md) -- so the fault bits must always be tested with
    // the mask and never against zero: `fsr != 0` is true even when nothing faulted.
    //
    // SS (bit30) is *not* a read-only status bit, contrary to what an earlier version of this comment
    // said: it is part of FSR_FAULT and the driver clears it with this very mask (arm-smmu.h:202,218-219,
    // arm-smmu.c:1692). It is harmless here only because kSmmuSctlrOn sets CFRE, which makes a fault
    // terminate instead of stall -- with CFRE clear, clearing FSR would leave a stalled transaction behind
    // that Linux answers by writing CBn_RESUME=TERMINATE (arm-smmu.h:160, arm-smmu.c:478-481).
    //
    // CBn_FAR is 64-bit (arm-smmu.c:415 reads it with arm_smmu_cb_readq; cbFaulted() below reads both
    // halves). Reading only the low half would print a zero for any address above 4 GiB -- and a zero FAR
    // is exactly what the "the fetch went to IOVA 0" story looks like, so a truncation bug there would
    // manufacture evidence for it.
    const uint32_t preFsr = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsr);
    const uint32_t preGfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
    // FAR is not cleared by clearing FSR (W1C clears FSR only), so it is only meaningful for a sample that
    // actually recorded faults, and it is read per sample rather than once and frozen.
    uint32_t preFarLo = 0, preFarHi = 0, preFsynr0 = 0, preFrsynra = 0;
    if ((preFsr & kSmmuFsrAll) != 0u) {
        preFarLo = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar);
        preFarHi = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar + 4u);
        preFsynr0 = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsynr0);
        preFrsynra = mmioLoad32 (fGmuSmmu.base, fSmmuPage + 0x400u + 4u * kGfxCtx);
        // A fault already recorded before the release. FSR/FAR alone do not say what caused it: TF says
        // the translation failed, not whether the access was a fetch, a walk or a write (FSYNR0 carries
        // PTWF/WNR/PLVL), so both are printed and neither is turned into a conclusion here.
        IOLog ("M2582Gpu: 4: ctx%u had already faulted before the release (fsr=%08x fault=%08x "
            "format=%u far=%08x%08x fsynr0=%08x frsynra=%08x gfsr=%08x); clearing it\n", kGfxCtx, preFsr,
            preFsr & kSmmuFsrAll, (preFsr >> 9) & 3u, preFarHi, preFarLo, preFsynr0, preFrsynra, preGfsr);
        // FSYNR0's own fields, because the whole story rests on them: PLVL[1:0] is the privilege level,
        // PNU[5]/IND[6] say privileged and instruction, WNR[4] says write, PTWF[10] says the fault was in
        // the walk rather than on the access (arm-smmu.h:229-235). CFNDX[23:16] is S1CBNDX, the context
        // bank the SMMU says the fault belongs to -- and it has to be ctx0 here, because that is the only
        // bank whose FSR we just read. A different value would mean the attribution, not the fetch, is what
        // needs explaining.
        IOLog ("M2582Gpu: 4:   fsynr0: plvl=%u wnr=%u pnu=%u ind=%u ptfw=%u s1cbndx=%u\n",
            preFsynr0 & 3u, (preFsynr0 >> 4) & 1u, (preFsynr0 >> 5) & 1u, (preFsynr0 >> 6) & 1u,
            (preFsynr0 >> 10) & 1u, (preFsynr0 >> 16) & 0xffu);
    } else {
        IOLog ("M2582Gpu: 4: ctx%u clean before the release (fsr=%08x gfsr=%08x)\n", kGfxCtx, preFsr,
            preGfsr);
    }
    // The "about to release" line reads two device registers (one GPU core, one GMU). A CPU register read
    // is not translated by the GPU's SMMU, so it cannot itself fault ctx0 -- what it can do is have a side
    // effect on a block that then issues a transaction (this file already says as much about
    // CP_SQE_CNTL). Either way the safe order is the same and the cost is one line: clear as late as
    // possible, so anything that lands between the sample and the release is not counted as pre-release.
    IOLog ("M2582Gpu: 4: about to release the SQE (sqe_cntl=%08x oob_g2h=%08x)\n",
        gpuReg (A8XX_CP_SQE_CNTL), gpuReg (kG8GmuG2hIntrInfo));
    mmioStore32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsr, kSmmuFsrAll);
    // sGFSR is write-1-to-clear as well, and nothing in this phase ever cleared it. A stale bit there
    // would be read after the release as if the release had caused it -- and the global branch outranks
    // the context one, so it would hide the context fault that actually carries the information. Writing
    // back what was sampled clears exactly the bits that were already set and leaves anything raised
    // since the sample alone.
    mmioStore32 (fGmuSmmu.base, kSmmuGfsr, preGfsr);
    __asm__ volatile ("dsb sy" : : : "memory");
    // Leave secure mode *before* releasing the SQE, not after ME_INIT has been waited for.
    //
    // Mainline's manual path (no zap shader, a6xx_gpu.c:1507-1508) writes RBBM_SECVID_TRUST_CNTL=0 in the
    // -ENODEV branch, i.e. it has given up letting a zap do it and clears trust itself before it submits any
    // work. We were clearing it *after* waiting for ME_INIT to complete -- and if the GPU is still in secure
    // mode at that point, the CP cannot execute the ME_INIT packet at all: the ring is never consumed, the
    // wait times out with rptr=0, and the clear that would have fixed it is sitting below the timeout.
    // That is the deadlock the 2026-12-07 runs show (CP_ME_INIT timeout, wptr=10, wptr_reg=10, rptr=0,
    // cp_busy=1, cp_fault=0: busy, not consuming, and no fault to explain it).
    //
    // Mainline's own warning applies: if this write is not permitted in the state the GPU is in, an access
    // is blocked and a permission violation follows. That is acceptable here because this module already
    // runs at m2582-gpu>=6 only, and the alternative -- waiting for a packet the CP may be dropping -- is
    // indistinguishable from a hang.
    gpuRegWrite (A6XX_RBBM_SECVID_TRUST_CNTL, 0u);
    IOLog ("M2582Gpu: 4: SECVID_TRUST_CNTL=%08x before the release (secure mode left)\n",
        gpuReg (A6XX_RBBM_SECVID_TRUST_CNTL));
    gpuRegWrite (A8XX_CP_SQE_CNTL, 1u);
    if (stopAt <= 5) {
        // Release, then touch the GPU *not at all*. From this write on the SQE is a bus master of its
        // own: if its fetch is faulted (a stream mapped to the wrong context, a wrong page table) the
        // GPU's register port can stop answering, and the next GPU register read would stall the CPU
        // until the watchdog resets the phone -- exactly the boot loop this level exists to break.
        // The only post-release reads therefore go to the SMMU, a different slave: sGFSR and the
        // context's FSR/FAR say whether the GPU's transaction was faulted without asking the GPU
        // anything.
        fCpLeftRunning = true;
        // Sample twice -- the first fixup is asynchronous, so one snapshot can miss it -- but keep each
        // sample a tuple of its own. FSR is write-1-to-clear but FAR is not, and a context FSR only holds
        // that context's *latest* fault, so OR-ing the samples together and reading FAR/FSYNR0/
        // CBFRSYNRA once afterwards can print one fault's address next to another fault's syndrome, and
        // in a clean run prints the stale pre-release FAR beside a clean FSR.
        uint32_t gfsr = 0, cbFsr = 0;
        uint32_t cbFarLo = 0, cbFarHi = 0, cbFsynr0 = 0, cbfrsynra = 0;
        for (unsigned sample = 0; sample < 2; ++sample) {
            IOSleep (100);
            const uint32_t sGfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
            const uint32_t sFsr = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsr);
            gfsr |= sGfsr;
            cbFsr |= sFsr;
            if ((sFsr & kSmmuFsrAll) != 0u) {
                // Only meaningful for a sample that recorded a fault: FAR is not cleared with FSR.
                cbFarLo = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar);
                cbFarHi = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar + 4u);
                cbFsynr0 = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsynr0);
                cbfrsynra = mmioLoad32 (fGmuSmmu.base, fSmmuPage + 0x400u + 4u * kGfxCtx);
            }
        }
        // sGFSYNR0/1 name the stream of a global fault; CBFRSYNRA(ctx) names the stream behind a context
        // fault. Without these two the report cannot tell "wrong stream" from "wrong page table".
        uint32_t gfsynr0 = mmioLoad32 (fGmuSmmu.base, kSmmuGfsynr0);
        uint32_t gfsynr1 = mmioLoad32 (fGmuSmmu.base, kSmmuGfsynr1);
        // SCTLR and TTBR0 are here to make "no fault" mean something: the block could also have turned the
        // context off, and a context that stopped translating looks exactly like one that translates
        // everything. The low half of TTBR0 is the table address and programSmmuContext() already compares
        // exactly that (arm-smmu.h:171 puts the ASID in [63:48]); the high half is printed but not
        // required to match, because the driver never verified that the block keeps it readable and a
        // false negative here would discard a good run.
        uint32_t cbSctlr = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbSctlr);
        uint32_t cbTtbr0Lo = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbTtbr0);
        uint32_t cbTtbr0Hi = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbTtbr0 + 4u);
        uint64_t cbTtbr0 = ((uint64_t) cbTtbr0Hi << 32) | (uint64_t) cbTtbr0Lo;
        uint64_t wantTtbr0 = fGfxPt.tables[0].phys | ((uint64_t) kGfxCtx << 48);
        bool ctxLive = ((cbSctlr & 1u) != 0u) && (cbTtbr0Lo == (uint32_t) wantTtbr0);
        IOLog ("M2582Gpu: 4: SQE released, no GPU-core register touched after it: smmu_gfsr=%08x "
            "gfsynr=%08x/%08x cb%u_fsr=%08x(fault=%08x format=%u) far=%08x%08x frsynra=%08x "
            "fsynr0=%08x sctlr=%08x ttbr0=%016llx want=%016llx ctx_live=%u\n",
            gfsr, gfsynr0, gfsynr1, kGfxCtx, cbFsr, cbFsr & kSmmuFsrAll, (cbFsr >> 9) & 3u, cbFarHi,
            cbFarLo, cbfrsynra, cbFsynr0, cbSctlr, (unsigned long long) cbTtbr0,
            (unsigned long long) wantTtbr0, ctxLive ? 1u : 0u);
        if (gfsr != 0u) {
            // sGFSYNR1[15:0] carries the stream id of an unmatched-stream fault -- that is what
            // arm-smmu.c:495,503-506 prints as the blocked unknown Stream ID, and what XNU's own SMMU
            // driver labels "stream" for offset 0x54. The guarantee only holds for the USF bit (sGFSR
            // BIT(1)); for any other global fault both syndromes stay raw.
            if ((gfsr & (1u << 1)) != 0u) {
                IOLog ("M2582Gpu: 4: GLOBAL SMMU fault USF: unmatched stream SID=%u "
                    "(gfsynr0=%08x gfsynr1=%08x); mapped streams are %u and %u\n",
                    gfsynr1 & 0xffffu, gfsynr0, gfsynr1, kGfxStream, kGfxStream2);
            } else {
                IOLog ("M2582Gpu: 4: GLOBAL SMMU fault gfsr=%08x (not USF; syndromes raw: "
                    "gfsynr0=%08x gfsynr1=%08x)\n", gfsr, gfsynr0, gfsynr1);
            }
        } else if ((cbFsr & kSmmuFsrAll) != 0u) {
            // TF at an IOVA is not automatically a broken page table: on this board the most likely one
            // is an access to the hole this module leaves at IOVA 0 on purpose, from a stale instruction
            // base. FAR, FSYNR0 (fetch/walk/write, privilege level) and the stream decide which.
            IOLog ("M2582Gpu: 4: context %u faulted after the release (sid=%u iova=%08x%08x fsr=%08x "
                "fsynr0=%08x): a translation fault, either that hole at a stale base or a real page "
                "table/attribute error\n", kGfxCtx, cbfrsynra & 0xffffu, cbFarHi, cbFarLo,
                cbFsr & kSmmuFsrAll, cbFsynr0);
        } else if ((preFsr & kSmmuFsrAll) != 0u) {
            // The only fault bits this run saw were the ones cleared just before the release -- and the
            // mask is what decides that, because FORMAT (0x400) is set even on a clean context.
            IOLog ("M2582Gpu: 4: no *new* SMMU fault after the release; the %08x seen before it was "
                "cleared, so this run does not show whether the SQE fetches\n", preFsr & kSmmuFsrAll);
        } else if (!ctxLive) {
            // Last, and it is a qualifier on everything above rather than a verdict of its own: a context
            // that is no longer ours records no new faults either, so "clean" here would mean "not
            // translating". Note this does not claim "no new fault" -- a disabled context cannot record
            // one, which is exactly the point.
            IOLog ("M2582Gpu: 4: ctx%u is no longer the context we programmed (sctlr=%08x ttbr0=%016llx "
                "want=%016llx), so a clean sample above means nothing translated\n", kGfxCtx, cbSctlr,
                (unsigned long long) cbTtbr0, (unsigned long long) wantTtbr0);
        } else {
            // Necessary, not sufficient: an empty ring keeps the CP silent, and this sample cannot see
            // whether the stream match still points at ctx0 either, so "the SQE is fetching" would be
            // three claims too many. Levels 6..7 are what prove the ring is consumed.
            IOLog ("M2582Gpu: 4: no SMMU fault after the release and ctx%u is still enabled on our "
                "tables; whether the SQE fetched is what level 6 shows\n", kGfxCtx);
        }
        IOLog ("M2582Gpu: 4: stopping after the SQE release (m2582-gpu=5); "
            "use m2582-gpu=6 to hand it the ring\n");
        return true;
    }
    fCpInitialized = true;
    // Level 6 is the first level that reads a GPU register *after* the release, so look at the SMMU first:
    // it is a different slave, reading it cannot stall the way a GPU core read can, and if that GPU read
    // does hang this evidence is already on the console.
    //
    // No sleep here, on purpose. The ring is still empty at this point (rbEmit has not run yet), so the
    // only transactions the GPU can have issued are SQE/AQE instruction fetches -- and delaying would move
    // the "SQE released (… rbbm=)" line that follows, which is the baseline the 2026-12-07 run is read
    // against. RPTR/WPTR are not sampled here either: before the doorbell they are 0 by construction, and
    // a doorbell sample that cannot tell "not consumed" from "never rung" is worse than none. That sample
    // lives in rbFlushAndIdle(), after the write.
    {
        uint32_t relFsr = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsr);
        // FAR is 64-bit and is only meaningful when this sample recorded a fault (W1C clears FSR, not FAR).
        uint32_t relFarLo = 0, relFarHi = 0, relFsynr0 = 0, relFrsynra = 0;
        if ((relFsr & kSmmuFsrAll) != 0u) {
            relFarLo = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar);
            relFarHi = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar + 4u);
            relFsynr0 = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsynr0);
            relFrsynra = mmioLoad32 (fGmuSmmu.base, fSmmuPage + 0x400u + 4u * kGfxCtx);
        }
        // The global syndromes matter as much as the context ones: an unmatched stream never reaches a
        // context bank at all, so a clean ctx0 FSR would read as "no fault" while every GPU access was
        // being aborted by the stream-match table.
        uint32_t relGfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
        uint32_t relGfsynr1 = mmioLoad32 (fGmuSmmu.base, kSmmuGfsynr1);
        IOLog ("M2582Gpu: 4: ctx%u just after the release, ring still empty: fsr=%08x(fault=%08x "
            "format=%u) far=%08x%08x fsynr0=%08x frsynra=%08x gfsr=%08x gfsynr1=%08x\n", kGfxCtx,
            relFsr, relFsr & kSmmuFsrAll, (relFsr >> 9) & 3u, relFarHi, relFarLo, relFsynr0, relFrsynra,
            relGfsr, relGfsynr1);
        if ((relGfsr & (1u << 1)) != 0u) {
            IOLog ("M2582Gpu: 4: GLOBAL SMMU fault USF after the release: unmatched stream SID=%u\n",
                relGfsynr1 & 0xffffu);
        } else if ((relFsr & kSmmuFsrAll) != 0u) {
            // Facts only. Nothing has been written to the ring yet, so this cannot be a ring fetch, and
            // the IGN bits among these (TLBLKF/TLBMCF/AFF) are the hardware's own fixups -- neither point
            // supports a claim about who faulted or whether the ring can advance.
            IOLog ("M2582Gpu: 4: ctx%u recorded fault bits %08x after the release with an empty ring: "
                "an SQE or AQE fetch, no ring command involved\n", kGfxCtx, relFsr & kSmmuFsrAll);
        }
    }
    IOLog ("M2582Gpu: 4: SQE released (sqe_cntl=%08x rbbm=%08x oob_g2h=%08x)\n",
        gpuReg (A8XX_CP_SQE_CNTL), gpuReg (kG8RbbmStatus), gpuReg (kG8GmuG2hIntrInfo));
    // Second look, after the baseline above so the two logs stay comparable with earlier runs. The first
    // sample fires within microseconds of the release; an SQE instruction fetch after it can easily take
    // longer than that, and level 5 waits 200 ms for the same reason.
    {
        IOSleep (20);
        uint32_t lateFsr = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFsr);
        uint32_t lateGfsr = mmioLoad32 (fGmuSmmu.base, kSmmuGfsr);
        uint32_t lateFarLo = 0, lateFarHi = 0;
        if ((lateFsr & kSmmuFsrAll) != 0u) {
            lateFarLo = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar);
            lateFarHi = mmioLoad32 (fGmuSmmu.base, fGfxCbBase + kSmmuCbFar + 4u);
        }
        IOLog ("M2582Gpu: 4: ctx%u 20 ms after the release: fsr=%08x(fault=%08x) far=%08x%08x "
            "gfsr=%08x\n", kGfxCtx, lateFsr, lateFsr & kSmmuFsrAll, lateFarHi, lateFarLo, lateGfsr);
    }

    // CP_ME_INIT with concurrent binning disabled and zero-length pwrup_reglist (IFPC off).
    rbEmit (a8xx_pkt7 (A8XX_CP_THREAD_CONTROL, 1u));
    rbEmit (1u << 27);
    rbEmit (a8xx_pkt7 (A8XX_CP_ME_INIT, 7u));
    rbEmit ((1u << 0) | (1u << 1) | (1u << 3) | (1u << 6) | (1u << 8)); // 0x14b
    rbEmit (0x00000003u);
    rbEmit (0x20000000u);
    rbEmit (0x00000002u);
    rbEmit (kGfxPwrupIova);
    rbEmit (0u);
    rbEmit (1u << 31);
    // What the CP looks like with the ring written and the SQE released, before anything is waited for.
    // The 2026-12-07 level-6 run showed RBBM_STATUS going from 00000001 to 00880005 across the release
    // (`(status & ~1) == 0` is the idle test, so something is busy) while RPTR stayed 0, no interrupt was
    // raised and no CP fault was recorded: the engine started and then stopped, or never consumed. These
    // readings are what separates those two, so they are taken while the ring state is still untouched.
    IOLog ("M2582Gpu: 4: ME_INIT emitted (wptr=%u), waiting for idle\n", fRbWptr);
    if (!rbFlushAndIdle ("CP_ME_INIT")) {
        return false;
    }
    IOLog ("M2582Gpu: 4: ME_INIT idle (rptr=%u shadow=%u)\n",
        gpuReg (A6XX_CP_RB_RPTR), ((volatile uint32_t *) fGfxMemptrs.virt)[0]);
    if (stopAt <= 6) {
        IOLog ("M2582Gpu: 4: stopping after CP_ME_INIT (m2582-gpu=6); "
            "use m2582-gpu=7 for the PM4 proof\n");
        return true;
    }

    // Leave secure mode before anything is asked of the CP -- see the clear above the SQE release.
    // Then program RB_GC_GMEM_PROTECT and enable HWCG.
    writePipe (A8XX_PIPE_BR, A8XX_RB_GC_GMEM_PROTECT, A8XX_GMEM_PROTECT_DEFAULT);
    IOLog ("M2582Gpu: 4: RB_GC_GMEM_PROTECT=%#x written on PIPE_BR\n",
        (uint32_t) A8XX_GMEM_PROTECT_DEFAULT);
    setAperture (A8XX_PIPE_NONE);
    IOLog ("M2582Gpu: 4: aperture cleared, starting HWCG\n");

    gpuRegWrite (A6XX_GPU_GMU_AO_GMU_CGC_MODE_CNTL, 0u);
    gpuRegWrite (A6XX_GPU_GMU_AO_GMU_CGC_DELAY_CNTL, 0x110111u);
    gpuRegWrite (A6XX_GPU_GMU_AO_GMU_CGC_HYST_CNTL, 0x55555u);
    gpuRegWrite (A8XX_RBBM_CLOCK_CNTL_GLOBAL, 1u);
    gpuRegWrite (A8XX_RBBM_CGC_GLOBAL_LOAD_CMD, 1u);
    gpuRegWrite (A8XX_RBBM_CGC_P2S_TRIG_CMD, 1u);
    bool hwcgDone = false;
    for (unsigned i = 0; i < 1000u; ++i) {
        if ((gpuReg (A8XX_RBBM_CGC_P2S_STATUS) & 1u) != 0u) {
            hwcgDone = true;
            break;
        }
        IODelay (1);
    }
    gpuRegWrite (A8XX_RBBM_CLOCK_CNTL_GLOBAL, 0u);
    IOLog ("M2582Gpu: 4: HWCG done=%u\n", hwcgDone ? 1u : 0u);

    // Proof PM4 submission: CP_SCRATCH_GLOBAL(2), CP_MEM_WRITE, CP_WAIT_MEM_WRITES, CP_EVENT_WRITE7.
    constexpr uint32_t kScratchRegVal = 0x4d323538u; // "M258"
    constexpr uint32_t kMemVal0       = 0xfeed0004u;
    constexpr uint32_t kMemVal1       = 0x50483034u; // "PH04"
    constexpr uint32_t kFenceVal      = 0x4d325801u;
    rbEmit (a8xx_pkt7 (A8XX_CP_THREAD_CONTROL, 1u));
    rbEmit (1u); // CP_SET_THREAD_BR
    rbEmit (a8xx_pkt4 (A8XX_CP_SCRATCH_GLOBAL (2), 1u));
    rbEmit (kScratchRegVal);
    rbEmit (a8xx_pkt7 (A8XX_CP_MEM_WRITE, 4u));
    rbEmit (kGfxScratchIova);
    rbEmit (0u);
    rbEmit (kMemVal0);
    rbEmit (kMemVal1);
    rbEmit (a8xx_pkt7 (A8XX_CP_WAIT_MEM_WRITES, 0u));
    rbEmit (a8xx_pkt7 (A8XX_CP_EVENT_WRITE7, 4u));
    rbEmit (A8XX_CP_EVENT_CACHE_CLEAN | A8XX_CP_EVENT_WRITE_EN | A8XX_CP_EVENT_IRQ);
    rbEmit (kGfxMemptrsIova + 4u);
    rbEmit (0u);
    rbEmit (kFenceVal);
    rbEmit (a8xx_pkt7 (A8XX_CP_THREAD_CONTROL, 1u));
    rbEmit (3u); // CP_SET_THREAD_BOTH
    IOLog ("M2582Gpu: 4: PM4 proof emitted (wptr=%u), waiting for idle\n", fRbWptr);
    if (!rbFlushAndIdle ("PM4 proof")) {
        return false;
    }

    uint32_t rptr = gpuReg (A6XX_CP_RB_RPTR);
    uint32_t shadow = *(volatile uint32_t *) fGfxMemptrs.virt;
    uint32_t fence = *(volatile uint32_t *) (fGfxMemptrs.virt + 4u);
    uint32_t scratchReg = gpuReg (A8XX_CP_SCRATCH_GLOBAL (2));
    uint32_t mem0 = *(volatile uint32_t *) fGfxScratch.virt;
    uint32_t mem1 = *(volatile uint32_t *) (fGfxScratch.virt + 4u);
    uint32_t rbbm = gpuReg (kG8RbbmStatus);
    uint32_t int0 = gpuReg (kG8RbbmInt0Status);
    uint32_t cpFault = gpuReg (A6XX_CP_HW_FAULT);
    bool faulted = cbFaulted (kGfxCtx, fGfxCbBase) || spaceFaulted ();

    IOLog ("M2582Gpu: 4: summary apt=%d hwcg=%u wptr=%u rptr=%u shadow=%u "
        "scratch_reg=%08x mem=%08x/%08x fence=%08x rbbm=%08x int0=%08x cp_fault=%08x fault=%u\n",
        aptRet, hwcgDone ? 1u : 0u, fRbWptr, rptr, shadow, scratchReg, mem0, mem1, fence,
        rbbm, int0, cpFault, faulted ? 1u : 0u);
    return !faulted && scratchReg == kScratchRegVal && mem0 == kMemVal0 &&
           mem1 == kMemVal1 && fence == kFenceVal;
}

void
M2582Gpu::teardownPhase2 (void)
{
    if (fCpInitialized) {
        setAperture (A8XX_PIPE_NONE);
        gpuRegWrite (A8XX_CP_SQE_CNTL, 3u);
        // Let the halt land before the context bank stops translating: pulling the translations out
        // from under a CP that is still fetching only turns a clean stop into a fault.
        IOSleep (2);
        fCpInitialized = false;
    }
    if (fCpLeftRunning) {
        // The SQE was released and the GPU has not been touched since. Writing a CP register now would
        // be an access that can stall if its fetch is wedged, and dropping the context bank's
        // translations would fault a SQE that may still be fetching -- so leave both alone for the rest
        // of this boot, together with the buffers it reads (releasePhase2Memory keeps them).
        IOLog ("M2582Gpu: leaving the SQE running; no CP register and no SMMU context is touched at "
            "teardown\n");
    } else {
        gfxSpaceDisable ();
    }
    if (fCorePowered && fGmuRuns) {
        uint32_t empty[2] = { 0, 0 };
        gpuRegWrite (kG8GmuH2gIntrSet, 1u << 31);
        IOSleep (5);
        (void) hfiSend ("prepare slumber", kHfiMsgPrepSlumber, empty, 2);
        fCorePowered = false;
    }
    if (fGmuRuns) {
        gpuRegWrite (kG8GmuCm3Sysreset, 1u);
        fGmuRuns = false;
        // The RSCC polls below read the GPU-core window (0x3d50004 / 0x3d50404 are inside
        // 0x3d00000+0x60000). While a released SQE is left running that window is exactly what must not
        // be touched, so skip the poll and leave the RSCC handshake to the next boot.
        if (fCpLeftRunning) {
            IOLog ("M2582Gpu: skipping the RSCC shutdown handshake (it polls the GPU-core window)\n");
        } else if (!(rsccReg (kG8RsccStatus0Drv0) & (1u << 16))) {
            gpuRegWrite (kG8GmuRsccReq, 1u);
            (void) waitBits (fGpuCore, kRsccOffset + kG8RsccStatus0Drv0 * 4u, 1u << 16, 1u << 16, 10000);
            gpuRegWrite (kG8GmuRsccReq, 0u);
        }
    }
    spaceDisable ();
    releasePhase2Memory ();
}

void
M2582Gpu::releasePhase2Memory (void)
{
    if (fCpLeftRunning) {
        // The SQE may still be fetching from these buffers; keep them until the next boot.
        return;
    }
    GpuBlock *blks[] = {
        &fGmuIcache, &fGmuDummy, &fGmuLog, &fGmuHfi, &fGmuDebug,
        &fGfxSqe, &fGfxAqe, &fGfxRb, &fGfxMemptrs, &fGfxPwrup, &fGfxScratch,
    };
    for (GpuBlock *b : blks) {
        if (b->desc) {
            b->desc->release ();
        }
        *b = GpuBlock{};
    }
    GpuPtSet *sets[] = { &fGmuPt, &fGfxPt };
    for (GpuPtSet *pts : sets) {
        for (unsigned i = 0; i < pts->count; ++i) {
            if (pts->tables[i].desc) {
                pts->tables[i].desc->release ();
            }
            pts->tables[i] = GpuPt{};
        }
        pts->count = 0;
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
    unsigned bw = 1;
    unsigned speed = 3;
    unsigned long long vote = 0, voteGfx = 0;
    unsigned long long gcc = 0, gpucc = 0, gmu = 0, gxclk = 0, cmddbBase = 0;

    // Default off: no argument, no MMIO at all.
    if (!PE_parse_boot_argn ("m2582-gpu", &phase, sizeof (phase))) {
        return false;
    }
    if (phase > 7) {
        IOLog ("M2582Gpu: m2582-gpu=%u is not a supported phase (0..7); doing nothing\n", phase);
        return false;
    }
    if (gRan) {
        return false;
    }
    gRan = true;
    fStateSink = provider;   // properties written here outlive a failed start()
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
    (void) PE_parse_boot_argn ("m2582-gpu-bw", &bw, sizeof (bw));
    (void) PE_parse_boot_argn ("m2582-gpu-speed", &speed, sizeof (speed));

    if (cmddb > 1 || force > 1 || strictCx > 1 || keep > 1 || rsc > 1 || bw > 1 ||
        speed == 0 || speed > 11 || (skip & ~0x1fu) != 0) {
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
    if (ok && !fStoppedEarly && phase >= 2) {
        ok = phaseGmuBoot ();
        if (ok && phase >= 3) {
            ok = phaseCorePower (speed, bw != 0);
            if (ok && phase >= 4) {
                ok = phaseCpInit (phase);
            }
        }
    }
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
            IOLog ("M2582Gpu: phase %u finished\n", phase);
            publishState (phase, true);
        }
        if (!fKeep) {
            teardownPhase2 ();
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
            IOLog ("M2582Gpu: phase %u left the block handed back (m2582-gpu-keep=1 keeps it instead)\n", phase);
        } else {
            IOLog ("M2582Gpu: phase %u kept what it lit (m2582-gpu-keep=1)\n", phase);
            if (phase >= 2) {
                return true;
            }
        }
    } else {
        // Reported before the rollback, because afterwards gcc_gpu_cfg_ahb is back to the bootloader's
        // value and reading GPUCC would be the unclocked access this module exists to avoid.
        publishState (phase, false);
        reportGccGpucc ("the state the phase reached");
        unsigned written = fChangeCount;
        teardownPhase2 ();
        unwind ();
        restoreCx ();
        IOLog ("M2582Gpu: phase %u stopped; %u register(s) written back, %u clock source(s) did not "
            "re-latch\n", fPhase, written, fLatchFailures);
        if (fRestoredValid) {
            IOLog ("M2582Gpu: at teardown: gmu_clk_src=%08x hub_clk_src=%08x pll0 mode=%08x "
                "gmu_clk_cmd=%08x\n", fRestored[0], fRestored[1], fRestored[2], fRestored[3]);
        }
    }
    // Nothing owns the GPU yet (unless m2582-gpu-keep=1 with phase>=2 holds the DMA buffers).
    return false;
}

void
M2582Gpu::stop (IOService *provider)
{
    teardownPhase2 ();
    unwind ();
    restoreCx ();
    IOService::stop (provider);
}
