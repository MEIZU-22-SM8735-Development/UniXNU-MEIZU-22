// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 825 (gen8_6_0, chipid 0x44030000) Phase 4 constants, tables, and PM4 builders.
// Derived from linux/drivers/gpu/drm/msm/adreno/{a8xx_gpu.c,a6xx_catalog.c,adreno_gpu.h}
// and linux/drivers/soc/qcom/ubwc_config.c (tuna_data).
#ifndef M2582_A825_PHASE4_H
#define M2582_A825_PHASE4_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---- Adreno pipe IDs (adreno_common.xml: enum adreno_pipe) ---------------------------------------------
enum {
    A8XX_PIPE_NONE   = 0u,
    A8XX_PIPE_BR     = 1u,
    A8XX_PIPE_BV     = 2u,
    A8XX_PIPE_LPAC   = 3u,
    A8XX_PIPE_DDE_BR = 6u,
    A8XX_PIPE_DDE_BV = 7u,
};

// ---- A8XX word register indices relative to GPU core base 0x03d00000 -----------------------------------
#define A8XX_RBBM_GBIF_HALT                         0x0000au
#define A8XX_RBBM_INTERFACE_HANG_INT_CNTL           0x0002fu
#define A8XX_RBBM_INT_CLEAR_CMD                     0x00061u
#define A8XX_RBBM_INT_0_MASK                        0x00062u
#define A8XX_RBBM_INT_0_STATUS                      0x0006au
#define A8XX_RBBM_CLOCK_CNTL_GLOBAL                 0x0009au
#define A8XX_RBBM_CGC_GLOBAL_LOAD_CMD               0x0009bu
#define A8XX_RBBM_CGC_P2S_TRIG_CMD                  0x0009cu
#define A8XX_RBBM_CGC_P2S_CNTL                      0x0009du
#define A8XX_RBBM_CGC_P2S_STATUS                    0x0009fu
#define A8XX_RBBM_PERFCTR_GPU_BUSY_MASKED           0x0019eu
#define A8XX_RBBM_PERFCTR_CNTL                      0x00460u
#define A8XX_RBBM_SLICE_PERFCTR_CNTL                0x00500u
#define A8XX_RBBM_SLICE_INTERFACE_HANG_INT_CNTL     0x0058fu

#define A6XX_CP_RB_BASE                             0x00800u
#define A6XX_CP_RB_CNTL                             0x00802u
#define A6XX_CP_RB_RPTR_ADDR                        0x00804u
#define A6XX_CP_RB_RPTR                             0x00806u
#define A6XX_CP_RB_WPTR                             0x00807u
#define A8XX_CP_RB_RPTR_ADDR_BV                     0x00808u
#define A8XX_CP_SQE_CNTL                            0x00815u
#define A8XX_CP_SQE_INSTR_BASE                      0x00816u
#define A8XX_CP_AQE_INSTR_BASE_0                    0x00818u
#define A8XX_CP_APERTURE_CNTL_HOST                  0x0081cu
#define A6XX_CP_HW_FAULT                            0x00821u
#define A8XX_CP_SCRATCH_GLOBAL_0                    0x0082au
#define A8XX_CP_SCRATCH_GLOBAL(i)                   (A8XX_CP_SCRATCH_GLOBAL_0 + (uint32_t)(i))
#define A8XX_CP_APRIV_CNTL_PIPE                     0x0084du
#define A8XX_CP_PROTECT_CNTL_PIPE                   0x0084eu
#define A8XX_CP_PROTECT_STATUS_PIPE                 0x0084fu
#define A8XX_CP_PROTECT_GLOBAL(i)                   (0x00850u + (uint32_t)(i))
#define A8XX_CP_PROTECT_PIPE(i)                     (0x008a0u + (uint32_t)(i))
#define A8XX_CP_HW_FAULT_STATUS_MASK_PIPE           0x008b4u
#define A8XX_CP_HW_FAULT_STATUS_PIPE                0x008b3u
#define A8XX_CP_INTERRUPT_STATUS_PIPE               0x008b7u
#define A8XX_CP_SQE_STATUS_PIPE                     0x008bbu
// Not behind the aperture: a8xx_gpu.c:1262-1267 reads these two in its CP_AHB_ERROR handler.
#define A6XX_CP_RL_ERROR_DETAILS_0                  0x00840u
#define A6XX_CP_RL_ERROR_DETAILS_1                  0x00841u
#define A8XX_CP_INTERRUPT_STATUS_MASK_GLOBAL        0x008b6u
#define A8XX_CP_INTERRUPT_STATUS_MASK_PIPE          0x008b8u
#define A8XX_CP_PERFCTR_CP_SEL(i)                   (0x008d0u + (uint32_t)(i))

#define A8XX_UCHE_WRITE_THRU_BASE                   0x00e06u
#define A8XX_UCHE_TRAP_BASE                         0x00e08u
#define A8XX_UCHE_CLIENT_PF                          0x00e11u
#define A8XX_UCHE_CCHE_WRITE_THRU_BASE              0x00f04u
#define A8XX_UCHE_CCHE_TRAP_BASE                    0x00f06u
#define A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN            0x00f08u

#define A6XX_GBIF_HALT                              0x03c45u
#define A8XX_GRAS_NC_MODE_CNTL                      0x08700u
#define A8XX_RB_CCU_NC_MODE_CNTL                    0x08e08u
#define A8XX_RB_GC_GMEM_PROTECT                     0x08e09u
#define A6XX_RB_CTXT_SWITCH_GMEM_SAVE_RESTORE       0x08e50u
#define A8XX_RB_CMP_NC_MODE_CNTL                    0x08f00u
#define A6XX_SP_NC_MODE_CNTL                        0x0ae02u
#define A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN              0x0ae10u
#define A6XX_TPL1_NC_MODE_CNTL                      0x0b604u
#define A8XX_TPL1_BICUBIC_WEIGHTS_TABLE(i)          (0x0b606u + (uint32_t)(i))

#define A6XX_RBBM_SECVID_TRUST_CNTL                 0x0f400u
#define A6XX_RBBM_SECVID_TSB_TRUSTED_BASE           0x0f800u
#define A6XX_RBBM_SECVID_TSB_TRUSTED_SIZE           0x0f802u
#define A6XX_RBBM_SECVID_TSB_CNTL                   0x0f803u

#define A8XX_GMU_CX_GMU_POWER_COUNTER_ENABLE        0x1fc10u
#define A8XX_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK0 0x1fc40u
#define A8XX_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK1 0x1fc41u
#define A6XX_GPU_GMU_AO_GMU_CGC_MODE_CNTL           0x23b09u
#define A6XX_GPU_GMU_AO_GMU_CGC_DELAY_CNTL          0x23b0au
#define A6XX_GPU_GMU_AO_GMU_CGC_HYST_CNTL           0x23b0bu
#define A6XX_GPU_GMU_AO_GPU_CX_BUSY_MASK            0x23b0eu

// ---- Bitmasks & UBWC / RB constants (tuna_data + a8xx_gpu.c) -------------------------------------------
#define A8XX_INT_MASK \
    (0x00000002u | 0x00000040u | 0x00000080u | 0x00000100u | \
     0x00000200u | 0x00008000u | 0x00020000u | 0x00100000u | \
     0x00400000u | 0x00800000u | 0x01000000u | 0x02000000u | \
     0x10000000u | 0x20000000u)

#define A8XX_APRIV_MASK     0x0000000fu
#define A8XX_BR_APRIV_MASK  (A8XX_APRIV_MASK | 0x00000020u | 0x00000040u)

#define A8XX_CP_GLOBAL_INT_MASK \
    (0x0000007fu | 0x007f0000u)

#define A8XX_CP_INT_STATUS_MASK_PIPE_VAL \
    (0x00000001u | 0x00000002u | 0x00000004u | 0x00000008u | \
     0x00000010u | 0x00000020u | 0x00000040u | 0x00000100u | \
     0x00000200u | 0x00000400u | 0x00000800u | 0x00001000u | \
     0x00002000u | 0x00080000u | 0x00200000u | 0x00400000u | \
     0x00800000u | 0x01000000u | 0x02000000u | 0x04000000u)

#define A8XX_CP_HW_FAULT_MASK_PIPE_VAL \
    (0x00000001u | 0x00000002u | 0x00000004u | 0x00000008u | \
     0x00000010u | 0x00000020u | 0x00000040u | 0x00000100u | \
     0x00000200u | 0x00000400u)

#define A8XX_CP_PROTECT_CNTL_VAL \
    (0x00000001u | 0x00000002u | 0x00000008u | 0xffff0000u)

// SM8735 (tuna) UBWC 5.0, swizzle LVL2|LVL3, HBB=16 -> hbb=3, hbb_hi=0, hbb_lo=3, tag=4.
#define TUNA_GRAS_NC_MODE_CNTL      0x00000060u
#define TUNA_RB_CCU_NC_MODE_CNTL    0x00000006u
#define TUNA_RB_CMP_NC_MODE_CNTL    0x00020006u
#define TUNA_SP_NC_MODE_CNTL        0x00000026u
#define TUNA_TPL1_NC_MODE_CNTL      0x00000006u

#define A8XX_UCHE_GMEM_RANGE_MIN    0x04000000ULL   // SZ_64M
#define A8XX_UCHE_TRAP_BASE_ADDR    0x000001fffffffff000ULL
#define A8XX_GMEM_PROTECT_DEFAULT   0x02600000u

#define A8XX_RB_BYTES               (32u * 1024u)
#define A8XX_RB_DWORDS              (A8XX_RB_BYTES / 4u)
#define A8XX_RB_CNTL_32K            ((2u << 8) | 12u) // BLKSZ=32B(2), BUFSZ=32K(12) -> 0x20c

// ---- PM4 packet encoders (adreno_gpu.h & adreno_pm4.xml) ------------------------------------------------
#define A8XX_CP_TYPE4_PKT           0x40000000u
#define A8XX_CP_TYPE7_PKT           0x70000000u
#define A8XX_CP_NOP                 16u
#define A8XX_CP_WAIT_MEM_WRITES     18u
#define A8XX_CP_THREAD_CONTROL      23u
#define A8XX_CP_MEM_WRITE           61u
#define A8XX_CP_EVENT_WRITE7        70u
#define A8XX_CP_ME_INIT             72u
#define A8XX_CP_EVENT_CACHE_CLEAN   0x31u
#define A8XX_CP_EVENT_WRITE_EN      (1u << 27)
#define A8XX_CP_EVENT_IRQ           (1u << 31)

static inline uint32_t a8xx_pm4_parity(uint32_t val)
{
    return (0x9669u >> (0xfu & (val ^
        (val >> 4) ^ (val >> 8) ^ (val >> 12) ^
        (val >> 16) ^ (val >> 20) ^ (val >> 24) ^
        (val >> 28)))) & 1u;
}

static inline uint32_t a8xx_pkt4(uint32_t reg, uint32_t cnt)
{
    return A8XX_CP_TYPE4_PKT |
           ((cnt & 0x7fu) << 0) |
           (a8xx_pm4_parity(cnt & 0x7fu) << 7) |
           ((reg & 0x3ffffu) << 8) |
           (a8xx_pm4_parity(reg & 0x3ffffu) << 27);
}

static inline uint32_t a8xx_pkt7(uint32_t opcode, uint32_t cnt)
{
    return A8XX_CP_TYPE7_PKT |
           ((cnt & 0x7fffu) << 0) |
           (a8xx_pm4_parity(cnt & 0x7fffu) << 15) |
           ((opcode & 0x7fu) << 16) |
           (a8xx_pm4_parity(opcode & 0x7fu) << 23);
}

// ---- Pipe-qualified non-context & protection tables (a6xx_catalog.c: a825_*) ---------------------------
struct A825PipeReg {
    uint32_t offset;
    uint32_t value;
    uint32_t pipeMask;
};

#define A8XX_PROTECT_NORDWR(reg, len) \
    ((1u << 31) | (((uint32_t)(len) & 0x1fffu) << 18) | ((uint32_t)(reg) & 0x3ffffu))
#define A8XX_PROTECT_RDONLY(reg, len) \
    ((((uint32_t)(len) & 0x1fffu) << 18) | ((uint32_t)(reg) & 0x3ffffu))

static const uint32_t kA825BicubicWeights[20] = {
    0x00000000u, 0x3fe05ff4u, 0x3fa0ebeeu, 0x3f5193edu, 0x3f0243f0u,
    0x00000000u, 0x3fd093e8u, 0x3f4133dcu, 0x3ea1dfdbu, 0x3e0283e0u,
    0x0000ac2bu, 0x0000f01du, 0x00114412u, 0x0021980au, 0x0051ec05u,
    0x0000380eu, 0x3ff09001u, 0x3fc10bfau, 0x3f9193f7u, 0x3f7227f7u,
};

static const struct A825PipeReg kA825NonCtxtRegs[] = {
    { 0x00814u, 0x00000101u, 1u << A8XX_PIPE_NONE }, // CP_SMMU_STREAM_ID_LPAC
    { 0x08702u, 0x00000800u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // GRAS_DBG_ECO_CNTL
    { 0x09e0au, 0x00000001u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_AUTO_VERTEX_STRIDE
    { 0x09e0du, 0x10010000u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_VIS_STREAM_CNTL
    { 0x09e64u, 0x00000002u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_CTXT_SW_STABILIZE_1
    { 0x09e50u, 0x00000003u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_CHICKEN_BITS_1
    { 0x09f20u, 0x00000200u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_CHICKEN_BITS_2
    { 0x09e22u, 0x00500000u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_CHICKEN_BITS_3
    { 0x09e23u, 0x00500050u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // PC_CHICKEN_BITS_4
    { 0x00e3au, 0x010240e0u, 1u << A8XX_PIPE_NONE }, // UCHE_GBIF_GX_CONFIG
    { 0x00008u, 0x22122212u, 1u << A8XX_PIPE_NONE }, // RBBM_GBIF_CLIENT_QOS_CNTL
    { 0x08e07u, 0x00000068u, 1u << A8XX_PIPE_BR },   // RB_CCU_CNTL
    { 0x08e09u, 0x02600000u, 1u << A8XX_PIPE_BR },   // RB_GC_GMEM_PROTECT
    { 0x08f01u, 0x00000007u, 1u << A8XX_PIPE_BR },   // RB_RESOLVE_PREFETCH_CNTL
    { 0x08f02u, 0x00004000u, 1u << A8XX_PIPE_BR },   // RB_CMP_DBG_ECO_CNTL
    { 0x00440u, 0x00000001u, 1u << A8XX_PIPE_NONE }, // RBBM_NC_MODE_CNTL
    { 0x005ecu, 0x00000001u, 1u << A8XX_PIPE_NONE }, // RBBM_SLICE_NC_MODE_CNTL
    { 0x00010u, 0x00000030u, 1u << A8XX_PIPE_NONE }, // RBBM_WAIT_IDLE_CLOCKS_CNTL
    { 0x00011u, 0x00000030u, 1u << A8XX_PIPE_NONE }, // RBBM_WAIT_IDLE_CLOCKS_CNTL2
    { 0x0009du, 0x00000040u, 1u << A8XX_PIPE_NONE }, // RBBM_CGC_P2S_CNTL
    { 0x0ae0fu, 0x0000003fu, 1u << A8XX_PIPE_NONE }, // SP_PERFCTR_SHADER_MASK
    { 0x0ae08u, (1u << 26) | (1u << 30), 1u << A8XX_PIPE_NONE }, // SP_CHICKEN_BITS_1
    { 0x0ae09u, (1u << 22) | (1u << 23), 1u << A8XX_PIPE_NONE }, // SP_CHICKEN_BITS_2
    { 0x0ae0au, 0x00300000u, 1u << A8XX_PIPE_NONE }, // SP_CHICKEN_BITS_3
    { 0x0ae6bu, 0x00000080u, 1u << A8XX_PIPE_NONE }, // SP_HLSQ_TIMEOUT_THRESHOLD_DP
    { 0x0b600u, 0x10000000u, 1u << A8XX_PIPE_NONE }, // TPL1_DBG_ECO_CNTL
    { 0x0b602u, 0x00000724u, 1u << A8XX_PIPE_NONE }, // TPL1_DBG_ECO_CNTL1
    { 0x00e01u, 0x00080000u, 1u << A8XX_PIPE_NONE }, // UCHE_MODE_CNTL
    { 0x00f01u, 0x00001000u, 1u << A8XX_PIPE_NONE }, // UCHE_CCHE_MODE_CNTL
    { 0x00f02u, 0x00000800u, 1u << A8XX_PIPE_NONE }, // UCHE_CCHE_CACHE_WAYS
    { 0x00e16u, (1u << 8),   1u << A8XX_PIPE_NONE }, // UCHE_HW_DBG_CNTL
    { 0x00e10u, 0x00000020u, 1u << A8XX_PIPE_NONE }, // UCHE_VARB_IDLE_TIMEOUT
    { 0x0a600u, 0x00008000u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // VFD_DBG_ECO_CNTL
    { 0x0a639u, 0x00500050u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // VFD_CB_BV_THRESHOLD
    { 0x0a63au, 0x00600060u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // VFD_CB_BR_THRESHOLD
    { 0x0a63bu, 0x00200020u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // VFD_CB_BUSY_REQ_CNT
    { 0x0a63cu, 0x00000020u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // VFD_CB_LP_REQ_CNT
    { 0x09741u, 0x00000001u, (1u << A8XX_PIPE_BV) | (1u << A8XX_PIPE_BR) }, // VPC_FLATSHADE_MODE_CNTL
};

static const uint32_t kA825ProtectRegs[64] = {
    A8XX_PROTECT_RDONLY(0x00000u, 0x03a3u), // 0
    A8XX_PROTECT_RDONLY(0x003b4u, 0x008bu), // 1
    A8XX_PROTECT_NORDWR(0x00440u, 0x001fu), // 2
    A8XX_PROTECT_RDONLY(0x00580u, 0x005fu), // 3
    A8XX_PROTECT_NORDWR(0x005e0u, 0x011fu), // 4
    A8XX_PROTECT_RDONLY(0x0074au, 0x0005u), // 5
    A8XX_PROTECT_RDONLY(0x00759u, 0x0026u), // 6
    A8XX_PROTECT_RDONLY(0x00789u, 0x0000u), // 7
    A8XX_PROTECT_RDONLY(0x0078cu, 0x0013u), // 8
    A8XX_PROTECT_NORDWR(0x00800u, 0x0029u), // 9
    A8XX_PROTECT_NORDWR(0x00837u, 0x00afu), // 10
    A8XX_PROTECT_RDONLY(0x008e7u, 0x00c9u), // 11
    A8XX_PROTECT_NORDWR(0x008ecu, 0x00c3u), // 12
    A8XX_PROTECT_NORDWR(0x009b1u, 0x0250u), // 13
    A8XX_PROTECT_RDONLY(0x00ce0u, 0x0001u), // 14
    A8XX_PROTECT_RDONLY(0x00df0u, 0x0000u), // 15
    A8XX_PROTECT_NORDWR(0x00df1u, 0x0000u), // 16
    A8XX_PROTECT_NORDWR(0x00e01u, 0x0000u), // 17
    A8XX_PROTECT_NORDWR(0x00e03u, 0x1fffu), // 18
    A8XX_PROTECT_NORDWR(0x03c00u, 0x00c5u), // 19
    A8XX_PROTECT_RDONLY(0x03cc6u, 0x1fffu), // 20
    A8XX_PROTECT_NORDWR(0x08600u, 0x01ffu), // 21
    A8XX_PROTECT_NORDWR(0x08e00u, 0x00ffu), // 22
    A8XX_PROTECT_RDONLY(0x08f00u, 0x0000u), // 23
    A8XX_PROTECT_NORDWR(0x08f01u, 0x01beu), // 24
    A8XX_PROTECT_NORDWR(0x09600u, 0x01ffu), // 25
    A8XX_PROTECT_RDONLY(0x0981au, 0x02e5u), // 26
    A8XX_PROTECT_NORDWR(0x09e00u, 0x01ffu), // 27
    A8XX_PROTECT_NORDWR(0x0a600u, 0x01ffu), // 28
    A8XX_PROTECT_NORDWR(0x0ae00u, 0x0000u), // 29
    A8XX_PROTECT_NORDWR(0x0ae02u, 0x0004u), // 30
    A8XX_PROTECT_NORDWR(0x0ae08u, 0x0006u), // 31
    A8XX_PROTECT_NORDWR(0x0ae10u, 0x036fu), // 32
    A8XX_PROTECT_NORDWR(0x0b600u, 0x1fffu), // 33
    A8XX_PROTECT_NORDWR(0x0dc00u, 0x1fffu), // 34
    A8XX_PROTECT_RDONLY(0x0fc00u, 0x1fffu), // 35
    A8XX_PROTECT_NORDWR(0x18400u, 0x003fu), // 36
    A8XX_PROTECT_RDONLY(0x18440u, 0x013fu), // 37
    A8XX_PROTECT_NORDWR(0x18580u, 0x1fffu), // 38
    A8XX_PROTECT_NORDWR(0x1b400u, 0x1fffu), // 39
    A8XX_PROTECT_NORDWR(0x1f400u, 0x0477u), // 40
    A8XX_PROTECT_RDONLY(0x1f878u, 0x0787u), // 41
    A8XX_PROTECT_NORDWR(0x1f930u, 0x0329u), // 42
    A8XX_PROTECT_NORDWR(0x20000u, 0x1fffu), // 43
    A8XX_PROTECT_NORDWR(0x27800u, 0x007fu), // 44
    A8XX_PROTECT_RDONLY(0x27880u, 0x0381u), // 45
    A8XX_PROTECT_NORDWR(0x27882u, 0x0001u), // 46
    0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
    0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,         // 47..62
    A8XX_PROTECT_NORDWR(0x27c02u, 0x0000u), // 63
};

#ifdef __cplusplus
}
#endif

#endif
