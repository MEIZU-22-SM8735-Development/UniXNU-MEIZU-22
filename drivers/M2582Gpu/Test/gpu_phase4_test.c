// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit test verifying Adreno 825 (gen8_6_0) Phase 4 tables, UBWC values, RB control, and PM4 parity.
#include <stdio.h>
#include "A825Phase4.h"

static unsigned failures = 0;

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        failures++; \
    } \
} while (0)

static void test_pm4_encoding(void)
{
    printf("pm4 packet parity and headers\n");
    // Reference parity checks: even vs odd popcount of 32-bit fields.
    CHECK(a8xx_pm4_parity(0u) == 1u);
    CHECK(a8xx_pm4_parity(1u) == 0u);
    CHECK(a8xx_pm4_parity(3u) == 1u);
    CHECK(a8xx_pm4_parity(0x82cu) == 1u); // CP_SCRATCH_GLOBAL(2): 4 bits set -> odd parity=1

    uint32_t pkt4 = a8xx_pkt4(A8XX_CP_SCRATCH_GLOBAL(2), 1u);
    CHECK((pkt4 & 0xf0000000u) == A8XX_CP_TYPE4_PKT);
    CHECK((pkt4 & 0x7fu) == 1u);
    CHECK(((pkt4 >> 7) & 1u) == 0u); // parity(1) == 0
    CHECK(((pkt4 >> 8) & 0x3ffffu) == 0x82cu);
    CHECK(((pkt4 >> 27) & 1u) == 1u); // parity(0x82c) == 1

    uint32_t pkt7_init = a8xx_pkt7(A8XX_CP_ME_INIT, 7u);
    CHECK((pkt7_init & 0xf0000000u) == A8XX_CP_TYPE7_PKT);
    CHECK((pkt7_init & 0x7fffu) == 7u);
    CHECK(((pkt7_init >> 15) & 1u) == 0u); // 3 bits set in 7 -> odd popcount -> odd_parity=0
    CHECK(((pkt7_init >> 16) & 0x7fu) == A8XX_CP_ME_INIT);
    CHECK(((pkt7_init >> 23) & 1u) == 1u); // 0x48 = 2 bits -> even popcount -> odd_parity=1

    uint32_t pkt7_ev = a8xx_pkt7(A8XX_CP_EVENT_WRITE7, 4u);
    CHECK((pkt7_ev & 0x7fffu) == 4u);
    CHECK(((pkt7_ev >> 15) & 1u) == 0u); // 1 bit set -> odd_parity=0
    CHECK(((pkt7_ev >> 16) & 0x7fu) == A8XX_CP_EVENT_WRITE7);
    CHECK(((pkt7_ev >> 23) & 1u) == 0u); // 0x46 = 3 bits -> odd_parity=0
}

static void test_a825_tables(void)
{
    printf("a825 register tables and constants\n");
    const size_t nonctxt_count = sizeof(kA825NonCtxtRegs) / sizeof(kA825NonCtxtRegs[0]);
    CHECK(nonctxt_count == 38u);
    int saw_gmem_protect = 0;
    for (size_t i = 0; i < nonctxt_count; ++i) {
        CHECK(kA825NonCtxtRegs[i].offset != 0u);
        CHECK(kA825NonCtxtRegs[i].offset < 0x30000u);
        CHECK((kA825NonCtxtRegs[i].pipeMask & ~(1u << A8XX_PIPE_LPAC)) != 0u);
        if (kA825NonCtxtRegs[i].offset == A8XX_RB_GC_GMEM_PROTECT) {
            saw_gmem_protect = 1;
            CHECK(kA825NonCtxtRegs[i].value == A8XX_GMEM_PROTECT_DEFAULT);
            CHECK(kA825NonCtxtRegs[i].pipeMask == (1u << A8XX_PIPE_BR));
        }
    }
    CHECK(saw_gmem_protect == 1);

    CHECK(sizeof(kA825ProtectRegs) / sizeof(kA825ProtectRegs[0]) == 64u);
    CHECK(kA825ProtectRegs[0] == A8XX_PROTECT_RDONLY(0x00000u, 0x03a3u));
    CHECK(kA825ProtectRegs[47] == 0u && kA825ProtectRegs[62] == 0u);
    CHECK(kA825ProtectRegs[63] == A8XX_PROTECT_NORDWR(0x27c02u, 0x0000u));

    // Confirm CP_SCRATCH_GLOBAL(2) (0x82c) is outside protect[9] (0x800..0x829) and protect[10] (0x837..).
    uint32_t p9_start = kA825ProtectRegs[9] & 0x3ffffu;
    uint32_t p9_len = (kA825ProtectRegs[9] >> 18) & 0x1fffu;
    uint32_t p10_start = kA825ProtectRegs[10] & 0x3ffffu;
    CHECK(p9_start + p9_len < A8XX_CP_SCRATCH_GLOBAL(2));
    CHECK(A8XX_CP_SCRATCH_GLOBAL(2) < p10_start);

    CHECK(A8XX_RB_CNTL_32K == 0x20cu);
    CHECK(A8XX_UCHE_TRAP_BASE_ADDR == 0x1fffffffff000ULL);
    CHECK(TUNA_GRAS_NC_MODE_CNTL == 0x60u);
    CHECK(TUNA_RB_CCU_NC_MODE_CNTL == 0x6u);
    CHECK(TUNA_RB_CMP_NC_MODE_CNTL == 0x20006u);
    CHECK(TUNA_SP_NC_MODE_CNTL == 0x26u);
    CHECK(TUNA_TPL1_NC_MODE_CNTL == 0x6u);
}

int main(void)
{
    test_pm4_encoding();
    test_a825_tables();
    if (failures) {
        printf("%u check(s) failed\n", failures);
        return 1;
    }
    printf("gpu phase4 test: PASS\n");
    return 0;
}
