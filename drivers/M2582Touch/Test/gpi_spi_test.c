// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit test for Qcom QUPv3 GPI/GSI SPI TRE encoding, ring setup, duplex transfer, and teardown.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "GpiSpi.h"
#include "TcmFrame.h"

static unsigned failures = 0;

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        failures++; \
    } \
} while (0)

struct FakeHw {
    uint8_t *slab;
    uint64_t slab_phys;
    uint32_t gpii;
    uint32_t ch_state[2];
    uint32_t ev_state;
    uint32_t ch_cfg[2];
    uint32_t ev_cfg;
    uint32_t ch_rp[2];
    uint32_t ch_wp[2];
    uint32_t ev_rp;
    uint32_t ev_wp;
    uint32_t se_dma_mode;
    uint32_t se_gsi_ev;
    uint32_t irq_en;
    uint32_t ieob_clr_cnt;
    unsigned clean_cnt;
    unsigned clean_inval_cnt;
    unsigned inval_cnt;
    unsigned barrier_cnt;
    uint8_t next_rx[256];
    size_t next_rx_len;
    int busy_gpii1;
};

static uint32_t fake_se_rd(void *ctx, uint32_t reg)
{
    struct FakeHw *hw = (struct FakeHw *)ctx;
    switch (reg) {
    case GENI_FW_REVISION_RO:   return (GENI_PROTO_SPI << GENI_FW_PROTO_SHIFT) | 0x25u;
    case GENI_IF_DISABLE_RO:    return GENI_FIFO_IF_DISABLE;
    case SE_GENI_STATUS:        return 0u;
    case SE_HW_PARAM_0:         return (32u << 24) | (16u << 16);
    case SE_GENI_DMA_MODE_EN:   return hw->se_dma_mode;
    case SE_GSI_EVENT_EN:       return hw->se_gsi_ev;
    default:                    return 0u;
    }
}

static void fake_se_wr(void *ctx, uint32_t reg, uint32_t val)
{
    struct FakeHw *hw = (struct FakeHw *)ctx;
    if (reg == SE_GENI_DMA_MODE_EN) hw->se_dma_mode = val;
    if (reg == SE_GSI_EVENT_EN) hw->se_gsi_ev = val;
}

static uint32_t fake_wrap_rd(void *ctx, uint32_t reg)
{
    (void)ctx;
    if (reg == QUPV3_HW_VER_REG) return (3u << 28) | (10u << 16); // v3.10 -> oversampling=1
    return 0u;
}

static void fake_wrap_wr(void *ctx, uint32_t reg, uint32_t val)
{
    (void)ctx; (void)reg; (void)val;
}

static void fake_delay_us(void *ctx, unsigned us)
{
    (void)ctx; (void)us;
}

static void emit_ev_complete(struct FakeHw *hw, uint32_t chid, uint32_t len, uint32_t code)
{
    uint32_t ev_base_phys = (uint32_t)(hw->slab_phys + GPI_SLAB_EV_OFF);
    uint32_t idx = (hw->ev_rp - ev_base_phys) / GPI_TRE_BYTES;
    uint32_t *ev = (uint32_t *)(hw->slab + GPI_SLAB_EV_OFF + idx * GPI_TRE_BYTES);
    ev[0] = 0u;
    ev[1] = 0u;
    ev[2] = (code << 24) | (len & 0xffffffu);
    ev[3] = (chid << 24) | (GPI_EV_XFER_COMPLETE << 16) | 1u;
    idx = (idx + 1u) % GPI_EV_RING_ENTRIES;
    hw->ev_rp = ev_base_phys + idx * GPI_TRE_BYTES;
}

static uint32_t fake_gpi_rd(void *ctx, uint32_t reg)
{
    struct FakeHw *hw = (struct FakeHw *)ctx;
    if (hw->busy_gpii1 && reg == GPI_EV_CNTXT_OFF(1u) + GPI_CNTXT_CONFIG) {
        return (GPI_CH_STATE_STARTED << 20);
    }
    uint32_t g = hw->gpii;
    if (reg == GPI_EV_CNTXT_OFF(g) + GPI_CNTXT_CONFIG) {
        return (hw->ev_state << 20) | (hw->ev_cfg & ~(0xfu << 20));
    }
    if (reg == GPI_EV_CNTXT_OFF(g) + GPI_CNTXT_RING_RP_LSB) {
        return hw->ev_rp;
    }
    for (uint32_t ch = 0; ch < 2u; ch++) {
        if (reg == GPI_CH_CNTXT_OFF(g, ch) + GPI_CNTXT_CONFIG) {
            return (hw->ch_state[ch] << 20) | (hw->ch_cfg[ch] & ~(0xfu << 20));
        }
        if (reg == GPI_CH_CNTXT_OFF(g, ch) + GPI_CNTXT_RING_RP_LSB) {
            return hw->ch_rp[ch];
        }
    }
    return 0u;
}

static void fake_gpi_wr(void *ctx, uint32_t reg, uint32_t val)
{
    struct FakeHw *hw = (struct FakeHw *)ctx;
    uint32_t g = hw->gpii;

    if (reg == GPI_EV_CMD_OFF(g)) {
        uint32_t cmd = (val >> 24) & 0xffu;
        if (cmd == 0x00u) {
            hw->ev_state = GPI_CH_STATE_ALLOCATED;
            hw->ev_rp = (uint32_t)(hw->slab_phys + GPI_SLAB_EV_OFF);
        } else if (cmd == 0x0au) {
            hw->ev_state = GPI_CH_STATE_NOT_ALLOC;
        }
        return;
    }
    if (reg == GPI_CH_CMD_OFF(g)) {
        uint32_t cmd = (val >> 24) & 0xffu;
        uint32_t ch = val & 0xffu;
        if (ch < 2u) {
            if (cmd == 0x00u) {
                hw->ch_state[ch] = GPI_CH_STATE_ALLOCATED;
                hw->ch_rp[ch] = (uint32_t)(hw->slab_phys + (ch == 0 ? GPI_SLAB_TX_RING_OFF : GPI_SLAB_RX_RING_OFF));
            } else if (cmd == 0x01u) {
                hw->ch_state[ch] = GPI_CH_STATE_STARTED;
            } else if (cmd == 0x02u) {
                hw->ch_state[ch] = GPI_CH_STATE_STOPPED;
            } else if (cmd == 0x09u) {
                hw->ch_state[ch] = GPI_CH_STATE_ALLOCATED;
            } else if (cmd == 0x0au) {
                hw->ch_state[ch] = GPI_CH_STATE_NOT_ALLOC;
            }
        }
        return;
    }
    if (reg == GPI_EV_CNTXT_OFF(g) + GPI_CNTXT_CONFIG) hw->ev_cfg = val;
    if (reg == GPI_CH_CNTXT_OFF(g, 0) + GPI_CNTXT_CONFIG) hw->ch_cfg[0] = val;
    if (reg == GPI_CH_CNTXT_OFF(g, 1) + GPI_CNTXT_CONFIG) hw->ch_cfg[1] = val;
    if (reg == GPI_GPII_IRQ_EN_OFF(g)) hw->irq_en = val;
    if (reg == GPI_SRC_IEOB_CLR_OFF(g)) hw->ieob_clr_cnt++;
    if (reg == GPI_EV_DB_OFF(g)) {
        hw->ev_wp = val;
        return;
    }
    if (reg == GPI_CH_DB_OFF(g, 1)) {
        hw->ch_wp[1] = val;
        return;
    }
    if (reg == GPI_CH_DB_OFF(g, 0)) {
        hw->ch_wp[0] = val;
        // Simulate hardware retiring RX ring + writing RX buffer + emitting TX completion EV.
        uint32_t rx_ring_base = (uint32_t)(hw->slab_phys + GPI_SLAB_RX_RING_OFF);
        if (hw->ch_wp[1] != hw->ch_rp[1] && hw->ch_wp[1] != 0u) {
            uint32_t rp_idx = (hw->ch_rp[1] - rx_ring_base) / GPI_TRE_BYTES;
            uint32_t *rx_tre = (uint32_t *)(hw->slab + GPI_SLAB_RX_RING_OFF + rp_idx * GPI_TRE_BYTES);
            uint32_t rx_len = rx_tre[2] & 0xffffffu;
            size_t n = rx_len < hw->next_rx_len ? rx_len : hw->next_rx_len;
            if (n > 0) {
                memcpy(hw->slab + GPI_SLAB_RX_BUF_OFF, hw->next_rx, n);
            }
            hw->ch_rp[1] = hw->ch_wp[1];
        }
        hw->ch_rp[0] = val;
        emit_ev_complete(hw, 0u, 4u, GPI_TCE_EOT);
    }
}

static void fake_clean(void *ctx, void *v, size_t len) { (void)v; (void)len; ((struct FakeHw *)ctx)->clean_cnt++; }
static void fake_clean_inval(void *ctx, void *v, size_t len) { (void)v; (void)len; ((struct FakeHw *)ctx)->clean_inval_cnt++; }
static void fake_inval(void *ctx, void *v, size_t len) { (void)v; (void)len; ((struct FakeHw *)ctx)->inval_cnt++; }
static void fake_barrier(void *ctx) { ((struct FakeHw *)ctx)->barrier_cnt++; }

static void test_tre_builders(void)
{
    uint32_t tre[4];
    printf("gpi tre builders\n");

    gpi_build_spi_config0_tre(tre, 8u, 0u, 0u, 100u);
    CHECK((tre[0] & 0x1fu) == 4u); // 8 - 4 = 4
    CHECK((tre[0] & ((1u << 24) | (1u << 25))) == ((1u << 24) | (1u << 25)));
    CHECK((tre[2] & 0xfffu) == 100u);
    CHECK(((tre[3] >> 16) & 0xffu) == GPI_TRE_TYPE_CONFIG0);
    CHECK((tre[3] & 0xffffu) == GPI_TRE_FLAG_CHAIN);

    gpi_build_spi_go_tre(tre, GPI_SPI_CMD_DUPLEX, 0u, 0u, 1, GPI_TRE_FLAG_CHAIN | GPI_TRE_FLAG_LINK);
    CHECK((tre[0] & 0x1fu) == GPI_SPI_CMD_DUPLEX);
    CHECK((tre[0] & (1u << 26)) != 0u); // keep_cs FRAG bit
    CHECK(((tre[3] >> 16) & 0xffu) == GPI_TRE_TYPE_GO);
    CHECK((tre[3] & (GPI_TRE_FLAG_CHAIN | GPI_TRE_FLAG_LINK)) == (GPI_TRE_FLAG_CHAIN | GPI_TRE_FLAG_LINK));

    uint8_t cmd[4] = { 0x25, 0x00, 0x00, 0x11 };
    gpi_build_imm_dma_tre(tre, cmd, 4u, GPI_TRE_FLAG_IEOT);
    CHECK(tre[0] == 0x11000025u);
    CHECK(tre[1] == 0u);
    CHECK(tre[2] == 4u);
    CHECK(((tre[3] >> 16) & 0xffu) == GPI_TRE_TYPE_IMM_DMA);
    CHECK((tre[3] & GPI_TRE_FLAG_IEOT) == GPI_TRE_FLAG_IEOT);

    gpi_build_dma_tre(tre, 0x123456789abcULL, 64u, GPI_TRE_FLAG_IEOT);
    CHECK(tre[0] == 0x56789abcu);
    CHECK(tre[1] == 0x1234u);
    CHECK(tre[2] == 64u);
    CHECK(((tre[3] >> 16) & 0xffu) == GPI_TRE_TYPE_DMA);
}

static void test_ring_lifecycle_and_transfers(void)
{
    printf("gpi ring lifecycle and transfers\n");
    uint8_t *slab = aligned_alloc(4096, GPI_SLAB_TOTAL_BYTES);
    CHECK(slab != NULL);
    memset(slab, 0, GPI_SLAB_TOTAL_BYTES);

    struct FakeHw hw;
    memset(&hw, 0, sizeof hw);
    hw.slab = slab;
    hw.slab_phys = 0x88000000ULL;
    hw.busy_gpii1 = 1; // GPII1 busy -> auto-select should pick GPII2
    hw.gpii = 2u;

    struct gpi_spi s;
    memset(&s, 0, sizeof s);
    s.se.ctx = &hw; s.se.rd = fake_se_rd; s.se.wr = fake_se_wr; s.se.delay_us = fake_delay_us;
    s.wrapper.ctx = &hw; s.wrapper.rd = fake_wrap_rd; s.wrapper.wr = fake_wrap_wr;
    s.gpi.ctx = &hw; s.gpi.rd = fake_gpi_rd; s.gpi.wr = fake_gpi_wr; s.gpi.delay_us = fake_delay_us;
    s.cache.ctx = &hw;
    s.cache.clean = fake_clean;
    s.cache.clean_inval = fake_clean_inval;
    s.cache.inval = fake_inval;
    s.cache.barrier = fake_barrier;
    s.slab_virt = slab;
    s.slab_phys = hw.slab_phys;
    s.slab_bytes = GPI_SLAB_TOTAL_BYTES;
    s.gpii_mask = 0x1eu;
    s.seid = 4u;

    CHECK(gpi_spi_init(&s) == 0);
    CHECK(s.gpii == 2u);
    CHECK(hw.se_dma_mode == GENI_DMA_MODE_EN);
    CHECK(hw.se_gsi_ev != 0u);
    CHECK(hw.ch_state[0] == GPI_CH_STATE_STARTED && hw.ch_state[1] == GPI_CH_STATE_STARTED);
    CHECK(hw.ev_state == GPI_CH_STATE_ALLOCATED);
    CHECK(gpi_spi_setup(&s, 1000000u, 100000000u, 0u, 0u, 8u) == 0);
    CHECK(s.clk_div == 100u);

    // TX-only 3-byte TouchComm command (uses CONFIG0 + GO + IMM_DMA TREs)
    hw.ieob_clr_cnt = 0u;
    uint8_t cmd_tx[3] = { TCM_CMD_GET_TOUCH_REPORT_CFG, 0x00, 0x00 };
    CHECK(gpi_spi_transfer(&s, cmd_tx, NULL, sizeof cmd_tx, 0) == 0);
    CHECK(s.tx_wp_idx == 3u);
    CHECK(s.rx_wp_idx == 0u);
    CHECK(hw.ieob_clr_cnt == 1u);

    // Duplex header read (4B, keep_cs=1 -> no extra CONFIG0 since clean)
    uint8_t hdr_rx[4] = { 0 };
    uint8_t sim_hdr[4] = { 0xa5, 0x01, 12, 0 };
    memcpy(hw.next_rx, sim_hdr, 4);
    hw.next_rx_len = 4;
    CHECK(gpi_spi_transfer(&s, NULL, hdr_rx, sizeof hdr_rx, 1) == 0);
    CHECK(memcmp(hdr_rx, sim_hdr, 4) == 0);
    CHECK(s.rx_wp_idx == 1u);
    // Verify tx_buf received 0xff dummy clocks
    CHECK(slab[GPI_SLAB_TX_BUF_OFF] == 0xffu);

    // Duplex large DMA payload (>8B forces GPI_TRE_TYPE_DMA) + EOM byte
    uint8_t payload_rx[13] = { 0 };
    uint8_t sim_payload[13] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0x5a };
    memcpy(hw.next_rx, sim_payload, sizeof sim_payload);
    hw.next_rx_len = sizeof sim_payload;
    CHECK(gpi_spi_transfer(&s, NULL, payload_rx, sizeof payload_rx, 0) == 0);
    CHECK(memcmp(payload_rx, sim_payload, sizeof sim_payload) == 0);
    // Last TX TRE should be DMA (type 0x10) since len=13 > 8
    uint32_t *last_tx_tre = (uint32_t *)(slab + GPI_SLAB_TX_RING_OFF + (s.tx_wp_idx - 1u) * GPI_TRE_BYTES);
    CHECK(((last_tx_tre[3] >> 16) & 0xffu) == GPI_TRE_TYPE_DMA);
    CHECK(hw.clean_cnt > 0u && hw.clean_inval_cnt > 0u && hw.inval_cnt > 0u && hw.barrier_cnt > 0u);

    gpi_spi_deinit(&s);
    CHECK(s.initialized == 0);
    CHECK(hw.ch_state[0] == GPI_CH_STATE_NOT_ALLOC && hw.ch_state[1] == GPI_CH_STATE_NOT_ALLOC);
    CHECK(hw.ev_state == GPI_CH_STATE_NOT_ALLOC);
    CHECK(hw.se_dma_mode == 0u && hw.se_gsi_ev == 0u);
    free(slab);
}

int main(void)
{
    test_tre_builders();
    test_ring_lifecycle_and_transfers();
    if (failures) {
        printf("%u check(s) failed\n", failures);
        return 1;
    }
    printf("gpi spi test: PASS\n");
    return 0;
}
