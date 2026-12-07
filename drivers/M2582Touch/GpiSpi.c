// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "GpiSpi.h"

#define GPI_CH_CMD_ALLOCATE   0x00u
#define GPI_CH_CMD_START      0x01u
#define GPI_CH_CMD_STOP       0x02u
#define GPI_CH_CMD_RESET      0x09u
#define GPI_CH_CMD_DEALLOCATE 0x0au

static uint32_t se_rd(const struct gpi_spi *s, uint32_t r) { return s->se.rd(s->se.ctx, r); }
static void se_wr(const struct gpi_spi *s, uint32_t r, uint32_t v) { s->se.wr(s->se.ctx, r, v); }
static uint32_t gpi_rd(const struct gpi_spi *s, uint32_t r) { return s->gpi.rd(s->gpi.ctx, r); }
static void gpi_wr(const struct gpi_spi *s, uint32_t r, uint32_t v) { s->gpi.wr(s->gpi.ctx, r, v); }

static void delay_us(const struct gpi_spi *s, unsigned us)
{
    if (s->gpi.delay_us) {
        s->gpi.delay_us(s->gpi.ctx, us);
    } else if (s->se.delay_us) {
        s->se.delay_us(s->se.ctx, us);
    }
}

static void mem_barrier(const struct gpi_spi *s)
{
    if (s->cache.barrier) {
        s->cache.barrier(s->cache.ctx);
    }
}

static uint32_t cntxt_state(uint32_t cntxt0)
{
    return (cntxt0 >> 20) & 0xfu;
}

static void zero_mem(uint8_t *p, size_t len)
{
    volatile uint8_t *vp = (volatile uint8_t *)p;
    for (size_t i = 0; i < len; i++) {
        vp[i] = 0;
    }
}

void gpi_build_spi_config0_tre(uint32_t tre[4], unsigned bpw, unsigned mode,
                               unsigned clk_src, unsigned clk_div)
{
    uint32_t word_sz = (bpw >= GENI_WORD_LEN_MIN ? (bpw - GENI_WORD_LEN_MIN) : 4u) & 0x1fu;
    uint32_t dw0 = word_sz;
    if (mode & GENI_SPI_LOOP) dw0 |= (1u << 8);
    if (mode & GENI_SPI_CPHA) dw0 |= (1u << 12);
    if (mode & GENI_SPI_CPOL) dw0 |= (1u << 13);
    dw0 |= (1u << 24) | (1u << 25); // TX_PACK | RX_PACK
    tre[0] = dw0;
    tre[1] = 0u;
    tre[2] = ((clk_src & 0xfu) << 16) | (clk_div & 0xfffu);
    tre[3] = (GPI_TRE_TYPE_CONFIG0 << 16) | GPI_TRE_FLAG_CHAIN;
}

void gpi_build_spi_go_tre(uint32_t tre[4], unsigned cmd, unsigned cs,
                          unsigned rx_len, int keep_cs, uint32_t flags)
{
    uint32_t dw0 = (cmd & 0x1fu) | ((cs & 0x7u) << 8);
    if (keep_cs) dw0 |= (1u << 26); // TRE_SPI_GO_FRAG
    tre[0] = dw0;
    tre[1] = 0u;
    tre[2] = rx_len & 0xffffffu;
    tre[3] = (GPI_TRE_TYPE_GO << 16) | (flags & 0xffffu);
}

void gpi_build_dma_tre(uint32_t tre[4], uint64_t addr, uint32_t len, uint32_t flags)
{
    tre[0] = (uint32_t)addr;
    tre[1] = (uint32_t)(addr >> 32);
    tre[2] = len & 0xffffffu;
    tre[3] = (GPI_TRE_TYPE_DMA << 16) | (flags & 0xffffu);
}

void gpi_build_imm_dma_tre(uint32_t tre[4], const uint8_t *data, uint32_t len, uint32_t flags)
{
    uint8_t buf[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t n = len <= 8u ? len : 8u;
    for (uint32_t i = 0; i < n; i++) {
        buf[i] = data[i];
    }
    tre[0] = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
    tre[1] = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8) | ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 24);
    tre[2] = n & 0xfu;
    tre[3] = (GPI_TRE_TYPE_IMM_DMA << 16) | (flags & 0xffffu);
}

static int wait_ev_state(const struct gpi_spi *s, uint32_t want, unsigned limit)
{
    for (unsigned i = 0; i < limit; i++) {
        uint32_t v = gpi_rd(s, GPI_EV_CNTXT_OFF(s->gpii) + GPI_CNTXT_CONFIG);
        if (cntxt_state(v) == want) {
            return 0;
        }
        delay_us(s, 10);
    }
    return GENI_ERR_TIMEOUT;
}

static int wait_ch_state(const struct gpi_spi *s, uint32_t ch, uint32_t want, unsigned limit)
{
    for (unsigned i = 0; i < limit; i++) {
        uint32_t v = gpi_rd(s, GPI_CH_CNTXT_OFF(s->gpii, ch) + GPI_CNTXT_CONFIG);
        if (cntxt_state(v) == want) {
            return 0;
        }
        delay_us(s, 10);
    }
    return GENI_ERR_TIMEOUT;
}

static void record_states(struct gpi_spi *s)
{
    s->last_ch0_state = cntxt_state(gpi_rd(s, GPI_CH_CNTXT_OFF(s->gpii, 0) + GPI_CNTXT_CONFIG));
    s->last_ch1_state = cntxt_state(gpi_rd(s, GPI_CH_CNTXT_OFF(s->gpii, 1) + GPI_CNTXT_CONFIG));
    s->last_ev_state = cntxt_state(gpi_rd(s, GPI_EV_CNTXT_OFF(s->gpii) + GPI_CNTXT_CONFIG));
    s->last_error_log = gpi_rd(s, GPI_ERROR_LOG_OFF(s->gpii));
}

int gpi_spi_find_gpii(struct gpi_spi *s, uint32_t mask, uint32_t *gpii_out)
{
    if (!s || !s->gpi.rd || !gpii_out) return GENI_ERR_PARAM;
    for (uint32_t gpii = 1; gpii < 12u; gpii++) {
        if ((mask & (1u << gpii)) == 0) continue;
        uint32_t ch0 = gpi_rd(s, GPI_CH_CNTXT_OFF(gpii, 0) + GPI_CNTXT_CONFIG);
        uint32_t ch1 = gpi_rd(s, GPI_CH_CNTXT_OFF(gpii, 1) + GPI_CNTXT_CONFIG);
        uint32_t ev0 = gpi_rd(s, GPI_EV_CNTXT_OFF(gpii) + GPI_CNTXT_CONFIG);
        if (cntxt_state(ch0) == GPI_CH_STATE_NOT_ALLOC &&
            cntxt_state(ch1) == GPI_CH_STATE_NOT_ALLOC &&
            cntxt_state(ev0) == GPI_CH_STATE_NOT_ALLOC) {
            *gpii_out = gpii;
            return 0;
        }
    }
    return GENI_ERR_NODEV;
}

static void se_init_gpi_mode(struct gpi_spi *s)
{
    // geni_se_init() + geni_se_select_gpi_mode()
    se_wr(s, SE_GSI_EVENT_EN, 0u);
    se_wr(s, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    se_wr(s, SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
    se_wr(s, SE_DMA_TX_IRQ_CLR, 0xffffffffu);
    se_wr(s, SE_DMA_RX_IRQ_CLR, 0xffffffffu);
    se_wr(s, SE_IRQ_EN, 0xffffffffu);

    se_wr(s, SE_GENI_CGC_CTRL, se_rd(s, SE_GENI_CGC_CTRL) | GENI_DEFAULT_CGC_EN);
    se_wr(s, SE_DMA_GENERAL_CFG, se_rd(s, SE_DMA_GENERAL_CFG) |
          GENI_AHB_SEC_SLV_CGC_ON | GENI_DMA_AHB_SLV_CGC_ON |
          GENI_DMA_TX_CGC_ON | GENI_DMA_RX_CGC_ON);
    se_wr(s, GENI_OUTPUT_CTRL, GENI_DEFAULT_IO_OUTPUT_CTRL);
    se_wr(s, GENI_FORCE_DEFAULT_REG, GENI_FORCE_DEFAULT);

    se_wr(s, SE_GENI_RX_WATERMARK_REG, s->info.tx_fifo_depth - 3u);
    se_wr(s, SE_GENI_RX_RFR_WATERMARK_REG, s->info.tx_fifo_depth - 2u);

    // Select GPI DMA mode (qcom-geni-se.c:424-442)
    se_wr(s, SE_GSI_EVENT_EN, 0u);
    se_wr(s, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    se_wr(s, SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
    se_wr(s, SE_DMA_TX_IRQ_CLR, 0xffffffffu);
    se_wr(s, SE_DMA_RX_IRQ_CLR, 0xffffffffu);
    se_wr(s, SE_IRQ_EN, 0u); // APPS SE IRQ off; completion travels via GSI event ring

    uint32_t mirq = se_rd(s, SE_GENI_M_IRQ_EN);
    mirq &= ~(GENI_M_CMD_DONE | GENI_M_TX_FIFO_WATERMARK |
              GENI_M_RX_FIFO_WATERMARK | GENI_M_RX_FIFO_LAST);
    se_wr(s, SE_GENI_M_IRQ_EN, mirq);
    se_wr(s, SE_GENI_DMA_MODE_EN, se_rd(s, SE_GENI_DMA_MODE_EN) | GENI_DMA_MODE_EN);
    se_wr(s, SE_GSI_EVENT_EN, se_rd(s, SE_GSI_EVENT_EN) | 0xfu);

    se_wr(s, SE_SPI_TRANS_CFG, se_rd(s, SE_SPI_TRANS_CFG) & ~GENI_CS_TOGGLE);

    // The chip-select routing, written explicitly instead of inherited from the bootloader.
    //
    // Linux's FIFO path writes these three (GeniSpi.c:102-106, 131, 135) and its FIFO fallback comment
    // says the SPI setup "assumes these registers start at 0" (spi-geni-qcom.c:681-684) -- i.e. they are
    // not safe to trust as they are. The GPI path (this one) writes none of them, so on this board the
    // static CS routing is whatever XBL/ABL left behind, and there is no log that would show it.
    //
    // That matters because the controller answers every read with 32 zero bits while the GPI ring proves
    // the transfer really happened (the 0x5a receive canary is overwritten, and the RX ring pointer
    // advances). A real sample of all-zero means MISO was never driven -- which is what a chip that is
    // never selected looks like -- so a demux selection that does not route CS to this pad, or an inverted
    // output on it, is the one failure that matches every observation at once.
    //
    // 0 and 0 are the values Linux programs: output 0, no inversion (demo0 active low for CS).
    se_wr(s, SE_SPI_DEMUX_SEL, 0u);
    se_wr(s, SE_SPI_DEMUX_OUTPUT_INV, 0u);
    se_wr(s, SE_SPI_LOOPBACK, 0u);
    mem_barrier(s);
}

static void gpi_clear_and_mask_irqs(struct gpi_spi *s)
{
    uint32_t g = s->gpii;
    gpi_wr(s, GPI_CNTXT_TYPE_MSK_OFF(g), 0u);
    gpi_wr(s, GPI_SRC_CH_MSK_OFF(g), 0u);
    gpi_wr(s, GPI_SRC_EV_MSK_OFF(g), 0u);
    gpi_wr(s, GPI_SRC_IEOB_MSK_OFF(g), 0u);
    gpi_wr(s, GPI_GLOB_IRQ_EN_OFF(g), 0u);
    gpi_wr(s, GPI_GPII_IRQ_EN_OFF(g), 0u);
    gpi_wr(s, GPI_CNTXT_INTSET_OFF(g), 0u); // polled mode: do not assert GIC SPI
    gpi_wr(s, GPI_CNTXT_MSI_LSB_OFF(g), 0u);
    gpi_wr(s, GPI_CNTXT_MSI_MSB_OFF(g), 0u);
    gpi_wr(s, GPI_CNTXT_SCRATCH0_OFF(g), 0u);
    gpi_wr(s, GPI_CNTXT_SCRATCH1_OFF(g), 0u);
    gpi_wr(s, GPI_ERROR_LOG_OFF(g), 0u);

    gpi_wr(s, GPI_SRC_CH_CLR_OFF(g), 0xffffffffu);
    gpi_wr(s, GPI_SRC_EV_CLR_OFF(g), 0xffffffffu);
    gpi_wr(s, GPI_SRC_IEOB_CLR_OFF(g), 0xffffffffu);
    gpi_wr(s, GPI_GLOB_IRQ_CLR_OFF(g), 0xffffffffu);
    gpi_wr(s, GPI_GPII_IRQ_CLR_OFF(g), 0xffffffffu);
    mem_barrier(s);
}

static int gpi_alloc_start_rings(struct gpi_spi *s)
{
    uint32_t g = s->gpii;
    uint64_t ev_phys = s->slab_phys + GPI_SLAB_EV_OFF;
    uint64_t tx_phys = s->slab_phys + GPI_SLAB_TX_RING_OFF;
    uint64_t rx_phys = s->slab_phys + GPI_SLAB_RX_RING_OFF;

    zero_mem(s->slab_virt, GPI_SLAB_TOTAL_BYTES);
    if (s->cache.clean) {
        s->cache.clean(s->cache.ctx, s->slab_virt, GPI_SLAB_TOTAL_BYTES);
    }

    // 1. Allocate & configure Event Ring
    gpi_wr(s, GPI_EV_CMD_OFF(g), (GPI_CH_CMD_ALLOCATE << 24) | 0u);
    mem_barrier(s);
    if (wait_ev_state(s, GPI_CH_STATE_ALLOCATED, 25000u) != 0) {
        record_states(s);
        return GENI_ERR_TIMEOUT;
    }

    uint32_t ev_base = GPI_EV_CNTXT_OFF(g);
    gpi_wr(s, ev_base + GPI_CNTXT_CONFIG, (16u << 24) | (1u << 16) | 2u);
    gpi_wr(s, ev_base + GPI_CNTXT_R_LENGTH, GPI_EV_RING_BYTES);
    gpi_wr(s, ev_base + GPI_CNTXT_RING_BASE_LSB, (uint32_t)ev_phys);
    gpi_wr(s, ev_base + GPI_CNTXT_RING_BASE_MSB, (uint32_t)(ev_phys >> 32));
    gpi_wr(s, GPI_EV_DB_OFF(g) + 4u, (uint32_t)(ev_phys >> 32));
    gpi_wr(s, ev_base + GPI_CNTXT_RING_INT_MOD, 0u);
    gpi_wr(s, ev_base + GPI_CNTXT_RING_INTVEC, 0u);
    gpi_wr(s, ev_base + GPI_CNTXT_RING_MSI_LSB, 0u);
    gpi_wr(s, ev_base + GPI_CNTXT_RING_MSI_MSB, 0u);
    gpi_wr(s, ev_base + GPI_CNTXT_RP_UPDATE_LSB, 0u);
    gpi_wr(s, ev_base + GPI_CNTXT_RP_UPDATE_MSB, 0u);

    s->ev_rp_idx = 0u;
    s->ev_wp_idx = GPI_EV_RING_ENTRIES - 1u;
    uint64_t ev_wp_phys = ev_phys + (uint64_t)s->ev_wp_idx * GPI_TRE_BYTES;
    mem_barrier(s);
    gpi_wr(s, GPI_EV_DB_OFF(g), (uint32_t)ev_wp_phys);
    mem_barrier(s);

    // 2. Allocate & configure TX (ch 0) and RX (ch 1) transfer channels
    for (uint32_t ch = 0; ch < 2u; ch++) {
        uint64_t ring_phys = (ch == 0) ? tx_phys : rx_phys;
        uint32_t dir = (ch == 0) ? 1u : 0u; // 1 = OUT (TX), 0 = IN (RX)
        uint32_t pair_ch = (ch == 0) ? 1u : 0u;

        gpi_wr(s, GPI_CH_CMD_OFF(g), (GPI_CH_CMD_ALLOCATE << 24) | ch);
        mem_barrier(s);
        if (wait_ch_state(s, ch, GPI_CH_STATE_ALLOCATED, 25000u) != 0) {
            record_states(s);
            return GENI_ERR_TIMEOUT;
        }

        uint32_t cb = GPI_CH_CNTXT_OFF(g, ch);
        gpi_wr(s, cb + GPI_CNTXT_CONFIG, (16u << 24) | (dir << 3) | 2u);
        gpi_wr(s, cb + GPI_CNTXT_R_LENGTH, GPI_CH_RING_BYTES);
        gpi_wr(s, cb + GPI_CNTXT_RING_BASE_LSB, (uint32_t)ring_phys);
        gpi_wr(s, cb + GPI_CNTXT_RING_BASE_MSB, (uint32_t)(ring_phys >> 32));
        gpi_wr(s, GPI_CH_DB_OFF(g, ch) + 4u, (uint32_t)(ring_phys >> 32));
        gpi_wr(s, cb + GPI_CH_SCRATCH_0, (pair_ch << 16) | (1u << 4) | (s->seid & 0xfu));
        gpi_wr(s, cb + GPI_CH_SCRATCH_1, 0u);
        gpi_wr(s, cb + GPI_CH_SCRATCH_2, 0u);
        gpi_wr(s, cb + GPI_CH_SCRATCH_3, 0u);
        gpi_wr(s, cb + GPI_CH_QOS, 1u);
        mem_barrier(s);
    }
    s->tx_wp_idx = 0u;
    s->rx_wp_idx = 0u;

    // 3. Start TX and RX channels
    for (uint32_t ch = 0; ch < 2u; ch++) {
        gpi_wr(s, GPI_CH_CMD_OFF(g), (GPI_CH_CMD_START << 24) | ch);
        mem_barrier(s);
        if (wait_ch_state(s, ch, GPI_CH_STATE_STARTED, 25000u) != 0) {
            record_states(s);
            return GENI_ERR_TIMEOUT;
        }
    }
    record_states(s);
    return 0;
}

int gpi_spi_init(struct gpi_spi *s)
{
    if (!s || !s->se.rd || !s->se.wr || !s->wrapper.rd || !s->gpi.rd || !s->gpi.wr ||
        !s->slab_virt || !s->slab_phys || s->slab_bytes < GPI_SLAB_TOTAL_BYTES ||
        (s->slab_phys & 4095u) != 0) {
        return GENI_ERR_PARAM;
    }

    uint32_t fw = se_rd(s, GENI_FW_REVISION_RO);
    s->info.fw_revision = fw;
    s->info.protocol = (fw >> GENI_FW_PROTO_SHIFT) & 0xffu;
    s->info.if_disable = se_rd(s, GENI_IF_DISABLE_RO);
    s->info.fifo_disabled = (s->info.if_disable & GENI_FIFO_IF_DISABLE) != 0;
    s->info.geni_status = se_rd(s, SE_GENI_STATUS);
    s->info.hw_param0 = se_rd(s, SE_HW_PARAM_0);
    s->info.qup_hw_version = s->wrapper.rd(s->wrapper.ctx, QUPV3_HW_VER_REG);
    uint32_t major = s->info.qup_hw_version >> 28;
    uint32_t minor = (s->info.qup_hw_version >> 16) & 0xfffu;
    uint32_t depth_mask = ((major == 3u && minor >= 10u) || major > 3u) ? 0xff0000u : 0x3f0000u;
    s->info.tx_fifo_depth = (s->info.hw_param0 & depth_mask) >> 16;
    s->info.fifo_width_bits = (s->info.hw_param0 >> 24) & 0x3fu;
    s->oversampling = (major == 1u && minor == 0u) ? 2u : 1u;

    if (s->info.protocol != GENI_PROTO_SPI) {
        return GENI_ERR_PROTO;
    }
    if (s->info.tx_fifo_depth < 4u || s->info.fifo_width_bits != 32u) {
        return GENI_ERR_NODEV;
    }
    if (s->gpii == 0u) {
        uint32_t mask = s->gpii_mask ? s->gpii_mask : 0x1eu;
        int rc = gpi_spi_find_gpii(s, mask, &s->gpii);
        if (rc != 0) return rc;
    }
    if (s->seid == 0u) s->seid = 4u;
    if (s->poll_limit == 0u) s->poll_limit = 100000u;
    if (s->cur_bpw == 0u) s->cur_bpw = 8u;

    se_init_gpi_mode(s);
    gpi_clear_and_mask_irqs(s);

    int rc = gpi_alloc_start_rings(s);
    if (rc != 0) {
        gpi_spi_deinit(s);
        return rc;
    }
    s->config_dirty = 1;
    s->initialized = 1;
    return 0;
}

void gpi_spi_deinit(struct gpi_spi *s)
{
    if (!s || !s->gpi.rd || !s->gpi.wr || s->gpii == 0u) return;
    uint32_t g = s->gpii;
    for (uint32_t ch = 0; ch < 2u; ch++) {
        uint32_t st = cntxt_state(gpi_rd(s, GPI_CH_CNTXT_OFF(g, ch) + GPI_CNTXT_CONFIG));
        if (st == GPI_CH_STATE_STARTED) {
            gpi_wr(s, GPI_CH_CMD_OFF(g), (GPI_CH_CMD_STOP << 24) | ch);
            mem_barrier(s);
            (void)wait_ch_state(s, ch, GPI_CH_STATE_STOPPED, 10000u);
        }
        st = cntxt_state(gpi_rd(s, GPI_CH_CNTXT_OFF(g, ch) + GPI_CNTXT_CONFIG));
        if (st != GPI_CH_STATE_NOT_ALLOC) {
            gpi_wr(s, GPI_CH_CMD_OFF(g), (GPI_CH_CMD_RESET << 24) | ch);
            mem_barrier(s);
            (void)wait_ch_state(s, ch, GPI_CH_STATE_ALLOCATED, 10000u);
            gpi_wr(s, GPI_CH_CMD_OFF(g), (GPI_CH_CMD_DEALLOCATE << 24) | ch);
            mem_barrier(s);
            (void)wait_ch_state(s, ch, GPI_CH_STATE_NOT_ALLOC, 10000u);
        }
    }
    uint32_t ev_st = cntxt_state(gpi_rd(s, GPI_EV_CNTXT_OFF(g) + GPI_CNTXT_CONFIG));
    if (ev_st != GPI_CH_STATE_NOT_ALLOC) {
        gpi_wr(s, GPI_EV_CMD_OFF(g), (GPI_CH_CMD_DEALLOCATE << 24) | 0u);
        mem_barrier(s);
        (void)wait_ev_state(s, GPI_CH_STATE_NOT_ALLOC, 10000u);
    }
    if (s->se.wr && s->se.rd) {
        se_wr(s, SE_GSI_EVENT_EN, 0u);
        se_wr(s, SE_GENI_DMA_MODE_EN, se_rd(s, SE_GENI_DMA_MODE_EN) & ~GENI_DMA_MODE_EN);
        mem_barrier(s);
    }
    s->initialized = 0;
}

int gpi_spi_setup(struct gpi_spi *s, unsigned speed_hz, unsigned sclk_hz,
                  unsigned mode, unsigned cs, unsigned bpw)
{
    if (!s || !speed_hz || !sclk_hz || cs > 7u || bpw < GENI_WORD_LEN_MIN || bpw > 32u ||
        !s->oversampling) {
        return GENI_ERR_PARAM;
    }
    unsigned long long denom = (unsigned long long)s->oversampling * speed_hz;
    unsigned long long div = (sclk_hz + denom - 1ull) / denom;
    if (div == 0ull || div > GENI_CLK_DIV_MAX) {
        return GENI_ERR_PARAM;
    }
    s->speed_hz = speed_hz;
    s->sclk_hz = sclk_hz;
    // CONFIG0 carries the SE clock-source index; the reference derives it from the SE rate table
    // (spi-geni-qcom.c:403-437). Left to the caller (gpi_spi.clk_src) so a bring-up can try another index
    // without a rebuild of this layer.
    s->clk_div = (unsigned)div;
    s->mode = mode;
    s->cs = cs;
    s->cur_bpw = bpw;
    s->config_dirty = 1;
    return 0;
}

static void ring_write_tre(uint8_t *ring_virt, uint32_t *wp_idx, const uint32_t tre[4])
{
    volatile uint32_t *dst = (volatile uint32_t *)(ring_virt + (*wp_idx * GPI_TRE_BYTES));
    dst[0] = tre[0];
    dst[1] = tre[1];
    dst[2] = tre[2];
    dst[3] = tre[3];
    *wp_idx = (*wp_idx + 1u) % GPI_CH_RING_ENTRIES;
}

int gpi_spi_transfer(struct gpi_spi *s, const uint8_t *tx, uint8_t *rx,
                     size_t len, int keep_cs)
{
    if (!s || !s->initialized || !len || len > GPI_DMA_BUF_BYTES || (!tx && !rx) || s->clk_div == 0u) {
        return GENI_ERR_PARAM;
    }

    uint32_t g = s->gpii;
    uint8_t *ev_ring = s->slab_virt + GPI_SLAB_EV_OFF;
    uint8_t *tx_ring = s->slab_virt + GPI_SLAB_TX_RING_OFF;
    uint8_t *rx_ring = s->slab_virt + GPI_SLAB_RX_RING_OFF;
    uint8_t *tx_buf = s->slab_virt + GPI_SLAB_TX_BUF_OFF;
    uint8_t *rx_buf = s->slab_virt + GPI_SLAB_RX_BUF_OFF;
    uint64_t ev_phys = s->slab_phys + GPI_SLAB_EV_OFF;
    uint64_t tx_ring_phys = s->slab_phys + GPI_SLAB_TX_RING_OFF;
    uint64_t rx_ring_phys = s->slab_phys + GPI_SLAB_RX_RING_OFF;
    uint64_t tx_buf_phys = s->slab_phys + GPI_SLAB_TX_BUF_OFF;
    uint64_t rx_buf_phys = s->slab_phys + GPI_SLAB_RX_BUF_OFF;

    int is_duplex = (rx != NULL);
    unsigned cmd = is_duplex ? GPI_SPI_CMD_DUPLEX : GPI_SPI_CMD_TX;

    // Populate TX buffer (0xff dummy clocks when caller passed tx == NULL)
    if (tx) {
        volatile uint8_t *tv = (volatile uint8_t *)tx_buf;
        for (size_t i = 0; i < len; i++) tv[i] = tx[i];
    } else {
        volatile uint8_t *tv = (volatile uint8_t *)tx_buf;
        for (size_t i = 0; i < len; i++) tv[i] = 0xffu;
    }
    if (s->cache.clean) s->cache.clean(s->cache.ctx, tx_buf, len);

    if (is_duplex) {
        volatile uint8_t *rv = (volatile uint8_t *)rx_buf;
        for (size_t i = 0; i < len; i++) rv[i] = 0x5au;
        if (s->cache.clean_inval) s->cache.clean_inval(s->cache.ctx, rx_buf, len);

        uint32_t rx_tre[4];
        gpi_build_dma_tre(rx_tre, rx_buf_phys, (uint32_t)len, 0u);
        ring_write_tre(rx_ring, &s->rx_wp_idx, rx_tre);
        if (s->cache.clean) s->cache.clean(s->cache.ctx, rx_ring, GPI_CH_RING_BYTES);
    }

    if (s->config_dirty) {
        uint32_t c0[4];
        gpi_build_spi_config0_tre(c0, s->cur_bpw, s->mode, s->clk_src, s->clk_div);
        ring_write_tre(tx_ring, &s->tx_wp_idx, c0);
        s->config_dirty = 0;
    }

    uint32_t go[4];
    uint32_t go_flags = GPI_TRE_FLAG_CHAIN | (is_duplex ? GPI_TRE_FLAG_LINK : 0u);
    gpi_build_spi_go_tre(go, cmd, s->cs, 0u, keep_cs, go_flags);
    ring_write_tre(tx_ring, &s->tx_wp_idx, go);

    uint32_t tx_dma[4];
    if (len <= 8u) {
        gpi_build_imm_dma_tre(tx_dma, tx_buf, (uint32_t)len, GPI_TRE_FLAG_IEOT);
    } else {
        gpi_build_dma_tre(tx_dma, tx_buf_phys, (uint32_t)len, GPI_TRE_FLAG_IEOT);
    }
    ring_write_tre(tx_ring, &s->tx_wp_idx, tx_dma);
    if (s->cache.clean) s->cache.clean(s->cache.ctx, tx_ring, GPI_CH_RING_BYTES);
    mem_barrier(s);

    // Order from setup_gsi_xfer(): ring RX doorbell first, then TX doorbell.
    if (is_duplex) {
        uint64_t rx_wp_phys = rx_ring_phys + (uint64_t)s->rx_wp_idx * GPI_TRE_BYTES;
        gpi_wr(s, GPI_CH_DB_OFF(g, 1), (uint32_t)rx_wp_phys);
        mem_barrier(s);
    }
    uint64_t tx_wp_phys = tx_ring_phys + (uint64_t)s->tx_wp_idx * GPI_TRE_BYTES;
    gpi_wr(s, GPI_CH_DB_OFF(g, 0), (uint32_t)tx_wp_phys);
    mem_barrier(s);

    // Poll Event Ring RP_LSB for completion on ch0 (TX).
    uint32_t tx_done = 0u, err = 0u;
    unsigned budget = GPI_EV_RING_ENTRIES * 2u;
    for (unsigned poll = 0; poll < s->poll_limit; poll++) {
        // Drain what the hardware has published. `hw_rp_lsb` used to be read once outside this loop, so
        // "caught up" could only be reached by wrapping a whole lap -- draining stale slots as if they
        // were fresh events, and spinning forever if the hardware's rptr never matched. Re-read it each
        // pass and cap the drain at one ring, so this can never be the loop that hangs a boot.
        for (unsigned guard = 0; guard < GPI_EV_RING_ENTRIES; ++guard) {
            uint32_t hw_rp = gpi_rd(s, GPI_EV_CNTXT_OFF(g) + GPI_CNTXT_RING_RP_LSB);
            uint32_t cur_rp_lsb = (uint32_t)(ev_phys + (uint64_t)s->ev_rp_idx * GPI_TRE_BYTES);
            if (hw_rp == 0xffffffffu) {
                // A floating bus reads as all ones; treating it as "new events" would spin here writing
                // doorbells. Give up instead -- the caller reports a timeout.
                break;
            }
            if (hw_rp == cur_rp_lsb) {
                break;
            }
            if (budget == 0u) {
                // The event ring is only ever written by the hardware; a consumer that needs more than two
                // rings' worth of events for one transfer is out of sync, not slow. Only events actually
                // consumed spend the budget, so an idle poll cannot exhaust it.
                record_states (s);
                return GENI_ERR_IO;
            }
            --budget;
            uint8_t *slot = ev_ring + (s->ev_rp_idx * GPI_TRE_BYTES);
            if (s->cache.inval) s->cache.inval(s->cache.ctx, slot, GPI_TRE_BYTES);
            const volatile uint32_t *ev = (const volatile uint32_t *)slot;
            uint32_t dw2 = ev[2];
            uint32_t dw3 = ev[3];
            uint32_t ev_type = (dw3 >> 16) & 0xffu;
            uint32_t ev_chid = (dw3 >> 24) & 0xffu;
            uint32_t ev_code = (dw2 >> 24) & 0xffu;
            s->last_ev_type = ev_type;
            s->last_ev_code = ev_code;
            s->last_ev_chid = ev_chid;
            s->last_ev_len = dw2 & 0xffffffu;
            s->last_ev_status = dw3 & 0xffffu;

            if (ev_type == GPI_EV_XFER_COMPLETE) {
                if (ev_code == GPI_TCE_UNEXP_ERR) {
                    err = 1u;
                }
                if (ev_chid == 0u) {
                    tx_done = 1u;
                }
            } else if (ev_type == GPI_EV_IMM_DATA) {
                // A short write travels as an IMM_DMA TRE. Linux classifies that event separately, but on the
                // TX channel it means the same thing as XFER_COMPLETE; accepting both costs nothing and
                // closes a "command sent, nobody reported it" gap.
                if (ev_chid == 0u) {
                    tx_done = 1u;
                }
            }
            s->ev_rp_idx = (s->ev_rp_idx + 1u) % GPI_EV_RING_ENTRIES;
            s->ev_wp_idx = (s->ev_wp_idx + 1u) % GPI_EV_RING_ENTRIES;
            cur_rp_lsb = (uint32_t)(ev_phys + (uint64_t)s->ev_rp_idx * GPI_TRE_BYTES);
            uint64_t next_wp_phys = ev_phys + (uint64_t)s->ev_wp_idx * GPI_TRE_BYTES;
            mem_barrier(s);
            gpi_wr(s, GPI_EV_DB_OFF(g), (uint32_t)next_wp_phys);
            gpi_wr(s, GPI_SRC_IEOB_CLR_OFF(g), 1u);
            mem_barrier(s);
        }
        if (err) {
            record_states(s);
            return GENI_ERR_IO;
        }
        if (tx_done) {
            break;
        }
        delay_us(s, 5);
    }
    if (!tx_done) {
        record_states(s);
        return GENI_ERR_TIMEOUT;
    }

    if (is_duplex) {
        // Ensure RX channel has also retired its TRE before reading rx_buf.
        uint32_t want_rx_rp = (uint32_t)(rx_ring_phys + (uint64_t)s->rx_wp_idx * GPI_TRE_BYTES);
        int rx_retired = 0;
        for (unsigned poll = 0; poll < 2000u; poll++) {
            uint32_t rx_rp = gpi_rd(s, GPI_CH_CNTXT_OFF(g, 1) + GPI_CNTXT_RING_RP_LSB);
            if (rx_rp == want_rx_rp) {
                rx_retired = 1;
                break;
            }
            delay_us(s, 5);
        }
        if (!rx_retired) {
            record_states(s);
            return GENI_ERR_TIMEOUT;
        }
        if (s->cache.inval) s->cache.inval(s->cache.ctx, rx_buf, len);
        volatile uint8_t *rv = (volatile uint8_t *)rx_buf;
        for (size_t i = 0; i < len; i++) rx[i] = rv[i];
    }
    return 0;
}
