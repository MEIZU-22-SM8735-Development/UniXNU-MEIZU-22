// SPDX-License-Identifier: BSD-2-Clause-Patent
// Qualcomm QUPv3 GPI/GSI DMA + GENI SE SPI transport (polled mode).
// Register offsets and TRE layouts follow linux/drivers/dma/qcom/gpi.c
// ("qcom,sm6350-gpi-dma" ee_offset = 0x10000) and drivers/spi/spi-geni-qcom.c.
#ifndef M2582_GPI_SPI_H
#define M2582_GPI_SPI_H

#include <stddef.h>
#include <stdint.h>
#include "GeniSpi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GPI_CH_RING_ENTRIES   64u
#define GPI_EV_RING_ENTRIES   256u
#define GPI_TRE_BYTES         16u
#define GPI_CH_RING_BYTES     (GPI_CH_RING_ENTRIES * GPI_TRE_BYTES)   // 1024 B
#define GPI_EV_RING_BYTES     (GPI_EV_RING_ENTRIES * GPI_TRE_BYTES)   // 4096 B
#define GPI_DMA_BUF_BYTES     2048u

// Layout inside one 16 KiB physically contiguous, 4 KiB aligned DMA slab:
//   0x0000..0x0fff : EV ring  (4096 B, 4 KiB aligned)
//   0x1000..0x1fff : TX ring  (1024 B, 4 KiB aligned)
//   0x2000..0x2fff : RX ring  (1024 B, 4 KiB aligned)
//   0x3000..0x37ff : TX DMA buffer (2048 B)
//   0x3800..0x3fff : RX DMA buffer (2048 B)
#define GPI_SLAB_EV_OFF       0x0000u
#define GPI_SLAB_TX_RING_OFF  0x1000u
#define GPI_SLAB_RX_RING_OFF  0x2000u
#define GPI_SLAB_TX_BUF_OFF   0x3000u
#define GPI_SLAB_RX_BUF_OFF   0x3800u
#define GPI_SLAB_TOTAL_BYTES  0x4000u

// GPI SPI commands (include/linux/dma/qcom-gpi-dma.h)
#define GPI_SPI_CMD_TX        1u
#define GPI_SPI_CMD_RX        2u
#define GPI_SPI_CMD_DUPLEX    3u

// TRE types & flags (drivers/dma/qcom/gpi.c)
#define GPI_TRE_TYPE_DMA      0x10u
#define GPI_TRE_TYPE_IMM_DMA  0x11u
#define GPI_TRE_TYPE_GO       0x20u
#define GPI_TRE_TYPE_CONFIG0  0x22u

#define GPI_TRE_FLAG_CHAIN    (1u << 0)
#define GPI_TRE_FLAG_IEOB     (1u << 8)
#define GPI_TRE_FLAG_IEOT     (1u << 9)
#define GPI_TRE_FLAG_LINK     (1u << 11)

// Event ring types & codes
#define GPI_EV_XFER_COMPLETE  0x22u
#define GPI_EV_IMM_DATA       0x30u
#define GPI_EV_QUP_NOTIF      0x31u
#define GPI_EV_STALE          0xffu

#define GPI_TCE_SUCCESS       1u
#define GPI_TCE_EOT           2u
#define GPI_TCE_EOB           4u
#define GPI_TCE_UNEXP_ERR     16u

// Channel states (CNTXT_0 bits [23:20])
#define GPI_CH_STATE_NOT_ALLOC 0u
#define GPI_CH_STATE_ALLOCATED 1u
#define GPI_CH_STATE_STARTED   2u
#define GPI_CH_STATE_STOPPED   3u
#define GPI_CH_STATE_ERROR     15u

// gpi_dma1 register offsets relative to DT reg base 0x00a00000 (ee_offset = 0x10000 applied)
#define GPI_EE_OFF(gpii)              (0x10000u + 0x4000u * (gpii))
#define GPI_CH_CNTXT_OFF(gpii, ch)    (GPI_EE_OFF(gpii) + 0x0000u + 0x80u * (ch))
#define GPI_EV_CNTXT_OFF(gpii)        (GPI_EE_OFF(gpii) + 0x1000u)
#define GPI_CH_DB_OFF(gpii, ch)       (GPI_EE_OFF(gpii) + 0x2000u + 0x8u * (ch))
#define GPI_EV_DB_OFF(gpii)           (GPI_EE_OFF(gpii) + 0x2100u)
#define GPI_CH_CMD_OFF(gpii)          (GPI_EE_OFF(gpii) + 0x3008u)
#define GPI_EV_CMD_OFF(gpii)          (GPI_EE_OFF(gpii) + 0x3010u)
#define GPI_CNTXT_TYPE_IRQ_OFF(gpii)  (GPI_EE_OFF(gpii) + 0x3080u)
#define GPI_CNTXT_TYPE_MSK_OFF(gpii)  (GPI_EE_OFF(gpii) + 0x3088u)
#define GPI_SRC_CH_IRQ_OFF(gpii)      (GPI_EE_OFF(gpii) + 0x3090u)
#define GPI_SRC_EV_IRQ_OFF(gpii)      (GPI_EE_OFF(gpii) + 0x3094u)
#define GPI_SRC_CH_MSK_OFF(gpii)      (GPI_EE_OFF(gpii) + 0x3098u)
#define GPI_SRC_EV_MSK_OFF(gpii)      (GPI_EE_OFF(gpii) + 0x309Cu)
#define GPI_SRC_CH_CLR_OFF(gpii)      (GPI_EE_OFF(gpii) + 0x30A0u)
#define GPI_SRC_EV_CLR_OFF(gpii)      (GPI_EE_OFF(gpii) + 0x30A4u)
#define GPI_SRC_IEOB_MSK_OFF(gpii)    (GPI_EE_OFF(gpii) + 0x30B8u)
#define GPI_SRC_IEOB_CLR_OFF(gpii)    (GPI_EE_OFF(gpii) + 0x30C0u)
#define GPI_GLOB_IRQ_STTS_OFF(gpii)   (GPI_EE_OFF(gpii) + 0x3100u)
#define GPI_GLOB_IRQ_EN_OFF(gpii)     (GPI_EE_OFF(gpii) + 0x3108u)
#define GPI_GLOB_IRQ_CLR_OFF(gpii)    (GPI_EE_OFF(gpii) + 0x3110u)
#define GPI_GPII_IRQ_STTS_OFF(gpii)   (GPI_EE_OFF(gpii) + 0x3118u)
#define GPI_GPII_IRQ_EN_OFF(gpii)     (GPI_EE_OFF(gpii) + 0x3120u)
#define GPI_GPII_IRQ_CLR_OFF(gpii)    (GPI_EE_OFF(gpii) + 0x3128u)
#define GPI_CNTXT_INTSET_OFF(gpii)    (GPI_EE_OFF(gpii) + 0x3180u)
#define GPI_CNTXT_MSI_LSB_OFF(gpii)   (GPI_EE_OFF(gpii) + 0x3188u)
#define GPI_CNTXT_MSI_MSB_OFF(gpii)   (GPI_EE_OFF(gpii) + 0x318Cu)
#define GPI_ERROR_LOG_OFF(gpii)       (GPI_EE_OFF(gpii) + 0x3200u)
#define GPI_CNTXT_SCRATCH0_OFF(gpii)  (GPI_EE_OFF(gpii) + 0x3400u)
#define GPI_CNTXT_SCRATCH1_OFF(gpii)  (GPI_EE_OFF(gpii) + 0x3404u)

// Context register sub-offsets
#define GPI_CNTXT_CONFIG          0x00u
#define GPI_CNTXT_R_LENGTH        0x04u
#define GPI_CNTXT_RING_BASE_LSB   0x08u
#define GPI_CNTXT_RING_BASE_MSB   0x0Cu
#define GPI_CNTXT_RING_RP_LSB     0x10u
#define GPI_CNTXT_RING_RP_MSB     0x14u
#define GPI_CNTXT_RING_WP_LSB     0x18u
#define GPI_CNTXT_RING_WP_MSB     0x1Cu
#define GPI_CNTXT_RING_INT_MOD    0x20u
#define GPI_CNTXT_RING_INTVEC     0x24u
#define GPI_CNTXT_RING_MSI_LSB    0x28u
#define GPI_CNTXT_RING_MSI_MSB    0x2Cu
#define GPI_CNTXT_RP_UPDATE_LSB   0x30u
#define GPI_CNTXT_RP_UPDATE_MSB   0x34u
#define GPI_CH_QOS                0x5Cu
#define GPI_CH_SCRATCH_0          0x60u
#define GPI_CH_SCRATCH_1          0x64u
#define GPI_CH_SCRATCH_2          0x68u
#define GPI_CH_SCRATCH_3          0x6Cu

struct gpi_cache_ops {
    void *ctx;
    void (*clean)(void *ctx, void *virt, size_t len);
    void (*clean_inval)(void *ctx, void *virt, size_t len);
    void (*inval)(void *ctx, void *virt, size_t len);
    void (*barrier)(void *ctx);
};

struct gpi_spi {
    struct geni_io se;
    struct geni_io wrapper;
    struct geni_io gpi;
    struct gpi_cache_ops cache;

    uint8_t *slab_virt;
    uint64_t slab_phys;
    size_t slab_bytes;

    uint32_t gpii;          // 1..4 (0 = auto-select first idle in gpii_mask)
    uint32_t gpii_mask;     // 0x1e for tuna gpi_dma1 (GPII 1..4)
    uint32_t seid;          // 4 for spi@a90000
    unsigned sclk_hz;
    unsigned speed_hz;
    unsigned clk_div;
    unsigned clk_src;       // CONFIG0 clock-source index; 0 unless the bring-up overrides it
    unsigned cur_bpw;
    unsigned mode;
    unsigned cs;
    unsigned poll_limit;
    int config_dirty;
    int initialized;

    uint32_t tx_wp_idx;
    uint32_t rx_wp_idx;
    uint32_t ev_rp_idx;
    uint32_t ev_wp_idx;

    struct geni_spi_info info;
    unsigned oversampling;

    // Diagnostics from latest init or transfer
    uint32_t last_ev_type;
    uint32_t last_ev_code;
    uint32_t last_ev_chid;
    uint32_t last_ev_len;
    uint32_t last_ev_status;
    uint32_t last_error_log;
    uint32_t last_ch0_state;
    uint32_t last_ch1_state;
    uint32_t last_ev_state;
};

void gpi_build_spi_config0_tre(uint32_t tre[4], unsigned bpw, unsigned mode,
                               unsigned clk_src, unsigned clk_div);
void gpi_build_spi_go_tre(uint32_t tre[4], unsigned cmd, unsigned cs,
                          unsigned rx_len, int keep_cs, uint32_t flags);
void gpi_build_dma_tre(uint32_t tre[4], uint64_t addr, uint32_t len, uint32_t flags);
void gpi_build_imm_dma_tre(uint32_t tre[4], const uint8_t *data, uint32_t len, uint32_t flags);

int gpi_spi_find_gpii(struct gpi_spi *s, uint32_t mask, uint32_t *gpii_out);
int gpi_spi_init(struct gpi_spi *s);
void gpi_spi_deinit(struct gpi_spi *s);
int gpi_spi_setup(struct gpi_spi *s, unsigned speed_hz, unsigned sclk_hz,
                  unsigned mode, unsigned cs, unsigned bpw);
int gpi_spi_transfer(struct gpi_spi *s, const uint8_t *tx, uint8_t *rx,
                     size_t len, int keep_cs);

#ifdef __cplusplus
}
#endif

#endif
