/* SPDX-License-Identifier: MIT
 * M2582 register profile for host-side tests. Firmware handoff and the
 * availability of the USB SMMU context are pending on-device qualification.
 */
#ifndef QUD_SM8735_H
#define QUD_SM8735_H

#define QUD_SOC_NAME "sm8735-m2582"

/* Keep the reference module's development ID during bench testing. */
#define QUD_USB_VID 0x1209u
#define QUD_USB_PID 0x316du
#define QUD_USB_SERIAL "M2582XnuDebug"
#define QUD_USB_PRODUCT "Meizu 22 XNU Debug"

/* tuna.dtsi: clock-controller@100000 and iommu@15000000.
 * Map only the GCC pages that cover the qualifier's USB30 registers.
 * tuna-usb.dtsi: USB glue window (core + QSCRATCH) and DWC3 SID 0x40.
 */
#define QUD_GCC_BASE 0x00100000ULL
#define QUD_GCC_BYTES 0x3a000u
#define QUD_DWC3_BASE 0x0a600000ULL
#define QUD_DWC3_BYTES 0x100000u
#define QUD_SMMU_BASE 0x15000000ULL
#define QUD_SMMU_BYTES 0x100000ULL
#define QUD_STREAM_ID 0x40u

/* M2582 UEFI snapshot: exact SID 0x40 in slot 3, routed to inactive CB3.
 * The 10 groups beyond the architected 128 are outside the visible scan.
 * Keep the inherited route and refuse all stream table writes on this board.
 */
#define QUD_INHERITED_ROUTE 1
#define QUD_INHERITED_SLOT 3u
#define QUD_INHERITED_BANK 3u
#define QUD_REPORTED_STREAMS 138u

/* The private 32 KiB arena starts just above the lower reserved range in
 * the factory dwc3_mem_region, and below its 0xf0000000 upper range.
 */
#define QUD_DMA_IOVA 0x90000000ULL

/* gcc-tuna.c: core, cfg_noc, aggre_axi, mock_utmi, sleep.
 * The separate QMP PIPE clock at 0x3906c must be checked at handoff.
 * gdsc.c: CFG_GDSCR is four bytes after GDSCR, using bit 16 on tuna.
 */
#define QUD_GCC_CBCR_OFFSETS {0x39018u, 0x39090u, 0x39094u, 0x3902cu, 0x39028u}
#define QUD_GCC_BCR_OFFSET 0x39000u
#define QUD_GCC_GDSCR_OFFSET 0x39004u
#define QUD_GCC_CFG_GDSCR_OFFSET 0x39008u

/* dwc3-qcom.c: QSCRATCH at core + 0xf8800, HS_PHY_CTRL at +0x10. */
#define QUD_QSCRATCH_HS_PHY_CTRL_OFFSET 0xf8810u
#define QUD_QSCRATCH_VBUS_MASK ((1u << 20) | (1u << 28))

#define QUD_PSCI_SMC_RESET 0
/* The M2582 kernel has no board-specific boot_progress_persist hook. */
#define QUD_CONSOLE_PROGRESS 1

#endif
