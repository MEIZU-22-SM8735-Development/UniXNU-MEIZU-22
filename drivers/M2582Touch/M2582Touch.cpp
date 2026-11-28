// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// SKELETON, not built yet: no board.toml archive entry selects it and it has never run on hardware.
// It records the shape the glue must take, with the two things that are still missing named where
// they are needed (GPIO/IRQ access and the TCM framing constants).
//
// The stack it plugs into (docs/research/04-touch-synaptics-tcm.md):
//
//   QcomGeniSpi (core, built into the kernel)  -> geni_spi_init / setup / set_clock / transfer
//   this file                                  -> TCM2 command + report loop
//   HID glue (sheng's NativeHidInput.cpp)      -> IOHIDDevice digitizer, reads the seqlock below
//
// The seqlock hand-off is the contract the HID glue already expects, so publishing through it is
// what makes the existing glue reusable:
//
//   extern volatile uint32_t native_touch_seq, native_touch_count, native_touch_hid_reports;
//   extern volatile int native_touch_xs[12], native_touch_ys[12], native_touch_ids[12];
#include <stdint.h>

#include "TcmFrame.h"

extern "C" {
struct geni_spi;
int geni_spi_init(struct geni_spi *spi);
int geni_spi_setup(struct geni_spi *spi, unsigned mode, unsigned chip_select);
int geni_spi_set_clock(struct geni_spi *spi, unsigned speed_hz, unsigned sclk_hz, unsigned clk_sel);
int geni_spi_transfer(struct geni_spi *spi, const uint8_t *tx, uint8_t *rx, size_t len, int keep_cs);

// Published for the HID glue; the values are the same arrays and widths it reads today.
volatile uint32_t native_touch_seq;
volatile uint32_t native_touch_count;
volatile uint32_t native_touch_hid_reports;
volatile int native_touch_xs[12], native_touch_ys[12], native_touch_ids[12];
}

static const unsigned kSpiClockHz = 15000000;   // [measured] meizu-m2582-touch.dtsi

// Publish one decoded report. The sequence bump is what the HID glue uses as a seqlock; write the
// payload first and keep the counter odd only across the update.
static void publish(const TcmReport &report)
{
    uint32_t count = report.count < 12 ? report.count : 12;
    native_touch_seq++;
    for (uint32_t i = 0; i < count; i++) {
        native_touch_xs[i] = report.objects[i].x;
        native_touch_ys[i] = report.objects[i].y;
        native_touch_ids[i] = report.objects[i].id;
    }
    native_touch_count = count;
    native_touch_hid_reports++;
    native_touch_seq++;
}

// One poll: read a response into `buffer`, validate it, and decode a touch report if that is what
// came back. Returns 0 on success or on "nothing to report", negative on a transport/protocol error.
//
// TODO(S5): the attention GPIO (gpio176, level low) and the reset line (gpio189) need a GPIO
// provider; the ADT carries them as data cells for that reason. Until then the caller must poll.
extern "C" int m2582_touch_poll(struct geni_spi *spi, uint8_t *buffer, size_t capacity)
{
    TcmMessage message;
    TcmEntity config[TCM_MAX_ENTITIES];
    size_t config_length;
    TcmReport report;

    if (geni_spi_transfer(spi, nullptr, buffer, capacity, 1) != 0) {
        return -1;
    }
    // One SPI read yields one message: a 4-byte header (marker 0xa5, code, little-endian length)
    // followed by the payload, which a touch report answers in the shape of the config sent.
    TcmResult parsed = tcm_message_parse(buffer, capacity, &message);
    if (parsed == TCM_BAD_STATUS || parsed == TCM_BAD_MARKER) {
        return -2;
    }
    if (parsed != TCM_OK || !message.is_report || message.code != TCM_REPORT_TOUCH) {
        return 0;
    }
    config_length = tcm_default_report_config(config, TCM_MAX_ENTITIES);
    if (config_length == 0) {
        return -3;
    }
    if (tcm_report_decode(config, config_length, message.payload, message.length, &report) != TCM_OK) {
        return -4;
    }
    publish(report);
    return 0;
}

// TODO(S5): start() must
//   1. reset the controller (gpio189 low -> high, reset-active-ms from the vendor keys),
//   2. geni_spi_init / setup(SPI_MODE_0, cs 0) / set_clock(kSpiClockHz, ...),
//   3. send SET_TOUCH_REPORT_CONFIG with tcm_default_report_config()'s entities, then
//      tcm_command_enable_report(), and poll or wire the attention interrupt,
//   4. register the HID glue.
extern "C" int m2582_touch_start(struct geni_spi *spi)
{
    (void)spi;
    return 0;
}
