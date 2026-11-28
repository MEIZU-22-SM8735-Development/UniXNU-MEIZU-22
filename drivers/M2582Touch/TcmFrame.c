// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// See TcmFrame.h: the framing and object layout below are the pending part; the validation and
// clamping around them is what the device and the tests rely on.
#include "TcmFrame.h"

// [pending] A TCM2 response as the factory transport reads it: one report code, one status byte, a
// 16-bit big-endian payload length, then the payload. Confirm against synaptics_tcm2_ts.ko's
// syna_tcm_read_message before trusting the offsets.
#define TCM_HEADER_BYTES 4u

// [pending] Touch report object table: a count byte, then per object six bytes in this order.
#define TCM_TOUCH_COUNT_OFFSET  0u
#define TCM_TOUCH_OBJECT_BYTES  6u
#define TCM_TOUCH_X_OFFSET      0u   // 16-bit big-endian
#define TCM_TOUCH_Y_OFFSET      2u   // 16-bit big-endian
#define TCM_TOUCH_ID_OFFSET     4u
#define TCM_TOUCH_STATE_OFFSET  5u

static uint16_t read_be16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}

TcmResult tcm_frame_parse(const uint8_t *buffer, size_t length, TcmFrame *frame)
{
    uint16_t declared;

    if (buffer == NULL || frame == NULL) {
        return TCM_SHORT_BUFFER;
    }
    if (length < TCM_HEADER_BYTES) {
        return TCM_SHORT_BUFFER;
    }
    frame->code = buffer[0];
    frame->status = buffer[1];
    declared = read_be16(buffer + 2);
    frame->length = declared;
    if (declared > TCM_MAX_PAYLOAD) {
        return TCM_PAYLOAD_TOO_LARGE;
    }
    if ((size_t)declared + TCM_HEADER_BYTES > length) {
        // The transport returned less than the header promised: never hand a short payload on.
        return TCM_LENGTH_OVERFLOW;
    }
    if (frame->status != TCM_STATUS_OK && frame->status != TCM_STATUS_COMPLETE) {
        return TCM_BAD_STATUS;
    }
    frame->payload = buffer + TCM_HEADER_BYTES;
    return TCM_OK;
}

TcmResult tcm_touch_decode(const TcmFrame *frame, TcmTouchReport *report)
{
    uint8_t claimed, usable, i;
    size_t need;

    if (frame == NULL || report == NULL || frame->payload == NULL) {
        return TCM_SHORT_BUFFER;
    }
    if (frame->length < TCM_TOUCH_COUNT_OFFSET + 1u) {
        return TCM_LENGTH_OVERFLOW;
    }
    claimed = frame->payload[TCM_TOUCH_COUNT_OFFSET];
    // Clamp instead of trusting the controller: the factory module refuses more than eight objects,
    // and a report that claims more is a protocol error the caller must still survive.
    usable = claimed > TCM_MAX_OBJECTS ? (uint8_t)TCM_MAX_OBJECTS : claimed;
    need = TCM_TOUCH_COUNT_OFFSET + 1u + (size_t)usable * TCM_TOUCH_OBJECT_BYTES;
    if (need > frame->length) {
        return TCM_LENGTH_OVERFLOW;
    }
    report->count = usable;
    report->reported_count = claimed;
    report->clamped = claimed > TCM_MAX_OBJECTS;
    for (i = 0; i < usable; i++) {
        const uint8_t *object = frame->payload + TCM_TOUCH_COUNT_OFFSET + 1u + (size_t)i * TCM_TOUCH_OBJECT_BYTES;
        report->touches[i].x = (int32_t)read_be16(object + TCM_TOUCH_X_OFFSET);
        report->touches[i].y = (int32_t)read_be16(object + TCM_TOUCH_Y_OFFSET);
        report->touches[i].id = object[TCM_TOUCH_ID_OFFSET];
        report->touches[i].state = object[TCM_TOUCH_STATE_OFFSET];
        report->touches[i].pressure = 0;
    }
    return TCM_OK;
}

uint8_t tcm_command_enable_report(void)
{
    return TCM_CMD_ENABLE_REPORT;
}

uint8_t tcm_command_disable_report(void)
{
    return TCM_CMD_DISABLE_REPORT;
}
