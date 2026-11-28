// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Host test for the TCM2 frame validation and touch-report clamping. It asserts the properties the
// hardware cannot be trusted to provide: short buffers are refused, a declared length beyond the
// transfer is refused, a controller that claims more objects than the protocol allows is clamped
// rather than trusted, and the command bytes match what the factory module was measured to use.
#include "../TcmFrame.h"

#include <stdio.h>
#include <string.h>

static unsigned failures;

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);      \
            failures++;                                                        \
        }                                                                      \
    } while (0)

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

// One report of `objects` touch objects, using the layout TcmFrame.c documents.
static size_t make_report(uint8_t *buffer, uint8_t objects, uint8_t claimed)
{
    size_t at = 4;
    uint8_t i;

    buffer[0] = 0x01;   // touch report code
    buffer[1] = 0x00;   // status ok
    buffer[at++] = claimed;
    for (i = 0; i < objects; i++) {
        put_be16(buffer + at, (uint16_t)(100 + i * 10)); at += 2;   // x
        put_be16(buffer + at, (uint16_t)(200 + i * 10)); at += 2;   // y
        buffer[at++] = (uint8_t)(i + 1);                            // id
        buffer[at++] = 2;                                           // state: move
    }
    put_be16(buffer + 2, (uint16_t)(at - 4));
    return at;
}

static void test_frame_bounds(void)
{
    uint8_t buffer[64];
    TcmFrame frame;

    memset(buffer, 0, sizeof buffer);
    printf("frame bounds\n");
    CHECK(tcm_frame_parse(buffer, 0, &frame) == TCM_SHORT_BUFFER);
    CHECK(tcm_frame_parse(buffer, 3, &frame) == TCM_SHORT_BUFFER);
    CHECK(tcm_frame_parse(buffer, 4, &frame) == TCM_OK);

    // declared payload longer than the transfer
    buffer[1] = 0x00;
    put_be16(buffer + 2, 16);
    CHECK(tcm_frame_parse(buffer, 8, &frame) == TCM_LENGTH_OVERFLOW);

    // declared payload beyond the protocol's own bound
    put_be16(buffer + 2, (uint16_t)(TCM_MAX_PAYLOAD + 1));
    CHECK(tcm_frame_parse(buffer, sizeof buffer, &frame) == TCM_PAYLOAD_TOO_LARGE);

    // a non-success status is an error, with the status still readable
    put_be16(buffer + 2, 0);
    buffer[1] = 0x42;
    CHECK(tcm_frame_parse(buffer, 4, &frame) == TCM_BAD_STATUS);
    CHECK(frame.status == 0x42);
}

static void test_touch_decode(void)
{
    uint8_t buffer[128];
    TcmFrame frame;
    TcmTouchReport report;
    size_t length;

    printf("touch decode\n");

    // no fingers
    length = make_report(buffer, 0, 0);
    CHECK(tcm_frame_parse(buffer, length, &frame) == TCM_OK);
    CHECK(tcm_touch_decode(&frame, &report) == TCM_OK);
    CHECK(report.count == 0);
    CHECK(report.clamped == false);

    // three fingers, positions and ids as encoded
    length = make_report(buffer, 3, 3);
    CHECK(tcm_frame_parse(buffer, length, &frame) == TCM_OK);
    CHECK(tcm_touch_decode(&frame, &report) == TCM_OK);
    CHECK(report.count == 3 && report.reported_count == 3);
    CHECK(report.touches[0].x == 100 && report.touches[0].y == 200 && report.touches[0].id == 1);
    CHECK(report.touches[2].x == 120 && report.touches[2].y == 220 && report.touches[2].id == 3);

    // the protocol's maximum
    length = make_report(buffer, TCM_MAX_OBJECTS, TCM_MAX_OBJECTS);
    CHECK(tcm_frame_parse(buffer, length, &frame) == TCM_OK);
    CHECK(tcm_touch_decode(&frame, &report) == TCM_OK);
    CHECK(report.count == TCM_MAX_OBJECTS && report.clamped == false);

    // a controller claiming more than eight is clamped, not trusted
    length = make_report(buffer, TCM_MAX_OBJECTS, (uint8_t)(TCM_MAX_OBJECTS + 5));
    CHECK(tcm_frame_parse(buffer, length, &frame) == TCM_OK);
    CHECK(tcm_touch_decode(&frame, &report) == TCM_OK);
    CHECK(report.count == TCM_MAX_OBJECTS);
    CHECK(report.reported_count == TCM_MAX_OBJECTS + 5);
    CHECK(report.clamped == true);

    // a truncated object table is refused
    length = make_report(buffer, 4, 4);
    CHECK(tcm_frame_parse(buffer, length - 3, &frame) == TCM_LENGTH_OVERFLOW);
}

static void test_commands(void)
{
    printf("command bytes\n");
    // [verified] measured from the factory module's syna_tcm_enable_report
    CHECK(tcm_command_enable_report() == 0x05);
    CHECK(tcm_command_disable_report() == 0x06);
}

int main(void)
{
    test_frame_bounds();
    test_touch_decode();
    test_commands();
    if (failures) {
        printf("%u check(s) failed\n", failures);
        return 1;
    }
    printf("tcm frame test: PASS\n");
    return 0;
}
