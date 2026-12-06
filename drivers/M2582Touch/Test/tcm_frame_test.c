// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Host test for the config-driven TCM2 report decoder. The bit order and the config walk are the
// ones the open-source synaptics_tcm driver uses, so the cases below are built the same way that
// driver packs its reports: least significant bit first, fields packed across the buffer.
#include "../TcmFrame.h"

#include <stdio.h>
#include <string.h>

static unsigned failures;

#define CHECK(condition)                                                  \
    do {                                                                  \
        if (!(condition)) {                                               \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            failures++;                                                   \
        }                                                                 \
    } while (0)

// Write `bits` of `value` at `bit_offset`, LSB first, the inverse of tcm_read_bits.
static void put_bits(uint8_t *buffer, size_t bit_offset, uint8_t bits, uint32_t value)
{
    for (uint8_t i = 0; i < bits; i++) {
        size_t at = bit_offset + i;
        if ((value >> i) & 1u) {
            buffer[at / 8] |= (uint8_t)(1u << (at % 8));
        }
    }
}

static void test_bit_order(void)
{
    uint8_t buffer[4] = { 0xa5, 0x5a, 0x00, 0x00 };
    uint32_t value = 0;

    printf("bit reader\n");
    // 0xa5 = 1010_0101; the first four bits LSB first are 0101 -> 0b0101 = 5
    CHECK(tcm_read_bits(buffer, 4, 0, 4, &value) && value == 0x5);
    // the next four are 1010 -> 0b1010 = 10
    CHECK(tcm_read_bits(buffer, 4, 4, 4, &value) && value == 0xa);
    // a field spanning the byte boundary: bits 4..15 of 0xa5,0x5a are 0xa then 0x5a, so the
    // LSB-first assembly is 0xa | (0x5a << 4) = 0x5aa
    CHECK(tcm_read_bits(buffer, 4, 4, 12, &value) && value == 0x5aa);
    // reading past the end reports absence instead of wrapping
    CHECK(!tcm_read_bits(buffer, 4, 30, 4, &value));
    CHECK(!tcm_read_bits(buffer, 4, 0, 0, &value));
}

static void test_default_config(void)
{
    TcmEntity config[TCM_MAX_ENTITIES];
    size_t count;

    printf("default config\n");
    count = tcm_default_report_config(config, TCM_MAX_ENTITIES);
    CHECK(count == 8);
    CHECK(config[0].code == TOUCH_NUM_OF_ACTIVE_OBJECTS && config[0].bits == 8);
    CHECK(config[1].code == TOUCH_FOREACH_ACTIVE_OBJECT);
    CHECK(config[6].code == TOUCH_FOREACH_END);
    CHECK(config[7].code == TOUCH_END);
    // a capacity that cannot hold it is refused rather than truncated
    CHECK(tcm_default_report_config(config, 3) == 0);
}

static void test_report_two_fingers(void)
{
    TcmEntity config[TCM_MAX_ENTITIES];
    size_t count = tcm_default_report_config(config, TCM_MAX_ENTITIES);
    uint8_t payload[64];
    TcmReport report;
    size_t offset;

    printf("report with two fingers\n");
    memset(payload, 0, sizeof payload);
    // count = 2, then per object: index 4 bits, classification 4 bits, x 12, y 12
    offset = 0;
    put_bits(payload, offset, 8, 2); offset += 8;        // active objects
    put_bits(payload, offset, 4, 1); offset += 4;        // id 1
    put_bits(payload, offset, 4, 0); offset += 4;        // finger
    put_bits(payload, offset, 12, 300); offset += 12;    // x
    put_bits(payload, offset, 12, 700); offset += 12;    // y
    put_bits(payload, offset, 4, 2); offset += 4;        // id 2
    put_bits(payload, offset, 4, 0); offset += 4;
    put_bits(payload, offset, 12, 400); offset += 12;
    put_bits(payload, offset, 12, 800); offset += 12;

    CHECK(tcm_report_decode(config, count, payload, (offset + 7) / 8, &report) == TCM_OK);
    CHECK(report.has_active_count && report.active_objects == 2);
    CHECK(report.count == 2);
    CHECK(report.objects[0].id == 1 && report.objects[0].x == 300 && report.objects[0].y == 700);
    CHECK(report.objects[1].id == 2 && report.objects[1].x == 400 && report.objects[1].y == 800);
    CHECK(report.truncated == false);

    // zero fingers: only the count byte is meaningful
    memset(payload, 0, sizeof payload);
    put_bits(payload, 0, 8, 0);
    CHECK(tcm_report_decode(config, count, payload, 1, &report) == TCM_OK);
    CHECK(report.count == 0 && report.active_objects == 0);
}

static void test_report_limits(void)
{
    TcmEntity config[TCM_MAX_ENTITIES];
    size_t count = tcm_default_report_config(config, TCM_MAX_ENTITIES);
    uint8_t payload[256];
    TcmReport report;
    size_t offset;

    printf("report limits\n");

    // the controller claims more objects than the protocol allows: only eight are decoded
    memset(payload, 0, sizeof payload);
    offset = 0;
    put_bits(payload, offset, 8, 12); offset += 8;
    for (uint8_t i = 0; i < 8; i++) {
        put_bits(payload, offset, 4, i + 1); offset += 4;
        put_bits(payload, offset, 4, 0); offset += 4;
        put_bits(payload, offset, 12, 100 + i); offset += 12;
        put_bits(payload, offset, 12, 200 + i); offset += 12;
    }
    CHECK(tcm_report_decode(config, count, payload, (offset + 7) / 8, &report) == TCM_OK);
    CHECK(report.active_objects == 12);
    CHECK(report.count <= TCM_MAX_OBJECTS);
    CHECK(report.objects[0].id == 1 && report.objects[report.count - 1].x == (int32_t)(99 + report.count));

    // a payload that ends early is reported as truncated, with the objects that did fit
    memset(payload, 0, sizeof payload);
    offset = 0;
    put_bits(payload, offset, 8, 2); offset += 8;
    put_bits(payload, offset, 4, 1); offset += 4;
    put_bits(payload, offset, 4, 0); offset += 4;
    put_bits(payload, offset, 12, 300); offset += 12;
    // stop in the middle of y (x needs through bit 28, so four bytes reach it and y is cut)
    CHECK(tcm_report_decode(config, count, payload, 4, &report) == TCM_OK);
    CHECK(report.truncated == true);
    CHECK(report.count == 1);
    CHECK(report.objects[0].x == 300);

    // a malformed config (width missing after a code) is refused
    {
        TcmEntity broken[2] = { { TOUCH_OBJECT_N_X_POSITION, 0 } };
        CHECK(tcm_report_decode(broken, 1, payload, 8, &report) == TCM_BAD_CONFIG);
    }
}

static void test_message_header(void)
{
    uint8_t buffer[64];
    TcmMessage message;

    printf("message header\n");
    memset(buffer, 0, sizeof buffer);
    // A touch report: marker 0xa5, code 0x11, length 6 little endian.
    buffer[0] = 0xa5; buffer[1] = 0x11; buffer[2] = 6; buffer[3] = 0;
    CHECK(tcm_message_parse(buffer, 10, &message) == TCM_OK);
    CHECK(message.is_report && message.code == 0x11);
    CHECK(message.length == 6 && message.payload == buffer + 4);

    // The length is little endian: 0x0200 = 512 exceeds the report bound, while 0x0002 would not.
    buffer[2] = 0x00; buffer[3] = 0x02;
    CHECK(tcm_message_parse(buffer, 300, &message) == TCM_PAYLOAD_TOO_LARGE);

    // A bad marker is refused.
    buffer[0] = 0x5a; buffer[2] = 0; buffer[3] = 0;
    CHECK(tcm_message_parse(buffer, 4, &message) == TCM_BAD_MARKER);

    // Fewer bytes than the header.
    buffer[0] = 0xa5;
    CHECK(tcm_message_parse(buffer, 3, &message) == TCM_SHORT_MESSAGE);

    // A declared payload the transfer does not contain.
    buffer[1] = 0x11; buffer[2] = 8; buffer[3] = 0;
    CHECK(tcm_message_parse(buffer, 6, &message) == TCM_SHORT_MESSAGE);

    // A status response: OK passes, an error status is surfaced.
    buffer[1] = 0x01; buffer[2] = 0; buffer[3] = 0;
    CHECK(tcm_message_parse(buffer, 4, &message) == TCM_OK);
    CHECK(!message.is_report);
    buffer[1] = 0x0f;   // STATUS_ERROR
    CHECK(tcm_message_parse(buffer, 4, &message) == TCM_BAD_STATUS);
}

static void test_commands(void)
{
    printf("command bytes\n");
    // [verified] measured from the factory module's syna_tcm_enable_report
    CHECK(tcm_command_enable_report() == 0x05);
    CHECK(tcm_command_disable_report() == 0x06);
}

static void test_v1_config_and_app_info(void)
{
    printf("v1 config and app info\n");
    // TouchComm v1 config: active count (8b), vendor entity 0xca (112b = 0x70 > 32!),
    // foreach_active (id:4, cls:4, x:12, y:12), pad_to_next_byte, end.
    uint8_t raw_cfg[] = {
        TOUCH_NUM_OF_ACTIVE_OBJECTS, 8,
        0xca, 0x70,
        TOUCH_FOREACH_ACTIVE_OBJECT, 0,
        TOUCH_OBJECT_N_INDEX, 4,
        TOUCH_OBJECT_N_CLASSIFICATION, 4,
        TOUCH_OBJECT_N_X_POSITION, 12,
        TOUCH_OBJECT_N_Y_POSITION, 12,
        TOUCH_FOREACH_END, 0,
        TOUCH_PAD_TO_NEXT_BYTE, 0,
        TOUCH_END, 0,
    };
    TcmEntity cfg[TCM_MAX_ENTITIES];
    size_t cfg_len = 0;
    CHECK(tcm_parse_v1_config(raw_cfg, sizeof raw_cfg, cfg, TCM_MAX_ENTITIES, &cfg_len));
    CHECK(cfg_len == 10);
    CHECK(cfg[1].code == 0xca && cfg[1].bits == 0x70);

    // Odd length rejected.
    CHECK(!tcm_parse_v1_config(raw_cfg, sizeof raw_cfg - 1, cfg, TCM_MAX_ENTITIES, &cfg_len));

    // Zero fingers: active_objects == 0 skips foreach body cleanly even with trailing zero bytes.
    uint8_t zero_payload[24];
    TcmReport report;
    memset(zero_payload, 0, sizeof zero_payload);
    CHECK(tcm_report_decode(cfg, cfg_len, zero_payload, sizeof zero_payload, &report) == TCM_OK);
    CHECK(report.has_active_count && report.active_objects == 0 && report.count == 0);

    // One finger after 8-bit count + 112-bit vendor entity (= 15 bytes before foreach!).
    uint8_t one_payload[32];
    memset(one_payload, 0, sizeof one_payload);
    put_bits(one_payload, 0, 8, 1);
    put_bits(one_payload, 120, 4, 2);      // id = 2
    put_bits(one_payload, 124, 4, 1);      // cls = 1
    put_bits(one_payload, 128, 12, 600);   // x = 600
    put_bits(one_payload, 140, 12, 1335);  // y = 1335
    CHECK(tcm_report_decode(cfg, cfg_len, one_payload, sizeof one_payload, &report) == TCM_OK);
    CHECK(report.count == 1 && report.objects[0].id == 2);
    CHECK(report.objects[0].x == 600 && report.objects[0].y == 1335);

    // App info offsets +32/+34/+36.
    uint8_t app_info[40];
    memset(app_info, 0, sizeof app_info);
    app_info[32] = 1200 & 0xff; app_info[33] = 1200 >> 8;
    app_info[34] = 2670 & 0xff; app_info[35] = 2670 >> 8;
    app_info[36] = 8; app_info[37] = 0;
    uint16_t mx = 0, my = 0, mo = 0;
    CHECK(tcm_v1_parse_app_info(app_info, sizeof app_info, &mx, &my, &mo));
    CHECK(mx == 1200 && my == 2670 && mo == 8);
    CHECK(!tcm_v1_parse_app_info(app_info, 37, &mx, &my, &mo));
}

int main(void)
{
    test_bit_order();
    test_default_config();
    test_report_two_fingers();
    test_report_limits();
    test_message_header();
    test_commands();
    test_v1_config_and_app_info();
    if (failures) {
        printf("%u check(s) failed\n", failures);
        return 1;
    }
    printf("tcm report test: PASS\n");
    return 0;
}
