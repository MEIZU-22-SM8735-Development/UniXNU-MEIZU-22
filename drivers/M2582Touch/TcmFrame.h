// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// TouchComm (TCM2) touch-report decoding for the Meizu 22's Synaptics controller.
//
// The report is NOT a fixed struct: its layout is the "report config" the host sends with
// SET_TOUCH_REPORT_CONFIG, and the controller answers in exactly that shape, bit-packed. This
// decoder therefore takes the config as input and walks it, which is how the open-source
// synaptics_tcm driver parses the same family of controllers.
//
// Grounded facts:
//
//   * entity codes and the walk (TOUCH_FOREACH_ACTIVE_OBJECT / TOUCH_FOREACH_END, per-entity bit
//     widths, TOUCH_PAD_TO_NEXT_BYTE, TOUCH_NUM_OF_ACTIVE_OBJECTS) come from that driver's
//     synaptics_tcm_touch.c: `syna_tcm_parse_touch_report` and `touch_get_report_data`;
//   * bit order is LSB first inside each byte, fields packed least-significant-bit first across the
//     buffer (`byte_data >>= bit_offset`, then mask the low `data_bits`);
//   * the command bytes were measured in this board's factory module
//     (vendor_dlkm:/lib/modules/synaptics_tcm2_ts.ko): enable report 0x05, disable 0x06, and the
//     controller reports at most eight objects.
//
// The message header that wraps a report is confirmed as well, from the same driver family's
// synaptics_tcm_core.h / synaptics_tcm_core.c:
//
//     struct syna_tcm_message_header {   // MESSAGE_HEADER_SIZE == 4
//         unsigned char marker;          // MESSAGE_MARKER == 0xa5
//         unsigned char code;            // >= REPORT_IDENTIFY (0x10) is a report, else a status
//         unsigned char length[2];       // little endian
//     };
//
// with REPORT_TOUCH = 0x11 and the status codes below. tcm_message_parse implements exactly that.
#ifndef M2582_TCM_FRAME_H
#define M2582_TCM_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TCM_MAX_OBJECTS   8u    // [verified] factory module: cmp ..., #0x8
#define TCM_MESSAGE_HEADER 4u   // [verified] reference driver: MESSAGE_HEADER_SIZE
#define TCM_MESSAGE_MARKER 0xa5u // [verified] reference driver: MESSAGE_MARKER
#define TCM_V1_EOM         0x5au // [verified] TouchComm v1 trailing end-of-message byte
#define TCM_MAX_ENTITIES  64u   // 128-byte config = 64 (code, bits) pairs
#define TCM_MAX_REPORT    256u  // bytes of one report payload

// [verified] command bytes (TouchComm v1)
#define TCM_CMD_IDENTIFY               0x02u
#define TCM_CMD_ENABLE_REPORT          0x05u
#define TCM_CMD_DISABLE_REPORT         0x06u
#define TCM_CMD_GET_APPLICATION_INFO   0x20u
#define TCM_CMD_GET_TOUCH_REPORT_CFG   0x25u

// [verified] report types (code >= TCM_REPORT_IDENTIFY means "this is a report, not a status")
#define TCM_REPORT_IDENTIFY 0x10u
#define TCM_REPORT_TOUCH    0x11u

// [verified] status codes carried in the code byte of a response
#define TCM_STATUS_IDLE                 0x00u
#define TCM_STATUS_OK                   0x01u
#define TCM_STATUS_BUSY                 0x02u
#define TCM_STATUS_CONTINUED_READ       0x03u
#define TCM_STATUS_NOT_EXECUTED        0x0bu
#define TCM_STATUS_RX_OVERFLOW         0x0cu
#define TCM_STATUS_PREVIOUS_PENDING    0x0du
#define TCM_STATUS_NOT_IMPLEMENTED     0x0eu
#define TCM_STATUS_ERROR               0x0fu
#define TCM_STATUS_INVALID             0xffu

// Report-config entity codes, in the order the controller's protocol defines them.
typedef enum {
    TOUCH_END = 0,
    TOUCH_FOREACH_ACTIVE_OBJECT,
    TOUCH_FOREACH_OBJECT,
    TOUCH_FOREACH_END,
    TOUCH_PAD_TO_NEXT_BYTE,
    TOUCH_TIMESTAMP,
    TOUCH_OBJECT_N_INDEX,
    TOUCH_OBJECT_N_CLASSIFICATION,
    TOUCH_OBJECT_N_X_POSITION,
    TOUCH_OBJECT_N_Y_POSITION,
    TOUCH_OBJECT_N_Z,
    TOUCH_OBJECT_N_X_WIDTH,
    TOUCH_OBJECT_N_Y_WIDTH,
    TOUCH_OBJECT_N_TX_POSITION_TIXELS,
    TOUCH_OBJECT_N_RX_POSITION_TIXELS,
    TOUCH_0D_BUTTONS_STATE,
    TOUCH_GESTURE_DOUBLE_TAP,
    TOUCH_FRAME_RATE,
    TOUCH_POWER_IM,
    TOUCH_CID_IM,
    TOUCH_RAIL_IM,
    TOUCH_CID_VARIANCE_IM,
    TOUCH_NSM_FREQUENCY,
    TOUCH_NSM_STATE,
    TOUCH_NUM_OF_ACTIVE_OBJECTS,
} TcmEntityCode;

typedef struct {
    uint8_t  code;   // TcmEntityCode
    uint8_t  bits;   // width of this entity, 1..32
} TcmEntity;

typedef struct {
    int32_t  x;
    int32_t  y;
    uint8_t  id;
    uint8_t  classification;
    bool     present;
} TcmObject;

typedef struct {
    uint8_t   count;            // objects decoded
    uint8_t   active_objects;   // what TOUCH_NUM_OF_ACTIVE_OBJECTS reported, if the config has it
    bool      has_active_count;
    bool      truncated;        // the report ended before the config did
    TcmObject objects[TCM_MAX_OBJECTS];
} TcmReport;

typedef enum {
    TCM_OK = 0,
    TCM_BAD_CONFIG,      // malformed config list
    TCM_BAD_ARGUMENT,
    TCM_BAD_MARKER,      // the header's marker byte is not 0xa5
    TCM_SHORT_MESSAGE,   // fewer bytes than a header, or fewer than it declares
    TCM_PAYLOAD_TOO_LARGE,
    TCM_BAD_STATUS,      // a response whose status is not OK/IDLE
} TcmResult;

// One parsed message: the 4-byte header plus the payload that follows it.
typedef struct {
    uint8_t        code;          // report type or status code
    bool           is_report;     // code >= TCM_REPORT_IDENTIFY
    uint16_t       length;        // declared payload length
    const uint8_t *payload;       // inside the caller's buffer
} TcmMessage;

// Parse a message header, exactly as synaptics_tcm_read_message does: the marker must be 0xa5, the
// length is little endian, and the payload that follows must be present in the buffer.
TcmResult tcm_message_parse(const uint8_t *buffer, size_t length, TcmMessage *message);

// Decode one report payload according to `config` (a list of TcmEntity, in report order).
// `objects` receives up to `max_objects` decoded fingers. The walk follows the reference driver:
//   END stops; FOREACH_ACTIVE_OBJECT/FOREACH_END repeat their body per active object (bounded by the
//   reported count when there is one, by the payload otherwise, and always by TCM_MAX_OBJECTS);
//   PAD_TO_NEXT_BYTE aligns the bit offset to a byte; every other entity consumes its width.
// Reading past the payload is not an error: the remaining fields are simply absent, and `truncated`
// records that.
TcmResult tcm_report_decode(const TcmEntity *config, size_t config_length,
                            const uint8_t *payload, size_t payload_bytes,
                            TcmReport *report);

// Read `bits` (1..32) starting at `bit_offset`, LSB first within each byte, exactly as the
// reference driver's touch_get_report_data. Returns false when the field lies beyond `bytes`.
bool tcm_read_bits(const uint8_t *payload, size_t bytes, size_t bit_offset, uint8_t bits,
                   uint32_t *value);

// A report config that asks for what a digitizer needs: the active-object count, then per object the
// index, classification and both coordinates. Returns the number of entities written, or 0 when the
// buffer cannot hold it.
size_t tcm_default_report_config(TcmEntity *config, size_t capacity);

uint8_t tcm_command_enable_report(void);
uint8_t tcm_command_disable_report(void);

// Parse a TouchComm v1 GET_TOUCH_REPORT_CONFIG (0x25) payload (array of (code, bits) byte pairs)
// into TcmEntity entries. Terminates on TOUCH_END or payload end.
bool tcm_parse_v1_config(const uint8_t *payload, size_t payload_bytes,
                         TcmEntity *config, size_t capacity, size_t *out_length);

// Parse a TouchComm v1 GET_APPLICATION_INFO (0x20) payload for sensor bounds (offsets +32/+34/+36).
bool tcm_v1_parse_app_info(const uint8_t *payload, size_t payload_bytes,
                           uint16_t *max_x, uint16_t *max_y, uint16_t *max_objects);

#endif
