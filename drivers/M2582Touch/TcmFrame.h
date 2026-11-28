// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// TouchComm (TCM2) frame validation and touch-report decoding for the Meizu 22's Synaptics
// controller. Plain C: no allocation, no hardware access, so the host test drives it directly.
//
// What is verified against the factory module (vendor_dlkm.img:/lib/modules/synaptics_tcm2_ts.ko):
//
//   * command bytes: TCM_CMD_ENABLE_REPORT = 0x05, TCM_CMD_DISABLE_REPORT = 0x06
//     (syna_tcm_enable_report disassembles to `mov w8, #0x5` then `cinc ..., eq`)
//   * the controller reports at most eight touch objects (syna_tcm_get_touch_data compares against 8)
//
// What is PENDING: the framing (marker bytes, length prefix width, checksum coverage) and the
// binary layout of a touch report. Those are not in the module's strings and were not recovered by
// disassembly yet. They are therefore isolated in one place below -- TCM_* constants and the object
// table layout -- with this note, so a wrong guess cannot be mistaken for a measurement. The
// validation and clamping logic around them is independent of the exact layout and is what the tests
// exercise.
#ifndef M2582_TCM_FRAME_H
#define M2582_TCM_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// A response is one status byte plus a length and a payload; TCM2 caps the payload at 2 KiB in the
// factory driver's buffers. Keep the bound here: the decoder must never read past what the SPI
// transfer produced.
#define TCM_MAX_PAYLOAD 2048u
#define TCM_MAX_OBJECTS 8u

// [verified] command bytes
#define TCM_CMD_ENABLE_REPORT  0x05u
#define TCM_CMD_DISABLE_REPORT 0x06u

// Response status bytes. [pending] only 0x00/0x01 are used by the validation logic as "not an
// error" / "ok"; the rest are treated as errors and surfaced with their value.
#define TCM_STATUS_OK      0x00u
#define TCM_STATUS_COMPLETE 0x01u

typedef struct {
    uint8_t  code;                 // report code the controller answered with
    uint8_t  status;               // TCM status byte
    uint16_t length;               // declared payload length
    const uint8_t *payload;        // payload inside the caller's buffer
} TcmFrame;

typedef enum {
    TCM_OK = 0,
    TCM_SHORT_BUFFER,      // fewer bytes than a header needs
    TCM_LENGTH_OVERFLOW,   // declared payload length exceeds the transport length
    TCM_PAYLOAD_TOO_LARGE, // declared payload length exceeds TCM_MAX_PAYLOAD
    TCM_BAD_STATUS,        // status byte is not a success value
} TcmResult;

// Parse the header of one response. `buffer` is the bytes the SPI transfer read; `length` is how many
// are valid. The frame's payload points into `buffer`, so the caller keeps it alive.
TcmResult tcm_frame_parse(const uint8_t *buffer, size_t length, TcmFrame *frame);

// One touch object as the report carries it, after the layout has been applied.
typedef struct {
    int32_t  x;
    int32_t  y;
    uint8_t  id;
    uint8_t  pressure;
    uint8_t  state;   // 0 up, 1 down, 2 move: the enum the HID glue publishes
} TcmTouch;

typedef struct {
    uint8_t  count;                       // objects present, clamped to TCM_MAX_OBJECTS
    uint8_t  reported_count;              // what the report claimed, before clamping
    bool     clamped;
    TcmTouch touches[TCM_MAX_OBJECTS];
} TcmTouchReport;

// Decode a touch report payload. [pending] the object table layout is not confirmed yet: the offsets
// live in TcmFrame.c next to the constants, so correcting them is a one-place change and the tests
// that check clamping and bounds keep their meaning.
TcmResult tcm_touch_decode(const TcmFrame *frame, TcmTouchReport *report);

// The register values a caller writes to begin/end streaming; small helper so the command bytes are
// not repeated at the call site.
uint8_t tcm_command_enable_report(void);
uint8_t tcm_command_disable_report(void);

#endif
