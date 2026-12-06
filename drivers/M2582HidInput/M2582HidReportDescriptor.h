// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// The HID report descriptor this board's touch screen presents, and the byte layout that goes with it.
//
// Why a descriptor at all: iOS 27's IOHIDFamily parses input through this chain --
//
//   IOHIDDevice  ->  IOHIDInterface  ->  IOHIDEventDriver  ->  IOHIDEventService  ->  backboardd
//
// and IOHIDEventDriver matches on IOProviderClass = IOHIDInterface with the digitizer usage page. So a
// device that publishes a correct Touch Screen descriptor gets Apple's own event driver for free, which
// is why this does not need to know anything about IOHIDFamily's internal layout -- unlike the sheng
// port's arm64/iOS 17 approach, which patched IOHIDDevice's virtual table by its iPadOS 17 offsets.
//
// Five fingers, each with its own report: a finger only has to be described while it is down, and a
// per-finger report id keeps the wire format one struct per contact, which is what the touch transport
// already produces.
#ifndef M2582_HID_REPORT_DESCRIPTOR_H
#define M2582_HID_REPORT_DESCRIPTOR_H

#include <stdint.h>

enum {
    kM2582HidReportIdTouch = 1,      // one contact
    kM2582HidReportIdCount = 2,      // how many contacts are down
    kM2582HidMaxContacts = 5,
    kM2582HidCoordinateMaxX = 1199,  // panel is 1200x2670; see the note in the .c about the sensor scale
    kM2582HidCoordinateMaxY = 2669,
};

// Report payloads. The descriptor below declares exactly these fields, in this order.
typedef struct {
    uint8_t contactId;   // 0 .. kM2582HidMaxContacts-1
    uint8_t tipSwitch;   // 1 while the finger is down
    uint16_t x;
    uint16_t y;
} M2582HidTouchReport;

typedef struct {
    uint8_t count;       // 0 .. kM2582HidMaxContacts
} M2582HidCountReport;

#ifdef __cplusplus
extern "C" {
#endif
extern const uint8_t kM2582HidReportDescriptor[];
extern const uint32_t kM2582HidReportDescriptorLength;
#ifdef __cplusplus
}
#endif

#endif /* M2582_HID_REPORT_DESCRIPTOR_H */
