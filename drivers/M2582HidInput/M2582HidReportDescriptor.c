// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Touch Screen (Digitizer page 0x0D, usage 0x04), five contacts, one report per contact plus a count
// report. Written out as bytes rather than generated so the exact wire format is reviewable next to the
// structs in the header.
//
// The X/Y logical maximum is the panel's own resolution. The touch controller reports in its own sensor
// units, so whatever fills these reports has to scale from that to this; the scale is the one thing about
// this stack that is still unmeasured (see docs/FEATURES.md §3.2).
#include "M2582HidReportDescriptor.h"

const uint8_t kM2582HidReportDescriptor[] = {
    /* --- touch collection ---------------------------------------------------------------- */
    0x05, 0x0D,                          /* Usage Page (Digitizer)                        */
    0x09, 0x04,                          /* Usage (Touch Screen)                          */
    0xA1, 0x01,                          /* Collection (Application)                      */
    0x85, kM2582HidReportIdCount,        /*   Report ID (2)                               */
    0x09, 0x54,                          /*   Usage (Contact Count)                       */
    0x15, 0x00,                          /*   Logical Minimum (0)                         */
    0x25, kM2582HidMaxContacts,          /*   Logical Maximum (5)                         */
    0x75, 0x08,                          /*   Report Size (8)                             */
    0x95, 0x01,                          /*   Report Count (1)                            */
    0x81, 0x02,                          /*   Input (Data,Var,Abs)                        */

    0x85, kM2582HidReportIdTouch,        /*   Report ID (1)                               */
    0x09, 0x22,                          /*   Usage (Finger)                              */
    0xA1, 0x02,                          /*   Collection (Logical)                        */
    0x09, 0x51,                          /*     Usage (Contact Identifier)                */
    0x15, 0x00,                          /*     Logical Minimum (0)                       */
    0x25, kM2582HidMaxContacts - 1,      /*     Logical Maximum (4)                       */
    0x75, 0x08,                          /*     Report Size (8)                           */
    0x95, 0x01,                          /*     Report Count (1)                          */
    0x81, 0x02,                          /*     Input (Data,Var,Abs)                      */
    0x09, 0x42,                          /*     Usage (Tip Switch)                        */
    0x15, 0x00,                          /*     Logical Minimum (0)                       */
    0x25, 0x01,                          /*     Logical Maximum (1)                       */
    0x75, 0x01,                          /*     Report Size (1)                           */
    0x95, 0x01,                          /*     Report Count (1)                          */
    0x81, 0x02,                          /*     Input (Data,Var,Abs)                      */
    0x75, 0x07,                          /*     Report Size (7) -- pad to a byte          */
    0x95, 0x01,                          /*     Report Count (1)                          */
    0x81, 0x03,                          /*     Input (Const,Var,Abs)                     */
    0x05, 0x01,                          /*     Usage Page (Generic Desktop)              */
    0x09, 0x30,                          /*     Usage (X)                                 */
    0x15, 0x00,                          /*     Logical Minimum (0)                       */
    0x26, 0xAF, 0x04,                    /*     Logical Maximum (1199)                    */
    0x75, 0x10,                          /*     Report Size (16)                          */
    0x95, 0x01,                          /*     Report Count (1)                          */
    0x81, 0x02,                          /*     Input (Data,Var,Abs)                      */
    0x09, 0x31,                          /*     Usage (Y)                                 */
    0x15, 0x00,                          /*     Logical Minimum (0)                       */
    0x26, 0x6D, 0x0A,                    /*     Logical Maximum (2669)                    */
    0x75, 0x10,                          /*     Report Size (16)                          */
    0x95, 0x01,                          /*     Report Count (1)                          */
    0x81, 0x02,                          /*     Input (Data,Var,Abs)                      */
    0xC0,                                /*   End Collection                              */
    0xC0,                                /* End Collection                                */
};

/* 0x26 is a two-byte logical maximum; the constants above are 1199 (0x04AF) and 2669 (0x0A6D). */
_Static_assert(kM2582HidCoordinateMaxX == 1199, "the descriptor above hard-codes 1199");
_Static_assert(kM2582HidCoordinateMaxY == 2669, "the descriptor above hard-codes 2669");
_Static_assert(sizeof(M2582HidTouchReport) == 6, "four fields plus alignment do not match the descriptor");

const uint32_t kM2582HidReportDescriptorLength = sizeof(kM2582HidReportDescriptor);
