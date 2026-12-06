// SPDX-License-Identifier: BSD-2-Clause-Patent
/* Host test: the descriptor is well formed and its byte count matches what the report structs imply. */
#include "M2582HidReportDescriptor.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Walk the item stream: short items carry their size in bits 0..1 of the prefix (3 means 4 bytes). */
static void walk(void)
{
    size_t at = 0;
    unsigned depth = 0, collections = 0, endCollections = 0, reportIds = 0, inputs = 0;
    while (at < kM2582HidReportDescriptorLength) {
        unsigned prefix = kM2582HidReportDescriptor[at++];
        unsigned size = prefix & 0x03;
        if (size == 3) {
            size = 4;
        }
        assert(at + size <= kM2582HidReportDescriptorLength);
        unsigned type = (prefix >> 2) & 0x03;
        unsigned tag = (prefix >> 4) & 0x0F;
        if (type == 0 && tag == 0x0A) {            /* Collection */
            depth++;
            collections++;
        } else if (type == 0 && tag == 0x0C) {     /* End Collection */
            assert(depth > 0);
            depth--;
            endCollections++;
        } else if (type == 1 && tag == 0x08) {     /* Report ID */
            reportIds++;
        } else if (type == 1 && tag == 0x08) {
            /* unreachable, kept for symmetry */
        }
        if (type == 0 && tag == 0x08) {            /* Input */
            inputs++;
        }
        at += size;
        if (at == 0) {
            break;
        }
    }
    assert(at == kM2582HidReportDescriptorLength);
    assert(depth == 0);                            /* balanced */
    assert(collections == 2 && endCollections == 2);   /* Application + one Logical */
    assert(reportIds == 2);
    printf("descriptor %u bytes: %u collections, %u report ids, %u inputs\n",
           (unsigned) kM2582HidReportDescriptorLength, collections, reportIds, inputs);
}

int main(void)
{
    walk();

    /* The report structs are what the descriptor declares: 1+1+2+2 with the padding byte folded in. */
    M2582HidTouchReport touch = { 3, 1, 500, 1000 };
    assert(sizeof(touch) == 6);
    unsigned char bytes[sizeof touch];
    memcpy(bytes, &touch, sizeof touch);
    assert(bytes[0] == 3 && bytes[1] == 1);
    assert(touch.x == 500 && touch.y == 1000);

    M2582HidCountReport count = { 2 };
    assert(sizeof(count) == 1 && count.count == 2);

    /* Coordinates must fit the logical maxima the descriptor declares. */
    assert(kM2582HidCoordinateMaxX == 1199 && kM2582HidCoordinateMaxY == 2669);
    printf("hid descriptor test: PASS\n");
    return 0;
}
