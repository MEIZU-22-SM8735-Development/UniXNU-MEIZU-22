/* SPDX-License-Identifier: MIT */
#ifndef QCOM_USB_KDP_H
#define QCOM_USB_KDP_H

#include "../include/QcomXnuUsbDebug.h"
#include "QcomUsbControl.h"

/* Keep the sampled Ethernet frame intact. The magic and CRC let the host
 * distinguish frames from console messages on the same CDC-ACM endpoint. */
#define QUD_KDP_HEADER_BYTES 10u
static const uint8_t qud_kdp_magic[] = {0, 'K', 'D', 'P'};

struct qud_kdp_reader {
    unsigned int used;
    unsigned int packet_bytes;
    uint8_t bytes[QUD_KDP_HEADER_BYTES + QCOM_USB_KDP_MAX_PACKET];
};

static inline uint16_t qud_kdp_be16(const uint8_t *bytes)
{
    return (uint16_t)((unsigned int)bytes[0] << 8 | bytes[1]);
}

static inline int qud_kdp_input_valid(const uint8_t *packet, size_t size)
{
    const unsigned int headers = 14u + 20u + 8u;
    /* kdp_poll() trusts the UDP length. Only the bridge's complete IPv4 UDP
     * datagrams may enter the packet buffer. */
    return size >= headers + 8u && qud_kdp_be16(packet + 12) == 0x0800u &&
           packet[14] == 0x45u && (qud_kdp_be16(packet + 20) & 0xbfffu) == 0 &&
           packet[23] == 17u && qud_kdp_be16(packet + 16) == size - 14u &&
           qud_kdp_be16(packet + 36) == 41139u &&
           qud_kdp_be16(packet + 38) == size - 34u &&
           (unsigned int)(packet[44] | packet[45] << 8) == size - headers;
}

static inline void qud_kdp_write_header(uint8_t *header, const void *packet,
                                        unsigned int size)
{
    uint32_t crc = sxnu_control_crc32(packet, size);

    for (unsigned int i = 0; i < sizeof(qud_kdp_magic); ++i) header[i] = qud_kdp_magic[i];
    header[4] = (uint8_t)size;
    header[5] = (uint8_t)(size >> 8);
    for (unsigned int i = 0; i < 4; ++i) header[6 + i] = (uint8_t)(crc >> (8u * i));
}

/* Return frame length on success, zero for more input, or -1 for a dropped frame. */
static inline int qud_kdp_read_byte(struct qud_kdp_reader *reader, uint8_t byte)
{
    if (reader->used < sizeof(qud_kdp_magic)) {
        if (byte == qud_kdp_magic[reader->used]) ++reader->used;
        else reader->used = byte == qud_kdp_magic[0];
        return 0;
    }
    reader->bytes[reader->used++] = byte;
    if (reader->used == 6u) {
        reader->packet_bytes = (unsigned int)(reader->bytes[4] | reader->bytes[5] << 8);
        if (reader->packet_bytes < 14u || reader->packet_bytes > QCOM_USB_KDP_MAX_PACKET) {
            reader->used = byte == qud_kdp_magic[0];
            return -1;
        }
    }
    if (reader->used < QUD_KDP_HEADER_BYTES ||
        reader->used != QUD_KDP_HEADER_BYTES + reader->packet_bytes) return 0;

    uint32_t crc = 0;
    for (unsigned int i = 0; i < 4; ++i) crc |= (uint32_t)reader->bytes[6 + i] << (8u * i);
    reader->used = 0;
    const uint8_t *packet = reader->bytes + QUD_KDP_HEADER_BYTES;
    if (sxnu_control_crc32(packet, reader->packet_bytes) != crc ||
        !qud_kdp_input_valid(packet, reader->packet_bytes)) return -1;
    return (int)reader->packet_bytes;
}

#endif
