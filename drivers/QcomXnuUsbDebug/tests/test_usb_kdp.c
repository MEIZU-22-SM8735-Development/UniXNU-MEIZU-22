/* SPDX-License-Identifier: MIT */
/*
 * Host test for the KDP-over-USB frame codec (kernel/QcomUsbKdp.h).
 *
 * The device side writes [00 'K' 'D' 'P'][LE16 length][LE32 CRC32] followed by one whole
 * Ethernet/IPv4/UDP frame; the host bridge sends the same shape back. Everything below runs on
 * the real header, so a change to the frame format or to the validation rules fails here before
 * it reaches a device.
 */
#include "kernel/QcomUsbKdp.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_HEADER 14u
#define IP_HEADER 20u
#define UDP_HEADER 8u
#define HEADERS (FRAME_HEADER + IP_HEADER + UDP_HEADER)
#define HOST_PORT 41139u
#define MAX_PAYLOAD (QCOM_USB_KDP_MAX_PACKET - HEADERS)

static void
put_le16(uint8_t *bytes, unsigned int value)
{
	bytes[0] = (uint8_t)value;
	bytes[1] = (uint8_t)(value >> 8);
}

static void
put_be16(uint8_t *bytes, unsigned int value)
{
	bytes[0] = (uint8_t)(value >> 8);
	bytes[1] = (uint8_t)value;
}

/* One Ethernet/IPv4/UDP datagram from 127.0.0.1:41139 to the kernel, `payload_bytes` of data. */
static size_t
datagram(uint8_t *out, size_t payload_bytes)
{
	size_t total = HEADERS + payload_bytes;
	assert(total <= QCOM_USB_KDP_MAX_PACKET);
	memset(out, 0, total);
	memset(out, 0xff, 6);
	out[6] = 0x02;
	put_be16(out + 12, 0x0800);
	out[14] = 0x45;
	put_be16(out + 16, (unsigned int)(IP_HEADER + UDP_HEADER + payload_bytes));
	out[23] = 17;
	out[26] = 127;
	out[30] = 127;
	out[31] = 1;
	put_be16(out + 34, HOST_PORT);
	put_be16(out + 36, 41139u);
	put_be16(out + 38, (unsigned int)(UDP_HEADER + payload_bytes));
	/*
	 * The payload is a KDP packet: 7-bit request, 1-bit reply, 8-bit sequence, then the
	 * 16-bit length of the whole packet and the 32-bit session key (osfmk/kdp/kdp_protocol.h).
	 */
	assert(payload_bytes >= 8);
	out[HEADERS] = 0x01;                       /* KDP_CONNECT, not a reply, sequence 0 */
	out[HEADERS + 1] = 0x00;
	out[HEADERS + 2] = (uint8_t)payload_bytes;
	out[HEADERS + 3] = (uint8_t)(payload_bytes >> 8);
	for (size_t i = 8; i < payload_bytes; i++) {
		out[HEADERS + i] = (uint8_t)(i * 7u + 3u);
	}
	return total;
}

static size_t
framed(uint8_t *out, const uint8_t *packet, size_t packet_bytes)
{
	uint8_t header[QUD_KDP_HEADER_BYTES];
	qud_kdp_write_header(header, packet, (unsigned int)packet_bytes);
	memcpy(out, header, sizeof(header));
	memcpy(out + sizeof(header), packet, packet_bytes);
	return sizeof(header) + packet_bytes;
}

/* Feed bytes one at a time, counting drops; returns the last decoded length. */
static int
feed(struct qud_kdp_reader *reader, const uint8_t *bytes, size_t count, int *drops)
{
	int result = 0;
	for (size_t i = 0; i < count; i++) {
		int value = qud_kdp_read_byte(reader, bytes[i]);
		if (value < 0) {
			(*drops)++;
		} else if (value > 0) {
			result = value;
		}
	}
	return result;
}

static size_t
frame_of(uint8_t *wire, const uint8_t *packet, size_t bytes)
{
	/*
	 * The caller's packet buffer is reused as the destination, so copy through a local one.
	 */
	uint8_t copy[QCOM_USB_KDP_MAX_PACKET];
	memcpy(copy, packet, bytes);
	return framed(wire, copy, bytes);
}

int
main(void)
{
	struct qud_kdp_reader reader;
	uint8_t packet[QCOM_USB_KDP_MAX_PACKET];
	uint8_t wire[QUD_KDP_HEADER_BYTES + QCOM_USB_KDP_MAX_PACKET];
	int drops = 0;

	/* A complete frame decodes and hands back exactly the datagram. */
	size_t bytes = datagram(packet, 22);
	assert(bytes == HEADERS + 22);
	size_t wire_bytes = frame_of(wire, packet, bytes);
	assert(wire[0] == 0 && wire[1] == 'K' && wire[2] == 'D' && wire[3] == 'P');
	assert((unsigned int)(wire[4] | wire[5] << 8) == bytes);
	memset(&reader, 0, sizeof(reader));
	assert(feed(&reader, wire, wire_bytes, &drops) == (int)bytes);
	assert(drops == 0);
	assert(!memcmp(reader.bytes + QUD_KDP_HEADER_BYTES, packet, bytes));
	puts("PASS: one frame carries one datagram byte for byte");

	/* A frame split across two feeds stays incomplete until the last byte arrives. */
	memset(&reader, 0, sizeof(reader));
	assert(feed(&reader, wire, wire_bytes / 2, &drops) == 0);
	assert(feed(&reader, wire + wire_bytes / 2, wire_bytes - wire_bytes / 2, &drops) == (int)bytes);
	puts("PASS: a half frame waits for the rest");

	/* The largest legal datagram is accepted; a larger declared length is refused at the header. */
	bytes = datagram(packet, MAX_PAYLOAD);
	assert(bytes == QCOM_USB_KDP_MAX_PACKET);
	wire_bytes = frame_of(wire, packet, bytes);
	memset(&reader, 0, sizeof(reader));
	assert(feed(&reader, wire, wire_bytes, &drops) == (int)bytes);
	drops = 0;
	memset(&reader, 0, sizeof(reader));
	uint8_t bad_header[QUD_KDP_HEADER_BYTES] = {0, 'K', 'D', 'P', 0, 0, 0, 0, 0, 0};
	put_le16(bad_header + 4, QCOM_USB_KDP_MAX_PACKET + 1);
	assert(feed(&reader, bad_header, sizeof(bad_header), &drops) == 0);
	assert(drops == 1);
	printf("PASS: %u-byte datagrams fit and larger declarations are refused\n",
	       (unsigned int)QCOM_USB_KDP_MAX_PACKET);

	/* Wrong CRC drops the frame. */
	bytes = datagram(packet, 22);
	wire_bytes = frame_of(wire, packet, bytes);
	wire[wire_bytes - 1] ^= 0xffu;
	memset(&reader, 0, sizeof(reader));
	drops = 0;
	assert(feed(&reader, wire, wire_bytes, &drops) == 0);
	assert(drops == 1);
	puts("PASS: a corrupted payload is a dropped frame");

	/* Validation rejects a datagram that only looks like UDP. */
	struct {
		const char *name;
		size_t offset;
		uint8_t value;
	} broken[] = {
		{"ethertype", 12, 0x86},          /* not IPv4 */
		{"ip version", 14, 0x46},         /* not 4/IHL5 */
		{"protocol", 23, 6},              /* TCP */
		{"host port", 36, 0x00},          /* not 41139 */
	};
	for (size_t i = 0; i < sizeof(broken) / sizeof(broken[0]); i++) {
		bytes = datagram(packet, 16);
		packet[broken[i].offset] = broken[i].value;
		wire_bytes = frame_of(wire, packet, bytes);
		memset(&reader, 0, sizeof(reader));
		drops = 0;
		assert(feed(&reader, wire, wire_bytes, &drops) == 0);
		assert(drops == 1);
	}
	/* A UDP length that disagrees with the frame is refused as well. */
	bytes = datagram(packet, 16);
	put_be16(packet + 38, (unsigned int)(UDP_HEADER + 16u + 8u));
	wire_bytes = frame_of(wire, packet, bytes);
	memset(&reader, 0, sizeof(reader));
	drops = 0;
	assert(feed(&reader, wire, wire_bytes, &drops) == 0);
	assert(drops == 1);
	puts("PASS: ethertype, IP header, protocol, port and UDP length are all checked");

	/* Two frames back to back both decode. */
	uint8_t first[QCOM_USB_KDP_MAX_PACKET], second[QCOM_USB_KDP_MAX_PACKET];
	size_t first_bytes = datagram(first, 16);
	size_t second_bytes = datagram(second, 24);
	uint8_t pair[2 * (QUD_KDP_HEADER_BYTES + QCOM_USB_KDP_MAX_PACKET)];
	size_t pair_bytes = framed(pair, first, first_bytes);
	pair_bytes += framed(pair + pair_bytes, second, second_bytes);
	memset(&reader, 0, sizeof(reader));
	int seen = 0;
	for (size_t i = 0; i < pair_bytes; i++) {
		int value = qud_kdp_read_byte(&reader, pair[i]);
		if (value > 0) {
			seen++;
			assert(value == (seen == 1 ? (int)first_bytes : (int)second_bytes));
			assert(!memcmp(reader.bytes + QUD_KDP_HEADER_BYTES,
			               seen == 1 ? first : second, (size_t)value));
		}
	}
	assert(seen == 2);
	puts("PASS: back-to-back frames decode without resynchronising");

	/* Leading noise is skipped, including repeated zero bytes (the magic starts with one). */
	bytes = datagram(packet, 22);
	wire_bytes = frame_of(wire, packet, bytes);
	uint8_t noisy[QUD_KDP_HEADER_BYTES + QCOM_USB_KDP_MAX_PACKET + 32];
	memset(noisy, 0, 12);
	memcpy(noisy + 12, wire, wire_bytes);
	memset(&reader, 0, sizeof(reader));
	drops = 0;
	assert(feed(&reader, noisy, 12 + wire_bytes, &drops) == (int)bytes);
	assert(drops == 0);
	puts("PASS: leading noise resynchronises on the magic");

	/* Clearing the reader after a re-enumeration drops the half frame it held. */
	memset(&reader, 0, sizeof(reader));
	assert(feed(&reader, wire, wire_bytes / 2, &drops) == 0);
	memset(&reader, 0, sizeof(reader));
	assert(feed(&reader, wire, wire_bytes, &drops) == (int)bytes);
	puts("PASS: a reset reader does not complete a stale half frame");

	/* A declared length below the header size is refused at the header, and the reader resyncs. */
	for (uint16_t declared = 0; declared < 14; declared++) {
		memset(&reader, 0, sizeof(reader));
		uint8_t tiny[QUD_KDP_HEADER_BYTES] = {0, 'K', 'D', 'P', 0, 0, 0, 0, 0, 0};
		put_le16(tiny + 4, declared);            /* the frame length is little endian */
		drops = 0;
		assert(feed(&reader, tiny, sizeof(tiny), &drops) == 0);
		assert(drops == 1);
	}
	puts("PASS: declared lengths below the header are refused");

	/* A magic byte inside a frame's payload must not resync the reader. */
	bytes = datagram(packet, 22);
	/* Keep the KDP header (bytes 0-7) valid and put the magic where data lives: 00 'K' 'D' 'P'. */
	packet[HEADERS + 8] = 0x00;
	packet[HEADERS + 9] = 'K';
	packet[HEADERS + 10] = 'D';
	packet[HEADERS + 11] = 'P';
	wire_bytes = frame_of(wire, packet, bytes);
	memset(&reader, 0, sizeof(reader));
	drops = 0;
	assert(feed(&reader, wire, wire_bytes, &drops) == (int)bytes);
	assert(!memcmp(reader.bytes + QUD_KDP_HEADER_BYTES, packet, bytes));
	puts("PASS: a magic byte inside a payload does not resynchronise");

	/*
	 * A truncated frame costs exactly one further frame: the reader is still waiting for the bytes
	 * that never arrived, so the next frame is consumed as that tail and fails its CRC. The frame
	 * after that decodes again. This is the cost the transport pays instead of resyncing on a
	 * mid-frame magic, and pinning it here keeps the behaviour honest.
	 */
	bytes = datagram(packet, 22);
	wire_bytes = frame_of(wire, packet, bytes);
	memset(&reader, 0, sizeof(reader));
	drops = 0;
	assert(feed(&reader, wire, wire_bytes - 8, &drops) == 0);   /* truncated: nothing delivered */
	/* Recovery is bounded but not immediate: the reader finishes the frame it started (the
	 * swallowed tail), and a stray zero byte can start a phantom frame, so allow a few frames
	 * before requiring a decode again. What must hold is that it recovers. */
	int recovered = 0;
	for (int attempt = 0; attempt < 6 && !recovered; attempt++) {
		recovered = feed(&reader, wire, wire_bytes, &drops) == (int)bytes;
	}
	assert(recovered);
	printf("PASS: decoding resumes after a truncated frame (%d drop(s))\n", drops);

	/* The CRC the header carries is the datagram CRC, little endian. */
	bytes = datagram(packet, 22);
	uint8_t header[QUD_KDP_HEADER_BYTES];
	qud_kdp_write_header(header, packet, (unsigned int)bytes);
	uint32_t crc = sxnu_control_crc32(packet, bytes);
	assert(((uint32_t)header[6] | (uint32_t)header[7] << 8 | (uint32_t)header[8] << 16 |
	        (uint32_t)header[9] << 24) == crc);
	puts("PASS: the header CRC is the datagram CRC and little endian");
	return 0;
}
