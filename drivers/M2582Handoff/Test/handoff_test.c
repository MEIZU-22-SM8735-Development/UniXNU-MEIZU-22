/* SPDX-License-Identifier: MIT */
/*
 * Host test for the firmware -> kernel handoff page (drivers/M2582Handoff/M2582Handoff.h).
 *
 * The page is the only contract between the firmware that owns SPI4/PMIC and the kernel that
 * consumes touch samples and battery state, so every boundary it relies on is exercised here:
 * a sealed page validates, and a page that is half written, of another version, of another
 * magic, truncated past its ring, or corrupted anywhere fails closed.
 */
#include "M2582Handoff.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void
seal(struct m2582_handoff_page *page)
{
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page));
}

static void
fill(struct m2582_handoff_page *page)
{
	memset(page, 0, sizeof(*page));
	page->seq = 2;
	page->touch_head = 3;
	for (unsigned i = 0; i < M2582_TOUCH_RING; i++) {
		page->touch[i].timestamp_us = 1000u + i;
		page->touch[i].points = 1;
		page->touch[i].point[0].x = (int16_t)(100 + i);
		page->touch[i].point[0].y = (int16_t)(200 + i);
		page->touch[i].point[0].pressure = 64;
		page->touch[i].point[0].flags = 1;
	}
	page->battery.voltage_uv = 4200000;
	page->battery.current_ua = -120000;
	page->battery.soc_pct = 73;
	page->battery.temp_deci_c = 291;
	page->battery.charger_online = 1;
	page->battery.status = 1;
	page->battery.present = 1;
}

int
main(void)
{
	struct m2582_handoff_page *page = malloc(sizeof(*page));
	assert(page);

	/* The page must fit one 4 KiB firmware allocation. */
	assert(sizeof(*page) <= M2582_HANDOFF_PAGE_BYTES);
	printf("PASS: page is %zu bytes, within the %u-byte region\n", sizeof(*page),
	       (unsigned)M2582_HANDOFF_PAGE_BYTES);

	/* A sealed page validates and its content survives. */
	fill(page);
	seal(page);
	assert(page->magic == M2582_HANDOFF_MAGIC);
	assert(page->version == M2582_HANDOFF_VERSION);
	assert(!(page->seq & 1u));
	assert(page->touch[5].point[0].x == 105 && page->battery.soc_pct == 73);
	puts("PASS: a sealed page validates and keeps its samples");

	/* A producer that is mid-write (odd seq) must be rejected, not read. */
	fill(page);
	seal(page);
	page->seq |= 1u;
	assert(!m2582_handoff_validate(page));
	page->seq &= ~1u;
	assert(m2582_handoff_validate(page));
	puts("PASS: an odd sequence number fails closed");

	/* Any single-byte corruption inside the covered range is caught by the CRC. */
	fill(page);
	seal(page);
	const size_t first = offsetof(struct m2582_handoff_page, touch_head);
	for (size_t at = first; at < sizeof(*page); at += 97) {
		unsigned char saved = ((unsigned char *)page)[at];
		((unsigned char *)page)[at] ^= 0x01;
		assert(!m2582_handoff_validate(page));
		((unsigned char *)page)[at] = saved;
		assert(m2582_handoff_validate(page));
	}
	puts("PASS: corruption anywhere in the covered range is rejected");

	/* Wrong magic, wrong version, and a head outside the ring are each refused. */
	fill(page); seal(page); page->magic ^= 1u; assert(!m2582_handoff_validate(page));
	fill(page); seal(page); page->version = M2582_HANDOFF_VERSION + 1u; assert(!m2582_handoff_validate(page));
	fill(page); seal(page); page->touch_head = M2582_TOUCH_RING; assert(!m2582_handoff_validate(page));
	puts("PASS: magic, version and ring bounds are enforced");

	/* A null page is refused rather than dereferenced. */
	assert(!m2582_handoff_validate(NULL));
	puts("PASS: a missing page is refused");

	/* Sealing normalises the sequence and the firmware may seal repeatedly (ring wrap). */
	fill(page);
	page->seq = 7;                    /* leave the odd value a producer would write */
	m2582_handoff_seal(page);
	assert(!(page->seq & 1u) && m2582_handoff_validate(page));
	page->touch_head = 0;             /* wrapped to the start of the ring */
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page));
	puts("PASS: sealing after a wrap keeps the page valid");

	/* The battery block stays inside the page and is covered by the CRC. */
	fill(page);
	seal(page);
	const size_t battery_at = offsetof(struct m2582_handoff_page, battery);
	const size_t battery_end = battery_at + sizeof(page->battery);
	assert(battery_end <= sizeof(*page));            /* tail alignment padding is allowed */
	assert(m2582_handoff_crc_bytes() ==
	       battery_end - offsetof(struct m2582_handoff_page, touch_head));
	page->battery.soc_pct = 12;
	assert(!m2582_handoff_validate(page));   /* changed without re-sealing */
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page) && page->battery.soc_pct == 12);
	puts("PASS: the battery block is inside the covered range");

	free(page);
	return 0;
}
