/* SPDX-License-Identifier: MIT */
/*
 * Host test for the firmware -> kernel handoff page (drivers/M2582Handoff/M2582Handoff.h).
 *
 * The page is the only contract between the firmware that owns SPI4/PMIC and the kernel that
 * consumes touch samples and battery state, so every boundary it relies on is exercised here:
 * a sealed page validates, and a page that is half written, of another version, of another
 * magic, truncated past its ring, or corrupted anywhere fails closed.
 */
/* assert() is the whole test: a build that defines NDEBUG (a release build, or CI with
 * -DNDEBUG) would silently pass every check below, so it is explicitly kept alive here. */
#undef NDEBUG
#include <assert.h>
#include "M2582Handoff.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void
seal(struct m2582_handoff_page *page)
{
	m2582_handoff_begin(page);
	assert(!m2582_handoff_validate(page));      /* odd while the producer writes */
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page));
	assert(!(page->seq & 1u));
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
	page->thermal.cpu_deci_c = 412;
	page->thermal.gpu_deci_c = 398;
	page->thermal.battery_deci_c = 291;
	page->thermal.charger_deci_c = 305;
	page->thermal.valid_mask = M2582_THERMAL_CPU | M2582_THERMAL_BATTERY;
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
	assert(page->thermal.cpu_deci_c == 412 && page->thermal.valid_mask ==
	       (M2582_THERMAL_CPU | M2582_THERMAL_BATTERY));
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
	for (size_t at = first; at < first + m2582_handoff_crc_bytes(); at++) {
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

	/* Bytes after the covered range are padding: changing them must not matter. */
	fill(page); seal(page);
	for (size_t at = offsetof(struct m2582_handoff_page, touch_head) + m2582_handoff_crc_bytes();
	     at < sizeof(*page); at++) {
		((unsigned char *)page)[at] ^= 0xa5;
		assert(m2582_handoff_validate(page));
	}
	puts("PASS: alignment padding sits outside the covered range");

	/* A producer that begins (odd seq) invalidates the page until it seals again. */
	fill(page); seal(page);
	m2582_handoff_begin(page);
	assert(!m2582_handoff_validate(page));
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page));
	puts("PASS: begin marks the page in flight and seal closes it");

	/* A sample claiming more points than the array holds is refused, not read. */
	fill(page); seal(page);
	page->touch[7].points = M2582_TOUCH_POINTS + 1;
	m2582_handoff_begin(page);
	m2582_handoff_seal(page);                    /* CRC is correct, the count is not */
	assert(!m2582_handoff_validate(page));
	puts("PASS: a sample count above the ring capacity is refused");

	/* A null page is refused rather than dereferenced. */
	assert(!m2582_handoff_validate(NULL));
	puts("PASS: a missing page is refused");

	/* Sealing normalises the sequence and the firmware may seal repeatedly (ring wrap). */
	fill(page);
	m2582_handoff_begin(page);
	m2582_handoff_seal(page);
	assert(!(page->seq & 1u) && m2582_handoff_validate(page));
	page->touch_head = 0;             /* wrapped to the start of the ring */
	m2582_handoff_begin(page);
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page));
	puts("PASS: sealing after a wrap keeps the page valid");

	/* The battery and thermal blocks stay inside the page and are covered by the CRC. */
	fill(page);
	seal(page);
	const size_t battery_at = offsetof(struct m2582_handoff_page, battery);
	const size_t battery_end = battery_at + sizeof(page->battery);
	const size_t thermal_at = offsetof(struct m2582_handoff_page, thermal);
	const size_t thermal_end = thermal_at + sizeof(page->thermal);
	assert(battery_end <= sizeof(*page));            /* tail alignment padding is allowed */
	assert(thermal_end <= sizeof(*page));
	assert(m2582_handoff_crc_bytes() ==
	       thermal_end - offsetof(struct m2582_handoff_page, touch_head));
	page->battery.soc_pct = 12;
	assert(!m2582_handoff_validate(page));   /* changed without re-sealing */
	m2582_handoff_begin(page);
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page) && page->battery.soc_pct == 12);
	/* A temperature written into the covered range is equally protected. */
	page->thermal.gpu_deci_c = 777;
	assert(!m2582_handoff_validate(page));
	m2582_handoff_begin(page);
	m2582_handoff_seal(page);
	assert(m2582_handoff_validate(page) && page->thermal.gpu_deci_c == 777);
	puts("PASS: the battery and thermal blocks are inside the covered range");

	/* A v1 page (the previous layout) must not be read as v2: the version is checked on its own,
	 * with a CRC that is otherwise correct, so this cannot pass by accident on a checksum mismatch
	 * (seal() stamps the current version, which is why the page is sealed first and the version
	 * changed afterwards). */
	fill(page);
	seal(page);
	page->version = 1u;
	page->crc32 = m2582_handoff_crc32(
	    (const uint8_t *)page + offsetof(struct m2582_handoff_page, touch_head),
	    m2582_handoff_crc_bytes());
	m2582_handoff_barrier();
	assert(!m2582_handoff_validate(page));
	puts("PASS: a page of another version fails closed");

	free(page);
	return 0;
}
