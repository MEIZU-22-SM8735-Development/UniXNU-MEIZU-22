/* SPDX-License-Identifier: MIT
 * Framebuffer text console for the boot phase that has no display driver.
 */
#ifndef QCOM_USB_SCREEN_H_
#define QCOM_USB_SCREEN_H_

#include <stddef.h>
#include <stdint.h>

/* Draws on the boot framebuffer handed over in boot_args.Video (PE_state.video).
 *
 * This exists because the USB console cannot report anything until the host has opened the
 * port, and because everything printed before the kernel's own console comes up has nowhere
 * to go. XNU's video console still paints this surface from the top-left even in text mode,
 * so this console owns the lower half of the panel and one status line at the bottom; both
 * streams stay readable. Writes go through an uncached ml_io_map() window, so the scanning
 * display sees each character immediately and a hang or panic leaves the log visible.
 *
 * Safe from any context that may print: no locks, no allocation, no scheduler use.
 * Every entry point is a no-op until qus_screen_init() has mapped a usable surface. */

/* Maps the surface if boot_args.Video is already populated; retried a bounded number of
 * times because the first console writes can precede the handoff. Idempotent. */
void qus_screen_init(void);
int  qus_screen_ready(void);

/* Console output: '\n' starts a line, '\r' returns to column 0, other bytes below 0x20 are
 * dropped and everything outside 0x20..0x7e draws as blank. */
void qus_screen_write(const void *bytes, size_t count);

/* Draws one line at 3x in the first three rows of this console's area, so a photograph of the
 * panel still names the last bring-up stage. */
void qus_screen_banner(const char *text);

/* Moves the scrolling log below the banner (row 0 is the first log row). */
void qus_screen_log_row(uint32_t row);

/* Replaces the live status line at the bottom of the screen. */
void qus_screen_status(const char *line);

/* Prints the mapped geometry, so a photo proves which surface was used. */
void qus_screen_report(void);

#endif
