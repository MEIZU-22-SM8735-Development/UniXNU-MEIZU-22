/* SPDX-License-Identifier: MIT
 * Framebuffer text console for the boot phase that has no display driver.
 *
 * The surface is the firmware's boot framebuffer: boot_args.Video carries it, and XNU
 * copies that into PE_state.video during PE_init_platform().
 *
 * Video.v_display == 0 selects XNU's *text* console, but that is not the same as "XNU does
 * not draw": initialize_screen() still maps the framebuffer and vcputc paints glyphs, only
 * the Apple-logo progress is suppressed. So the upper half of the panel belongs to XNU's
 * video console and this console owns the lower half plus one status line; that keeps the
 * kprintf stream (which reaches this hook, not the video console) readable next to it.
 *
 * The mapping is uncached (ml_io_map), which is what makes the log survive a hang: the
 * scanning display shows every write without a flush.
*/
#include "QcomUsbScreen.h"
#include "QcomUsbScreenFont.h"
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

/* Set by qcom_usb_debug_screen_off() when the display port's compositor presents its first frame.
 * From then on the panel is the compositor's: this console owns the lower half plus one status
 * line, and XNU's video console owns the rest, so leaving either painting overwrites the frame.
 * Kept inside this archive on purpose: the module imports a fixed set of kernel symbols, and a
 * symbol from another board archive is not one of them. */
static volatile uint32_t qus_panel_taken;

void qcom_usb_debug_screen_off(void)
{
    qus_panel_taken = 1;
}

/* initialize_screen() maps the same framebuffer with VM_WIMG_WCOMB on this platform (its
 * machine_routines.h sets HAS_UCNORMAL_MEM), so a device-nGnRnE alias here would be two memory
 * types for one physical page, which the architecture leaves UNPREDICTABLE. Match it, and put a
 * barrier after each drawing burst because write-combining is buffered. */
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
static void qus_barrier(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

#define QUS_TEXT_COLOR   0x00d6d6d6u
#define QUS_STATUS_COLOR 0x00ffd24du
#define QUS_BG_COLOR     0x00000000u
/* A failed map means boot_args.Video was not populated yet; the handoff can land after
 * the first console writes, so retry a few times instead of giving up for good. */
#define QUS_INIT_ATTEMPTS 64
/* The first three text rows hold the 3x stage banner; the log scrolls below them. */
#define QUS_LOG_FIRST_ROW 4u

static struct {
    char banner[48];
    int have_banner;
    volatile uint32_t *pixels;
    uint32_t stride;
    uint32_t width;
    uint32_t height;
    uint32_t cols;
    uint32_t first_row;   /* first text row owned by this console */
    uint32_t text_rows;   /* rows available between first_row and the status line */
    uint32_t status_row;
    uint32_t status_y;    /* pixel row where the 2x status line starts */
    uint32_t status_cols;
    uint32_t x;
    uint32_t y;
    uint32_t attempts;
    int ready;
} qus;

static void qus_fill(uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t color)
{
    uint32_t row;
    if (!qus.ready || x >= qus.width || y >= qus.height) return;
    for (row = 0; row < h && y + row < qus.height; row++) {
        volatile uint32_t *line = qus.pixels + (size_t)(y + row) * qus.stride + x;
        uint32_t limit = qus.width - x;
        uint32_t count = w < limit ? w : limit;
        for (uint32_t i = 0; i < count; i++) line[i] = color;
    }
}
static void qus_cell_at(uint32_t x0, uint32_t y0, char ch, uint32_t color, uint32_t scale)
{
    const uint8_t *glyph = 0;
    uint32_t w = QUS_GLYPH_WIDTH * scale, h = QUS_GLYPH_HEIGHT * scale;
    if (!scale || x0 + w > qus.width || y0 + h > qus.height) return;
    if (ch >= 0x20 && ch <= 0x7e) glyph = qus_font_glyphs[ch - 0x20];
    for (uint32_t r = 0; r < QUS_GLYPH_HEIGHT; r++) {
        uint8_t bits = glyph ? glyph[r] : 0;
        for (uint32_t dy = 0; dy < scale; dy++) {
            volatile uint32_t *line = qus.pixels + (size_t)(y0 + r * scale + dy) * qus.stride + x0;
            for (uint32_t c = 0; c < QUS_GLYPH_WIDTH; c++) {
                uint32_t value = (bits & (0x80u >> c)) ? color : QUS_BG_COLOR;
                for (uint32_t dx = 0; dx < scale; dx++) line[c * scale + dx] = value;
            }
        }
    }
}
static void qus_cell(uint32_t col, uint32_t row, char ch, uint32_t color)
{
    qus_cell_at(col * QUS_GLYPH_WIDTH, (qus.first_row + row) * QUS_GLYPH_HEIGHT,
                ch, color, 1);
}
/* The stage banner is what a photograph has to survive: three glyph rows at 3x fills 57 px and
 * carries about 50 characters, so the last bring-up stage stays legible from arm's length. */
static void qus_draw_banner(void)
{
    uint32_t y0, w = QUS_GLYPH_WIDTH * 3, h = QUS_GLYPH_HEIGHT * 3;
    y0 = qus.first_row * QUS_GLYPH_HEIGHT;
    qus_fill(0, y0, qus.width, QUS_LOG_FIRST_ROW * QUS_GLYPH_HEIGHT, QUS_BG_COLOR);
    for (uint32_t i = 0; qus.banner[i] && (i + 1) * w <= qus.width; i++)
        qus_cell_at(i * w, y0, qus.banner[i], QUS_STATUS_COLOR, 3);
    qus_barrier();
}

/* The stage banner is what a photograph has to survive: three glyph rows at 3x fills 57 px and
 * carries about 50 characters, so the last bring-up stage stays legible from arm's length. The
 * text is remembered because XNU's own video console scrolls the whole panel once it starts
 * printing, and a stale banner is worse than none: every status refresh redraws it. */
void qus_screen_banner(const char *text)
{
    uint32_t i = 0;
    if (!qus.ready || !text || qus_panel_taken) return;
    while (text[i] && i + 1 < sizeof(qus.banner)) {
        qus.banner[i] = text[i];
        i++;
    }
    qus.banner[i] = 0;
    qus.have_banner = 1;
    qus_draw_banner();
}

static void qus_clear_text(void)
{

    /* Rows above QUS_LOG_FIRST_ROW hold the stage banner and are never cleared here. */
    qus_fill(0, (qus.first_row + QUS_LOG_FIRST_ROW) * QUS_GLYPH_HEIGHT, qus.width,
             (qus.text_rows - QUS_LOG_FIRST_ROW) * QUS_GLYPH_HEIGHT, QUS_BG_COLOR);
    qus.x = 0;
    qus.y = QUS_LOG_FIRST_ROW;
}
static void qus_newline(void)
{
    qus.x = 0;
    if (++qus.y >= qus.text_rows) qus_clear_text();
}
/* No scroll: the panel is 140 text rows tall and copying the surface is far more
 * expensive than clearing it on the rare wrap. Recent output is what matters. */
static void qus_putc(char ch, uint32_t color)
{
    if (ch == '\n') { qus_newline(); return; }
    if (ch == '\r') { qus.x = 0; return; }
    if (ch < 0x20 || ch > 0x7e) return;
    qus_cell(qus.x, qus.y, ch, color);
    if (++qus.x >= qus.cols) qus_newline();
}
static void qus_puts(const char *text, uint32_t color)
{
    while (*text) qus_putc(*text++, color);
}
static char *qus_text(char *to, const char *text)
{
    while (*text) *to++ = *text++;
    return to;
}
static char *qus_dec(char *to, uint64_t value)
{
    char digits[24];
    uint32_t n = 0;
    do { digits[n++] = (char)('0' + (uint32_t)(value % 10u)); value /= 10u; } while (value);
    while (n) *to++ = digits[--n];
    return to;
}
static char *qus_hex(char *to, uint64_t value)
{
    static const char digits[16] = "0123456789abcdef";
    int shift;
    for (shift = 60; shift > 0 && !((value >> shift) & 0xfu); shift -= 4) { }
    for (; shift >= 0; shift -= 4) *to++ = digits[(value >> shift) & 0xfu];
    return to;
}

void qus_screen_init(void)
{
    uint64_t base = 0, row_bytes = 0, width = 0, height = 0;
    vm_offset_t mapped;
    if (qus.ready) return;
    base = (uint64_t)PE_state.video.v_baseAddr;
    /* The handoff fills PE_state.video from boot_args during PE_init_platform(), which can
     * land after the first console writes. Waiting without consuming an attempt is what lets
     * a later write take the surface instead of the panel staying dark for the whole boot. */
    if (!base) return;
    if (qus.attempts >= QUS_INIT_ATTEMPTS) return;
    qus.attempts++;
    row_bytes = (uint64_t)PE_state.video.v_rowBytes;
    width = (uint64_t)PE_state.video.v_width;
    height = (uint64_t)PE_state.video.v_height;
    /* Refuse anything that is not a plausible 32-bit surface: mapping what a wrong
     * boot_args entry points at would fault the kernel this console exists to observe. */
    if ((base & 3u) || !row_bytes || width < QUS_GLYPH_WIDTH || width > 8192u ||
        height < 2u * QUS_GLYPH_HEIGHT || height > 8192u || row_bytes < width * 4u) return;
    if (row_bytes > 0x10000u || row_bytes * height > (uint64_t)0x4000000u) return;
    mapped = ml_io_map_wcomb((vm_offset_t)base, (vm_size_t)(row_bytes * height));
    if (!mapped) return;
    qus.pixels = (volatile uint32_t *)(uintptr_t)mapped;
    qus.stride = (uint32_t)(row_bytes / 4u);
    qus.width = (uint32_t)width;
    qus.height = (uint32_t)height;
    qus.cols = qus.width / QUS_GLYPH_WIDTH;
    /* The status line is the most diagnostic line on the panel, so it is drawn at 2x; that
     * halves how many columns it has, and screen_status() trims its fields to match. */
    qus.status_y = qus.height - 2u * QUS_GLYPH_HEIGHT;
    qus.status_cols = qus.width / (2u * QUS_GLYPH_WIDTH);
    qus.status_row = qus.status_y / QUS_GLYPH_HEIGHT;
    /* XNU's own video console keeps painting this same surface from the top-left even in
     * text mode (v_display only suppresses the Apple-logo progress, not the glyph output),
     * so this console owns the lower half of the panel and never touches the upper half.
     * Both logs then stay readable instead of erasing each other. */
    qus.first_row = qus.status_row / 2u;
    qus.text_rows = qus.status_row - qus.first_row;
    qus.x = 0;
    qus.y = 0;
    qus.ready = 1;
    qus_clear_text();
    qus_fill(0, qus.status_y, qus.width, qus.height - qus.status_y, QUS_BG_COLOR);
}

int qus_screen_ready(void)
{
    return qus.ready;
}

void qus_screen_write(const void *bytes, size_t count)
{
    const char *text = bytes;
    if (!bytes || !count) return;
    /* The compositor owns the panel once it presents; the transport keeps its own log. */
    if (qus_panel_taken) return;
    /* Mapping happens only when qcom_usb_debug_init() asks for it, never lazily from a
     * console write: PE_state.video is filled in PE_init_platform(), which runs before the
     * startup phases, so a lazy map here could reach ml_io_map() earlier than any proven
     * point -- and faulting inside the console path is the silent death this console fixes. */
    if (!qus.ready) return;
    while (count--) qus_putc(*text++, QUS_TEXT_COLOR);
    qus_barrier();
}

void qus_screen_log_row(uint32_t row)
{
    if (!qus.ready || row >= qus.text_rows) return;
    qus.x = 0;
    qus.y = row;
}

void qus_screen_status(const char *line)
{
    if (!qus.ready || qus_panel_taken) return;
    if (qus.have_banner) qus_draw_banner();
    qus_fill(0, qus.status_y, qus.width, qus.height - qus.status_y, QUS_BG_COLOR);
    for (uint32_t col = 0; line[col] && col < qus.status_cols; col++)
        qus_cell_at(col * 2u * QUS_GLYPH_WIDTH, qus.status_y, line[col], QUS_STATUS_COLOR, 2u);
    qus_barrier();
}

void qus_screen_report(void)
{
    char line[160];
    char *p = line;
    if (!qus.ready) return;
    p = qus_text(p, "screen fb=");
    p = qus_hex(p, (uint64_t)(uintptr_t)PE_state.video.v_baseAddr);
    p = qus_text(p, " str=");
    p = qus_dec(p, qus.stride);
    p = qus_text(p, " px=");
    p = qus_dec(p, qus.width);
    p = qus_text(p, "x");
    p = qus_dec(p, qus.height);
    p = qus_text(p, " cell=");
    p = qus_dec(p, qus.cols);
    p = qus_text(p, "x");
    p = qus_dec(p, qus.text_rows);
    p = qus_text(p, " rows=");
    p = qus_dec(p, qus.first_row);
    p = qus_text(p, "-");
    p = qus_dec(p, qus.status_row);
    *p = 0;
    qus_puts(line, QUS_TEXT_COLOR);
    qus_puts("\n", QUS_TEXT_COLOR);
}
