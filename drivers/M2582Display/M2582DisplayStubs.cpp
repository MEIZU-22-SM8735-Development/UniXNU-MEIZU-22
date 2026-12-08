/*
 * The two loader symbols and the logging shim the display stand-ins need.
 *
 * MiniIOMobileFramebuffer.cpp and MiniIOSurface.cpp come from the Xiaomi 15 port (hakios-arm64e-dada),
 * written against the same XNU (12377.121.6) but not against this kernel. They reference three symbols that
 * exist only in that kernel's patch series:
 *
 *   redwood_tl(fmt, ...)      that port's line logger
 *   loader_log_line(line)     the line sink its logging goes through
 *   loader_recording[3]      { physical address, bytes, kernel address } of the loader's frame recording
 *
 * The first two are logging, and are forwarded to IOLog here. The third describes a debug feature of that
 * port (recording every presented frame into a buffer the loader left behind); nothing in this kernel
 * produces such a recording, so the array stays zero. The display code reads it only to publish the
 * descriptor, and it treats a zero address as "no recording" -- see the `if (loader_recording[0] != 0)`
 * guard next to its use.
 */
#include <IOKit/IOLib.h>
#include <stdarg.h>
#include <stdint.h>

extern "C" uint64_t loader_recording[3] = { 0, 0, 0 };

extern "C" void loader_log_line(const char * line)
{
    if (line != nullptr) {
        IOLog("%s\n", line);
    }
}

extern "C" void redwood_tl(const char * format, ...)
{
    va_list ap;

    va_start(ap, format);
    vprintf(format, ap);
    va_end(ap);
}
