#!/usr/bin/env python3
"""Follow the XNU USB console by serial number, and never fail silently.

Why this exists: the previous reader opened a hardcoded /dev/ttyACM0 read-only and retried
open failures without logging them. The board re-enumerates from the firmware console
(serial M2582XNU) to the kernel console (serial M2582XnuDebug) on the same tty path, and any
other process that grabs the port first makes our open fail with EBUSY -- which looked exactly
like "the kernel printed nothing", even though the 48-byte IN transfer armed by the kernel is
already sitting in the controller and goes out as soon as somebody actually reads it.

So: pick the device by serial, open read-write (DTR is only asserted on an activating open),
say explicitly when a port disappears, and warn when another process holds it.

Usage:
    read-xnu-console.py [--log FILE] [--seconds N] [--serial M2582XnuDebug] [--any]
"""

import argparse
import errno
import fcntl
import glob
import os
import struct
import select
import sys
import termios
import time
import tty


def find_by_id(serial, any_serial):
    """Resolve /dev/serial/by-id entries to a tty, preferring the kernel console's serial."""
    candidates = []
    for link in sorted(glob.glob('/dev/serial/by-id/*')):
        name = os.path.basename(link)
        if serial in name or (any_serial and 'M2582' in name):
            candidates.append((serial in name, link, os.path.realpath(link)))
    candidates.sort(reverse=True)
    return [(link, path) for _exact, link, path in candidates]


def holders(tty_path):
    """Processes that already hold this tty; a reader that ignores this reports silence."""
    found = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            for fd in os.listdir('/proc/%s/fd' % pid):
                try:
                    if os.readlink('/proc/%s/fd/%s' % (pid, fd)) == tty_path:
                        cmd = open('/proc/%s/comm' % pid).read().strip()
                        found.append('%s(%s)' % (cmd, pid))
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--log', default='xnu-console.log')
    parser.add_argument('--seconds', type=float, default=600.0)
    parser.add_argument('--serial', default='M2582XnuDebug',
                        help='USB serial of the kernel console (firmware is M2582XNU)')
    parser.add_argument('--any', action='store_true', help='accept any M2582 device')
    args = parser.parse_args()

    out = open(args.log, 'wb', buffering=0)
    deadline = time.time() + args.seconds
    announced = None
    while time.time() < deadline:
        devices = find_by_id(args.serial, args.any)
        if not devices:
            if announced != 'absent':
                out.write(b'\n=== %s no M2582 serial device ===\n' % time.strftime('%H:%M:%S').encode())
                announced = 'absent'
            time.sleep(0.2)
            continue
        link, tty_path = devices[0]
        busy = holders(tty_path)
        try:
            # O_NONBLOCK so a wedged device (kernel panicked, controller stopped answering
            # control transfers) makes this fail fast instead of hanging the whole reader.
            fd = os.open(tty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as error:
            if announced != ('busy', error.errno):
                hint = errno.errorcode.get(error.errno, str(error.errno))
                out.write(b'\n=== %s open %s failed: %s%s ===\n' % (
                    time.strftime('%H:%M:%S').encode(), tty_path.encode(), hint.encode(),
                    (' (held by ' + ', '.join(busy) + ')').encode() if busy else b''))
                announced = ('busy', error.errno)
            time.sleep(0.05)
            continue
        try:
            # A stopped controller can block the line discipline's termios ioctls forever;
            # say where we are so "no output" is never mistaken for "nothing happened".
            out.write(b'\n=== %s opened %s, configuring ===\n' % (
                time.strftime('%H:%M:%S').encode(), tty_path.encode()))
            try:
                # tty.setraw() defaults to TCSAFLUSH, which drains the output queue. A cdc_acm
                # port whose device side (XNU) has not armed its IN endpoint yet never finishes
                # that drain, and the reader hangs in set_termios forever -- exactly the
                # "kernel printed nothing" illusion this tool exists to kill. TCSANOW only
                # changes local line discipline flags and cannot wait on the device.
                attrs = termios.tcgetattr(fd)
                attrs[0] &= ~(termios.BRKINT | termios.ICRNL | termios.INPCK |
                              termios.ISTRIP | termios.IXON)
                attrs[1] &= ~termios.OPOST
                attrs[2] &= ~(termios.CSIZE | termios.PARENB)
                attrs[2] |= termios.CS8
                attrs[3] &= ~(termios.ECHO | termios.ICANON | termios.IEXTEN | termios.ISIG)
                attrs[6][termios.VMIN] = 1
                attrs[6][termios.VTIME] = 0
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
            except OSError as error:
                out.write(b'\n=== %s setraw failed: %s (device likely wedged) ===\n' % (
                    time.strftime('%H:%M:%S').encode(),
                    errno.errorcode.get(error.errno, str(error.errno)).encode()))
                os.close(fd)
                announced = None
                time.sleep(0.5)
                continue
            # cdc_acm sends SET_CONTROL_LINE_STATE when the port is activated; raise DTR/RTS
            # explicitly so the kernel's dwc3_ready() cannot stay false because of this reader.
            try:
                fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack('I', termios.TIOCM_DTR | termios.TIOCM_RTS))
            except OSError as error:
                out.write(b'\n=== %s DTR raise failed: %s ===\n' % (
                    time.strftime('%H:%M:%S').encode(),
                    errno.errorcode.get(error.errno, str(error.errno)).encode()))
            out.write(b'\n=== %s attached %s (%s)%s ===\n' % (
                time.strftime('%H:%M:%S').encode(), os.path.basename(link).encode(), tty_path.encode(),
                (' holders: ' + ', '.join(busy)).encode() if busy else b''))
            announced = 'attached'
            try:
                os.set_blocking(fd, True)
            except (AttributeError, OSError):
                pass
            while time.time() < deadline:
                ready, _, _ = select.select([fd], [], [], 0.05)
                if not ready:
                    continue
                try:
                    chunk = os.read(fd, 4096)
                except OSError as error:
                    out.write(b'\n=== %s read stopped: %s ===\n' % (
                        time.strftime('%H:%M:%S').encode(),
                        errno.errorcode.get(error.errno, str(error.errno)).encode()))
                    break
                if not chunk:
                    out.write(b'\n=== %s end of stream ===\n' % time.strftime('%H:%M:%S').encode())
                    break
                out.write(b'\n=== %s ===\n' % time.strftime('%H:%M:%S').encode())
                out.write(chunk)
        finally:
            os.close(fd)
            announced = None
    out.write(b'\n=== %s reader exiting ===\n' % time.strftime('%H:%M:%S').encode())


if __name__ == '__main__':
    main()
