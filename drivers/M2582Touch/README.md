# M2582Touch

Synaptics TCM touch on SPI4 for the Meizu 22 (M2582 / SM8735).

Hardware and protocol facts, their sources, and the open questions are in
`docs/research/04-touch-synaptics-tcm.md` at the workspace root.

| File | Contents |
|---|---|
| `TcmFrame.h` / `TcmFrame.c` | TouchComm frame validation and touch-report decoding. Plain C, no allocation, no hardware access. |
| `Test/tcm_frame_test.c` | Host test: legal frames, truncated frames, bad status, 0 and 8 objects. |
| `M2582Touch.cpp` | I/O glue skeleton: GENI SPI + attention/reset GPIOs, publishes the finger state through the same seqlock the HID glue reads. Not built yet. |

The constants that the factory module `synaptics_tcm2_ts.ko` confirmed (enable report 0x05, disable
0x06, eight objects at most) are marked as verified; the framing that has not been confirmed against
that module yet is marked as pending in the header, so nobody mistakes a guess for a measurement.

Build the host test:

    cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
       -I. TcmFrame.c Test/tcm_frame_test.c -o /tmp/tcm_frame_test && /tmp/tcm_frame_test
