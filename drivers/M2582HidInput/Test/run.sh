#!/bin/sh
# Host test for the report descriptor. Needs only a C compiler: the descriptor is pure data.
set -eu
cd "$(dirname "$0")/.."
${CC:-cc} -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I. \
    -o "${TMPDIR:-/tmp}/m2582-hid-descriptor-test" Test/hid_descriptor_test.c M2582HidReportDescriptor.c
"${TMPDIR:-/tmp}/m2582-hid-descriptor-test"
